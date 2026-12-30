// ROS 2 port of the ROS 1 official_keyframe_adapter (exploration/ros1/skid_keyframe): same topics,
// parameters (ROS 1 "a/b" is ROS 2 "a.b") and behaviour. The ROS-free headers are those of exploration/common/skid_keyframe;
// skid_keyframe/ros2/contract.hpp and scan_match.hpp are the ROS 1 contract.hpp and scan_match.hpp on ROS 2 types.
// QoS (ROS 1 queue sizes as depths, all reliable): clouds 5, odometry 30, requests 100, pose reference status 3
// transient local (latched on ROS 1), publishers volatile.
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <unordered_map>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <skid_msgs/msg/commerge_descriptor.hpp>
#include <skid_msgs/msg/commerge_map_update.hpp>
#include <skid_msgs/msg/commerge_scan_request.hpp>
#include <skid_msgs/msg/commerge_scan_response.hpp>
#include <skid_msgs/msg/pose_reference_status.hpp>
#include <solid/extractor.hpp>
#include <inlier_core/encoder.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include "skid_keyframe/ros2/contract.hpp"
#include "skid_keyframe/ros2/scan_match.hpp"
#include "skid_keyframe/inlierpp_uplink.hpp"
#include "skid_keyframe/inlier_ground.hpp"
#include "skid_keyframe/inlier_measured_ground.hpp"

namespace so=skid_keyframe;
using Cloud2=sensor_msgs::msg::PointCloud2;
using Odometry=nav_msgs::msg::Odometry;
class Adapter : public rclcpp::Node {
  using Sync=message_filters::sync_policies::ApproximateTime<Cloud2,Odometry>;
  message_filters::Subscriber<Cloud2> cloud_;
  message_filters::Subscriber<Odometry> odom_;
  std::unique_ptr<message_filters::Synchronizer<Sync>> sync_;
  rclcpp::Subscription<skid_msgs::msg::PoseReferenceStatus>::SharedPtr origin_sub_;
  rclcpp::Subscription<so::msg::CommergeScanRequest>::SharedPtr request_sub_;
  rclcpp::Publisher<so::msg::CommergeDescriptor>::SharedPtr descriptors_,local_descriptors_;
  rclcpp::Publisher<so::msg::CommergeScanResponse>::SharedPtr responses_;
  rclcpp::Publisher<so::msg::CommergeMapUpdate>::SharedPtr updates_;
  skid_msgs::msg::PoseReferenceStatus origin_;
  std::unique_ptr<solid::Extractor> extractor_;
  std::unique_ptr<inlier::Encoder> inlier_;double inlier_voxel_{.5};
  std::map<std::uint64_t,so::msg::CommergeScanResponse> cache_;
  std::string robot_;
  so::Stamp last_;
  // Livox: a keyframe is the last accumulate_scans_ registered scans (map frame), as
  // non-repetitive scanners are used; 1 keeps the single-scan keyframe.
  int accumulate_scans_{1};std::deque<commerge::Cloud> recent_;
  std::uint64_t sequence_{0},bytes_{0},max_bytes_;
  int max_cache_;double period_,slop_;
  // Scan cache record (logging only): keyframes put in and evicted, requests served and not served by reason;
  // a throttled WARN per request not served, and a "scan_cache_stats" line every 10 s (read by scan_health.py).
  std::uint64_t inserts_{0},evictions_{0},evicted_upto_{0},served_{0},miss_origin_{0},miss_not_cached_{0},miss_identity_{0};
  rclcpp::TimerBase::SharedPtr stats_timer_;
  void logStats() {
    RCLCPP_INFO_STREAM(get_logger(),robot_<<" scan_cache_stats {\"robot\":\""<<robot_<<"\",\"inserts\":"<<inserts_<<",\"evictions\":"<<evictions_
      <<",\"evicted_upto_id\":"<<evicted_upto_<<",\"cached\":"<<cache_.size()<<",\"cached_bytes\":"<<bytes_
      <<",\"oldest_cached_id\":"<<(cache_.empty()?0:cache_.begin()->first)<<",\"served\":"<<served_
      <<",\"not_served\":{\"origin_not_initialized\":"<<miss_origin_<<",\"not_cached\":"<<miss_not_cached_
      <<",\"identity_mismatch\":"<<miss_identity_<<"}}");
  }
  // Keyframe dump (keyframe_dump_dir, default off): every published keyframe's InLiER input and output
  // appended to <dir>/<robot>.kfdump for offline replays. Nothing on the wire changes.
  std::ofstream dump_;std::unique_ptr<inlier::Encoder> dump_encoder_;
  // Commerge++ uplink (inlierpp_uplink_bits >= 0, default off; needs descriptor inlier): every keyframe also as an
  // InLiER++ PROTOCOL v1 payload (inlierpp_uplink.hpp) on /<robot>/commergepp/uplink, for the Commerge++ server.
  int uplink_bits_{-1};rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr uplink_;inlier::InLiERConfig inlier_config_;
  so::ground::Setting ground_;long ground_given_{0},ground_keyframes_{0};
  // inlier.ground_plane measured: the ground height measured from this robot's own keyframes (default off)
  std::unique_ptr<so::ground::MeasuredGround> measured_;std::map<std::string,long> measured_sources_;

  // Parameters as ROS 1's param(): declared on first use with the default; a double also takes an integer.
  static rcl_interfaces::msg::ParameterDescriptor anyType() {
    rcl_interfaces::msg::ParameterDescriptor d;d.dynamic_typing=true;return d;
  }
  rclcpp::Parameter declared(const std::string& name,const rclcpp::ParameterValue& fallback) {
    if(!has_parameter(name))declare_parameter(name,fallback,anyType());
    return get_parameter(name);
  }
  double real(const std::string& name,double fallback) {
    const auto p=declared(name,rclcpp::ParameterValue(fallback));
    return p.get_type()==rclcpp::ParameterType::PARAMETER_INTEGER?double(p.as_int()):p.as_double();
  }
  int integer(const std::string& name,int fallback) {return int(declared(name,rclcpp::ParameterValue(fallback)).as_int());}
  bool flag(const std::string& name,bool fallback) {return declared(name,rclcpp::ParameterValue(fallback)).as_bool();}
  std::string text(const std::string& name,const std::string& fallback) {
    return declared(name,rclcpp::ParameterValue(fallback)).as_string();
  }
  // ROS 1 setParam(): a parameter other nodes and tools read back.
  template<class T> void put(const std::string& name,const T& value) {
    if(!has_parameter(name))declare_parameter(name,rclcpp::ParameterValue(value),anyType());
    set_parameter(rclcpp::Parameter(name,value));
  }

 public:
  Adapter() : rclcpp::Node("official_keyframe_adapter") {
    robot_=text("robot_id","");
    if(!so::supportedRobot(robot_))throw std::runtime_error("unknown robot");
    solid::Config c;
    const double up=real("fov_up",15.),down=real("fov_down",-15.);
    const double minimum=real("min_range",1.6),maximum=real("max_range",80.),voxel=real("voxel_size",.4);
    if(!std::isfinite(up)||!std::isfinite(down)||!std::isfinite(minimum)||!std::isfinite(maximum)||
       !std::isfinite(voxel)||up<=down||up>90||down<-90||minimum<0||maximum<=minimum||voxel<=0)
      throw std::runtime_error("invalid SOLiD sensor geometry");
    c.fov_up=up;c.fov_down=down;c.min_range=minimum;c.max_range=maximum;c.voxel_size=voxel;
    const int nr=integer("num_range",40),na=integer("num_angle",60),nh=integer("num_height",16);
    // Only R/A lengths are on the wire. Elevation bins are internal to SOLiD;
    // do not silently retain Config's HDL-64 default when using the VLP-16.
    if(nr!=40||na!=60)throw std::runtime_error("descriptor dimensions differ from pinned wire contract");
    if(nh<2||nh>128)throw std::runtime_error("invalid SOLiD elevation bin count");
    c.num_range=nr;c.num_angle=na;c.num_height=nh;
    extractor_=std::make_unique<solid::Extractor>(c);
    descriptor_voxel_=real("descriptor_voxel_m",0.);
    if(!std::isfinite(descriptor_voxel_)||descriptor_voxel_<0)throw std::runtime_error("descriptor_voxel_m must be >= 0");
    put("effective_num_height",int(extractor_->config().num_height));
    put("effective_min_range",double(extractor_->config().min_range));
    const std::string descriptor=text("descriptor","solid");
    if(descriptor=="inlier") {
      inlier::InLiERConfig ic;inlier_voxel_=real("inlier.voxel_size",.5);
      ic.z_max=real("inlier.z_max",ic.z_max);ic.r_max=real("inlier.r_max",ic.r_max);ic.xy_max=real("inlier.xy_max",ic.xy_max);
      ic.cell_size=real("inlier.cell_size",ic.cell_size);ic.N_h=integer("inlier.N_h",ic.N_h);
      ic.ransac_min_inliers=integer("inlier.ransac_min_inliers",ic.ransac_min_inliers);
      if(!(inlier_voxel_>0))throw std::runtime_error("invalid InLiER voxel");
      inlier_=std::make_unique<inlier::Encoder>(ic);inlier_config_=ic;
    } else if(descriptor!="solid")throw std::runtime_error("descriptor must be solid or inlier");
    const std::string dump_dir=text("keyframe_dump_dir","");
    if(!dump_dir.empty()) {
      std::filesystem::create_directories(dump_dir);
      dump_.open(dump_dir+"/"+robot_+".kfdump",std::ios::binary|std::ios::app);
      if(!dump_)throw std::runtime_error("cannot open keyframe dump");
      if(!inlier_){inlier_voxel_=real("inlier.voxel_size",.5);dump_encoder_=std::make_unique<inlier::Encoder>(inlier::InLiERConfig());}
    }
    // Ground plane for InLiER (skid_keyframe/inlier_ground.hpp). ransac, the default, is the encoder alone.
    const std::string ground=text("inlier.ground_plane","ransac");ground_.mode=so::ground::mode(ground);
    if(ground_.mode!=so::ground::Mode::kRansac) {
      if(!inlier_&&!dump_encoder_)throw std::runtime_error("inlier/ground_plane needs descriptor inlier");
      // The platform's sensor height above the ground, from its navigation configuration (launch passes it).
      // level_scan takes the height from the scan instead.
      if(ground_.mode!=so::ground::Mode::kLevelScan) {
        const std::string name="platform_navigation.terrainAnalysisExt.terrainUnderVehicle";
        const auto under=declared(name,rclcpp::ParameterValue());
        if(under.get_type()==rclcpp::ParameterType::PARAMETER_NOT_SET)
          throw std::runtime_error("inlier/ground_plane "+ground+" needs "+name);
        ground_.sensor_height_m=-(under.get_type()==rclcpp::ParameterType::PARAMETER_INTEGER?double(under.as_int()):under.as_double());
      }
      if(ground_.mode==so::ground::Mode::kMeasured) {
        // inlier.measured_per_keyframe: true for a platform without a constant sensor height (the drone)
        so::ground::MeasuredSetting m;m.per_keyframe=flag("inlier.measured_per_keyframe",false);
        m.configured_height_m=ground_.sensor_height_m;measured_=std::make_unique<so::ground::MeasuredGround>(m);
        RCLCPP_INFO_STREAM(get_logger(),robot_<<" InLiER ground plane measured from the scans, "<<(m.per_keyframe?"per keyframe (level_scan fallback)":
          "platform height = median of the measured ones")<<", configured "<<m.configured_height_m<<" m until measured");
      }
      ground_.max_tilt_deg=real("inlier.ground_max_tilt_deg",ground_.max_tilt_deg);
      ground_.height_band_m=real("inlier.ground_height_band_m",ground_.height_band_m);
      so::ground::check(ground_);
      RCLCPP_INFO_STREAM(get_logger(),robot_<<" InLiER ground plane: "<<ground<<", sensor "<<ground_.sensor_height_m<<" m above the ground, guard "
        <<ground_.max_tilt_deg<<" deg / "<<ground_.height_band_m<<" m");
    }
    uplink_bits_=integer("inlierpp_uplink_bits",-1);
    if(uplink_bits_>=0) {
      if(!inlier_||uplink_bits_>8)throw std::runtime_error("inlierpp_uplink_bits needs descriptor inlier and 0-8 bits");
      uplink_=create_publisher<std_msgs::msg::UInt8MultiArray>("/"+robot_+"/commergepp/uplink",rclcpp::QoS(100));
      // What the server must share to decode the stream (commergepp.inlier: cfg.key), for its start-up check.
      put("inlierpp_stream_key",double(so::uplink::streamKey(uplink_bits_,false,inlier_config_)));
    }
    accumulate_scans_=integer("accumulate_scans",1);if(accumulate_scans_<1)throw std::runtime_error("accumulate_scans must be >= 1");
    period_=real("keyframe_period_s",1.);slop_=real("maximum_sync_slop_s",.05);
    max_cache_=integer("maximum_cached_keyframes",256);const int mib=integer("maximum_cache_mebibytes",256);
    if(!std::isfinite(period_)||period_<=0||!std::isfinite(slop_)||slop_<0||max_cache_<=0||mib<=0)
      throw std::runtime_error("invalid cache/timing parameters");
    max_bytes_=std::uint64_t(mib)*1024*1024;
    descriptors_=create_publisher<so::msg::CommergeDescriptor>("/fleet/commerge_official/descriptors",rclcpp::QoS(100));
    local_descriptors_=create_publisher<so::msg::CommergeDescriptor>("/"+robot_+"/commerge_transport/adapter/descriptors_out",rclcpp::QoS(100));
    responses_=create_publisher<so::msg::CommergeScanResponse>("/fleet/commerge_official/selected_scan_responses",rclcpp::QoS(20));
    updates_=create_publisher<so::msg::CommergeMapUpdate>("/fleet/commerge_official/map_updates",rclcpp::QoS(5));
    origin_sub_=create_subscription<skid_msgs::msg::PoseReferenceStatus>("/"+robot_+"/pose_reference_status",
      rclcpp::QoS(3).transient_local(),
      [this](const skid_msgs::msg::PoseReferenceStatus::ConstSharedPtr s){
        if(s->robot_id==robot_&&!s->origin_initialized) {
          origin_.origin_initialized=false;cache_.clear();bytes_=0;return;
        }
        if(s->robot_id!=robot_||s->pose_reference_mode!="local_origin"||s->global_pose_available||!s->origin_initialized||!s->origin_epoch||
           so::isZero(s->origin_source_stamp)||s->local_map_frame!=robot_+"/map"||s->header.frame_id!=s->local_map_frame)return;
        if(origin_.origin_initialized && so::before(s->origin_source_stamp,origin_.origin_source_stamp))return;
        if(origin_.origin_epoch!=s->origin_epoch||origin_.origin_source_stamp!=s->origin_source_stamp) {
          cache_.clear();recent_.clear();last_=so::Stamp();bytes_=0;sequence_=0;
        }
        origin_=*s;
      });
    request_sub_=create_subscription<so::msg::CommergeScanRequest>("/fleet/commerge_official/selected_scan_requests",
      rclcpp::QoS(100),std::bind(&Adapter::fetch,this,std::placeholders::_1));
    stats_timer_=create_wall_timer(std::chrono::seconds(10),[this]{logStats();});
    cloud_.subscribe(this,"/"+robot_+"/registered_scan",rclcpp::QoS(5).get_rmw_qos_profile());
    odom_.subscribe(this,"/"+robot_+"/state_estimation",rclcpp::QoS(30).get_rmw_qos_profile());
    sync_=std::make_unique<message_filters::Synchronizer<Sync>>(Sync(30),cloud_,odom_);
    sync_->registerCallback(std::bind(&Adapter::scan,this,std::placeholders::_1,std::placeholders::_2));
    put("implementation",std::string("sparolab/SOLiD solid::Extractor single_sensor_keyframe"));
    RCLCPP_INFO_STREAM(get_logger(),robot_<<" official SOLiD adapter ready; no GT input; elevation bins="
      <<c.num_height<<", FOV="<<c.fov_down<<":"<<c.fov_up<<", descriptor range="
      <<c.min_range<<":"<<c.max_range<<", voxel="<<c.voxel_size);
  }
 private:
  // SKID_MATCHER=solid (descriptor_voxel_m 0.5): SOLiD of the scan with one point, the first, per voxel -- the points the
  // keyframe dump holds and skid_merge registers, so that a live run makes the descriptors the offline replays were made with
  double descriptor_voxel_{0};
  static std::vector<Eigen::Vector3f> thinned(const std::vector<Eigen::Vector3f>& points,double voxel) {
    std::unordered_map<std::uint64_t,char> seen;seen.reserve(points.size());std::vector<Eigen::Vector3f> out;
    for(const auto& q:points){const Eigen::Vector3i c=(q.cast<double>()/voxel).array().floor().cast<int>();
      const std::uint64_t k=(std::uint64_t(std::uint32_t(c.x()+(1<<20)))<<42)|(std::uint64_t(std::uint32_t(c.y()+(1<<20)))<<21)|std::uint64_t(std::uint32_t(c.z()+(1<<20)));
      if(seen.emplace(k,0).second)out.push_back(q);}
    return out;
  }
  void scan(const Cloud2::ConstSharedPtr& cloud,const Odometry::ConstSharedPtr& odom) {
    const so::Stamp now=this->now();
    if(!origin_.origin_initialized||cloud->header.frame_id!=origin_.local_map_frame||
       odom->header.frame_id!=origin_.local_map_frame||odom->child_frame_id!=robot_+"/velodyne"||
       so::before(cloud->header.stamp,origin_.origin_source_stamp)||so::before(now,cloud->header.stamp)||
       std::abs(so::durationSec(cloud->header.stamp,odom->header.stamp))>slop_)return;
    try {
      const auto T=so::matrix(odom->pose.pose);
      const auto map=so::decode(*cloud);
      if(accumulate_scans_>1){recent_.push_back(map);while(int(recent_.size())>accumulate_scans_)recent_.pop_front();}
      if(!so::isZero(last_)&&so::durationSec(cloud->header.stamp,last_)<period_)return;
      if(map.rows()<200)return;
      commerge::Cloud acc;
      if(accumulate_scans_>1){long n=0;for(const auto& c:recent_)n+=c.rows();acc.resize(n,map.cols());n=0;
        for(const auto& c:recent_){acc.middleRows(n,c.rows())=c;n+=c.rows();}}
      auto sensor=so::transform(accumulate_scans_>1?acc:map,T.inverse());
      if(accumulate_scans_>1) {
        // Thin the accumulated cloud (0.1 m voxels) so a keyframe costs about one scan in the cache.
        std::unordered_map<std::uint64_t,long> seen;seen.reserve(sensor.rows());commerge::Cloud thin(sensor.rows(),sensor.cols());long k=0;
        for(long i=0;i<sensor.rows();++i){const Eigen::Vector3i c=(sensor.row(i).head<3>().transpose().cast<double>()/0.1).array().floor().cast<int>();
          const std::uint64_t key=(std::uint64_t(std::uint32_t(c.x()+(1<<20)))<<42)|(std::uint64_t(std::uint32_t(c.y()+(1<<20)))<<21)|std::uint64_t(std::uint32_t(c.z()+(1<<20)));
          if(seen.emplace(key,k).second)thin.row(k++)=sensor.row(i);}
        sensor=thin.topRows(k);
      }
      std::vector<Eigen::Vector3f> points;points.reserve(sensor.rows());
      for(long i=0;i<sensor.rows();++i)points.push_back(sensor.row(i).head<3>().transpose());
      const auto desc=extractor_->extract(descriptor_voxel_>0?thinned(points,descriptor_voxel_):points);
      if(!desc.rsolid.allFinite()||desc.rsolid.norm()==0||!desc.asolid.allFinite()){
        RCLCPP_WARN_STREAM_THROTTLE(get_logger(),*get_clock(),5000,robot_<<" keyframe skipped: empty SOLiD ("<<points.size()<<" points)");return;}
      so::msg::CommergeDescriptor d;
      d.header=cloud->header;d.robot_id=robot_;d.pose_reference_mode="local_origin";
      d.origin_epoch=origin_.origin_epoch;d.origin_source_stamp=origin_.origin_source_stamp;
      d.keyframe_id=++sequence_;d.source_stamp=cloud->header.stamp;d.local_map_frame=origin_.local_map_frame;
      d.sensor_frame=robot_+"/velodyne";d.local_sensor_pose=odom->pose.pose;d.submap_scan_count=accumulate_scans_>1?recent_.size():1;
      d.point_count=sensor.rows();d.descriptor_backend=inlier_?so::kInlierBackend:so::kBackend;
      inlier::Encoder::PointMatrix P;std::pair<inlier::Keypoints,inlier::Tokens> encoded;
      if(inlier_||dump_.is_open()) {
        // InLiER encodes a voxelised sensor-frame scan (its reference pipeline
        // downsamples at voxel_size before encoding).
        std::unordered_map<std::uint64_t,Eigen::Vector3d> cells;cells.reserve(points.size());
        for(const auto& q:points){const Eigen::Vector3d p=q.cast<double>();const Eigen::Vector3i c=(p/inlier_voxel_).array().floor().cast<int>();
          const std::uint64_t k=(std::uint64_t(std::uint32_t(c.x()+(1<<20)))<<42)|(std::uint64_t(std::uint32_t(c.y()+(1<<20)))<<21)|std::uint64_t(std::uint32_t(c.z()+(1<<20)));
          cells.emplace(k,p);}
        P.resize(cells.size(),3);long r=0;for(const auto& kv:cells)P.row(r++)=kv.second.transpose();
        const inlier::Encoder& encoder=inlier_?*inlier_:*dump_encoder_;
        so::ground::Choice plane;
        if(measured_) {
          // the drone's fallback is level_scan; a ground robot always gets a height (configured until measured)
          so::ground::Setting scan=ground_;scan.mode=so::ground::Mode::kLevelScan;
          so::ground::Choice fallback;double fallback_h=NAN;
          if(measured_->perKeyframe()){fallback=so::ground::choose(scan,encoder.config(),P,T);fallback_h=fallback.ransac_height_m;}
          const double stamp=so::toSec(cloud->header.stamp);
          measured_->add(stamp,Eigen::Matrix4d(T),P);
          const so::ground::MeasuredResult m=measured_->measure(stamp,Eigen::Matrix4d(T),fallback_h);
          ++measured_sources_[so::ground::name(m.source)];if(!m.why.empty())++measured_sources_["gate:"+m.why];
          if(m.has_height){plane.plane=so::ground::level(Eigen::Matrix4d(T),m.height_m);plane.given=true;}
          else plane=fallback;
          std::string so_far;for(const auto& kv:measured_sources_)so_far+=kv.first+" "+std::to_string(kv.second)+", ";
          RCLCPP_INFO_STREAM_THROTTLE(get_logger(),*get_clock(),60000,robot_<<" InLiER measured ground: "<<m.height_m<<" m ("<<so::ground::name(m.source)
            <<(m.why.empty()?"":", gate failed: "+m.why)<<"); per keyframe so far: "<<so_far);
        } else plane=so::ground::choose(ground_,encoder.config(),P,T);
        encoded=encoder.Encode(P,plane.plane);
        if(ground_.mode!=so::ground::Mode::kRansac) {
          ground_given_+=plane.given;++ground_keyframes_;
          RCLCPP_INFO_STREAM_THROTTLE(get_logger(),*get_clock(),60000,
            robot_<<" InLiER ground plane: level plane given in "<<ground_given_<<" of "<<ground_keyframes_<<" keyframes");
        }
      }
      if(inlier_) {
        d.inlier_tokens=encoded.second.token_id;
        if(d.inlier_tokens.empty()){
          RCLCPP_WARN_STREAM_THROTTLE(get_logger(),*get_clock(),5000,robot_<<" keyframe skipped: no InLiER tokens ("<<P.rows()<<" voxels)");return;}
      }
      d.solid_range.assign(desc.rsolid.data(),desc.rsolid.data()+desc.rsolid.size());
      d.solid_angle.assign(desc.asolid.data(),desc.asolid.data()+desc.asolid.size());
      so::msg::CommergeScanResponse response;
      response.header=d.header;response.robot_id=robot_;response.pose_reference_mode=d.pose_reference_mode;
      response.origin_epoch=d.origin_epoch;response.origin_source_stamp=d.origin_source_stamp;
      response.keyframe_id=d.keyframe_id;response.source_stamp=d.source_stamp;response.local_map_frame=d.local_map_frame;
      response.sensor_frame=d.sensor_frame;response.local_sensor_pose=d.local_sensor_pose;
      response.point_count=d.point_count;response.available=true;
      // Selected scan payload is sensor-frame; upstream Session transforms it once.
      std_msgs::msg::Header h=d.header;h.frame_id=d.sensor_frame;
      response.cloud=so::encode(sensor,h);response.serialized_bytes=so::serializedBytes(response.cloud);
      d.cached_scan_bytes=response.serialized_bytes;
      if(d.cached_scan_bytes>max_bytes_){
        RCLCPP_WARN_STREAM_THROTTLE(get_logger(),*get_clock(),5000,robot_<<" keyframe skipped: scan larger than cache");return;}
      cache_[d.keyframe_id]=std::move(response);bytes_+=d.cached_scan_bytes;++inserts_;
      while(cache_.size()>std::size_t(max_cache_)||bytes_>max_bytes_) {
        bytes_-=cache_.begin()->second.serialized_bytes;evicted_upto_=cache_.begin()->first;cache_.erase(cache_.begin());
        ++evictions_;
      }
      last_=d.source_stamp;descriptors_->publish(d);local_descriptors_->publish(d);
      if(uplink_bits_>=0) {
        std_msgs::msg::UInt8MultiArray m;m.data=so::uplink::payload(d.keyframe_id,T,encoded.first,encoded.second.token_id,uplink_bits_,inlier_config_);
        uplink_->publish(m);
      }
      if(dump_.is_open())dump(d,T,P,encoded);
      // Map accumulation has its own local-frame stream, never a sensor cloud.
      so::msg::CommergeMapUpdate u;u.header=d.header;u.robot_id=robot_;u.pose_reference_mode=d.pose_reference_mode;
      u.origin_epoch=d.origin_epoch;u.origin_source_stamp=d.origin_source_stamp;u.update_id=d.keyframe_id;
      u.source_keyframe_id=d.keyframe_id;u.source_stamp=d.source_stamp;u.local_map_frame=d.local_map_frame;
      u.cloud=so::encode(map,d.header);u.point_count=map.rows();u.serialized_bytes=so::serializedBytes(u.cloud);
      updates_->publish(u);
    }catch(const std::exception& e){RCLCPP_WARN_STREAM_THROTTLE(get_logger(),*get_clock(),2000,"Official keyframe rejected: "<<e.what());}
  }
  // One record: magic "KFD1", keyframe id (u64), stamp (f64, s), origin epoch (u64), sensor pose in the
  // local map and InLiER's T_ground (16 f64 each, row-major), K (u32), K tokens (u64), K keypoints
  // (3 f64, sensor frame), N (u32), the N voxelised points InLiER encoded (3 f32, sensor frame).
  void dump(const so::msg::CommergeDescriptor& d,const commerge::Pose& T,const inlier::Encoder::PointMatrix& P,
            const std::pair<inlier::Keypoints,inlier::Tokens>& e) {
    const auto put=[this](const void* p,std::size_t n){dump_.write(static_cast<const char*>(p),n);};
    const std::uint32_t magic=0x3144464B,K=e.second.token_id.size(),N=P.rows();
    const std::uint64_t id=d.keyframe_id,epoch=d.origin_epoch;const double stamp=so::toSec(d.source_stamp);
    put(&magic,4);put(&id,8);put(&stamp,8);put(&epoch,8);
    for(const Eigen::Matrix4d& M:{Eigen::Matrix4d(T),e.first.T_ground})for(int i=0;i<4;++i)for(int j=0;j<4;++j){const double v=M(i,j);put(&v,8);}
    put(&K,4);put(e.second.token_id.data(),8*std::size_t(K));
    if(e.first.p.rows()!=long(K))throw std::runtime_error("keyframe dump: keypoints and tokens differ in number");
    for(long i=0;i<long(K);++i)for(int j=0;j<3;++j){const double v=e.first.p(i,j);put(&v,8);}
    put(&N,4);for(long i=0;i<long(N);++i)for(int j=0;j<3;++j){const float v=float(P(i,j));put(&v,4);}
    dump_.flush();
  }
  void fetch(const so::msg::CommergeScanRequest::ConstSharedPtr r) {
    const bool target=r->target_robot_id==robot_,source=r->source_robot_id==robot_;
    if(!target&&!source)return;
    const auto id=target?r->target_keyframe_id:r->source_keyframe_id;
    const auto it=cache_.find(id);
    if(!origin_.origin_initialized||it==cache_.end()||!skid_keyframe::scanMatches(it->second,*r,target)) {
      const char* why=!origin_.origin_initialized?"origin_not_initialized":it==cache_.end()?"not_cached":"identity_mismatch";
      ++(!origin_.origin_initialized?miss_origin_:it==cache_.end()?miss_not_cached_:miss_identity_);
      RCLCPP_WARN_STREAM_THROTTLE(get_logger(),*get_clock(),1000,robot_<<" scan request "<<r->request_id<<" keyframe "<<id<<" not served: "<<why
        <<" (cached "<<cache_.size()<<", oldest id "<<(cache_.empty()?0:cache_.begin()->first)<<", evicted up to id "
        <<evicted_upto_<<"; not served so far "<<miss_origin_+miss_not_cached_+miss_identity_<<")");
      so::msg::CommergeScanResponse missing;missing.request_id=r->request_id;missing.robot_id=robot_;
      missing.keyframe_id=id;missing.available=false;missing.failure_reason="selected_keyframe_unavailable_or_wrong_session";
      responses_->publish(missing);return;
    }
    auto response=it->second;response.request_id=r->request_id;responses_->publish(response);++served_;
  }
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);int code=0;
  try{rclcpp::spin(std::make_shared<Adapter>());}
  catch(const std::exception& e){RCLCPP_FATAL_STREAM(rclcpp::get_logger("official_keyframe_adapter"),e.what());code=1;}
  rclcpp::shutdown();return code;
}
