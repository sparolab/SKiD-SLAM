#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <nav_msgs/Odometry.h>
#include <skid_msgs/PoseReferenceStatus.h>
#include <skid_msgs/CommergeMapUpdate.h>
#include <solid/extractor.hpp>
#include <unordered_map>
#include <deque>
#include <inlier_core/encoder.hpp>
#include <std_msgs/UInt8MultiArray.h>
#include "skid_keyframe/contract.hpp"
#include "skid_keyframe/scan_match.hpp"
#include "skid_keyframe/inlierpp_uplink.hpp"
#include "skid_keyframe/inlier_ground.hpp"
#include "skid_keyframe/inlier_measured_ground.hpp"

namespace so=skid_keyframe;
class Adapter {
  using Sync=message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2,nav_msgs::Odometry>;
  ros::NodeHandle n_,p_{"~"};
  message_filters::Subscriber<sensor_msgs::PointCloud2> cloud_;
  message_filters::Subscriber<nav_msgs::Odometry> odom_;
  std::unique_ptr<message_filters::Synchronizer<Sync>> sync_;
  ros::Subscriber origin_sub_,request_sub_;
  ros::Publisher descriptors_,local_descriptors_,responses_,updates_;
  skid_msgs::PoseReferenceStatus origin_;
  std::unique_ptr<solid::Extractor> extractor_;
  std::unique_ptr<inlier::Encoder> inlier_;double inlier_voxel_{.5};
  std::map<std::uint64_t,so::msg::CommergeScanResponse> cache_;
  std::string robot_;
  ros::Time last_;
  // Livox: a keyframe is the last accumulate_scans_ registered scans (map frame), as
  // non-repetitive scanners are used; 1 keeps the single-scan keyframe.
  int accumulate_scans_{1};std::deque<commerge::Cloud> recent_;
  std::uint64_t sequence_{0},bytes_{0},max_bytes_;
  int max_cache_;double period_,slop_;
  // Scan cache record (logging only): keyframes put in and evicted, requests served and not served by reason;
  // a throttled WARN per request not served, and a "scan_cache_stats" line every 10 s (read by scan_health.py).
  std::uint64_t inserts_{0},evictions_{0},evicted_upto_{0},served_{0},miss_origin_{0},miss_not_cached_{0},miss_identity_{0};
  ros::SteadyTimer stats_timer_;
  void logStats() {
    ROS_INFO_STREAM(robot_<<" scan_cache_stats {\"robot\":\""<<robot_<<"\",\"inserts\":"<<inserts_<<",\"evictions\":"<<evictions_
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
  int uplink_bits_{-1};ros::Publisher uplink_;inlier::InLiERConfig inlier_config_;
  so::ground::Setting ground_;long ground_given_{0},ground_keyframes_{0};
  // inlier/ground_plane measured: the ground height measured from this robot's own keyframes (default off)
  std::unique_ptr<so::ground::MeasuredGround> measured_;std::map<std::string,long> measured_sources_;
 public:
  Adapter() {
    p_.param<std::string>("robot_id",robot_,"");
    if(!so::supportedRobot(robot_))throw std::runtime_error("unknown robot");
    solid::Config c; double up,down,minimum,maximum,voxel;
    p_.param("fov_up",up,15.);p_.param("fov_down",down,-15.);
    p_.param("min_range",minimum,1.6);p_.param("max_range",maximum,80.);p_.param("voxel_size",voxel,.4);
    if(!std::isfinite(up)||!std::isfinite(down)||!std::isfinite(minimum)||!std::isfinite(maximum)||
       !std::isfinite(voxel)||up<=down||up>90||down<-90||minimum<0||maximum<=minimum||voxel<=0)
      throw std::runtime_error("invalid SOLiD sensor geometry");
    c.fov_up=up;c.fov_down=down;c.min_range=minimum;c.max_range=maximum;c.voxel_size=voxel;
    int nr=40,na=60,nh=16;p_.param("num_range",nr,40);p_.param("num_angle",na,60);p_.param("num_height",nh,16);
    // Only R/A lengths are on the wire. Elevation bins are internal to SOLiD;
    // do not silently retain Config's HDL-64 default when using the VLP-16.
    if(nr!=40||na!=60)throw std::runtime_error("descriptor dimensions differ from pinned wire contract");
    if(nh<2||nh>128)throw std::runtime_error("invalid SOLiD elevation bin count");
    c.num_range=nr;c.num_angle=na;c.num_height=nh;
    extractor_=std::make_unique<solid::Extractor>(c);
    p_.param("descriptor_voxel_m",descriptor_voxel_,0.);
    if(!std::isfinite(descriptor_voxel_)||descriptor_voxel_<0)throw std::runtime_error("descriptor_voxel_m must be >= 0");
    p_.setParam("effective_num_height",extractor_->config().num_height);
    p_.setParam("effective_min_range",double(extractor_->config().min_range));
    std::string descriptor;p_.param<std::string>("descriptor",descriptor,"solid");
    if(descriptor=="inlier") {
      inlier::InLiERConfig ic;p_.param("inlier/voxel_size",inlier_voxel_,.5);
      p_.param("inlier/z_max",ic.z_max,ic.z_max);p_.param("inlier/r_max",ic.r_max,ic.r_max);p_.param("inlier/xy_max",ic.xy_max,ic.xy_max);
      p_.param("inlier/cell_size",ic.cell_size,ic.cell_size);p_.param("inlier/N_h",ic.N_h,ic.N_h);
      p_.param("inlier/ransac_min_inliers",ic.ransac_min_inliers,ic.ransac_min_inliers);
      if(!(inlier_voxel_>0))throw std::runtime_error("invalid InLiER voxel");
      inlier_=std::make_unique<inlier::Encoder>(ic);inlier_config_=ic;
    } else if(descriptor!="solid")throw std::runtime_error("descriptor must be solid or inlier");
    std::string dump_dir;p_.param<std::string>("keyframe_dump_dir",dump_dir,"");
    if(!dump_dir.empty()) {
      std::filesystem::create_directories(dump_dir);
      dump_.open(dump_dir+"/"+robot_+".kfdump",std::ios::binary|std::ios::app);
      if(!dump_)throw std::runtime_error("cannot open keyframe dump");
      if(!inlier_){p_.param("inlier/voxel_size",inlier_voxel_,.5);dump_encoder_=std::make_unique<inlier::Encoder>(inlier::InLiERConfig());}
    }
    // Ground plane for InLiER (skid_keyframe/inlier_ground.hpp). ransac, the default, is the encoder alone.
    std::string ground;p_.param<std::string>("inlier/ground_plane",ground,"ransac");ground_.mode=so::ground::mode(ground);
    if(ground_.mode!=so::ground::Mode::kRansac) {
      if(!inlier_&&!dump_encoder_)throw std::runtime_error("inlier/ground_plane needs descriptor inlier");
      // The platform's sensor height above the ground, from its navigation configuration (launch loads the file).
      // level_scan takes the height from the scan instead.
      if(ground_.mode!=so::ground::Mode::kLevelScan) {
        double under=NAN;
        if(!p_.getParam("platform_navigation/terrainAnalysisExt/terrainUnderVehicle",under))
          throw std::runtime_error("inlier/ground_plane "+ground+" needs platform_navigation/terrainAnalysisExt/terrainUnderVehicle");
        ground_.sensor_height_m=-under;
      }
      if(ground_.mode==so::ground::Mode::kMeasured) {
        // inlier/measured_per_keyframe: true for a platform without a constant sensor height (the drone)
        so::ground::MeasuredSetting m;p_.param("inlier/measured_per_keyframe",m.per_keyframe,false);
        m.configured_height_m=ground_.sensor_height_m;measured_=std::make_unique<so::ground::MeasuredGround>(m);
        ROS_INFO_STREAM(robot_<<" InLiER ground plane measured from the scans, "<<(m.per_keyframe?"per keyframe (level_scan fallback)":
          "platform height = median of the measured ones")<<", configured "<<m.configured_height_m<<" m until measured");
      }
      p_.param("inlier/ground_max_tilt_deg",ground_.max_tilt_deg,ground_.max_tilt_deg);
      p_.param("inlier/ground_height_band_m",ground_.height_band_m,ground_.height_band_m);
      so::ground::check(ground_);
      ROS_INFO_STREAM(robot_<<" InLiER ground plane: "<<ground<<", sensor "<<ground_.sensor_height_m<<" m above the ground, guard "
        <<ground_.max_tilt_deg<<" deg / "<<ground_.height_band_m<<" m");
    }
    p_.param("inlierpp_uplink_bits",uplink_bits_,-1);
    if(uplink_bits_>=0) {
      if(!inlier_||uplink_bits_>8)throw std::runtime_error("inlierpp_uplink_bits needs descriptor inlier and 0-8 bits");
      uplink_=n_.advertise<std_msgs::UInt8MultiArray>("/"+robot_+"/commergepp/uplink",100);
      // What the server must share to decode the stream (commergepp.inlier: cfg.key), for its start-up check.
      p_.setParam("inlierpp_stream_key",double(so::uplink::streamKey(uplink_bits_,false,inlier_config_)));
    }
    p_.param("accumulate_scans",accumulate_scans_,1);if(accumulate_scans_<1)throw std::runtime_error("accumulate_scans must be >= 1");
    p_.param("keyframe_period_s",period_,1.);p_.param("maximum_sync_slop_s",slop_,.05);
    p_.param("maximum_cached_keyframes",max_cache_,256);int mib=256;p_.param("maximum_cache_mebibytes",mib,256);
    if(!std::isfinite(period_)||period_<=0||!std::isfinite(slop_)||slop_<0||max_cache_<=0||mib<=0)
      throw std::runtime_error("invalid cache/timing parameters");
    max_bytes_=std::uint64_t(mib)*1024*1024;
    descriptors_=n_.advertise<so::msg::CommergeDescriptor>("/fleet/commerge_official/descriptors",100);
    local_descriptors_=n_.advertise<so::msg::CommergeDescriptor>("/"+robot_+"/commerge_transport/adapter/descriptors_out",100);
    responses_=n_.advertise<so::msg::CommergeScanResponse>("/fleet/commerge_official/selected_scan_responses",20);
    updates_=n_.advertise<so::msg::CommergeMapUpdate>("/fleet/commerge_official/map_updates",5);
    origin_sub_=n_.subscribe<skid_msgs::PoseReferenceStatus>("/"+robot_+"/pose_reference_status",3,
      [this](const skid_msgs::PoseReferenceStatus::ConstPtr& s){
        if(s->robot_id==robot_&&!s->origin_initialized) {
          origin_.origin_initialized=false;cache_.clear();bytes_=0;return;
        }
        if(s->robot_id!=robot_||s->pose_reference_mode!="local_origin"||s->global_pose_available||!s->origin_initialized||!s->origin_epoch||
           s->origin_source_stamp.isZero()||s->local_map_frame!=robot_+"/map"||s->header.frame_id!=s->local_map_frame)return;
        if(origin_.origin_initialized && s->origin_source_stamp<origin_.origin_source_stamp)return;
        if(origin_.origin_epoch!=s->origin_epoch||origin_.origin_source_stamp!=s->origin_source_stamp) {
          cache_.clear();recent_.clear();last_=ros::Time();bytes_=0;sequence_=0;
        }
        origin_=*s;
      });
    request_sub_=n_.subscribe("/fleet/commerge_official/selected_scan_requests",100,&Adapter::fetch,this);
    stats_timer_=n_.createSteadyTimer(ros::WallDuration(10.0),[this](const ros::SteadyTimerEvent&){logStats();});
    cloud_.subscribe(n_,"/"+robot_+"/registered_scan",5);
    odom_.subscribe(n_,"/"+robot_+"/state_estimation",30);
    sync_=std::make_unique<message_filters::Synchronizer<Sync>>(Sync(30),cloud_,odom_);
    sync_->registerCallback(boost::bind(&Adapter::scan,this,_1,_2));
    p_.setParam("implementation","sparolab/SOLiD solid::Extractor single_sensor_keyframe");
    ROS_INFO_STREAM(robot_<<" official SOLiD adapter ready; no GT input; elevation bins="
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
  void scan(const sensor_msgs::PointCloud2::ConstPtr& cloud,const nav_msgs::Odometry::ConstPtr& odom) {
    if(!origin_.origin_initialized||cloud->header.frame_id!=origin_.local_map_frame||
       odom->header.frame_id!=origin_.local_map_frame||odom->child_frame_id!=robot_+"/velodyne"||
       cloud->header.stamp<origin_.origin_source_stamp||cloud->header.stamp>ros::Time::now()||
       std::abs((cloud->header.stamp-odom->header.stamp).toSec())>slop_||
       false)return;
    try {
      const auto T=so::matrix(odom->pose.pose);
      const auto map=so::decode(*cloud);
      if(accumulate_scans_>1){recent_.push_back(map);while(int(recent_.size())>accumulate_scans_)recent_.pop_front();}
      if(!last_.isZero()&&(cloud->header.stamp-last_).toSec()<period_)return;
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
      if(!desc.rsolid.allFinite()||desc.rsolid.norm()==0||!desc.asolid.allFinite()){ROS_WARN_STREAM_THROTTLE(5,robot_<<" keyframe skipped: empty SOLiD ("<<points.size()<<" points)");return;}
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
          // the drone's fallback is today's level_scan; a ground robot always gets a height (configured until measured)
          so::ground::Setting scan=ground_;scan.mode=so::ground::Mode::kLevelScan;
          so::ground::Choice fallback;double fallback_h=NAN;
          if(measured_->perKeyframe()){fallback=so::ground::choose(scan,encoder.config(),P,T);fallback_h=fallback.ransac_height_m;}
          const double stamp=cloud->header.stamp.toSec();
          measured_->add(stamp,Eigen::Matrix4d(T),P);
          const so::ground::MeasuredResult m=measured_->measure(stamp,Eigen::Matrix4d(T),fallback_h);
          ++measured_sources_[so::ground::name(m.source)];if(!m.why.empty())++measured_sources_["gate:"+m.why];
          if(m.has_height){plane.plane=so::ground::level(Eigen::Matrix4d(T),m.height_m);plane.given=true;}
          else plane=fallback;
          ROS_INFO_STREAM_THROTTLE(60,robot_<<" InLiER measured ground: "<<m.height_m<<" m ("<<so::ground::name(m.source)
            <<(m.why.empty()?"":", gate failed: "+m.why)<<"); per keyframe so far: "<<[this]{std::string o;
              for(const auto& [k,n]:measured_sources_)o+=k+" "+std::to_string(n)+", ";return o;}());
        } else plane=so::ground::choose(ground_,encoder.config(),P,T);
        encoded=encoder.Encode(P,plane.plane);
        if(ground_.mode!=so::ground::Mode::kRansac) {
          ground_given_+=plane.given;++ground_keyframes_;
          ROS_INFO_STREAM_THROTTLE(60,robot_<<" InLiER ground plane: level plane given in "<<ground_given_<<" of "<<ground_keyframes_<<" keyframes");
        }
      }
      if(inlier_) {
        d.inlier_tokens=encoded.second.token_id;
        if(d.inlier_tokens.empty()){ROS_WARN_STREAM_THROTTLE(5,robot_<<" keyframe skipped: no InLiER tokens ("<<P.rows()<<" voxels)");return;}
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
      std_msgs::Header h=d.header;h.frame_id=d.sensor_frame;
      response.cloud=so::encode(sensor,h);response.serialized_bytes=ros::serialization::serializationLength(response.cloud);
      d.cached_scan_bytes=response.serialized_bytes;
      if(d.cached_scan_bytes>max_bytes_){ROS_WARN_STREAM_THROTTLE(5,robot_<<" keyframe skipped: scan larger than cache");return;}
      cache_[d.keyframe_id]=std::move(response);bytes_+=d.cached_scan_bytes;++inserts_;
      while(cache_.size()>std::size_t(max_cache_)||bytes_>max_bytes_) {
        bytes_-=cache_.begin()->second.serialized_bytes;evicted_upto_=cache_.begin()->first;cache_.erase(cache_.begin());
        ++evictions_;
      }
      last_=d.source_stamp;descriptors_.publish(d);local_descriptors_.publish(d);
      if(uplink_bits_>=0) {
        std_msgs::UInt8MultiArray m;m.data=so::uplink::payload(d.keyframe_id,T,encoded.first,encoded.second.token_id,uplink_bits_,inlier_config_);
        uplink_.publish(m);
      }
      if(dump_.is_open())dump(d,T,P,encoded);
      // Map accumulation has its own local-frame stream, never a sensor cloud.
      so::msg::CommergeMapUpdate u;u.header=d.header;u.robot_id=robot_;u.pose_reference_mode=d.pose_reference_mode;
      u.origin_epoch=d.origin_epoch;u.origin_source_stamp=d.origin_source_stamp;u.update_id=d.keyframe_id;
      u.source_keyframe_id=d.keyframe_id;u.source_stamp=d.source_stamp;u.local_map_frame=d.local_map_frame;
      u.cloud=so::encode(map,d.header);u.point_count=map.rows();u.serialized_bytes=ros::serialization::serializationLength(u.cloud);
      updates_.publish(u);
    }catch(const std::exception& e){ROS_WARN_STREAM_THROTTLE(2,"Official keyframe rejected: "<<e.what());}
  }
  // One record: magic "KFD1", keyframe id (u64), stamp (f64, s), origin epoch (u64), sensor pose in the
  // local map and InLiER's T_ground (16 f64 each, row-major), K (u32), K tokens (u64), K keypoints
  // (3 f64, sensor frame), N (u32), the N voxelised points InLiER encoded (3 f32, sensor frame).
  void dump(const so::msg::CommergeDescriptor& d,const commerge::Pose& T,const inlier::Encoder::PointMatrix& P,
            const std::pair<inlier::Keypoints,inlier::Tokens>& e) {
    const auto put=[this](const void* p,std::size_t n){dump_.write(static_cast<const char*>(p),n);};
    const std::uint32_t magic=0x3144464B,K=e.second.token_id.size(),N=P.rows();
    const std::uint64_t id=d.keyframe_id,epoch=d.origin_epoch;const double stamp=d.source_stamp.toSec();
    put(&magic,4);put(&id,8);put(&stamp,8);put(&epoch,8);
    for(const Eigen::Matrix4d& M:{Eigen::Matrix4d(T),e.first.T_ground})for(int i=0;i<4;++i)for(int j=0;j<4;++j){const double v=M(i,j);put(&v,8);}
    put(&K,4);put(e.second.token_id.data(),8*std::size_t(K));
    if(e.first.p.rows()!=long(K))throw std::runtime_error("keyframe dump: keypoints and tokens differ in number");
    for(long i=0;i<long(K);++i)for(int j=0;j<3;++j){const double v=e.first.p(i,j);put(&v,8);}
    put(&N,4);for(long i=0;i<long(N);++i)for(int j=0;j<3;++j){const float v=float(P(i,j));put(&v,4);}
    dump_.flush();
  }
  void fetch(const so::msg::CommergeScanRequest::ConstPtr& r) {
    const bool target=r->target_robot_id==robot_,source=r->source_robot_id==robot_;
    if(!target&&!source)return;
    const auto id=target?r->target_keyframe_id:r->source_keyframe_id;
    const auto it=cache_.find(id);
    if(!origin_.origin_initialized||it==cache_.end()||!skid_keyframe::scanMatches(it->second,*r,target)) {
      const char* why=!origin_.origin_initialized?"origin_not_initialized":it==cache_.end()?"not_cached":"identity_mismatch";
      ++(!origin_.origin_initialized?miss_origin_:it==cache_.end()?miss_not_cached_:miss_identity_);
      ROS_WARN_STREAM_THROTTLE(1,robot_<<" scan request "<<r->request_id<<" keyframe "<<id<<" not served: "<<why
        <<" (cached "<<cache_.size()<<", oldest id "<<(cache_.empty()?0:cache_.begin()->first)<<", evicted up to id "
        <<evicted_upto_<<"; not served so far "<<miss_origin_+miss_not_cached_+miss_identity_<<")");
      so::msg::CommergeScanResponse missing;missing.request_id=r->request_id;missing.robot_id=robot_;
      missing.keyframe_id=id;missing.available=false;missing.failure_reason="selected_keyframe_unavailable_or_wrong_session";
      responses_.publish(missing);return;
    }
    auto response=it->second;response.request_id=r->request_id;responses_.publish(response);++served_;
  }
};
int main(int argc,char** argv){ros::init(argc,argv,"official_keyframe_adapter");try{Adapter a;ros::spin();}
  catch(const std::exception& e){ROS_FATAL_STREAM(e.what());return 1;}return 0;}
