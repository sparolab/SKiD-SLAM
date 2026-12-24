#pragma once
// ROS 2 twin of the ROS 1 package's skid_keyframe/contract.hpp: the same checks and conversions on ROS 2 types.
// Times are builtin_interfaces/Time; the time helpers below give the values ROS 1's ros::Time and ros::Duration
// give (toSec, differences, comparisons), and serializedBytes() is ROS 1's serializationLength() of a cloud, so
// the cache accounting and the cached_scan_bytes / serialized_bytes fields stay the same as on ROS 1.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <skid_msgs/msg/commerge_descriptor.hpp>
#include <skid_msgs/msg/commerge_scan_request.hpp>
#include <skid_msgs/msg/commerge_scan_response.hpp>
#include <std_msgs/msg/header.hpp>
#include "skid_keyframe/commerge_types.hpp"  // from the ROS 1 package (ROS-free)

namespace skid_keyframe {
namespace msg = skid_msgs::msg;
using Stamp = builtin_interfaces::msg::Time;
inline constexpr const char* kBackend = "solid_official_v2";
// SOLiD is still computed (logged, used when affinity:=solid); tokens are added.
inline constexpr const char* kInlierBackend = "solid_official_v2+inlier_515759c";
inline constexpr const char* kCommit = "9a9e35489cc019864b26ddd7505b06beb703f72e";

// ros::Time semantics on builtin_interfaces/Time.
inline std::int64_t nanoseconds(const Stamp& t) { return std::int64_t(t.sec)*1000000000LL+std::int64_t(t.nanosec); }
inline bool isZero(const Stamp& t) { return t.sec==0 && t.nanosec==0; }
inline bool before(const Stamp& a,const Stamp& b) { return nanoseconds(a)<nanoseconds(b); }
inline Stamp stamp(std::int32_t sec,std::uint32_t nanosec) { Stamp t;t.sec=sec;t.nanosec=nanosec;return t; }
// ros::Time::toSec()
inline double toSec(const Stamp& t) { return double(t.sec)+1e-9*double(t.nanosec); }
// (a - b).toSec() with ros::Duration's normalization (nsec in [0, 1e9))
inline double durationSec(const Stamp& a,const Stamp& b) {
  std::int64_t s=std::int64_t(a.sec)-std::int64_t(b.sec),n=std::int64_t(a.nanosec)-std::int64_t(b.nanosec);
  s+=n/1000000000LL;n%=1000000000LL;
  if(n<0){n+=1000000000LL;--s;}
  return double(s)+1e-9*double(n);
}
// ros::serialization::serializationLength(sensor_msgs::PointCloud2) (ROS 1 wire format; the header has a seq)
inline std::uint64_t serializedBytes(const sensor_msgs::msg::PointCloud2& c) {
  std::uint64_t n=4+8+4+c.header.frame_id.size();  // header: seq, stamp, frame_id
  n+=4+4;                                            // height, width
  n+=4;for(const auto& f:c.fields)n+=4+f.name.size()+4+1+4;  // fields: name, offset, datatype, count
  n+=1+4+4;                                          // is_bigendian, point_step, row_step
  n+=4+c.data.size();                                // data
  n+=1;                                              // is_dense
  return n;
}

// robot1 .. robot9 (the merge's robot-frame graph names a robot by the last digit of its name)
inline bool supportedRobot(const std::string& id) {
  return id.size()==6 && id.compare(0,5,"robot")==0 && id[5]>='1' && id[5]<='9';
}
inline commerge::Pose matrix(const geometry_msgs::msg::Pose& p) {
  Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
  Eigen::Vector3d t(p.position.x,p.position.y,p.position.z);
  if (!q.coeffs().allFinite() || !t.allFinite() || std::abs(q.norm()-1.)>1e-3)
    throw std::runtime_error("invalid_pose");
  commerge::Pose T=commerge::Pose::Identity();
  T.block<3,3>(0,0)=q.normalized().toRotationMatrix(); T.block<3,1>(0,3)=t;
  return T;
}
inline bool sameOrigin(const msg::CommergeDescriptor& a,const msg::CommergeDescriptor& b) {
  return a.robot_id==b.robot_id && a.pose_reference_mode==b.pose_reference_mode &&
    a.origin_epoch==b.origin_epoch && a.origin_source_stamp==b.origin_source_stamp &&
    a.local_map_frame==b.local_map_frame && a.sensor_frame==b.sensor_frame;
}
inline bool validDescriptor(const msg::CommergeDescriptor& d, const Stamp& now) {
  if (!supportedRobot(d.robot_id) || d.pose_reference_mode!="local_origin" ||
      !d.origin_epoch || isZero(d.origin_source_stamp) || before(d.source_stamp,d.origin_source_stamp) ||
      before(now,d.source_stamp) || d.header.stamp!=d.source_stamp || d.header.frame_id!=d.local_map_frame ||
      d.local_map_frame!=d.robot_id+"/map" || d.sensor_frame!=d.robot_id+"/velodyne" ||
      !d.keyframe_id || !d.point_count || !d.cached_scan_bytes || d.submap_scan_count<1 || d.submap_scan_count>64 ||
      (d.descriptor_backend!=kBackend && d.descriptor_backend!=kInlierBackend) || d.solid_range.size()!=40 || d.solid_angle.size()!=60 ||
      !d.scan_context.empty()) return false;
  double norm=0;
  for(float x:d.solid_range) {if(!std::isfinite(x)) return false;norm+=x*x;}
  for(float x:d.solid_angle) if(!std::isfinite(x)) return false;
  try {matrix(d.local_sensor_pose);} catch(...) {return false;}
  return norm>0;
}
inline commerge::Cloud decode(const sensor_msgs::msg::PointCloud2& m) {
  if (m.is_bigendian || !m.point_step || m.row_step<std::uint64_t(m.width)*m.point_step ||
      m.data.size()!=std::uint64_t(m.row_step)*m.height || m.data.size()>64U*1024U*1024U)
    throw std::runtime_error("invalid_cloud_layout");
  std::array<unsigned,3> offsets{};
  for(int k=0;k<3;++k) {
    const std::string name=std::string(1,"xyz"[k]); bool found=false;
    for(const auto& f:m.fields) if(f.name==name) {
      if(f.datatype!=sensor_msgs::msg::PointField::FLOAT32 || f.count!=1 || std::uint64_t(f.offset)+4>m.point_step)
        throw std::runtime_error("unsupported_xyz_layout");
      offsets[k]=f.offset;found=true;break;
    }
    if(!found)throw std::runtime_error("missing_xyz");
  }
  commerge::Cloud c(std::uint64_t(m.width)*m.height,4); long n=0;
  for(unsigned r=0;r<m.height;++r)for(unsigned col=0;col<m.width;++col) {
    Eigen::Vector3f p;
    for(int k=0;k<3;++k)std::memcpy(&p[k],m.data.data()+r*m.row_step+col*m.point_step+offsets[k],4);
    if(!p.allFinite())continue;
    c.row(n++)<<p.x(),p.y(),p.z(),0.f;
  }
  c.conservativeResize(n,4);return c;
}
inline sensor_msgs::msg::PointCloud2 encode(const commerge::Cloud& c,const std_msgs::msg::Header& header) {
  sensor_msgs::msg::PointCloud2 out;out.header=header;
  sensor_msgs::PointCloud2Modifier mod(out);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(c.rows());
  sensor_msgs::PointCloud2Iterator<float> x(out,"x"),y(out,"y"),z(out,"z");
  for(long i=0;i<c.rows();++i,++x,++y,++z){*x=c(i,0);*y=c(i,1);*z=c(i,2);}
  out.is_dense=true;return out;
}
inline commerge::Cloud transform(const commerge::Cloud& c,const commerge::Pose& T) {
  commerge::Cloud out=c;
  for(long i=0;i<c.rows();++i)out.row(i).head<3>()=
    (T.block<3,3>(0,0)*c.row(i).head<3>().cast<double>().transpose()+T.block<3,1>(0,3)).cast<float>().transpose();
  if(!out.allFinite())throw std::runtime_error("nonfinite_transformed_cloud");
  return out;
}
// Square in this robot's local-map XY, centred on its representative matched
// keyframe. Keep original coordinates, heights and intensity; 0 disables crop.
inline commerge::Cloud cropSubmapXY(const commerge::Cloud& cloud,
    const Eigen::Vector2d& center,double side_m) {
  if(!std::isfinite(side_m)||side_m<0||!center.allFinite())
    throw std::runtime_error("invalid_submap_crop");
  if(side_m==0)return cloud;
  commerge::Cloud out(cloud.rows(),cloud.cols());long count=0;
  for(long i=0;i<cloud.rows();++i)
    if(std::abs(double(cloud(i,0))-center.x())<=side_m/2 &&
       std::abs(double(cloud(i,1))-center.y())<=side_m/2)
      out.row(count++)=cloud.row(i);
  out.conservativeResize(count,cloud.cols());return out;
}
inline msg::CommergeScanRequest request(std::uint64_t id,const msg::CommergeDescriptor& a,
    const msg::CommergeDescriptor& b,const Stamp& now,double affinity) {
  msg::CommergeScanRequest r;r.header.stamp=now;r.header.frame_id=a.local_map_frame;r.request_id=id;
  r.target_robot_id=a.robot_id;r.target_pose_reference_mode=a.pose_reference_mode;r.target_origin_epoch=a.origin_epoch;
  r.target_origin_source_stamp=a.origin_source_stamp;r.target_keyframe_id=a.keyframe_id;
  r.target_source_stamp=a.source_stamp;r.target_map_frame=a.local_map_frame;r.target_sensor_frame=a.sensor_frame;
  r.source_robot_id=b.robot_id;r.source_pose_reference_mode=b.pose_reference_mode;r.source_origin_epoch=b.origin_epoch;
  r.source_origin_source_stamp=b.origin_source_stamp;r.source_keyframe_id=b.keyframe_id;
  r.source_source_stamp=b.source_stamp;r.source_map_frame=b.local_map_frame;r.source_sensor_frame=b.sensor_frame;
  // A dot product of two normalized vectors can be 1 + 2e-16. Normalize
  // only that representation roundoff at the ROS boundary, not a threshold.
  if(!std::isfinite(affinity)||affinity < -1e-12||affinity > 1.+1e-12)
    throw std::runtime_error("invalid_selected_cosine_similarity");
  r.descriptor_similarity=std::clamp(affinity,0.,1.);
  // This upstream pipeline has no three-callback confirmation count. Do not
  // relabel the number of clique pairs as legacy sequence confirmations.
  r.sequence_confirmations=0;return r;
}
inline bool matches(const msg::CommergeScanResponse& r,const msg::CommergeDescriptor& d) {
  if(r.robot_id!=d.robot_id || r.pose_reference_mode!=d.pose_reference_mode || r.origin_epoch!=d.origin_epoch ||
     r.origin_source_stamp!=d.origin_source_stamp || r.keyframe_id!=d.keyframe_id || r.source_stamp!=d.source_stamp ||
     r.local_map_frame!=d.local_map_frame || r.sensor_frame!=d.sensor_frame) return false;
  try{return (matrix(r.local_sensor_pose)-matrix(d.local_sensor_pose)).norm()<1e-6;}catch(...){return false;}
}
}  // namespace skid_keyframe
