// Explicit GT position-estimation adapter for aerial runs. Only stamped body
// poses enter here; occupancy and terrain still come from actual sensor rays.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <iterator>
#include <std_msgs/Header.h>
#include <stdexcept>
#include <string>
#include <Eigen/Geometry>
#include <ros/ros.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>

class AerialGtOdomBridge {
 public:
  AerialGtOdomBridge() : private_("~") {
    const auto required = [this](const std::string& key) {
      std::string value;
      if (!private_.getParam(key, value) || value.empty())
        throw std::invalid_argument("Missing parameter: " + key);
      return value;
    };
    robot_ = required("robot");
    private_.param<std::string>("gt_frame", gt_frame_, "world");
    private_.param<std::string>("gt_child_frame", gt_child_frame_, "drone_body");
    private_.param("maximum_pose_gap", maximum_gap_, .03);
    private_.param("maximum_source_age", maximum_age_, .5);
    private_.param("lidar_x_offset", offset_.x(), 0.);
    private_.param("lidar_y_offset", offset_.y(), 0.);
    private_.param("lidar_z_offset", offset_.z(), -.20);
    if (!offset_.allFinite() || !std::isfinite(maximum_gap_) || maximum_gap_ <= 0 ||
        !std::isfinite(maximum_age_) || maximum_age_ <= 0)
      throw std::invalid_argument("Invalid GT interpolation limits or sensor mount");
    output_ = node_.advertise<nav_msgs::Odometry>(required("odometry_topic"), 20);
    std::string gravity_topic;
    private_.param<std::string>("gravity_topic", gravity_topic, "/" + robot_ + "/fastlio/gravity");
    if (gravity_topic.empty()) throw std::invalid_argument("Missing gravity_topic");
    gravity_output_ = node_.advertise<geometry_msgs::Vector3Stamped>(gravity_topic, 20);
    gt_sub_ = node_.subscribe(required("gt_odometry_topic"), 500,
                              &AerialGtOdomBridge::groundTruth, this);
    scan_sub_ = node_.subscribe(required("cloud_topic"), 10,
                                &AerialGtOdomBridge::scan, this);
    ROS_WARN("%s aerial position estimation uses source-stamped Gazebo GT; terrain remains measured LiDAR", robot_.c_str());
  }

 private:
  struct Pose {
    ros::Time stamp;
    Eigen::Vector3d position;
    Eigen::Quaterniond rotation;
    Eigen::Vector3d linear_velocity, angular_velocity; // world frame, p3d localTwist=false
  };
  static std::string frame(std::string name) {
    while (!name.empty() && name.front() == '/') name.erase(name.begin());
    return name;
  }
  void groundTruth(const nav_msgs::Odometry::ConstPtr& input) {
    if (input->header.stamp.isZero() || frame(input->header.frame_id) != frame(gt_frame_) ||
        frame(input->child_frame_id) != frame(gt_child_frame_)) return;
    const auto& p = input->pose.pose.position;
    const auto& q = input->pose.pose.orientation;
    const auto& v = input->twist.twist.linear;
    const auto& w = input->twist.twist.angular;
    Pose pose{input->header.stamp, {p.x,p.y,p.z}, {q.w,q.x,q.y,q.z},
              {v.x,v.y,v.z}, {w.x,w.y,w.z}};
    if (!pose.position.allFinite() || !pose.rotation.coeffs().allFinite() ||
        std::abs(pose.rotation.norm()-1.) > .01 || !pose.linear_velocity.allFinite() ||
        !pose.angular_velocity.allFinite()) return;
    pose.rotation.normalize();
    if (!poses_.empty() && pose.stamp <= poses_.back().stamp) {
      if ((poses_.back().stamp-pose.stamp).toSec() <= .5) return;
      // A simulation clock reset is a new origin, never a relabelled old pose.
      poses_.clear(); pending_.clear(); origin_ready_=false; last_output_=ros::Time();
    }
    poses_.push_back(pose);
    while (poses_.size()>500 || (poses_.size()>2 &&
           (poses_.back().stamp-poses_.front().stamp).toSec()>maximum_age_+maximum_gap_+.2))
      poses_.pop_front();
    emit();
  }
  void scan(const sensor_msgs::PointCloud2::ConstPtr& input) {
    if (input->header.stamp.isZero() || input->header.stamp <= last_output_) return;
    pending_[input->header.stamp.toNSec()] = input->header;
    while (pending_.size()>10) pending_.erase(pending_.begin());
    emit();
  }
  bool interpolate(const ros::Time& stamp, Pose& result) const {
    auto upper = std::lower_bound(poses_.begin(), poses_.end(), stamp,
                                 [](const Pose& p,const ros::Time& t){return p.stamp<t;});
    if (upper==poses_.end()) return false;
    if (upper->stamp==stamp) { result=*upper; return true; }
    if (upper==poses_.begin()) return false;
    const Pose& lower=*std::prev(upper);
    const double dt=(upper->stamp-lower.stamp).toSec();
    if (dt<=0 || dt>maximum_gap_) return false;
    const double fraction=(stamp-lower.stamp).toSec()/dt;
    result.stamp=stamp;
    result.position=(1-fraction)*lower.position+fraction*upper->position;
    result.rotation=lower.rotation.slerp(fraction,upper->rotation).normalized();
    result.linear_velocity=(1-fraction)*lower.linear_velocity+fraction*upper->linear_velocity;
    result.angular_velocity=(1-fraction)*lower.angular_velocity+fraction*upper->angular_velocity;
    return true;
  }
  void emit() {
    if (poses_.empty()) return;
    for (auto it=pending_.begin();it!=pending_.end();) {
      const auto header=it->second;
      if (header.stamp <= last_output_ || header.stamp < poses_.front().stamp ||
          (ros::Time::now()-header.stamp).toSec()>maximum_age_) {
        it=pending_.erase(it); continue;
      }
      if (header.stamp>poses_.back().stamp) break; // wait for a genuine right bracket
      Pose body;
      if (!interpolate(header.stamp,body)) {
        ROS_WARN_THROTTLE(2., "Aerial GT scan rejected: no valid source-time pose bracket");
        it=pending_.erase(it); continue;
      }
      it=pending_.erase(it);
      const Eigen::Vector3d world_offset=body.rotation*offset_;
      const Eigen::Vector3d sensor=body.position+world_offset;
      if (!origin_ready_) {
        origin_position_=sensor; origin_rotation_=body.rotation;
        origin_ready_=true;
        ROS_INFO("%s GT sensor origin established at matched source stamp %.9f", robot_.c_str(),header.stamp.toSec());
      }
      const Eigen::Quaterniond inverse=origin_rotation_.conjugate();
      const Eigen::Vector3d position=inverse*(sensor-origin_position_);
      const Eigen::Quaterniond rotation=(inverse*body.rotation).normalized();
      // nav_msgs twist is expressed in the child sensor axes. The downstream
      // flight backend derives its own BODY dynamics from original poses.
      const Eigen::Vector3d child_velocity=body.rotation.conjugate()*
          (body.linear_velocity+body.angular_velocity.cross(world_offset));
      const Eigen::Vector3d child_angular=body.rotation.conjugate()*body.angular_velocity;
      nav_msgs::Odometry output;
      output.header=header; output.header.frame_id="camera_init"; output.child_frame_id="body";
      output.pose.pose.position.x=position.x();output.pose.pose.position.y=position.y();output.pose.pose.position.z=position.z();
      output.pose.pose.orientation.x=rotation.x();output.pose.pose.orientation.y=rotation.y();
      output.pose.pose.orientation.z=rotation.z();output.pose.pose.orientation.w=rotation.w();
      output.twist.twist.linear.x=child_velocity.x();output.twist.twist.linear.y=child_velocity.y();output.twist.twist.linear.z=child_velocity.z();
      output.twist.twist.angular.x=child_angular.x();output.twist.twist.angular.y=child_angular.y();output.twist.twist.angular.z=child_angular.z();
      // The initial local frame is the first interpolated GT body frame.
      // Express world gravity in that same frame so the alignment basis does
      // not depend on an IMU-estimated orientation.
      const Eigen::Vector3d gravity_vector = inverse * Eigen::Vector3d(0., 0., -9.81);
      geometry_msgs::Vector3Stamped gravity;
      gravity.header = output.header;
      gravity.vector.x = gravity_vector.x(); gravity.vector.y = gravity_vector.y(); gravity.vector.z = gravity_vector.z();
      output_.publish(output);gravity_output_.publish(gravity);last_output_=header.stamp;
    }
  }
  ros::NodeHandle node_,private_;
  ros::Subscriber gt_sub_,scan_sub_;
  ros::Publisher output_,gravity_output_;
  std::string robot_,gt_frame_,gt_child_frame_;
  double maximum_gap_=0,maximum_age_=0;
  Eigen::Vector3d offset_=Eigen::Vector3d::Zero(),origin_position_=Eigen::Vector3d::Zero();
  Eigen::Quaterniond origin_rotation_=Eigen::Quaterniond::Identity();
  bool origin_ready_=false;
  ros::Time last_output_;
  std::deque<Pose> poses_;
  std::map<std::uint64_t,std_msgs::Header> pending_;
};
int main(int argc,char**argv) {
  ros::init(argc,argv,"aerial_gt_odom_bridge");
  try { AerialGtOdomBridge bridge;ros::spin(); }
  catch(const std::exception& error){ROS_FATAL("%s",error.what());return 1;}
  return 0;
}
