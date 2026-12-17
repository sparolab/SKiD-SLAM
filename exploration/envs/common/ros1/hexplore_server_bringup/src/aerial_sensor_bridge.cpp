// Aerial sensor plumbing only: one scan at its exact odometry stamp. The
// optional legacy gravity relay uses measured stationary IMU samples.
#include <algorithm>
#include <stdexcept>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <Eigen/Geometry>
#include <ros/ros.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Header.h>
#include <pcl/common/transforms.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <hexplore_merge/PoseReferenceStatus.h>

class AerialSensorBridge {
 public:
  AerialSensorBridge() : private_("~") {
    const auto param = [this](const std::string& name) {
      std::string value;
      if (!private_.getParam(name, value) || value.empty())
        throw std::invalid_argument("Missing parameter: " + name);
      return value;
    };
    robot_ = param("robot");
    frame_ = robot_ + "/map";
    cloud_pub_ = node_.advertise<sensor_msgs::PointCloud2>(param("output_cloud_topic"), 5);
    private_.param("publish_imu_gravity", publish_imu_gravity_, true);
    if (publish_imu_gravity_) {
      gravity_pub_ = node_.advertise<geometry_msgs::Vector3Stamped>(param("gravity_topic"), 20);
      imu_sub_ = node_.subscribe(param("imu_topic"), 400, &AerialSensorBridge::imu, this);
    }
    origin_pub_ = node_.advertise<std_msgs::Header>("/" + robot_ + "/aerial/origin", 1, true);
    cloud_sub_ = node_.subscribe(param("cloud_topic"), 10, &AerialSensorBridge::cloud, this);
    odom_sub_ = node_.subscribe(param("odometry_topic"), 30, &AerialSensorBridge::odometry, this);
    origin_sub_ = node_.subscribe("/" + robot_ + "/pose_reference_status", 5,
                                 &AerialSensorBridge::origin, this);
  }

 private:
  struct Pair {
    sensor_msgs::PointCloud2::ConstPtr cloud;
    nav_msgs::Odometry::ConstPtr odom;
  };
  void imu(const sensor_msgs::Imu::ConstPtr& message) {
    if (gravity_ready_) return;
    const auto& a = message->linear_acceleration;
    const auto& w = message->angular_velocity;
    Eigen::Vector3d acceleration(a.x, a.y, a.z), angular(w.x, w.y, w.z);
    if (!acceleration.allFinite() || !angular.allFinite() ||
        std::abs(acceleration.norm() - 9.81) > .5 || angular.norm() > .05) {
      acceleration_sum_.setZero();
      imu_count_ = 0;
      return;
    }
    acceleration_sum_ += acceleration;
    if (++imu_count_ >= 200) {
      gravity_ = -9.81 * acceleration_sum_.normalized();
      gravity_ready_ = true;
      ROS_INFO("Aerial sensor bridge fixed gravity from 200 stationary measured IMU samples");
    }
  }
  void cloud(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (message->header.stamp.isZero()) return;
    pending_[message->header.stamp.toNSec()].cloud = message;
    emit(message->header.stamp.toNSec());
  }
  void odometry(const nav_msgs::Odometry::ConstPtr& message) {
    if (message->header.stamp.isZero()) return;
    if (publish_imu_gravity_ && gravity_ready_) {
      geometry_msgs::Vector3Stamped gravity;
      gravity.header = message->header;
      gravity.vector.x = gravity_.x();
      gravity.vector.y = gravity_.y();
      gravity.vector.z = gravity_.z();
      gravity_pub_.publish(gravity);
    }
    pending_[message->header.stamp.toNSec()].odom = message;
    emit(message->header.stamp.toNSec());
  }
  void emit(std::uint64_t stamp) {
    auto it = pending_.find(stamp);
    if (it != pending_.end() && it->second.cloud && it->second.odom) {
      const Pair pair = it->second;
      pending_.erase(it);
      const auto& p = pair.odom->pose.pose.position;
      const auto& q = pair.odom->pose.pose.orientation;
      Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
      Eigen::Vector3d translation(p.x, p.y, p.z);
      if (translation.allFinite() && rotation.coeffs().allFinite() &&
          std::abs(rotation.norm() - 1.) < .01) {
        pcl::PointCloud<pcl::PointXYZI> scan, transformed;
        const bool has_intensity = std::any_of(pair.cloud->fields.begin(), pair.cloud->fields.end(),
            [](const sensor_msgs::PointField& field) { return field.name == "intensity"; });
        if (has_intensity) {
          pcl::fromROSMsg(*pair.cloud, scan);
        } else {
          pcl::PointCloud<pcl::PointXYZ> xyz;
          pcl::fromROSMsg(*pair.cloud, xyz);
          scan.reserve(xyz.size());
          for (const auto& point : xyz) {
            pcl::PointXYZI compatible;
            compatible.x = point.x;
            compatible.y = point.y;
            compatible.z = point.z;
            // TARE's cloud schema includes intensity. This placeholder is not
            // a height or ground classification; geometry uses XYZ only.
            compatible.intensity = 0.f;
            scan.push_back(compatible);
          }
        }
        scan.erase(std::remove_if(scan.begin(), scan.end(), [](const pcl::PointXYZI& v) {
          return !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z);
        }), scan.end());
        Eigen::Affine3d transform = Eigen::Translation3d(translation) * rotation.normalized();
        pcl::transformPointCloud(scan, transformed, transform.cast<float>());
        sensor_msgs::PointCloud2 output;
        pcl::toROSMsg(transformed, output);
        output.header = pair.odom->header;
        cloud_pub_.publish(output);
      }
    }
    while (pending_.size() > 30) pending_.erase(pending_.begin());
  }
  void origin(const hexplore_merge::PoseReferenceStatus::ConstPtr& m) {
    std_msgs::Header header;
    const bool valid = m->robot_id == robot_ && m->pose_reference_mode == "local_origin" &&
        !m->global_pose_available && m->origin_initialized &&
        m->initialization_failure_reason.empty() && m->header.frame_id == frame_ &&
        m->local_map_frame == frame_ && !m->origin_source_stamp.isZero() &&
        m->origin_epoch > 0 && m->origin_epoch <= std::numeric_limits<std::uint32_t>::max();
    header.frame_id = frame_;
    if (valid) {
      header.seq = static_cast<std::uint32_t>(m->origin_epoch);
      header.stamp = m->origin_source_stamp;
    }
    // Invalid origins are explicit zero-stamp messages, never reused old state.
    origin_pub_.publish(header);
  }
  ros::NodeHandle node_, private_;
  ros::Publisher cloud_pub_, gravity_pub_, origin_pub_;
  ros::Subscriber cloud_sub_, odom_sub_, imu_sub_, origin_sub_;
  std::string robot_, frame_;
  std::map<std::uint64_t, Pair> pending_;
  Eigen::Vector3d acceleration_sum_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_ = Eigen::Vector3d::Zero();
  unsigned imu_count_ = 0;
  bool gravity_ready_ = false;
  bool publish_imu_gravity_ = true;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "aerial_sensor_bridge");
  try {
    AerialSensorBridge bridge;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
