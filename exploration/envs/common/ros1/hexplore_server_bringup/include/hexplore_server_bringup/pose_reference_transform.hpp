#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

#include <geometry_msgs/Point.h>
#include <nav_msgs/Odometry.h>
#include <ros/time.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Transform.h>

namespace hexplore_server_bringup {

enum class PoseReferenceMode {
  kGlobalKnown,
  kLocalOrigin,
};

struct LocalOriginStabilityConfig {
  std::size_t required_consecutive_samples{10};
  double minimum_stable_duration_s{0.5};
  double maximum_position_spread_m{0.05};
  double maximum_yaw_spread_rad{0.03};
  double initialization_timeout_s{15.0};
};

struct PoseReferenceConfig {
  PoseReferenceMode mode{PoseReferenceMode::kGlobalKnown};
  std::string robot_namespace;
  std::string global_map_frame{"map"};
  std::string local_map_frame;
  std::string base_frame;
  std::string sensor_frame;
  std::string expected_odom_frame{"map"};
  std::string expected_odom_child_frame{"sensor"};
  std::string expected_cloud_frame{"map"};
  tf2::Transform global_from_initial_base{tf2::Transform::getIdentity()};
  tf2::Transform base_to_sensor{tf2::Transform::getIdentity()};
  LocalOriginStabilityConfig local_origin;
};

// Deterministic, ROS-node-independent coordinate-reference state machine.
//
// A-LOAM/loamInterface supplies the tracked sensor pose T_A_S.  Global mode
// reproduces the established transform T_W_A=T_W_B0*T_B_S.  Local mode waits
// for a stable base pose T_A_B0=T_A_S0*T_S_B and latches a gravity-aligned
// four-DoF origin (translation plus yaw) exactly once.
class PoseReferenceTransform {
 public:
  explicit PoseReferenceTransform(const PoseReferenceConfig& config);

  static PoseReferenceMode ParseMode(const std::string& value);
  static const char* ModeName(PoseReferenceMode mode);
  static std::string CanonicalName(const std::string& value);
  static bool IsCanonicalFrameName(const std::string& value);
  static std::string LocalMapFrameForNamespace(
      const std::string& robot_namespace);

  // Validate and observe one sensor odometry sample. sample_stability_gate is
  // the optional Gazebo-velocity gate only; Gazebo pose is never consumed.
  // The caller must enforce spawn readiness. The first contract-valid sample
  // starts the bounded local-origin interval, excluding estimator startup.
  // Returns true iff this sample may be transformed and published.
  bool ObserveOdometry(const nav_msgs::Odometry& input,
                       bool sample_stability_gate, double wall_time_s);

  // Permanently fails closed if a local origin was not established in time.
  bool CheckInitializationTimeout(double wall_time_s);

  // Validate a cloud source contract and monotonically increasing timestamp.
  bool ObserveCloud(const sensor_msgs::PointCloud2& input);

  bool TransformOdometry(const nav_msgs::Odometry& input,
                         nav_msgs::Odometry* output,
                         tf2::Transform* output_from_base) const;
  geometry_msgs::Point TransformPoint(
      const geometry_msgs::Point& source_point) const;

  bool transform_ready() const { return transform_ready_ && !failed_; }
  bool origin_initialized() const { return origin_initialized_; }
  bool failed() const { return failed_; }
  std::uint64_t origin_epoch() const { return origin_epoch_; }
  const ros::Time& origin_source_stamp() const {
    return origin_source_stamp_;
  }
  const std::string& failure_reason() const { return failure_reason_; }
  const std::string& output_frame() const { return output_frame_; }
  const PoseReferenceConfig& config() const { return config_; }
  const tf2::Transform& output_from_source() const {
    return output_from_source_;
  }

 private:
  struct StableCandidate {
    ros::Time stamp;
    tf2::Transform source_from_base;
  };

  void StartInitialization(double wall_time_s);
  bool ValidateOdometry(const nav_msgs::Odometry& input,
                        tf2::Transform* source_from_sensor);
  bool StabilityWindowAccepted() const;
  void LatchLocalOrigin(const StableCandidate& candidate);
  void Fail(const std::string& reason);

  PoseReferenceConfig config_;
  std::string output_frame_;
  tf2::Transform output_from_source_{tf2::Transform::getIdentity()};
  std::deque<StableCandidate> stable_candidates_;
  ros::Time last_odom_stamp_;
  ros::Time last_cloud_stamp_;
  ros::Time origin_source_stamp_;
  double initialization_start_wall_s_{0.0};
  bool initialization_started_{false};
  bool transform_ready_{false};
  bool origin_initialized_{false};
  bool failed_{false};
  std::uint64_t origin_epoch_{0};
  std::string failure_reason_;
};

}  // namespace hexplore_server_bringup
