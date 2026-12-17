#include "hexplore_energy/aede_kinematic_state_provider.hpp"

#include <algorithm>
#include <cmath>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include "hexplore_energy/pose_reference_contract.hpp"

namespace hexplore_energy {
namespace {
constexpr double kTwoPi = 6.283185307179586476925286766559;
}  // namespace

AedeKinematicStateProvider::AedeKinematicStateProvider(
    ros::NodeHandle& nh, ros::NodeHandle& private_nh) {
  private_nh.param("effective_icr_half_width_m", effective_icr_half_width_m_,
                   effective_icr_half_width_m_);
  private_nh.param("runtime_state_timeout_s", maximum_state_age_s_,
                   maximum_state_age_s_);
  private_nh.param("runtime_state_future_tolerance_s",
                   future_stamp_tolerance_s_, future_stamp_tolerance_s_);
  private_nh.param<std::string>("expected_navigation_frame",
                                expected_navigation_frame_,
                                expected_navigation_frame_);
  maximum_state_age_s_ = std::max(0.01, maximum_state_age_s_);
  future_stamp_tolerance_s_ = std::max(0.0, future_stamp_tolerance_s_);
  std::string odometry_topic = "state_estimation";
  private_nh.param<std::string>("odometry_topic", odometry_topic,
                                odometry_topic);
  odometry_subscriber_ = nh.subscribe(
      odometry_topic, 5, &AedeKinematicStateProvider::OdometryCallback, this);
}

bool AedeKinematicStateProvider::ready() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return StateFreshLocked(ros::Time::now().toSec());
}

RuntimeState AedeKinematicStateProvider::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  RuntimeState result = state_;
  result.valid = StateFreshLocked(ros::Time::now().toSec());
  return result;
}

std::string AedeKinematicStateProvider::reason() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!state_.valid) {
    return "waiting for finite executed nav_msgs/Odometry state in " +
           expected_navigation_frame_;
  }
  return StateFreshLocked(ros::Time::now().toSec())
             ? "fresh finite executed nav_msgs/Odometry state is available"
             : "executed nav_msgs/Odometry state is stale, future-dated, or "
               "from before a simulation-time reset";
}

bool AedeKinematicStateProvider::StateFreshLocked(double now_s) const {
  if (!state_.valid || !std::isfinite(now_s) ||
      !std::isfinite(state_.stamp_s)) {
    return false;
  }
  const double age_s = now_s - state_.stamp_s;
  return age_s >= -future_stamp_tolerance_s_ &&
         age_s <= maximum_state_age_s_;
}

void AedeKinematicStateProvider::OdometryCallback(
    const nav_msgs::Odometry::ConstPtr& message) {
  if (!FrameMatchesExpected(message->header.frame_id,
                            expected_navigation_frame_) ||
      message->header.stamp.isZero()) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.valid = false;
    previous_pose_valid_ = false;
    ROS_WARN_STREAM_THROTTLE(
        2.0, "Rejecting AEDE runtime odometry without a nonzero stamp in "
                 "configured frame "
                 << expected_navigation_frame_ << "; received frame="
                 << message->header.frame_id);
    return;
  }
  double velocity = message->twist.twist.linear.x;
  double lateral_velocity = message->twist.twist.linear.y;
  double vertical_velocity = message->twist.twist.linear.z;
  double yaw_rate = message->twist.twist.angular.z;
  const double height = message->pose.pose.position.z;
  if (!std::isfinite(velocity) || !std::isfinite(lateral_velocity) ||
      !std::isfinite(vertical_velocity) || !std::isfinite(yaw_rate) ||
      !std::isfinite(message->pose.pose.position.x) ||
      !std::isfinite(message->pose.pose.position.y) ||
      !std::isfinite(height)) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.valid = false;
    previous_pose_valid_ = false;
    return;
  }

  const double stamp_s = message->header.stamp.toSec();
  const auto& orientation_message = message->pose.pose.orientation;
  if (!std::isfinite(orientation_message.x) ||
      !std::isfinite(orientation_message.y) ||
      !std::isfinite(orientation_message.z) ||
      !std::isfinite(orientation_message.w)) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.valid = false;
    previous_pose_valid_ = false;
    return;
  }
  tf2::Quaternion orientation(orientation_message.x, orientation_message.y,
                              orientation_message.z, orientation_message.w);
  if (!std::isfinite(orientation.length2()) || orientation.length2() < 1e-12 ||
      !std::isfinite(stamp_s)) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.valid = false;
    previous_pose_valid_ = false;
    return;
  }
  orientation.normalize();
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);

  // Several AEDE/LOAM odometry publishers leave twist at exactly zero even
  // while pose changes.  Finite-difference the executed odometry pose in that
  // case; raw cmd_vel is intentionally never used as an energy measurement.
  std::lock_guard<std::mutex> lock(mutex_);
  if (previous_pose_valid_ &&
      stamp_s + future_stamp_tolerance_s_ < previous_stamp_s_) {
    previous_pose_valid_ = false;
  }
  const double dt_s = stamp_s - previous_stamp_s_;
  const bool reported_twist_zero =
      std::abs(velocity) < 1e-9 && std::abs(lateral_velocity) < 1e-9 &&
      std::abs(vertical_velocity) < 1e-9 && std::abs(yaw_rate) < 1e-9;
  if (reported_twist_zero && previous_pose_valid_ && dt_s > 1e-6 &&
      dt_s < 1.0) {
    const double world_vx =
        (message->pose.pose.position.x - previous_x_m_) / dt_s;
    const double world_vy =
        (message->pose.pose.position.y - previous_y_m_) / dt_s;
    velocity = std::cos(yaw) * world_vx + std::sin(yaw) * world_vy;
    lateral_velocity = -std::sin(yaw) * world_vx + std::cos(yaw) * world_vy;
    vertical_velocity = (height - previous_z_m_) / dt_s;
    yaw_rate = std::remainder(yaw - previous_yaw_rad_, kTwoPi) / dt_s;
  }

  previous_x_m_ = message->pose.pose.position.x;
  previous_y_m_ = message->pose.pose.position.y;
  previous_z_m_ = height;
  previous_yaw_rad_ = yaw;
  previous_stamp_s_ = stamp_s;
  previous_pose_valid_ = true;

  RuntimeState next;
  next.stamp_s = stamp_s;
  next.body_linear_x_mps = velocity;
  next.body_linear_y_mps = lateral_velocity;
  next.body_linear_z_mps = vertical_velocity;
  next.yaw_rate_radps = yaw_rate;
  next.com_world_z_m = height;
  const auto tread_speeds = InferTreadSpeeds(
      velocity, yaw_rate, effective_icr_half_width_m_);
  next.left_tread_speed_mps = tread_speeds.first;
  next.right_tread_speed_mps = tread_speeds.second;
  next.valid = std::isfinite(next.stamp_s) && next.stamp_s >= 0.0;
  state_ = next;
}

}  // namespace hexplore_energy
