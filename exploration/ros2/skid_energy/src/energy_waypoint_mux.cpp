// ROS 2 port of exploration/envs/common/ros1/skid_energy/src/energy_waypoint_mux.cpp.
// Same node name, topics, parameters, depths and selection rules. The latched commit ack is transient_local
// (depth 1). Times are ROS time (sim time with use_sim_time); a zero time means "unset" as in ROS 1.
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>

#include "skid_energy/ros2/pose_reference_contract.hpp"

namespace skid_energy {

using geometry_msgs::msg::PointStamped;

class EnergyWaypointMux : public rclcpp::Node {
 public:
  EnergyWaypointMux() : rclcpp::Node("energy_waypoint_mux") {
    pose_reference_mode_ = declare_parameter<std::string>("pose_reference_mode", pose_reference_mode_);
    expected_navigation_frame_ =
        declare_parameter<std::string>("expected_navigation_frame", expected_navigation_frame_);
    if (!ValidPoseReferenceContract(pose_reference_mode_, expected_navigation_frame_, get_namespace())) {
      throw std::runtime_error(
          "invalid pose-reference contract for this robot namespace");
    }
    const auto tare_topic = declare_parameter<std::string>("tare_waypoint_topic", "way_point_raw");
    const auto energy_topic = declare_parameter<std::string>("energy_waypoint_topic", "energy_return_waypoint");
    const auto active_topic = declare_parameter<std::string>("energy_return_active_topic", "energy_return_active");
    const auto output_topic = declare_parameter<std::string>("output_waypoint_topic", "way_point_selected");
    energy_timeout_s_ = declare_parameter<double>("energy_waypoint_timeout_s", energy_timeout_s_);
    const auto cooperative_topic = declare_parameter<std::string>("cooperative_waypoint_topic", "");
    const auto commit_topic = declare_parameter<std::string>("cooperative_commit_topic", "");
    const auto commit_ack_topic = declare_parameter<std::string>("cooperative_ack_topic", "");
    cooperative_timeout_s_ = declare_parameter<double>("cooperative_waypoint_timeout_s", 2.0);
    tare_waypoint_hold_s_ = declare_parameter<double>("tare_waypoint_hold_s", 0.0);
    tare_waypoint_progress_m_ = declare_parameter<double>("tare_waypoint_progress_m", 1.5);
    if (!std::isfinite(tare_waypoint_hold_s_) || tare_waypoint_hold_s_ < 0 ||
        !std::isfinite(tare_waypoint_progress_m_) || tare_waypoint_progress_m_ <= 0)
      throw std::runtime_error("invalid planner waypoint continuity parameters");
    if ((!cooperative_topic.empty() || !commit_topic.empty() || !commit_ack_topic.empty()) &&
        (cooperative_topic.empty() || commit_topic.empty() || commit_ack_topic.empty() ||
         !std::isfinite(cooperative_timeout_s_) || cooperative_timeout_s_ <= 0))
      throw std::runtime_error("cooperative mux requires complete topics and a positive timeout");

    tare_subscriber_ = create_subscription<PointStamped>(
        tare_topic, 5, [this](PointStamped::ConstSharedPtr m) { TareWaypointCallback(*m); });
    energy_subscriber_ = create_subscription<PointStamped>(
        energy_topic, 5, [this](PointStamped::ConstSharedPtr m) { EnergyWaypointCallback(*m); });
    active_subscriber_ = create_subscription<std_msgs::msg::Bool>(
        active_topic, 5, [this](std_msgs::msg::Bool::ConstSharedPtr m) { ActiveCallback(*m); });
    if (tare_waypoint_hold_s_ > 0) {
      const auto state_topic = declare_parameter<std::string>("tare_waypoint_state_topic", "state_estimation");
      state_subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
          state_topic, 5, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { StateCallback(*m); });
    }
    publisher_ = create_publisher<PointStamped>(output_topic, 5);
    if (!commit_topic.empty()) {
      commit_ack_publisher_ =
          create_publisher<std_msgs::msg::Bool>(commit_ack_topic, rclcpp::QoS(1).transient_local());
      cooperative_subscriber_ = create_subscription<PointStamped>(
          cooperative_topic, 5, [this](PointStamped::ConstSharedPtr m) { CooperativeWaypointCallback(*m); });
      // ROS 1 subscribes the latched commit with queue 1; transient_local here so a commit published before this
      // node started still arrives (its publisher must be transient_local too).
      commit_subscriber_ = create_subscription<std_msgs::msg::Header>(
          commit_topic, rclcpp::QoS(1).transient_local(),
          [this](std_msgs::msg::Header::ConstSharedPtr m) { CommitCallback(*m); });
      const bool committed_on_start = declare_parameter<bool>("skid_cooperative_committed", false);
      if (committed_on_start) {
        // Remain closed even if the latched commit has not arrived yet.
        cooperative_committed_ = true;
        const auto sec = declare_parameter<int64_t>("skid_cooperative_commit_sec", 0);
        const auto nsec = declare_parameter<int64_t>("skid_cooperative_commit_nsec", 0);
        if (sec >= 0 && nsec >= 0 && nsec < 1000000000 && (sec || nsec))
          commit_stamp_ = rclcpp::Time(static_cast<int32_t>(sec), static_cast<uint32_t>(nsec), RCL_ROS_TIME);
      }
      PublishCommitAck();
    }
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.1),
                                  [this] { TimerCallback(); });
    RCLCPP_INFO_STREAM(get_logger(), "Energy waypoint mux pose_reference_mode="
                                         << pose_reference_mode_
                                         << " expected_navigation_frame="
                                         << expected_navigation_frame_);
  }

 private:
  static rclcpp::Time Zero() { return rclcpp::Time(0, 0, RCL_ROS_TIME); }
  static bool IsZero(const rclcpp::Time& t) { return t.nanoseconds() == 0; }
  static rclcpp::Time Stamp(const builtin_interfaces::msg::Time& t) { return rclcpp::Time(t, RCL_ROS_TIME); }

  void StateCallback(const nav_msgs::msg::Odometry& message) {
    const auto& position = message.pose.pose.position;
    if (message.header.frame_id == expected_navigation_frame_ &&
        std::isfinite(position.x) && std::isfinite(position.y)) {
      state_position_ = position;
      state_stamp_ = Stamp(message.header.stamp);
    } else {
      state_stamp_ = Zero();
    }
  }

  bool ValidWaypoint(const PointStamped& message) const {
    return std::isfinite(message.point.x) &&
           std::isfinite(message.point.y) &&
           std::isfinite(message.point.z) &&
           FrameMatchesExpected(message.header.frame_id,
                                expected_navigation_frame_);
  }

  void TareWaypointCallback(const PointStamped& message) {
    if (cooperative_committed_) return;
    if (!ValidWaypoint(message)) {
      have_tare_ = false;
      RCLCPP_WARN_STREAM_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Rejecting malformed or wrong-frame planner waypoint; expected " << expected_navigation_frame_);
      return;
    }
    const rclcpp::Time now = this->now();
    const bool state_fresh = !IsZero(state_stamp_) && state_stamp_ <= now &&
                             (now - state_stamp_).seconds() <= 1.0;
    const bool retain = tare_waypoint_hold_s_ > 0 && !energy_return_active_ &&
        have_tare_ && !IsZero(tare_hold_since_) && state_fresh && now >= tare_hold_since_ &&
        (now - tare_hold_since_).seconds() < tare_waypoint_hold_s_ &&
        std::hypot(state_position_.x-tare_hold_x_,state_position_.y-tare_hold_y_) < tare_waypoint_progress_m_ &&
        // A new goal at the body is TARE's explicit hold/arrival request.
        std::hypot(state_position_.x-message.point.x,state_position_.y-message.point.y) > .6 &&
        std::hypot(state_position_.x-latest_tare_.point.x,state_position_.y-latest_tare_.point.y) > .6;
    if (!retain) {
      latest_tare_ = message;
      have_tare_ = true;
      tare_hold_since_ = state_fresh && !energy_return_active_ ? now : Zero();
      tare_hold_x_ = state_position_.x;
      tare_hold_y_ = state_position_.y;
    } else {
      // Preserve a fresh source heartbeat without changing the selected goal.
      latest_tare_.header.stamp = message.header.stamp;
    }
    if (!energy_return_active_) publisher_->publish(latest_tare_);
  }

  void PublishCommitAck() {
    if (!commit_ack_publisher_) return;
    std_msgs::msg::Bool ack;
    ack.data = cooperative_committed_ && !IsZero(commit_stamp_);
    commit_ack_publisher_->publish(ack);
  }

  void CommitCallback(const std_msgs::msg::Header& message) {
    const rclcpp::Time stamp = Stamp(message.stamp);
    if (IsZero(stamp) || stamp > now() || message.frame_id.empty()) return;
    if (cooperative_committed_ && !IsZero(commit_stamp_)) {
      if (stamp == commit_stamp_) PublishCommitAck();
      return;
    }
    cooperative_committed_ = true;
    commit_stamp_ = stamp;
    have_tare_ = false;
    tare_hold_since_ = Zero();
    have_cooperative_ = false;
    latest_tare_ = PointStamped();
    latest_cooperative_ = PointStamped();
    PublishCommitAck();
  }

  void CooperativeWaypointCallback(const PointStamped& message) {
    const rclcpp::Time now = this->now();
    const rclcpp::Time stamp = Stamp(message.header.stamp);
    if (!cooperative_committed_ || IsZero(commit_stamp_) || !ValidWaypoint(message) ||
        stamp <= commit_stamp_ || stamp > now ||
        (now - stamp).seconds() > cooperative_timeout_s_) return;
    latest_cooperative_ = message;
    cooperative_received_at_ = now;
    have_cooperative_ = true;
    if (!energy_return_active_) publisher_->publish(latest_cooperative_);
  }

  bool CooperativeWaypointFresh() {
    if (!have_cooperative_) return false;
    const rclcpp::Time now = this->now();
    const rclcpp::Time stamp = Stamp(latest_cooperative_.header.stamp);
    return !IsZero(cooperative_received_at_) && cooperative_received_at_ <= now &&
        stamp <= now &&
        (now - cooperative_received_at_).seconds() <= cooperative_timeout_s_ &&
        (now - stamp).seconds() <= cooperative_timeout_s_;
  }

  void EnergyWaypointCallback(const PointStamped& message) {
    if (!ValidWaypoint(message)) {
      have_energy_ = false;
      energy_received_at_ = Zero();
      RCLCPP_WARN_STREAM_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Rejecting malformed or wrong-frame energy waypoint; expected " << expected_navigation_frame_);
      return;
    }
    latest_energy_ = message;
    energy_received_at_ = now();
    have_energy_ = true;
    if (energy_return_active_) publisher_->publish(latest_energy_);
  }

  void ActiveCallback(const std_msgs::msg::Bool& message) {
    const bool was_active = energy_return_active_;
    energy_return_active_ = message.data;
    if (was_active != energy_return_active_) tare_hold_since_ = Zero();
    if (was_active && !energy_return_active_) {
      if (cooperative_committed_ && CooperativeWaypointFresh()) publisher_->publish(latest_cooperative_);
      else if (!cooperative_committed_ && have_tare_) publisher_->publish(latest_tare_);
    } else if (!was_active && energy_return_active_ && EnergyWaypointFresh()) {
      publisher_->publish(latest_energy_);
    }
  }

  bool EnergyWaypointFresh() {
    if (!have_energy_) return false;
    const double age = (now() - energy_received_at_).seconds();
    return age >= 0.0 && age <= energy_timeout_s_;
  }

  void TimerCallback() {
    if (!energy_return_active_) return;
    if (EnergyWaypointFresh()) {
      publisher_->publish(latest_energy_);
    } else {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Energy return is active but no fresh graph-conditioned return "
          "waypoint is available; refusing to emit a distant direct goal");
    }
  }

  rclcpp::Subscription<PointStamped>::SharedPtr tare_subscriber_;
  rclcpp::Subscription<PointStamped>::SharedPtr energy_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr active_subscriber_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_subscriber_;
  rclcpp::Subscription<PointStamped>::SharedPtr cooperative_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr commit_subscriber_;
  rclcpp::Publisher<PointStamped>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr commit_ack_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  PointStamped latest_tare_;
  PointStamped latest_energy_;
  PointStamped latest_cooperative_;
  rclcpp::Time energy_received_at_{Zero()};
  rclcpp::Time state_stamp_{Zero()}, tare_hold_since_{Zero()};
  geometry_msgs::msg::Point state_position_;
  rclcpp::Time cooperative_received_at_{Zero()}, commit_stamp_{Zero()};
  std::string pose_reference_mode_{"global_known"};
  std::string expected_navigation_frame_{"map"};
  double energy_timeout_s_ = 2.0;
  double tare_waypoint_hold_s_ = 0.0, tare_waypoint_progress_m_ = 1.5;
  double tare_hold_x_ = 0.0, tare_hold_y_ = 0.0;
  double cooperative_timeout_s_ = 2.0;
  bool have_tare_ = false;
  bool have_energy_ = false;
  bool energy_return_active_ = false;
  bool cooperative_committed_ = false;
  bool have_cooperative_ = false;
};

}  // namespace skid_energy

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<skid_energy::EnergyWaypointMux>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("energy_waypoint_mux"),
                        "Failed to initialize energy waypoint mux: " << error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
