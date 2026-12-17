#include <cmath>
#include <stdexcept>
#include <string>

#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Header.h>

#include "hexplore_energy/pose_reference_contract.hpp"

namespace hexplore_energy {

class EnergyWaypointMux {
 public:
  EnergyWaypointMux() : private_node_("~") {
    std::string tare_topic = "way_point_raw";
    std::string energy_topic = "energy_return_waypoint";
    std::string active_topic = "energy_return_active";
    std::string output_topic = "way_point_selected";
    std::string cooperative_topic, commit_topic, commit_ack_topic;
    private_node_.param<std::string>("pose_reference_mode",
                                     pose_reference_mode_,
                                     pose_reference_mode_);
    private_node_.param<std::string>("expected_navigation_frame",
                                     expected_navigation_frame_,
                                     expected_navigation_frame_);
    if (!ValidPoseReferenceContract(pose_reference_mode_,
                                    expected_navigation_frame_,
                                    node_.getNamespace())) {
      throw std::runtime_error(
          "invalid pose-reference contract for this robot namespace");
    }
    private_node_.param<std::string>("tare_waypoint_topic", tare_topic,
                                     tare_topic);
    private_node_.param<std::string>("energy_waypoint_topic", energy_topic,
                                     energy_topic);
    private_node_.param<std::string>("energy_return_active_topic", active_topic,
                                     active_topic);
    private_node_.param<std::string>("output_waypoint_topic", output_topic,
                                     output_topic);
    private_node_.param("energy_waypoint_timeout_s", energy_timeout_s_,
                        energy_timeout_s_);
    private_node_.param<std::string>("cooperative_waypoint_topic", cooperative_topic, "");
    private_node_.param<std::string>("cooperative_commit_topic", commit_topic, "");
    private_node_.param<std::string>("cooperative_ack_topic", commit_ack_topic, "");
    private_node_.param("cooperative_waypoint_timeout_s", cooperative_timeout_s_, 2.0);
    private_node_.param("tare_waypoint_hold_s", tare_waypoint_hold_s_, 0.0);
    private_node_.param("tare_waypoint_progress_m", tare_waypoint_progress_m_, 1.5);
    if (!std::isfinite(tare_waypoint_hold_s_) || tare_waypoint_hold_s_ < 0 ||
        !std::isfinite(tare_waypoint_progress_m_) || tare_waypoint_progress_m_ <= 0)
      throw std::runtime_error("invalid TARE waypoint continuity parameters");
    if ((!cooperative_topic.empty() || !commit_topic.empty() || !commit_ack_topic.empty()) &&
        (cooperative_topic.empty() || commit_topic.empty() || commit_ack_topic.empty() ||
         !std::isfinite(cooperative_timeout_s_) || cooperative_timeout_s_ <= 0))
      throw std::runtime_error("cooperative mux requires complete topics and a positive timeout");

    tare_subscriber_ = node_.subscribe(
        tare_topic, 5, &EnergyWaypointMux::TareWaypointCallback, this);
    energy_subscriber_ = node_.subscribe(
        energy_topic, 5, &EnergyWaypointMux::EnergyWaypointCallback, this);
    active_subscriber_ = node_.subscribe(
        active_topic, 5, &EnergyWaypointMux::ActiveCallback, this);
    if (tare_waypoint_hold_s_ > 0) {
      std::string state_topic;
      private_node_.param<std::string>("tare_waypoint_state_topic", state_topic, "state_estimation");
      state_subscriber_ = node_.subscribe(state_topic, 5, &EnergyWaypointMux::StateCallback, this);
    }
    publisher_ =
        node_.advertise<geometry_msgs::PointStamped>(output_topic, 5, false);
    if (!commit_topic.empty()) {
      commit_ack_publisher_ = node_.advertise<std_msgs::Bool>(commit_ack_topic, 1, true);
      cooperative_subscriber_ = node_.subscribe(cooperative_topic, 5,
          &EnergyWaypointMux::CooperativeWaypointCallback, this);
      commit_subscriber_ = node_.subscribe(commit_topic, 1, &EnergyWaypointMux::CommitCallback, this);
      bool committed_on_start = false;
      private_node_.param("hexplore_cooperative_committed", committed_on_start, false);
      if (committed_on_start) {
        // Remain closed even if the latched commit has not arrived yet.
        cooperative_committed_ = true;
        int sec = 0, nsec = 0;
        private_node_.param("hexplore_cooperative_commit_sec", sec, 0);
        private_node_.param("hexplore_cooperative_commit_nsec", nsec, 0);
        if (sec >= 0 && nsec >= 0 && nsec < 1000000000 && (sec || nsec))
          commit_stamp_ = ros::Time(static_cast<uint32_t>(sec), static_cast<uint32_t>(nsec));
      }
      PublishCommitAck();
    }
    timer_ = node_.createTimer(ros::Duration(0.1),
                               &EnergyWaypointMux::TimerCallback, this);
    ROS_INFO_STREAM("Energy waypoint mux pose_reference_mode="
                    << pose_reference_mode_
                    << " expected_navigation_frame="
                    << expected_navigation_frame_);
  }

 private:
  void StateCallback(const nav_msgs::Odometry::ConstPtr& message) {
    const auto& position = message->pose.pose.position;
    if (message->header.frame_id == expected_navigation_frame_ &&
        std::isfinite(position.x) && std::isfinite(position.y)) {
      state_position_ = position;
      state_stamp_ = message->header.stamp;
    } else {
      state_stamp_ = ros::Time();
    }
  }

  bool ValidWaypoint(const geometry_msgs::PointStamped& message) const {
    return std::isfinite(message.point.x) &&
           std::isfinite(message.point.y) &&
           std::isfinite(message.point.z) &&
           FrameMatchesExpected(message.header.frame_id,
                                expected_navigation_frame_);
  }

  void TareWaypointCallback(
      const geometry_msgs::PointStamped::ConstPtr& message) {
    if (cooperative_committed_) return;
    if (!ValidWaypoint(*message)) {
      have_tare_ = false;
      ROS_WARN_STREAM_THROTTLE(
          2.0, "Rejecting malformed or wrong-frame TARE waypoint; expected "
                   << expected_navigation_frame_);
      return;
    }
    const ros::Time now = ros::Time::now();
    const bool state_fresh = !state_stamp_.isZero() && state_stamp_ <= now &&
                             (now-state_stamp_).toSec() <= 1.0;
    const bool retain = tare_waypoint_hold_s_ > 0 && !energy_return_active_ &&
        have_tare_ && !tare_hold_since_.isZero() && state_fresh && now >= tare_hold_since_ &&
        (now-tare_hold_since_).toSec() < tare_waypoint_hold_s_ &&
        std::hypot(state_position_.x-tare_hold_x_,state_position_.y-tare_hold_y_) < tare_waypoint_progress_m_ &&
        // A new goal at the body is TARE's explicit hold/arrival request.
        std::hypot(state_position_.x-message->point.x,state_position_.y-message->point.y) > .6 &&
        std::hypot(state_position_.x-latest_tare_.point.x,state_position_.y-latest_tare_.point.y) > .6;
    if (!retain) {
      latest_tare_ = *message;
      have_tare_ = true;
      tare_hold_since_ = state_fresh && !energy_return_active_ ? now : ros::Time();
      tare_hold_x_ = state_position_.x;
      tare_hold_y_ = state_position_.y;
    } else {
      // Preserve a fresh source heartbeat without changing the selected goal.
      latest_tare_.header.stamp = message->header.stamp;
    }
    if (!energy_return_active_) publisher_.publish(latest_tare_);
  }

  void PublishCommitAck() {
    if (!commit_ack_publisher_) return;
    std_msgs::Bool ack; ack.data = cooperative_committed_ && !commit_stamp_.isZero();
    commit_ack_publisher_.publish(ack);
  }

  void CommitCallback(const std_msgs::Header::ConstPtr& message) {
    if (message->stamp.isZero() || message->stamp > ros::Time::now() || message->frame_id.empty()) return;
    if (cooperative_committed_ && !commit_stamp_.isZero()) {
      if (message->stamp == commit_stamp_) PublishCommitAck();
      return;
    }
    cooperative_committed_ = true;
    commit_stamp_ = message->stamp;
    have_tare_ = false;
    tare_hold_since_ = ros::Time();
    have_cooperative_ = false;
    latest_tare_ = geometry_msgs::PointStamped();
    latest_cooperative_ = geometry_msgs::PointStamped();
    PublishCommitAck();
  }

  void CooperativeWaypointCallback(const geometry_msgs::PointStamped::ConstPtr& message) {
    const ros::Time now = ros::Time::now();
    if (!cooperative_committed_ || commit_stamp_.isZero() || !ValidWaypoint(*message) ||
        message->header.stamp <= commit_stamp_ || message->header.stamp > now ||
        (now - message->header.stamp).toSec() > cooperative_timeout_s_) return;
    latest_cooperative_ = *message;
    cooperative_received_at_ = now;
    have_cooperative_ = true;
    if (!energy_return_active_) publisher_.publish(latest_cooperative_);
  }

  bool CooperativeWaypointFresh() const {
    if (!have_cooperative_) return false;
    const ros::Time now = ros::Time::now();
    return !cooperative_received_at_.isZero() && cooperative_received_at_ <= now &&
        latest_cooperative_.header.stamp <= now &&
        (now - cooperative_received_at_).toSec() <= cooperative_timeout_s_ &&
        (now - latest_cooperative_.header.stamp).toSec() <= cooperative_timeout_s_;
  }

  void EnergyWaypointCallback(
      const geometry_msgs::PointStamped::ConstPtr& message) {
    if (!ValidWaypoint(*message)) {
      have_energy_ = false;
      energy_received_at_ = ros::Time();
      ROS_WARN_STREAM_THROTTLE(
          2.0, "Rejecting malformed or wrong-frame energy waypoint; expected "
                   << expected_navigation_frame_);
      return;
    }
    latest_energy_ = *message;
    energy_received_at_ = ros::Time::now();
    have_energy_ = true;
    if (energy_return_active_) publisher_.publish(latest_energy_);
  }

  void ActiveCallback(const std_msgs::Bool::ConstPtr& message) {
    const bool was_active = energy_return_active_;
    energy_return_active_ = message->data;
    if (was_active != energy_return_active_) tare_hold_since_ = ros::Time();
    if (was_active && !energy_return_active_) {
      if (cooperative_committed_ && CooperativeWaypointFresh()) publisher_.publish(latest_cooperative_);
      else if (!cooperative_committed_ && have_tare_) publisher_.publish(latest_tare_);
    } else if (!was_active && energy_return_active_ && EnergyWaypointFresh()) {
      publisher_.publish(latest_energy_);
    }
  }

  bool EnergyWaypointFresh() const {
    if (!have_energy_) return false;
    const double age = (ros::Time::now() - energy_received_at_).toSec();
    return age >= 0.0 && age <= energy_timeout_s_;
  }

  void TimerCallback(const ros::TimerEvent&) {
    if (!energy_return_active_) return;
    if (EnergyWaypointFresh()) {
      publisher_.publish(latest_energy_);
    } else {
      ROS_WARN_THROTTLE(
          2.0,
          "Energy return is active but no fresh graph-conditioned return "
          "waypoint is available; refusing to emit a distant direct goal");
    }
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Subscriber tare_subscriber_;
  ros::Subscriber energy_subscriber_;
  ros::Subscriber active_subscriber_;
  ros::Subscriber state_subscriber_;
  ros::Subscriber cooperative_subscriber_, commit_subscriber_;
  ros::Publisher publisher_;
  ros::Publisher commit_ack_publisher_;
  ros::Timer timer_;
  geometry_msgs::PointStamped latest_tare_;
  geometry_msgs::PointStamped latest_energy_;
  geometry_msgs::PointStamped latest_cooperative_;
  ros::Time energy_received_at_;
  ros::Time state_stamp_, tare_hold_since_;
  geometry_msgs::Point state_position_;
  ros::Time cooperative_received_at_, commit_stamp_;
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

}  // namespace hexplore_energy

int main(int argc, char** argv) {
  ros::init(argc, argv, "energy_waypoint_mux");
  try {
    hexplore_energy::EnergyWaypointMux node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("Failed to initialize energy waypoint mux: "
                     << error.what());
    return 1;
  }
  return 0;
}
