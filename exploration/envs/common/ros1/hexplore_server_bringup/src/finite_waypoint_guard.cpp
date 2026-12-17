#include <cmath>
#include <cstdint>
#include <string>

#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Header.h>
#include <tf/transform_datatypes.h>

class FiniteWaypointGuard {
 public:
  FiniteWaypointGuard() : private_node_("~") {
    std::string input_topic;
    std::string output_topic;
    std::string state_topic;
    std::string commit_topic, commit_ack_topic;
    private_node_.param<std::string>("input_topic", input_topic,
                                     "way_point_raw");
    private_node_.param<std::string>("output_topic", output_topic,
                                     "way_point");
    private_node_.param<std::string>("state_topic", state_topic,
                                     "state_estimation");
    private_node_.param<std::string>("fallback_frame", fallback_frame_,
                                     "map");
    private_node_.param("navigation_sensor_offset_x", sensor_offset_x_, 0.0);
    private_node_.param("navigation_sensor_offset_y", sensor_offset_y_, 0.0);
    private_node_.param<std::string>("cooperative_commit_topic", commit_topic, "");
    private_node_.param<std::string>("cooperative_ack_topic", commit_ack_topic, "");
    if (commit_topic.empty() != commit_ack_topic.empty()) {
      ROS_FATAL("Cooperative waypoint guard requires commit and acknowledgment topics");
      ros::shutdown();
      return;
    }
    if (!std::isfinite(sensor_offset_x_) || !std::isfinite(sensor_offset_y_)) {
      ROS_FATAL("Navigation sensor offsets must be finite");
      ros::shutdown();
      return;
    }
    if (fallback_frame_.empty() || fallback_frame_.front() == '/') {
      ROS_FATAL("~fallback_frame must be a non-empty canonical tf2 frame");
      ros::shutdown();
      return;
    }

    publisher_ = node_.advertise<geometry_msgs::PointStamped>(output_topic, 5);
    waypoint_subscriber_ = node_.subscribe(
        input_topic, 10, &FiniteWaypointGuard::WaypointCallback, this);
    state_subscriber_ = node_.subscribe(
        state_topic, 5, &FiniteWaypointGuard::StateCallback, this);
    if (!commit_topic.empty()) {
      commit_ack_publisher_ = node_.advertise<std_msgs::Bool>(commit_ack_topic, 1, true);
      commit_subscriber_ = node_.subscribe(commit_topic, 1, &FiniteWaypointGuard::CommitCallback, this);
      bool committed_on_start = false;
      private_node_.param("hexplore_cooperative_committed", committed_on_start, false);
      if (committed_on_start) {
        cooperative_committed_ = true;
        int sec = 0, nsec = 0;
        private_node_.param("hexplore_cooperative_commit_sec", sec, 0);
        private_node_.param("hexplore_cooperative_commit_nsec", nsec, 0);
        if (sec >= 0 && nsec >= 0 && nsec < 1000000000 && (sec || nsec))
          commit_stamp_ = ros::Time(static_cast<uint32_t>(sec), static_cast<uint32_t>(nsec));
      }
      PublishCommitAck();
    }
  }

 private:
  static bool IsFinite(const geometry_msgs::Point& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) &&
           std::isfinite(point.z);
  }

  void StateCallback(const nav_msgs::Odometry::ConstPtr& state) {
    latest_position_ = state->pose.pose.position;
    const double yaw = tf::getYaw(state->pose.pose.orientation);
    latest_position_.x -= std::cos(yaw) * sensor_offset_x_ - std::sin(yaw) * sensor_offset_y_;
    latest_position_.y -= std::sin(yaw) * sensor_offset_x_ + std::cos(yaw) * sensor_offset_y_;
    has_state_ = IsFinite(latest_position_);
    latest_state_header_ = state->header;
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
    has_finite_waypoint_ = false;
    last_finite_waypoint_ = geometry_msgs::PointStamped();
    PublishCommitAck();
  }

  void WaypointCallback(const geometry_msgs::PointStamped::ConstPtr& input) {
    if (cooperative_committed_ &&
        (commit_stamp_.isZero() || input->header.frame_id != fallback_frame_ ||
         input->header.stamp <= commit_stamp_ || input->header.stamp > ros::Time::now())) return;
    if (IsFinite(input->point)) {
      last_finite_waypoint_ = *input;
      has_finite_waypoint_ = true;
      publisher_.publish(input);
      return;
    }

    ++rejected_count_;
    geometry_msgs::PointStamped fallback;
    fallback.header = input->header;
    if (fallback.header.frame_id.empty()) {
      fallback.header.frame_id = fallback_frame_;
    }
    if (cooperative_committed_) {
      const auto now = ros::Time::now();
      if (!has_state_ || latest_state_header_.frame_id != fallback_frame_ ||
          latest_state_header_.stamp.isZero() || latest_state_header_.stamp > now ||
          (now - latest_state_header_.stamp).toSec() > 2.0) return;
      fallback.point = latest_position_;
    } else if (has_finite_waypoint_) {
      fallback.point = last_finite_waypoint_.point;
    } else if (has_state_) {
      fallback.point = latest_position_;
    } else {
      ROS_ERROR_THROTTLE(
          1.0, "Non-finite raw TARE waypoint rejected before state was available");
      return;
    }
    ROS_WARN_THROTTLE(
        5.0,
        "Non-finite raw TARE waypoint rejected; publishing last finite target "
        "(rejected=%u)",
        rejected_count_);
    publisher_.publish(fallback);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Publisher publisher_;
  ros::Publisher commit_ack_publisher_;
  ros::Subscriber waypoint_subscriber_;
  ros::Subscriber state_subscriber_;
  ros::Subscriber commit_subscriber_;
  geometry_msgs::PointStamped last_finite_waypoint_;
  geometry_msgs::Point latest_position_;
  std_msgs::Header latest_state_header_;
  ros::Time commit_stamp_;
  double sensor_offset_x_{0.0};
  double sensor_offset_y_{0.0};
  bool has_finite_waypoint_{false};
  bool has_state_{false};
  bool cooperative_committed_{false};
  std::uint32_t rejected_count_{0};
  std::string fallback_frame_{"map"};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "finite_waypoint_guard");
  FiniteWaypointGuard guard;
  ros::spin();
  return 0;
}
