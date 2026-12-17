#include <algorithm>
#include <cmath>
#include <deque>
#include <string>
#include <utility>

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

class TwistStampedToTwist {
 public:
  TwistStampedToTwist() : private_node_("~") {
    std::string input_topic;
    std::string output_topic;
    private_node_.param<std::string>("input_topic", input_topic,
                                     "cmd_vel_stamped");
    private_node_.param<std::string>("output_topic", output_topic, "cmd_vel");
    // Optional (0: off, the default): while the commanded speed is above turn_limit_speed (m/s) the yaw rate is
    // limited to turn_limit_yaw_rate (rad/s). For a legged robot that must not turn fast while it walks.
    private_node_.param<double>("turn_limit_speed", turn_limit_speed_, 0.0);
    private_node_.param<double>("turn_limit_yaw_rate", turn_limit_yaw_rate_, 0.0);
    // Optional (tilt_slow_start_deg 0: off, the default): the command is scaled down with the body roll measured
    // on tilt_topic (nav_msgs/Odometry): 1 up to tilt_slow_start_deg, falling linearly to tilt_slow_scale at
    // tilt_slow_end_deg and beyond; speed and yaw rate alike. The roll that counts is the largest of the last
    // tilt_slow_hold_s (a trot rolls the body at its step rate). No roll for 0.5 s: no scaling.
    private_node_.param<double>("tilt_slow_start_deg", tilt_slow_start_deg_, 0.0);
    private_node_.param<double>("tilt_slow_end_deg", tilt_slow_end_deg_, 0.0);
    private_node_.param<double>("tilt_slow_scale", tilt_slow_scale_, 0.5);
    private_node_.param<double>("tilt_slow_hold_s", tilt_slow_hold_s_, 1.0);
    std::string tilt_topic;
    private_node_.param<std::string>("tilt_topic", tilt_topic, "");
    if (tilt_slow_start_deg_ > 0.0 && tilt_slow_end_deg_ > tilt_slow_start_deg_ && !tilt_topic.empty()) {
      tilt_subscriber_ = node_.subscribe(tilt_topic, 5, &TwistStampedToTwist::TiltCallback, this);
    }

    publisher_ = node_.advertise<geometry_msgs::Twist>(output_topic, 5);
    subscriber_ = node_.subscribe(input_topic, 5,
                                  &TwistStampedToTwist::Callback, this);
  }

 private:
  void Callback(const geometry_msgs::TwistStamped::ConstPtr& input) {
    geometry_msgs::Twist output = input->twist;
    if (turn_limit_yaw_rate_ > 0.0 &&
        std::fabs(input->twist.linear.x) > turn_limit_speed_) {
      output.angular.z = std::max(-turn_limit_yaw_rate_,
                                  std::min(turn_limit_yaw_rate_, output.angular.z));
    }
    if (tilt_slow_start_deg_ > 0.0 && !roll_stamp_.isZero() &&
        std::fabs((ros::Time::now() - roll_stamp_).toSec()) <= 0.5 &&
        roll_deg_ > tilt_slow_start_deg_) {
      const double part = std::min(1.0, (roll_deg_ - tilt_slow_start_deg_) /
                                            (tilt_slow_end_deg_ - tilt_slow_start_deg_));
      const double scale = 1.0 - part * (1.0 - tilt_slow_scale_);
      output.linear.x *= scale;
      output.linear.y *= scale;
      output.angular.z *= scale;
    }
    publisher_.publish(output);
  }

  void TiltCallback(const nav_msgs::Odometry::ConstPtr& odometry) {
    const auto& q = odometry->pose.pose.orientation;
    const double roll = std::fabs(std::atan2(2.0 * (q.w * q.x + q.y * q.z),
                                             1.0 - 2.0 * (q.x * q.x + q.y * q.y))) * 180.0 / M_PI;
    roll_stamp_ = ros::Time::now();
    rolls_.emplace_back(roll_stamp_.toSec(), roll);
    while (!rolls_.empty() && (rolls_.front().first < roll_stamp_.toSec() - tilt_slow_hold_s_ ||
                               rolls_.front().first > roll_stamp_.toSec())) {
      rolls_.pop_front();
    }
    roll_deg_ = 0.0;
    for (const auto& r : rolls_) roll_deg_ = std::max(roll_deg_, r.second);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  double turn_limit_speed_ = 0.0;
  double turn_limit_yaw_rate_ = 0.0;
  double tilt_slow_start_deg_ = 0.0;
  double tilt_slow_end_deg_ = 0.0;
  double tilt_slow_scale_ = 0.5;
  double tilt_slow_hold_s_ = 1.0;
  double roll_deg_ = 0.0;
  std::deque<std::pair<double, double>> rolls_;
  ros::Time roll_stamp_;
  ros::Subscriber tilt_subscriber_;
  ros::Subscriber subscriber_;
  ros::Publisher publisher_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "twist_stamped_to_twist");
  TwistStampedToTwist bridge;
  ros::spin();
  return 0;
}
