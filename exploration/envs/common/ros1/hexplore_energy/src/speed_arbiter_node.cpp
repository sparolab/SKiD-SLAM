#include <algorithm>
#include <cmath>
#include <string>

#include <ros/ros.h>
#include <std_msgs/Float32.h>

namespace hexplore_energy {

// Optional speed gate. It is a transparent single-publisher replacement for
// AEDE's speed topic unless enable_battery_limit=true. It never publishes
// cmd_vel and therefore preserves pathFollower as the only velocity source.
class SpeedArbiterNode {
 public:
  SpeedArbiterNode() : private_node_("~") {
    std::string existing_topic = "speed";
    std::string battery_topic = "battery_speed_limit";
    std::string output_topic = "final_speed";
    private_node_.param<std::string>("existing_speed_topic", existing_topic,
                                     existing_topic);
    private_node_.param<std::string>("battery_speed_limit_topic",
                                     battery_topic, battery_topic);
    private_node_.param<std::string>("output_speed_topic", output_topic,
                                     output_topic);
    private_node_.param("enable_battery_limit", enable_battery_limit_,
                        enable_battery_limit_);
    private_node_.param("limit_timeout_s", limit_timeout_s_,
                        limit_timeout_s_);
    existing_subscriber_ = node_.subscribe(
        existing_topic, 5, &SpeedArbiterNode::ExistingCallback, this);
    limit_subscriber_ = node_.subscribe(
        battery_topic, 5, &SpeedArbiterNode::LimitCallback, this);
    publisher_ = node_.advertise<std_msgs::Float32>(output_topic, 5);
  }

 private:
  void ExistingCallback(const std_msgs::Float32::ConstPtr& message) {
    if (!std::isfinite(message->data)) return;
    std_msgs::Float32 output = *message;
    if (enable_battery_limit_ && LimitFresh()) {
      output.data = std::copysign(
          std::min(std::abs(static_cast<double>(output.data)), limit_mps_),
          output.data);
    } else if (enable_battery_limit_ && have_limit_) {
      ROS_WARN_THROTTLE(2.0,
                        "Battery speed limit is stale; forwarding existing "
                        "AEDE speed unchanged");
    }
    publisher_.publish(output);
  }

  void LimitCallback(const std_msgs::Float32::ConstPtr& message) {
    if (!std::isfinite(message->data) || message->data < 0.0F) return;
    limit_mps_ = message->data;
    limit_stamp_ = ros::Time::now();
    have_limit_ = true;
  }

  bool LimitFresh() const {
    if (!have_limit_) return false;
    const double age = (ros::Time::now() - limit_stamp_).toSec();
    return age >= 0.0 &&
           (limit_timeout_s_ <= 0.0 || age <= limit_timeout_s_);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Subscriber existing_subscriber_;
  ros::Subscriber limit_subscriber_;
  ros::Publisher publisher_;
  ros::Time limit_stamp_;
  double limit_mps_{0.0};
  double limit_timeout_s_{1.0};
  bool enable_battery_limit_{false};
  bool have_limit_{false};
};

}  // namespace hexplore_energy

int main(int argc, char** argv) {
  ros::init(argc, argv, "speed_arbiter");
  hexplore_energy::SpeedArbiterNode node;
  ros::spin();
  return 0;
}
