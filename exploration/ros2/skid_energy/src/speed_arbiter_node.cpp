// ROS 2 port of exploration/envs/common/ros1/skid_energy/src/speed_arbiter_node.cpp.
// Same node name, topics (relative to the namespace), parameters and queue sizes.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

namespace skid_energy {

// Optional speed gate. It is a transparent single-publisher replacement for
// AEDE's speed topic unless enable_battery_limit=true. It never publishes
// cmd_vel and therefore preserves pathFollower as the only velocity source.
class SpeedArbiterNode : public rclcpp::Node {
 public:
  SpeedArbiterNode() : rclcpp::Node("speed_arbiter") {
    const auto existing_topic = declare_parameter<std::string>("existing_speed_topic", "speed");
    const auto battery_topic = declare_parameter<std::string>("battery_speed_limit_topic", "battery_speed_limit");
    const auto output_topic = declare_parameter<std::string>("output_speed_topic", "final_speed");
    enable_battery_limit_ = declare_parameter<bool>("enable_battery_limit", enable_battery_limit_);
    limit_timeout_s_ = declare_parameter<double>("limit_timeout_s", limit_timeout_s_);
    existing_subscriber_ = create_subscription<std_msgs::msg::Float32>(
        existing_topic, 5, [this](std_msgs::msg::Float32::ConstSharedPtr m) { ExistingCallback(*m); });
    limit_subscriber_ = create_subscription<std_msgs::msg::Float32>(
        battery_topic, 5, [this](std_msgs::msg::Float32::ConstSharedPtr m) { LimitCallback(*m); });
    publisher_ = create_publisher<std_msgs::msg::Float32>(output_topic, 5);
  }

 private:
  void ExistingCallback(const std_msgs::msg::Float32& message) {
    if (!std::isfinite(message.data)) return;
    std_msgs::msg::Float32 output = message;
    if (enable_battery_limit_ && LimitFresh()) {
      output.data = std::copysign(
          std::min(std::abs(static_cast<double>(output.data)), limit_mps_),
          output.data);
    } else if (enable_battery_limit_ && have_limit_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Battery speed limit is stale; forwarding existing "
                           "AEDE speed unchanged");
    }
    publisher_->publish(output);
  }

  void LimitCallback(const std_msgs::msg::Float32& message) {
    if (!std::isfinite(message.data) || message.data < 0.0F) return;
    limit_mps_ = message.data;
    limit_stamp_ = now();
    have_limit_ = true;
  }

  bool LimitFresh() {
    if (!have_limit_) return false;
    const double age = (now() - limit_stamp_).seconds();
    return age >= 0.0 &&
           (limit_timeout_s_ <= 0.0 || age <= limit_timeout_s_);
  }

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr existing_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr limit_subscriber_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher_;
  rclcpp::Time limit_stamp_{0, 0, RCL_ROS_TIME};
  double limit_mps_{0.0};
  double limit_timeout_s_{1.0};
  bool enable_battery_limit_{false};
  bool have_limit_{false};
};

}  // namespace skid_energy

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<skid_energy::SpeedArbiterNode>());
  rclcpp::shutdown();
  return 0;
}
