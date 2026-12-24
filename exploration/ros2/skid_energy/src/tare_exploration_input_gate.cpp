// ROS 2 port of exploration/envs/common/ros1/skid_energy/src/tare_exploration_input_gate.cpp.
// Same node name, topics, parameters and depths. ROS 1 asked for TCP_NODELAY on the scan subscription; ROS 2 has
// no such hint (the scan is forwarded as received).
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>

namespace skid_energy {

// Freezes the official TARE representation at its current keypose while an
// energy mission is returning/docked/charging. Registered scans are the only
// upstream trigger that appends keyposes and starts a new planning cycle in
// the audited official TARE revision. The node never mutates TARE state and
// resumes forwarding the same stream after recharge.
class TareExplorationInputGate : public rclcpp::Node {
 public:
  TareExplorationInputGate() : rclcpp::Node("tare_exploration_input_gate") {
    const auto input_topic = declare_parameter<std::string>("input_topic", "registered_scan");
    const auto output_topic = declare_parameter<std::string>("output_topic", "registered_scan_tare");
    const auto suspend_topic = declare_parameter<std::string>("suspend_topic", "energy_exploration_suspended");
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, 2);
    scan_subscriber_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic, 2, [this](sensor_msgs::msg::PointCloud2::UniquePtr m) {
          if (!suspended_) publisher_->publish(std::move(m));
        });
    suspend_subscriber_ = create_subscription<std_msgs::msg::Bool>(
        suspend_topic, 2, [this](std_msgs::msg::Bool::ConstSharedPtr m) { SuspendCallback(*m); });
  }

 private:
  void SuspendCallback(const std_msgs::msg::Bool& message) {
    if (suspended_ != message.data) {
      suspended_ = message.data;
      RCLCPP_INFO_STREAM(get_logger(), "TARE registered-scan planning input "
                                           << (suspended_ ? "suspended; keypose/map state retained"
                                                          : "resumed from retained state"));
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr suspend_subscriber_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  bool suspended_{false};
};

}  // namespace skid_energy

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<skid_energy::TareExplorationInputGate>());
  rclcpp::shutdown();
  return 0;
}
