// ROS 2 port of exploration/envs/common/ros1/skid_energy/src/stop_arbiter_node.cpp, on the ROS 1 package's
// ROS-free StopArbiter. Same node name, topics, parameters and depths; the latched output is transient_local with
// depth 2. Times are ROS time in seconds (sim time with use_sim_time).
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int8.hpp>

#include "skid_energy/stop_arbiter.hpp"

namespace skid_energy {

class StopArbiterNode : public rclcpp::Node {
 public:
  StopArbiterNode() : rclcpp::Node("stop_arbiter"), arbiter_(LoadConfig()) {
    const auto existing_topic = declare_parameter<std::string>("existing_stop_topic", "stop");
    const auto battery_topic = declare_parameter<std::string>("battery_stop_topic", "battery_stop_request");
    const auto operator_topic = declare_parameter<std::string>("operator_stop_topic", "operator_stop_request");
    const auto output_topic = declare_parameter<std::string>("output_stop_topic", "final_stop");

    existing_subscriber_ = create_subscription<std_msgs::msg::Int8>(
        existing_topic, 5,
        [this](std_msgs::msg::Int8::ConstSharedPtr message) { Update(StopInputSource::Existing, message->data); });
    battery_subscriber_ = create_subscription<std_msgs::msg::Int8>(
        battery_topic, 5,
        [this](std_msgs::msg::Int8::ConstSharedPtr message) { Update(StopInputSource::Battery, message->data); });
    operator_subscriber_ = create_subscription<std_msgs::msg::Int8>(
        operator_topic, 5,
        [this](std_msgs::msg::Int8::ConstSharedPtr message) { Update(StopInputSource::Operator, message->data); });
    publisher_ = create_publisher<std_msgs::msg::Int8>(output_topic, rclcpp::QoS(2).transient_local());

    double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 20.0);
    publish_rate_hz = std::max(1.0, publish_rate_hz);
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / publish_rate_hz),
                                  [this] { TimerCallback(); });
  }

 private:
  static StaleStopPolicy ParsePolicy(const std::string& value) {
    if (value == "hold_last") return StaleStopPolicy::HoldLast;
    if (value == "full_stop") return StaleStopPolicy::FullStop;
    if (value == "ignore") return StaleStopPolicy::Ignore;
    throw std::invalid_argument(
        "stale stop policy must be ignore, hold_last, or full_stop");
  }

  StopArbiterConfig LoadConfig() {
    StopArbiterConfig config;
    const std::array<std::pair<StopInputSource, std::string>, 3> sources{{
        {StopInputSource::Existing, "existing"},
        {StopInputSource::Battery, "battery"},
        {StopInputSource::Operator, "operator"},
    }};
    for (const auto& source : sources) {
      const auto index = static_cast<std::size_t>(source.first);
      auto& policy = config.inputs[index];
      policy.enabled = declare_parameter<bool>(source.second + "_enabled", policy.enabled);
      policy.timeout_s = declare_parameter<double>(source.second + "_timeout_s", policy.timeout_s);
      policy.fail_safe_when_missing =
          declare_parameter<bool>(source.second + "_fail_safe_when_missing", policy.fail_safe_when_missing);
      // Preserve StopArbiterConfig's source-specific fail-safe default unless
      // the launch explicitly overrides it. In particular, silently replacing
      // Battery's FullStop default with Ignore would let a vehicle keep moving
      // after the periodic battery safety publisher dies.
      const auto stale_policy = declare_parameter<std::string>(source.second + "_stale_policy", "");
      if (!stale_policy.empty()) policy.stale_policy = ParsePolicy(stale_policy);
    }
    return config;
  }

  double NowS() { return now().seconds(); }

  void Update(StopInputSource source, int level) {
    const double now = NowS();
    if (now < last_ros_time_s_) arbiter_.reset();
    last_ros_time_s_ = now;
    arbiter_.update(source, level, now);
  }

  void TimerCallback() {
    const double now = NowS();
    if (now < last_ros_time_s_) {
      RCLCPP_WARN(get_logger(), "Simulation time reset detected; clearing stop arbiter ages");
      arbiter_.reset();
    }
    last_ros_time_s_ = now;
    const auto result = arbiter_.evaluate(now);
    if (!published_ || result.final_stop != last_published_level_ ||
        now - last_publish_time_s_ >= 1.0) {
      std_msgs::msg::Int8 output;
      output.data = result.final_stop;
      publisher_->publish(output);
      published_ = true;
      last_published_level_ = result.final_stop;
      last_publish_time_s_ = now;
    }
  }

  StopArbiter arbiter_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr existing_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr battery_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr operator_subscriber_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  double last_ros_time_s_ = 0.0;
  double last_publish_time_s_ = -1.0;
  std::int8_t last_published_level_ = 0;
  bool published_ = false;
};

}  // namespace skid_energy

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<skid_energy::StopArbiterNode>());
  rclcpp::shutdown();
  return 0;
}
