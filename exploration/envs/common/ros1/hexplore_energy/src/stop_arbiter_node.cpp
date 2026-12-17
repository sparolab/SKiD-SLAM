#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

#include <ros/ros.h>
#include <std_msgs/Int8.h>

#include "hexplore_energy/stop_arbiter.hpp"

namespace hexplore_energy {

class StopArbiterNode {
 public:
  StopArbiterNode() : private_node_("~"), arbiter_(LoadConfig()) {
    std::string existing_topic = "stop";
    std::string battery_topic = "battery_stop_request";
    std::string operator_topic = "operator_stop_request";
    std::string output_topic = "final_stop";
    private_node_.param<std::string>("existing_stop_topic", existing_topic,
                                     existing_topic);
    private_node_.param<std::string>("battery_stop_topic", battery_topic,
                                     battery_topic);
    private_node_.param<std::string>("operator_stop_topic", operator_topic,
                                     operator_topic);
    private_node_.param<std::string>("output_stop_topic", output_topic,
                                     output_topic);

    existing_subscriber_ = node_.subscribe<std_msgs::Int8>(
        existing_topic, 5,
        [this](const std_msgs::Int8::ConstPtr& message) {
          Update(StopInputSource::Existing, message->data);
        });
    battery_subscriber_ = node_.subscribe<std_msgs::Int8>(
        battery_topic, 5,
        [this](const std_msgs::Int8::ConstPtr& message) {
          Update(StopInputSource::Battery, message->data);
        });
    operator_subscriber_ = node_.subscribe<std_msgs::Int8>(
        operator_topic, 5,
        [this](const std_msgs::Int8::ConstPtr& message) {
          Update(StopInputSource::Operator, message->data);
        });
    publisher_ = node_.advertise<std_msgs::Int8>(output_topic, 2, true);

    double publish_rate_hz = 20.0;
    private_node_.param("publish_rate_hz", publish_rate_hz, publish_rate_hz);
    publish_rate_hz = std::max(1.0, publish_rate_hz);
    timer_ = node_.createTimer(ros::Duration(1.0 / publish_rate_hz),
                               &StopArbiterNode::TimerCallback, this);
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
      private_node_.param(source.second + "_enabled", policy.enabled,
                          policy.enabled);
      private_node_.param(source.second + "_timeout_s", policy.timeout_s,
                          policy.timeout_s);
      private_node_.param(source.second + "_fail_safe_when_missing",
                          policy.fail_safe_when_missing,
                          policy.fail_safe_when_missing);
      // Preserve StopArbiterConfig's source-specific fail-safe default unless
      // the launch explicitly overrides it. In particular, silently replacing
      // Battery's FullStop default with Ignore would let a vehicle keep moving
      // after the periodic battery safety publisher dies.
      std::string stale_policy;
      if (private_node_.getParam(source.second + "_stale_policy",
                                 stale_policy)) {
        policy.stale_policy = ParsePolicy(stale_policy);
      }
    }
    return config;
  }

  void Update(StopInputSource source, int level) {
    const double now = ros::Time::now().toSec();
    if (now < last_ros_time_s_) arbiter_.reset();
    last_ros_time_s_ = now;
    arbiter_.update(source, level, now);
  }

  void TimerCallback(const ros::TimerEvent&) {
    const double now = ros::Time::now().toSec();
    if (now < last_ros_time_s_) {
      ROS_WARN("Simulation time reset detected; clearing stop arbiter ages");
      arbiter_.reset();
    }
    last_ros_time_s_ = now;
    const auto result = arbiter_.evaluate(now);
    if (!published_ || result.final_stop != last_published_level_ ||
        now - last_publish_time_s_ >= 1.0) {
      std_msgs::Int8 output;
      output.data = result.final_stop;
      publisher_.publish(output);
      published_ = true;
      last_published_level_ = result.final_stop;
      last_publish_time_s_ = now;
    }
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  StopArbiter arbiter_;
  ros::Subscriber existing_subscriber_;
  ros::Subscriber battery_subscriber_;
  ros::Subscriber operator_subscriber_;
  ros::Publisher publisher_;
  ros::Timer timer_;
  double last_ros_time_s_ = 0.0;
  double last_publish_time_s_ = -1.0;
  std::int8_t last_published_level_ = 0;
  bool published_ = false;
};

}  // namespace hexplore_energy

int main(int argc, char** argv) {
  ros::init(argc, argv, "stop_arbiter");
  hexplore_energy::StopArbiterNode node;
  ros::spin();
  return 0;
}
