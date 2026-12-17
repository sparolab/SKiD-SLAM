#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>

namespace hexplore_energy {

// Freezes the official TARE representation at its current keypose while an
// energy mission is returning/docked/charging. Registered scans are the only
// upstream trigger that appends keyposes and starts a new planning cycle in
// the audited official TARE revision. The node never mutates TARE state and
// resumes forwarding the same stream after recharge.
class TareExplorationInputGate {
 public:
  TareExplorationInputGate() : private_node_("~") {
    std::string input_topic = "registered_scan";
    std::string output_topic = "registered_scan_tare";
    std::string suspend_topic = "energy_exploration_suspended";
    private_node_.param<std::string>("input_topic", input_topic, input_topic);
    private_node_.param<std::string>("output_topic", output_topic,
                                     output_topic);
    private_node_.param<std::string>("suspend_topic", suspend_topic,
                                     suspend_topic);
    publisher_ = node_.advertise<sensor_msgs::PointCloud2>(output_topic, 2);
    scan_subscriber_ = node_.subscribe(
        input_topic, 2, &TareExplorationInputGate::ScanCallback, this,
        ros::TransportHints().tcpNoDelay());
    suspend_subscriber_ = node_.subscribe(
        suspend_topic, 2, &TareExplorationInputGate::SuspendCallback, this);
  }

 private:
  void ScanCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!suspended_) publisher_.publish(message);
  }

  void SuspendCallback(const std_msgs::Bool::ConstPtr& message) {
    if (suspended_ != message->data) {
      suspended_ = message->data;
      ROS_INFO_STREAM("TARE registered-scan planning input "
                      << (suspended_ ? "suspended; keypose/map state retained"
                                     : "resumed from retained state"));
    }
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Subscriber scan_subscriber_;
  ros::Subscriber suspend_subscriber_;
  ros::Publisher publisher_;
  bool suspended_{false};
};

}  // namespace hexplore_energy

int main(int argc, char** argv) {
  ros::init(argc, argv, "tare_exploration_input_gate");
  hexplore_energy::TareExplorationInputGate node;
  ros::spin();
  return 0;
}
