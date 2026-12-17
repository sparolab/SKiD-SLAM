// The joint controller of the tbai locomotion controller for our Gazebo: torque = feed-forward + kp * position error
// + kd * velocity error per joint, clipped at the URDF effort limit. Same law as tbai_ros_gazebo/JointController
// (MIT, github.com/lnotspotl/tbai_ros, release_v3.1.0); it differs in where its settings come from: ROS parameters of
// the controller's own namespace instead of tbai's global YAML file, so it builds against the system ROS without
// tbai_core and several robots can each have one.
//   <controller>/joints          joint names, in tbai's order
//   <controller>/command_topic   tbai_ros_msgs/JointCommandArray (default: tbai/command, relative to the robot namespace)
// The URDF is the robot's own (robot_description searched upwards from the controller's namespace).
#include <algorithm>
#include <map>
#include <string>
#include <vector>

#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>
#include <pluginlib/class_list_macros.h>
#include <realtime_tools/realtime_buffer.h>
#include <ros/ros.h>
#include <tbai_ros_msgs/JointCommandArray.h>
#include <urdf/model.h>

namespace hexplore_tbai {

class JointController : public controller_interface::Controller<hardware_interface::EffortJointInterface> {
   public:
    bool init(hardware_interface::EffortJointInterface *hw, ros::NodeHandle &n) override {
        std::vector<std::string> joint_names;
        if (!n.getParam("joints", joint_names) || joint_names.empty()) {
            ROS_FATAL_STREAM("hexplore_tbai/JointController: no joints in " << n.getNamespace() << "/joints");
            return false;
        }
        std::string description_param;
        urdf::Model urdf;
        if (!n.searchParam("robot_description", description_param) || !urdf.initParam(description_param)) {
            ROS_FATAL("hexplore_tbai/JointController: no robot_description");
            return false;
        }
        for (size_t i = 0; i < joint_names.size(); ++i) {
            const std::string &name = joint_names[i];
            try {
                handles_.push_back(hw->getHandle(name));
            } catch (const hardware_interface::HardwareInterfaceException &e) {
                ROS_FATAL_STREAM("hexplore_tbai/JointController: joint " << name << " is not in the hardware interface");
                return false;
            }
            urdf::JointConstSharedPtr joint = urdf.getJoint(name);
            if (!joint || !joint->limits) {
                ROS_FATAL_STREAM("hexplore_tbai/JointController: joint " << name << " has no limits in the URDF");
                return false;
            }
            effort_limits_.push_back(joint->limits->effort);
            index_[name] = i;
        }
        std::string topic;
        n.param<std::string>("command_topic", topic, "tbai/command");
        // relative names are resolved in the robot's namespace (the parent of the controller's)
        ros::NodeHandle robot_nh(ros::names::parentNamespace(n.getNamespace()));
        subscriber_ = robot_nh.subscribe<tbai_ros_msgs::JointCommandArray>(topic, 1, &JointController::callback, this,
                                                                             ros::TransportHints().tcpNoDelay());
        buffer_.writeFromNonRT(tbai_ros_msgs::JointCommandArray());
        ROS_INFO_STREAM("hexplore_tbai/JointController: " << joint_names.size() << " joints, commands on "
                                                          << subscriber_.getTopic());
        return true;
    }

    void update(const ros::Time & /*time*/, const ros::Duration &period) override {
        tbai_ros_msgs::JointCommandArray &commands = *buffer_.readFromRT();
        if (first_) {
            last_position_.resize(handles_.size());
            for (size_t i = 0; i < handles_.size(); ++i) last_position_[i] = handles_[i].getPosition();
            first_ = false;
        }
        const double dt = period.toSec();
        if (dt <= 0.0) return;
        for (const tbai_ros_msgs::JointCommand &c : commands.joint_commands) {
            const auto it = index_.find(c.joint_name);
            if (it == index_.end()) continue;
            const size_t i = it->second;
            const double q = handles_[i].getPosition();
            const double dq = (q - last_position_[i]) / dt;   // as upstream: velocity by difference of positions
            last_position_[i] = q;
            const double torque = c.torque_ff + c.kp * (c.desired_position - q) + c.kd * (c.desired_velocity - dq);
            handles_[i].setCommand(std::max(-effort_limits_[i], std::min(effort_limits_[i], torque)));
        }
    }

   private:
    void callback(const tbai_ros_msgs::JointCommandArrayConstPtr &msg) { buffer_.writeFromNonRT(*msg); }

    std::vector<hardware_interface::JointHandle> handles_;
    std::vector<double> effort_limits_;
    std::vector<double> last_position_;
    std::map<std::string, size_t> index_;
    realtime_tools::RealtimeBuffer<tbai_ros_msgs::JointCommandArray> buffer_;
    ros::Subscriber subscriber_;
    bool first_ = true;
};

}  // namespace hexplore_tbai

PLUGINLIB_EXPORT_CLASS(hexplore_tbai::JointController, controller_interface::ControllerBase)
