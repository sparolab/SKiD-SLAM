// The state the tbai controller reads, taken from the simulator (tbai's estimator_type "ground_truth"): base
// orientation as OCS2-style roll-pitch-yaw with continuous yaw, base position, base angular and linear velocity in
// the base frame (differences of successive poses), joint angles and velocities (differences), and the four foot
// contact flags. Same content and arithmetic as tbai_ros_gazebo/StatePublisher (MIT, github.com/lnotspotl/tbai_ros,
// release_v3.1.0; Euler helpers from OCS2, BSD-3); settings come from the plugin's SDF instead of tbai's YAML file,
// so the plugin builds against the system ROS and Gazebo without tbai_core:
//   <stateTopic>      tbai_ros_msgs/RbdState, absolute name
//   <baseName>        base link (default base)
//   <updateRate>      Hz (default 400)
//   <jointNames>      space-separated, in tbai's order
//   <contactTopics>   space-separated std_msgs/Bool topics, in tbai's foot order (LF RF LH RH)
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <tbai_ros_msgs/RbdState.h>

namespace {

// ocs2_robotic_tools/common/RotationTransforms.h
void makeEulerAnglesUnique(Eigen::Vector3d &e) {
    const double tol = 1e-9;
    const double pi = M_PI;
    if (e.y() < -pi / 2 - tol) {
        e.x() = e.x() < 0 ? e.x() + pi : e.x() - pi;
        e.y() = -(e.y() + pi);
        e.z() = e.z() < 0 ? e.z() + pi : e.z() - pi;
    } else if (-pi / 2 - tol <= e.y() && e.y() <= -pi / 2 + tol) {
        e.x() -= e.z();
        e.z() = 0;
    } else if (-pi / 2 + tol < e.y() && e.y() < pi / 2 - tol) {
        // unique already
    } else if (pi / 2 - tol <= e.y() && e.y() <= pi / 2 + tol) {
        e.x() += e.z();
        e.z() = 0;
    } else {
        e.x() = e.x() < 0 ? e.x() + pi : e.x() - pi;
        e.y() = -(e.y() - pi);
        e.z() = e.z() < 0 ? e.z() + pi : e.z() - pi;
    }
}

double moduloAngleWithReference(double x, double reference) {
    const double ub = reference + M_PI;
    const double lb = reference - M_PI;
    if (x > ub) {
        x = lb + std::fmod(x - lb, 2.0 * M_PI);
    } else if (x < lb) {
        x = ub - std::fmod(ub - x, 2.0 * M_PI);
    }
    return x;
}

Eigen::Vector3d mat2oc2rpy(const Eigen::Matrix3d &R, double last_yaw) {
    Eigen::Vector3d e = R.eulerAngles(0, 1, 2);
    makeEulerAnglesUnique(e);
    e.z() = moduloAngleWithReference(e.z(), last_yaw);
    return e;
}

std::vector<std::string> words(const std::string &text) {
    std::vector<std::string> out;
    std::istringstream in(text);
    for (std::string w; in >> w;) out.push_back(w);
    return out;
}

}  // namespace

namespace gazebo {

class HexploreTbaiState : public ModelPlugin {
   public:
    void Load(physics::ModelPtr robot, sdf::ElementPtr sdf) override {
        if (!ros::isInitialized()) {
            ROS_FATAL("hexplore_tbai state plugin: ROS is not initialized (gazebo_ros_api_plugin missing)");
            return;
        }
        robot_ = robot;
        const std::string topic = sdf->Get<std::string>("stateTopic");
        const std::string base = sdf->HasElement("baseName") ? sdf->Get<std::string>("baseName") : "base";
        period_ = 1.0 / (sdf->HasElement("updateRate") ? sdf->Get<double>("updateRate") : 400.0);
        base_ = robot->GetChildLink(base);
        if (!base_) {
            ROS_FATAL_STREAM("hexplore_tbai state plugin: no link " << base << " in model " << robot->GetName());
            return;
        }
        for (const std::string &name : words(sdf->Get<std::string>("jointNames"))) {
            joints_.push_back(robot->GetJoint(name));
            if (!joints_.back()) {
                ROS_FATAL_STREAM("hexplore_tbai state plugin: no joint " << name << " in model " << robot->GetName());
                return;
            }
        }
        ros::NodeHandle nh;
        publisher_ = nh.advertise<tbai_ros_msgs::RbdState>(topic, 2);
        const std::vector<std::string> contacts = words(sdf->Get<std::string>("contactTopics"));
        contact_flags_.assign(contacts.size(), false);
        for (size_t i = 0; i < contacts.size(); ++i) {
            contact_subscribers_.push_back(nh.subscribe<std_msgs::Bool>(
                contacts[i], 1, [this, i](const std_msgs::Bool::ConstPtr &msg) { contact_flags_[i] = msg->data; }));
        }
        last_time_ = robot->GetWorld()->SimTime();
        connection_ = event::Events::ConnectWorldUpdateBegin(std::bind(&HexploreTbaiState::OnUpdate, this));
        ROS_INFO_STREAM("hexplore_tbai state plugin: " << topic << ", " << joints_.size() << " joints, "
                                                       << contacts.size() << " contact topics, " << 1.0 / period_ << " Hz");
    }

    void OnUpdate() {
        const common::Time now = robot_->GetWorld()->SimTime();
        const double dt = (now - last_time_).Double();
        if (dt < 0.0) {   // the world was reset
            last_time_ = now;
            first_ = true;
            return;
        }
        if (dt < period_) return;

        const size_t n = joints_.size();
        tbai_ros_msgs::RbdState msg;
        msg.rbd_state.resize(12 + 2 * n);
        msg.contact_flags.resize(contact_flags_.size());

        const ignition::math::Pose3d pose = base_->WorldPose();
        const Eigen::Quaterniond q(pose.Rot().W(), pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z());
        const Eigen::Matrix3d R_world_base = q.toRotationMatrix();
        const Eigen::Matrix3d R_base_world = R_world_base.transpose();
        const Eigen::Vector3d rpy = mat2oc2rpy(R_world_base, last_yaw_);
        last_yaw_ = rpy[2];
        const Eigen::Vector3d position(pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z());
        if (first_) {
            last_R_base_world_ = R_base_world;
            last_position_ = position;
            last_angles_.resize(n);
            for (size_t i = 0; i < n; ++i) last_angles_[i] = joints_[i]->Position(0);
            first_ = false;
        }
        const Eigen::AngleAxisd aa(R_world_base * last_R_base_world_);
        const Eigen::Vector3d angular_base = R_base_world * (aa.axis() * aa.angle() / dt);
        const Eigen::Vector3d linear_base = R_base_world * ((position - last_position_) / dt);
        for (int k = 0; k < 3; ++k) {
            msg.rbd_state[k] = rpy[k];
            msg.rbd_state[3 + k] = position[k];
            msg.rbd_state[6 + k] = angular_base[k];
            msg.rbd_state[9 + k] = linear_base[k];
        }
        last_R_base_world_ = R_base_world;
        last_position_ = position;
        for (size_t i = 0; i < n; ++i) {
            const double angle = joints_[i]->Position(0);
            msg.rbd_state[12 + i] = angle;
            msg.rbd_state[12 + n + i] = (angle - last_angles_[i]) / dt;
            last_angles_[i] = angle;
        }
        msg.stamp = ros::Time::now();
        for (size_t i = 0; i < contact_flags_.size(); ++i) msg.contact_flags[i] = contact_flags_[i];
        publisher_.publish(msg);
        last_time_ = now;
    }

   private:
    physics::ModelPtr robot_;
    physics::LinkPtr base_;
    std::vector<physics::JointPtr> joints_;
    event::ConnectionPtr connection_;
    ros::Publisher publisher_;
    std::vector<ros::Subscriber> contact_subscribers_;
    std::vector<char> contact_flags_;
    std::vector<double> last_angles_;
    Eigen::Matrix3d last_R_base_world_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d last_position_ = Eigen::Vector3d::Zero();
    common::Time last_time_;
    double period_ = 0.0025;
    double last_yaw_ = 0.0;
    bool first_ = true;
};

GZ_REGISTER_MODEL_PLUGIN(HexploreTbaiState)

}  // namespace gazebo
