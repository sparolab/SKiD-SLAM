#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Vector3.hh>
#include <hexplore_aerial_control/BodyCommand.h>
#include <hexplore_aerial_control/attitude_control.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/String.h>

namespace gazebo {
namespace {
using Vector = ignition::math::Vector3d;
Vector Limit(Vector value, double maximum) {
  if (value.Length() > maximum) value *= maximum/value.Length();
  return value;
}
bool Finite(const geometry_msgs::Vector3& v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
double Angle(double value) { return std::atan2(std::sin(value),std::cos(value)); }
}

// Deliberately a simple fully-actuated simulator, not a rotor/aerodynamic model.
// Force and torque are applied through physics (no pose/velocity teleportation).
// World state is internal actuator feedback only; no state/ground/map publisher.
class AerialActuator : public ModelPlugin {
 public:
  ~AerialActuator() override {
    update_.reset(); command_sub_.shutdown(); queue_.disable();
    if (node_) node_->shutdown();
  }
  void Reset() override {
    have_command_=was_active_=false; published_initial_=false;
    if (body_) { hold_position_=body_->WorldPose().Pos(); hold_yaw_=body_->WorldPose().Rot().Yaw(); }
  }
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_=std::move(model); world_=model_->GetWorld();
    if (!ros::isInitialized()) { gzerr << "hexplore_aerial_actuator needs gazebo_ros\n"; return; }
    const auto ns=sdf->Get<std::string>("robotNamespace");
    body_=model_->GetLink(sdf->Get<std::string>("bodyLink"));
    if (!body_) { gzerr << "hexplore_aerial_actuator missing body link\n"; return; }
    body_frame_=sdf->HasElement("bodyFrame") ? sdf->Get<std::string>("bodyFrame") : model_->GetName()+"/drone_body";
    if (sdf->HasElement("maximumSpeed")) max_speed_=sdf->Get<double>("maximumSpeed");
    if (sdf->HasElement("maximumAcceleration")) max_accel_=sdf->Get<double>("maximumAcceleration");
    if (sdf->HasElement("commandTimeout")) timeout_=sdf->Get<double>("commandTimeout");
    for (const auto& link : model_->GetLinks()) mass_+=link->GetInertial()->Mass();
    if (!(mass_>0 && max_speed_>0 && max_accel_>0 && timeout_>0)) {
      gzerr << "hexplore_aerial_actuator invalid mass/limits\n"; return;
    }
    node_=std::make_unique<ros::NodeHandle>(ns); node_->setCallbackQueue(&queue_);
    command_sub_=node_->subscribe("aerial/body_command",1,&AerialActuator::Command,this);
    status_pub_=node_->advertise<std_msgs::String>("aerial/actuator_status",1,true);
    hold_position_=body_->WorldPose().Pos(); hold_yaw_=body_->WorldPose().Rot().Yaw();
    update_=event::Events::ConnectWorldUpdateBegin(std::bind(&AerialActuator::Update,this));
    ROS_INFO_STREAM("[AerialActuator] " << model_->GetName() << " mass=" << mass_ << "kg; 3D force servo, initial hover; no planner GT output");
  }
 private:
  void Command(const hexplore_aerial_control::BodyCommand::ConstPtr& message) {
    const double age=(ros::Time::now()-message->header.stamp).toSec();
    if (message->header.frame_id!=body_frame_ || message->header.stamp.isZero() ||
        age < -0.05 || age > timeout_ || !Finite(message->velocity) || !Finite(message->acceleration) ||
        !std::isfinite(message->yaw_rate) || !std::isfinite(message->yaw_acceleration)) {
      ROS_WARN_THROTTLE(2,"[AerialActuator] invalid/stale/wrong-frame command rejected"); return;
    }
    command_=*message; command_time_=world_->SimTime().Double(); have_command_=true;
  }
  void Update() {
    queue_.callAvailable(ros::WallDuration(0));
    const auto pose=body_->WorldPose(); const auto rotation=pose.Rot();
    const double now=world_->SimTime().Double();
    const bool active=have_command_ && now>=command_time_ && now-command_time_<=timeout_;
    if (!active && was_active_) { hold_position_=pose.Pos(); hold_yaw_=rotation.Yaw(); }
    if (active!=was_active_ || !published_initial_) {
      std_msgs::String status; status.data=active ? "TRACKING_BODY_COMMAND" : "FORCE_CONTROLLED_HOVER";
      status_pub_.publish(status); published_initial_=true;
    }
    was_active_=active;
    Vector velocity, acceleration; double yaw_rate=0,yaw_accel=0;
    if (active) {
      velocity=rotation.RotateVector({command_.velocity.x,command_.velocity.y,command_.velocity.z});
      acceleration=rotation.RotateVector({command_.acceleration.x,command_.acceleration.y,command_.acceleration.z});
      yaw_rate=std::clamp(command_.yaw_rate,-0.6,0.6);
      yaw_accel=std::clamp(command_.yaw_acceleration,-1.0,1.0);
    } else {
      velocity=(hold_position_-pose.Pos())*1.2;
      yaw_rate=std::clamp(1.5*Angle(hold_yaw_-rotation.Yaw()),-0.6,0.6);
    }
    velocity=Limit(velocity,max_speed_);
    acceleration=Limit(acceleration+(velocity-body_->WorldLinearVel())*4.0,max_accel_);
    // Gravity compensation runs on every physics tick including stale-command HOLD.
    body_->AddForce(mass_*(acceleration-world_->Gravity()));
    const auto omega=body_->WorldAngularVel();
    Vector torque=hexplore_aerial_control::levelTorque(rotation,omega,body_->WorldInertiaMatrix(),
                                                  yaw_rate,yaw_accel);
    torque=Limit(torque,2.0); body_->AddTorque(torque);
  }
  physics::ModelPtr model_; physics::WorldPtr world_; physics::LinkPtr body_;
  event::ConnectionPtr update_; std::unique_ptr<ros::NodeHandle> node_; ros::CallbackQueue queue_;
  ros::Subscriber command_sub_; ros::Publisher status_pub_;
  hexplore_aerial_control::BodyCommand command_; std::string body_frame_;
  double mass_=0,max_speed_=0.6,max_accel_=0.8,timeout_=0.3,command_time_=0,hold_yaw_=0;
  Vector hold_position_; bool have_command_=false,was_active_=false,published_initial_=false;
};
GZ_REGISTER_MODEL_PLUGIN(AerialActuator)
}
