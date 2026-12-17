#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <sstream>
#include <iomanip>
#include <cstdlib>
#include <cstdint>

#include <geometry_msgs/Vector3Stamped.h>
#include <hexplore_aerial_control/BodyCommand.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Int8.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <trajectory_msgs/MultiDOFJointTrajectory.h>

namespace {
bool Finite(double value) { return std::isfinite(value); }
template <typename Vector> bool FiniteVector(const Vector& v) {
  return Finite(v.x) && Finite(v.y) && Finite(v.z);
}
tf2::Vector3 Vector(const geometry_msgs::Vector3& v) { return {v.x, v.y, v.z}; }
geometry_msgs::Vector3 Message(const tf2::Vector3& v) {
  geometry_msgs::Vector3 result; result.x=v.x(); result.y=v.y(); result.z=v.z(); return result;
}
tf2::Vector3 Limited(tf2::Vector3 v, double limit) {
  if (v.length() > limit) v *= limit / v.length();
  return v;
}
bool Quaternion(const geometry_msgs::Quaternion& value, tf2::Quaternion* q) {
  if (!FiniteVector(value) || !Finite(value.w)) return false;
  *q = tf2::Quaternion(value.x, value.y, value.z, value.w);
  if (q->length2() < 1e-10) return false;
  q->normalize(); return true;
}
double Yaw(const tf2::Quaternion& q) {
  double r,p,y; tf2::Matrix3x3(q).getRPY(r,p,y); return y;
}
double Wrapped(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
}

// The only state input is estimator-derived BODY odometry in robot/map.
// Gazebo world poses and spawn coordinates are deliberately absent here.
class AerialTracker {
 public:
  AerialTracker() : private_node_("~") {
    private_node_.param<std::string>("map_frame", map_frame_, "robot3/map");
    private_node_.param<std::string>("body_frame", body_frame_, "robot3/drone_body");
    private_node_.param("position_gain", kp_, 1.2);
    private_node_.param("yaw_gain", kyaw_, 1.5);
    private_node_.param("maximum_speed_mps", max_speed_, 0.6);
    private_node_.param("maximum_acceleration_mps2", max_accel_, 0.8);
    private_node_.param("maximum_yaw_rate_radps", max_yaw_rate_, 0.6);
    private_node_.param("maximum_yaw_acceleration_radps2", max_yaw_accel_, 1.0);
    private_node_.param("maximum_odometry_age_s", odom_age_, 0.6);
    private_node_.param("maximum_setpoint_age_s", command_age_, 0.3);
    private_node_.param("maximum_stop_age_s", stop_age_, 1.5);
    double frequency; private_node_.param("control_rate_hz", frequency, 50.0);
    for (double value : {frequency,kp_,kyaw_,max_speed_,max_accel_,max_yaw_rate_,max_yaw_accel_,odom_age_,command_age_,stop_age_})
      if (!Finite(value) || value <= 0) throw std::invalid_argument("tracker limits must be finite and positive");
    command_pub_ = node_.advertise<hexplore_aerial_control::BodyCommand>("aerial/body_command", 1);
    status_pub_ = node_.advertise<std_msgs::String>("aerial/tracker_status", 1, true);
    timing_pub_ = node_.advertise<std_msgs::String>("aerial/tracker_timing", 10);
    error_pub_ = node_.advertise<geometry_msgs::Vector3Stamped>("aerial/tracking_error", 1);
    odom_sub_ = node_.subscribe("aerial/body_odometry", 2, &AerialTracker::Odometry, this);
    setpoint_sub_ = node_.subscribe("aerial/setpoint", 2, &AerialTracker::Setpoint, this);
    stop_sub_ = node_.subscribe("final_stop", 2, &AerialTracker::Stop, this);
    event_sub_ = node_.subscribe("aerial/events", 10, &AerialTracker::FlightEvent, this);
    timer_ = node_.createTimer(ros::Duration(1.0/frequency), &AerialTracker::Tick, this);
  }

 private:
  bool Fresh(const ros::Time& stamp, double limit) const {
    const double age = (ros::Time::now()-stamp).toSec();
    return !stamp.isZero() && age >= -0.05 && age <= limit;
  }
  void Status(const std::string& mode) {
    if (mode == mode_) return;
    mode_ = mode; std_msgs::String msg; msg.data=mode; status_pub_.publish(msg);
    ROS_INFO_STREAM("[AerialTracker] " << mode);
  }
  void Odometry(const nav_msgs::Odometry::ConstPtr& msg) {
    tf2::Quaternion q;
    if (msg->header.frame_id != map_frame_ || !Fresh(msg->header.stamp, odom_age_) ||
        !FiniteVector(msg->pose.pose.position) || !Quaternion(msg->pose.pose.orientation, &q)) {
      ROS_WARN_THROTTLE(2, "[AerialTracker] rejecting invalid/stale/wrong-frame body odometry"); return;
    }
    if (has_odom_ && msg->header.stamp <= odom_stamp_) return;
    position_ = {msg->pose.pose.position.x,msg->pose.pose.position.y,msg->pose.pose.position.z};
    orientation_ = q; odom_stamp_ = msg->header.stamp; has_odom_=true;
  }
  void Setpoint(const trajectory_msgs::MultiDOFJointTrajectory::ConstPtr& msg) {
    if (msg->header.frame_id != map_frame_ || !Fresh(msg->header.stamp, command_age_) || msg->points.size()!=1) {
      ROS_WARN_THROTTLE(2, "[AerialTracker] rejecting stale/wrong-frame/non-sampled setpoint"); return;
    }
    const auto& p = msg->points.front(); tf2::Quaternion q;
    if (p.transforms.size()!=1 || p.velocities.size()!=1 || p.accelerations.size()!=1 ||
        !FiniteVector(p.transforms[0].translation) || !Quaternion(p.transforms[0].rotation, &q) ||
        !FiniteVector(p.velocities[0].linear) || !FiniteVector(p.accelerations[0].linear) ||
        !FiniteVector(p.velocities[0].angular) || !FiniteVector(p.accelerations[0].angular) ||
        p.time_from_start.toSec() < 0 || p.time_from_start.toSec() > 0.05) {
      ROS_WARN_THROTTLE(2, "[AerialTracker] invalid sampled position/velocity/acceleration/yaw setpoint"); return;
    }
    goal_=Vector(p.transforms[0].translation); velocity_=Vector(p.velocities[0].linear);
    acceleration_=Vector(p.accelerations[0].linear); goal_yaw_=Yaw(q);
    yaw_rate_=p.velocities[0].angular.z; yaw_accel_=p.accelerations[0].angular.z;
    setpoint_stamp_=msg->header.stamp; has_setpoint_=true; fallback_hold_=false;
    if (trace_pending_ && setpoint_stamp_ >= trace_started_) {
      trace_setpoint_stamp_=setpoint_stamp_;
      trace_setpoint_received_=ros::Time::now();
      trace_setpoint_wall_=ros::WallTime::now();
      trace_sample_ready_=true;
    }
  }
  void FlightEvent(const std_msgs::String::ConstPtr& msg) {
    if (msg->data.find("\"event\":\"trajectory_activated\"")==std::string::npos) return;
    const auto id_at=msg->data.find("\"goal_id\":");
    const auto stamp_at=msg->data.find("\"stamp\":");
    if (id_at==std::string::npos || stamp_at==std::string::npos) return;
    const char* id_start=msg->data.c_str()+id_at+10;
    const char* stamp_start=msg->data.c_str()+stamp_at+8;
    char* end=nullptr;
    const auto id=std::strtoull(id_start,&end,10);
    if (end==id_start || !id) return;
    const double stamp=std::strtod(stamp_start,&end);
    if (end==stamp_start || !Finite(stamp) || stamp<=0) return;
    trace_goal_=id; trace_started_.fromSec(stamp);
    trace_pending_=true; trace_sample_ready_=false;
  }
  void Stop(const std_msgs::Int8::ConstPtr& msg) {
    stop_level_=msg->data; stop_stamp_=ros::Time::now();
  }
  void Tick(const ros::TimerEvent& event) {
    if (!has_odom_ || !Fresh(odom_stamp_, odom_age_)) {
      // Stop command publication: the actuator keeps a force-controlled hover.
      // Never extrapolate a lost estimator into a flight command.
      has_setpoint_=false; fallback_hold_=false; stop_hold_=false; last_velocity_.setZero();
      Status("ODOMETRY_STALE_ACTUATOR_HOLD"); return;
    }
    const bool stopped=stop_level_!=0 || !Fresh(stop_stamp_,stop_age_);
    if (stopped) {
      if (!stop_hold_) { stop_position_=position_; stop_yaw_=Yaw(orientation_); stop_hold_=true; }
      goal_=stop_position_; goal_yaw_=stop_yaw_; velocity_.setZero(); acceleration_.setZero();
      yaw_rate_=yaw_accel_=0; Status("FINAL_STOP_ESTIMATOR_HOLD");
    } else if (!has_setpoint_ || !Fresh(setpoint_stamp_, command_age_)) {
      stop_hold_=false;
      if (!fallback_hold_) { goal_=position_; goal_yaw_=Yaw(orientation_); fallback_hold_=true; }
      velocity_.setZero(); acceleration_.setZero(); yaw_rate_=yaw_accel_=0;
      Status("SETPOINT_STALE_ESTIMATOR_HOLD");
    } else { stop_hold_=false; Status("TRACKING"); }
    const auto error=goal_-position_;
    auto desired_velocity=Limited(velocity_+error*kp_, max_speed_);
    const double dt=std::clamp((event.current_real-event.last_real).toSec(),0.001,0.1);
    desired_velocity=last_velocity_+Limited(desired_velocity-last_velocity_, max_accel_*dt);
    last_velocity_=desired_velocity;
    const tf2::Matrix3x3 body_from_map = tf2::Matrix3x3(orientation_).transpose();
    hexplore_aerial_control::BodyCommand command;
    command.header.stamp=ros::Time::now(); command.header.frame_id=body_frame_;
    command.velocity=Message(body_from_map*desired_velocity);
    command.acceleration=Message(body_from_map*Limited(acceleration_,max_accel_));
    command.yaw_rate=std::clamp(yaw_rate_+kyaw_*Wrapped(goal_yaw_-Yaw(orientation_)), -max_yaw_rate_,max_yaw_rate_);
    command.yaw_acceleration=std::clamp(yaw_accel_,-max_yaw_accel_,max_yaw_accel_);
    command_pub_.publish(command);
    if (trace_pending_ && trace_sample_ready_ && !stopped && mode_=="TRACKING") {
      std_msgs::String timing; std::ostringstream s;
      s<<std::setprecision(17)<<"{\"goal_id\":"<<trace_goal_
       <<",\"setpoint_stamp\":"<<trace_setpoint_stamp_.toSec()
       <<",\"setpoint_received_stamp\":"<<trace_setpoint_received_.toSec()
       <<",\"setpoint_received_wall\":"<<trace_setpoint_wall_.toSec()
       <<",\"command_stamp\":"<<command.header.stamp.toSec()
       <<",\"command_wall\":"<<ros::WallTime::now().toSec()<<"}";
      timing.data=s.str(); timing_pub_.publish(timing);
      ROS_INFO_STREAM("AerialTracker timing "<<timing.data);
      trace_pending_=false; trace_sample_ready_=false;
    }
    geometry_msgs::Vector3Stamped error_msg; error_msg.header.stamp=command.header.stamp;
    error_msg.header.frame_id=map_frame_; error_msg.vector=Message(error); error_pub_.publish(error_msg);
  }
  ros::NodeHandle node_,private_node_; ros::Subscriber odom_sub_,setpoint_sub_,stop_sub_,event_sub_;
  ros::Publisher command_pub_,status_pub_,error_pub_,timing_pub_; ros::Timer timer_;
  std::string map_frame_,body_frame_,mode_;
  double kp_,kyaw_,max_speed_,max_accel_,max_yaw_rate_,max_yaw_accel_,odom_age_,command_age_,stop_age_;
  bool has_odom_=false,has_setpoint_=false,fallback_hold_=false;
  ros::Time odom_stamp_,setpoint_stamp_,stop_stamp_; int stop_level_=2; bool stop_hold_=false;
  uint64_t trace_goal_=0;
  bool trace_pending_=false,trace_sample_ready_=false;
  ros::Time trace_started_,trace_setpoint_stamp_,trace_setpoint_received_;
  ros::WallTime trace_setpoint_wall_;
  tf2::Vector3 position_{0,0,0},goal_{0,0,0},velocity_{0,0,0},acceleration_{0,0,0},last_velocity_{0,0,0};
  tf2::Quaternion orientation_{0,0,0,1}; double goal_yaw_=0,yaw_rate_=0,yaw_accel_=0;
  tf2::Vector3 stop_position_{0,0,0}; double stop_yaw_=0;
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"aerial_trajectory_tracker");
  try { AerialTracker tracker; ros::spin(); }
  catch (const std::exception& error) { ROS_FATAL_STREAM(error.what()); return 1; }
  return 0;
}
