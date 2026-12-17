#include "hexplore_energy/gazebo_dynamics_state_provider.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

#include <gazebo_msgs/GetLinkProperties.h>
#include <gazebo_msgs/GetLinkState.h>
#include <gazebo_msgs/GetModelProperties.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace hexplore_energy {
namespace {

bool Finite(double value) { return std::isfinite(value); }

std::array<double, 3> PositionArray(const geometry_msgs::Point& position) {
  return {{position.x, position.y, position.z}};
}

std::array<double, 4> QuaternionArray(
    const geometry_msgs::Quaternion& orientation) {
  return {{orientation.x, orientation.y, orientation.z, orientation.w}};
}

std::string ScopedLinkName(const std::string& model_name,
                           const std::string& link_name) {
  if (link_name.empty() || link_name.find("::") != std::string::npos) {
    return link_name;
  }
  return model_name + "::" + link_name;
}

}  // namespace

GazeboDynamicsStateProvider::GazeboDynamicsStateProvider(
    ros::NodeHandle& nh, ros::NodeHandle& private_nh) {
  private_nh.param<std::string>("model_name", model_name_, "scout");
  private_nh.param("wheel_radius_m", wheel_radius_m_, wheel_radius_m_);
  private_nh.param("com_z_offset_m", com_z_offset_m_, com_z_offset_m_);
  private_nh.param("maximum_state_pair_skew_s", maximum_state_pair_skew_s_,
                   maximum_state_pair_skew_s_);
  private_nh.param("maximum_state_age_s", maximum_state_age_s_,
                   maximum_state_age_s_);
  private_nh.param("time_reset_tolerance_s", time_reset_tolerance_s_,
                   time_reset_tolerance_s_);
  private_nh.param("use_gazebo_model_inertials", use_model_inertials_,
                   use_model_inertials_);
  private_nh.param("require_gazebo_model_inertials", require_model_inertials_,
                   require_model_inertials_);
  private_nh.param("inertial_retry_period_s", inertial_retry_period_s_,
                   inertial_retry_period_s_);
  private_nh.param<std::string>("inertial_reference_link",
                                inertial_reference_link_, "");
  if (require_model_inertials_) use_model_inertials_ = true;
  maximum_state_pair_skew_s_ = std::max(0.0, maximum_state_pair_skew_s_);
  maximum_state_age_s_ = std::max(0.0, maximum_state_age_s_);
  inertial_retry_period_s_ = std::max(0.05, inertial_retry_period_s_);
  time_reset_tolerance_s_ = std::max(0.0, time_reset_tolerance_s_);

  wheel_joint_names_ = {{"front_right_wheel", "front_left_wheel",
                         "rear_left_wheel", "rear_right_wheel"}};
  wheel_direction_signs_ = {{1.0, -1.0, -1.0, 1.0}};
  for (std::size_t index = 0; index < wheel_joint_names_.size(); ++index) {
    private_nh.param<std::string>(
        "wheel_joint_" + std::to_string(index), wheel_joint_names_[index],
        wheel_joint_names_[index]);
    private_nh.param("wheel_direction_sign_" + std::to_string(index),
                     wheel_direction_signs_[index],
                     wheel_direction_signs_[index]);
  }

  std::string model_states_topic = "/gazebo/model_states";
  std::string joint_states_topic = "joint_states";
  std::string get_model_properties_service = "/gazebo/get_model_properties";
  std::string get_link_properties_service = "/gazebo/get_link_properties";
  std::string get_link_state_service = "/gazebo/get_link_state";
  private_nh.param<std::string>("model_states_topic", model_states_topic,
                                model_states_topic);
  private_nh.param<std::string>("joint_states_topic", joint_states_topic,
                                joint_states_topic);
  private_nh.param<std::string>("get_model_properties_service",
                                get_model_properties_service,
                                get_model_properties_service);
  private_nh.param<std::string>("get_link_properties_service",
                                get_link_properties_service,
                                get_link_properties_service);
  private_nh.param<std::string>("get_link_state_service",
                                get_link_state_service,
                                get_link_state_service);
  get_model_properties_client_ = nh.serviceClient<gazebo_msgs::GetModelProperties>(
      get_model_properties_service, false);
  get_link_properties_client_ = nh.serviceClient<gazebo_msgs::GetLinkProperties>(
      get_link_properties_service, false);
  get_link_state_client_ =
      nh.serviceClient<gazebo_msgs::GetLinkState>(get_link_state_service,
                                                  false);
  model_states_subscriber_ = nh.subscribe(
      model_states_topic, 2,
      &GazeboDynamicsStateProvider::ModelStatesCallback, this);
  joint_states_subscriber_ = nh.subscribe(
      joint_states_topic, 5,
      &GazeboDynamicsStateProvider::JointStateCallback, this);
}

bool GazeboDynamicsStateProvider::ready() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return DynamicStateValidLocked(ros::Time::now().toSec());
}

RuntimeState GazeboDynamicsStateProvider::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  RuntimeState result = state_;
  result.valid = DynamicStateValidLocked(ros::Time::now().toSec());
  return result;
}

std::string GazeboDynamicsStateProvider::reason() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!model_state_received_) {
    return "waiting for finite Gazebo model pose and twist for '" +
           model_name_ + "'";
  }
  if (!wheel_state_received_) {
    return "waiting for all four finite wheel velocities in joint_states";
  }
  const double now_s = ros::Time::now().toSec();
  if (!Finite(now_s) || now_s + time_reset_tolerance_s_ < model_state_stamp_s_ ||
      now_s + time_reset_tolerance_s_ < wheel_state_stamp_s_) {
    return "Gazebo state timestamps are invalid after a simulation-time reset";
  }
  if (maximum_state_age_s_ > 0.0 &&
      (now_s - model_state_stamp_s_ > maximum_state_age_s_ ||
       now_s - wheel_state_stamp_s_ > maximum_state_age_s_)) {
    return "Gazebo model or wheel state is stale";
  }
  if (std::abs(model_state_stamp_s_ - wheel_state_stamp_s_) >
      maximum_state_pair_skew_s_) {
    return "Gazebo model and wheel states are too far apart in time";
  }
  if (use_model_inertials_ && !model_inertials_resolved_) {
    if (require_model_inertials_) {
      return "waiting for required Gazebo model inertials: " + inertial_status_;
    }
    return "Gazebo dynamic state is valid; using configured inertial fallback (" +
           inertial_status_ + ")";
  }
  if (model_inertials_resolved_) {
    return "Gazebo model/wheel state and aggregated inertials are valid in '" +
           resolved_inertial_reference_link_ + "'";
  }
  return "Gazebo model state and all four physical wheel velocities are valid; "
         "Gazebo inertial lookup is disabled";
}

void GazeboDynamicsStateProvider::MaybeResolveModelInertials(double now_s) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!use_model_inertials_ || model_inertials_resolved_ ||
        inertial_resolution_in_progress_ || !Finite(now_s)) {
      return;
    }
    if (last_inertial_attempt_s_ >= 0.0 &&
        now_s + time_reset_tolerance_s_ < last_inertial_attempt_s_) {
      last_inertial_attempt_s_ = -1.0;
    }
    if (last_inertial_attempt_s_ >= 0.0 &&
        now_s - last_inertial_attempt_s_ < inertial_retry_period_s_) {
      return;
    }
    last_inertial_attempt_s_ = now_s;
    inertial_resolution_in_progress_ = true;
    inertial_resolution_attempted_ = true;
  }

  std::string reference_link;
  const ModelInertialSummary summary = ResolveModelInertials(&reference_link);
  std::lock_guard<std::mutex> lock(mutex_);
  inertial_resolution_in_progress_ = false;
  inertial_status_ = summary.status;
  if (summary.valid) ApplyInertialSummaryLocked(summary, reference_link);
  UpdateReadyLocked();
}

ModelInertialSummary GazeboDynamicsStateProvider::ResolveModelInertials(
    std::string* reference_link) {
  ModelInertialSummary failure;
  gazebo_msgs::GetModelProperties model_service;
  model_service.request.model_name = model_name_;
  if (!get_model_properties_client_.call(model_service)) {
    failure.status = "get_model_properties service call failed";
    return failure;
  }
  if (!model_service.response.success) {
    failure.status = "get_model_properties rejected model '" + model_name_ +
                     "': " + model_service.response.status_message;
    return failure;
  }
  if (model_service.response.body_names.empty()) {
    failure.status = "Gazebo model has no body links";
    return failure;
  }

  // Gazebo Classic 11's gazebo_ros_api_plugin commonly returns unscoped
  // body_names and leaves canonical_body_name empty.  Normalize every body
  // before comparing it with the configured reference or passing it to the
  // link services; otherwise a valid model such as robot1 can never satisfy
  // require_gazebo_model_inertials=true.
  std::vector<std::string> body_names;
  body_names.reserve(model_service.response.body_names.size());
  for (const std::string& body_name : model_service.response.body_names) {
    const std::string scoped_name = ScopedLinkName(model_name_, body_name);
    if (scoped_name.empty()) {
      failure.status = "Gazebo reported an empty body link name";
      return failure;
    }
    body_names.push_back(scoped_name);
  }

  const std::string resolved_reference =
      inertial_reference_link_.empty()
          ? ScopedLinkName(model_name_,
                           model_service.response.canonical_body_name)
          : ScopedLinkName(model_name_, inertial_reference_link_);
  if (resolved_reference.empty()) {
    failure.status =
        "Gazebo did not report a canonical body link and no "
        "inertial_reference_link was configured";
    return failure;
  }
  if (std::find(body_names.begin(), body_names.end(), resolved_reference) ==
      body_names.end()) {
    failure.status = "inertial reference link is not a body of model: " +
                     resolved_reference;
    return failure;
  }

  std::vector<LinkInertialData> links;
  links.reserve(body_names.size());
  for (const std::string& body_name : body_names) {
    gazebo_msgs::GetLinkProperties properties_service;
    properties_service.request.link_name = body_name;
    if (!get_link_properties_client_.call(properties_service)) {
      failure.status = "get_link_properties service call failed for '" +
                       body_name + "'";
      return failure;
    }
    if (!properties_service.response.success) {
      failure.status = "get_link_properties rejected '" + body_name +
                       "': " + properties_service.response.status_message;
      return failure;
    }

    gazebo_msgs::GetLinkState state_service;
    state_service.request.link_name = body_name;
    state_service.request.reference_frame = resolved_reference;
    const bool state_call_ok = get_link_state_client_.call(state_service) &&
                               state_service.response.success;
    geometry_msgs::Pose link_pose;
    link_pose.orientation.w = 1.0;
    if (state_call_ok) {
      link_pose = state_service.response.link_state.pose;
    } else if (body_name != resolved_reference) {
      failure.status = "get_link_state failed for '" + body_name +
                       "' in reference '" + resolved_reference + "'";
      return failure;
    }

    LinkInertialData link;
    link.link_name = body_name;
    link.mass_kg = properties_service.response.mass;
    link.link_position_in_reference_m = PositionArray(link_pose.position);
    link.link_orientation_in_reference_xyzw =
        QuaternionArray(link_pose.orientation);
    link.com_position_in_link_m =
        PositionArray(properties_service.response.com.position);
    link.inertia_orientation_in_link_xyzw =
        QuaternionArray(properties_service.response.com.orientation);
    link.inertia_kg_m2 = {{properties_service.response.ixx,
                           properties_service.response.ixy,
                           properties_service.response.ixz,
                           properties_service.response.iyy,
                           properties_service.response.iyz,
                           properties_service.response.izz}};
    links.push_back(link);
  }

  ModelInertialSummary summary = AggregateModelInertials(links);
  if (summary.valid) {
    summary.status = "resolved " + std::to_string(summary.link_count) +
                     " Gazebo body links in '" + resolved_reference + "'";
    if (reference_link != nullptr) *reference_link = resolved_reference;
  }
  return summary;
}

void GazeboDynamicsStateProvider::ApplyInertialSummaryLocked(
    const ModelInertialSummary& summary, const std::string& reference_link) {
  state_.mass_kg = summary.total_mass_kg;
  state_.yaw_inertia_kg_m2 = summary.yaw_inertia_kg_m2;
  state_.com_offset_x_m = summary.com_offset_in_reference_m[0];
  state_.com_offset_y_m = summary.com_offset_in_reference_m[1];
  state_.com_offset_z_m = summary.com_offset_in_reference_m[2];
  state_.model_inertials_valid = summary.valid;
  model_inertials_resolved_ = summary.valid;
  resolved_inertial_reference_link_ = reference_link;
}

void GazeboDynamicsStateProvider::ModelStatesCallback(
    const gazebo_msgs::ModelStates::ConstPtr& message) {
  const auto iterator =
      std::find(message->name.begin(), message->name.end(), model_name_);
  if (iterator == message->name.end()) return;
  const std::size_t index =
      static_cast<std::size_t>(std::distance(message->name.begin(), iterator));
  if (index >= message->pose.size() || index >= message->twist.size()) return;

  const auto& pose = message->pose[index];
  const auto& twist = message->twist[index];
  const bool finite =
      Finite(pose.position.x) && Finite(pose.position.y) &&
      Finite(pose.position.z) && Finite(pose.orientation.x) &&
      Finite(pose.orientation.y) && Finite(pose.orientation.z) &&
      Finite(pose.orientation.w) && Finite(twist.linear.x) &&
      Finite(twist.linear.y) && Finite(twist.linear.z) &&
      Finite(twist.angular.x) && Finite(twist.angular.y) &&
      Finite(twist.angular.z);
  if (!finite) return;

  tf2::Quaternion orientation(pose.orientation.x, pose.orientation.y,
                              pose.orientation.z, pose.orientation.w);
  if (orientation.length2() < 1e-12) return;
  orientation.normalize();
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
  const double cosine = std::cos(yaw);
  const double sine = std::sin(yaw);
  const double now_s = ros::Time::now().toSec();
  if (!Finite(now_s)) return;

  MaybeResolveModelInertials(now_s);

  std::lock_guard<std::mutex> lock(mutex_);
  if ((model_state_received_ &&
       now_s + time_reset_tolerance_s_ < model_state_stamp_s_) ||
      (wheel_state_received_ &&
       now_s + time_reset_tolerance_s_ < wheel_state_stamp_s_)) {
    ResetDynamicStateLocked();
  }

  const double offset_x =
      state_.model_inertials_valid ? state_.com_offset_x_m : 0.0;
  const double offset_y =
      state_.model_inertials_valid ? state_.com_offset_y_m : 0.0;
  const double offset_z =
      state_.model_inertials_valid ? state_.com_offset_z_m : com_z_offset_m_;
  const tf2::Vector3 reference_to_com_world =
      tf2::quatRotate(orientation, tf2::Vector3(offset_x, offset_y, offset_z));
  const tf2::Vector3 angular_world(twist.angular.x, twist.angular.y,
                                   twist.angular.z);
  const tf2::Vector3 origin_velocity_world(twist.linear.x, twist.linear.y,
                                           twist.linear.z);
  const tf2::Vector3 com_velocity_world =
      origin_velocity_world + angular_world.cross(reference_to_com_world);

  model_state_stamp_s_ = now_s;
  state_.stamp_s = model_state_stamp_s_;
  state_.body_linear_x_mps =
      cosine * com_velocity_world.x() + sine * com_velocity_world.y();
  state_.body_linear_y_mps =
      -sine * com_velocity_world.x() + cosine * com_velocity_world.y();
  state_.body_linear_z_mps = com_velocity_world.z();
  state_.yaw_rate_radps = twist.angular.z;
  state_.com_world_z_m = pose.position.z + reference_to_com_world.z();
  model_state_received_ = true;
  UpdateReadyLocked();
}

void GazeboDynamicsStateProvider::JointStateCallback(
    const sensor_msgs::JointState::ConstPtr& message) {
  if (message->name.empty() || message->velocity.empty()) return;
  std::unordered_map<std::string, std::size_t> indices;
  for (std::size_t index = 0; index < message->name.size(); ++index) {
    indices.emplace(message->name[index], index);
  }

  std::array<double, 4> angular_velocity{};
  std::array<double, 4> effort{};
  bool effort_valid = true;
  for (std::size_t wheel = 0; wheel < wheel_joint_names_.size(); ++wheel) {
    const auto found = indices.find(wheel_joint_names_[wheel]);
    if (found == indices.end() || found->second >= message->velocity.size() ||
        !Finite(message->velocity[found->second])) {
      return;
    }
    angular_velocity[wheel] =
        wheel_direction_signs_[wheel] * message->velocity[found->second];
    if (found->second >= message->effort.size() ||
        !Finite(message->effort[found->second])) {
      effort_valid = false;
    } else {
      effort[wheel] =
          wheel_direction_signs_[wheel] * message->effort[found->second];
    }
  }

  const double now_s = ros::Time::now().toSec();
  if (!Finite(now_s)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  if ((model_state_received_ &&
       now_s + time_reset_tolerance_s_ < model_state_stamp_s_) ||
      (wheel_state_received_ &&
       now_s + time_reset_tolerance_s_ < wheel_state_stamp_s_)) {
    ResetDynamicStateLocked();
  }
  state_.wheel_angular_velocity_radps = angular_velocity;
  state_.wheel_effort_nm = effort;
  state_.wheel_effort_valid = effort_valid;
  const double left =
      0.5 * (angular_velocity[1] + angular_velocity[2]) * wheel_radius_m_;
  const double right =
      0.5 * (angular_velocity[0] + angular_velocity[3]) * wheel_radius_m_;
  state_.left_tread_speed_mps = left;
  state_.right_tread_speed_mps = right;
  wheel_state_stamp_s_ = now_s;
  wheel_state_received_ = true;
  UpdateReadyLocked();
}

bool GazeboDynamicsStateProvider::DynamicStateValidLocked(double now_s) const {
  if (!model_state_received_ || !wheel_state_received_ ||
      !Finite(state_.stamp_s) || !Finite(state_.left_tread_speed_mps) ||
      !Finite(state_.right_tread_speed_mps) ||
      !Finite(model_state_stamp_s_) || !Finite(wheel_state_stamp_s_) ||
      !Finite(now_s)) {
    return false;
  }
  if (now_s + time_reset_tolerance_s_ < model_state_stamp_s_ ||
      now_s + time_reset_tolerance_s_ < wheel_state_stamp_s_) {
    return false;
  }
  if (maximum_state_age_s_ > 0.0 &&
      (now_s - model_state_stamp_s_ > maximum_state_age_s_ ||
       now_s - wheel_state_stamp_s_ > maximum_state_age_s_)) {
    return false;
  }
  if (std::abs(model_state_stamp_s_ - wheel_state_stamp_s_) >
      maximum_state_pair_skew_s_) {
    return false;
  }
  if (require_model_inertials_ && !model_inertials_resolved_) return false;
  return true;
}

void GazeboDynamicsStateProvider::ResetDynamicStateLocked() {
  model_state_received_ = false;
  wheel_state_received_ = false;
  model_state_stamp_s_ = 0.0;
  wheel_state_stamp_s_ = 0.0;
  state_.stamp_s = 0.0;
  state_.body_linear_x_mps = 0.0;
  state_.body_linear_y_mps = 0.0;
  state_.body_linear_z_mps = 0.0;
  state_.yaw_rate_radps = 0.0;
  state_.left_tread_speed_mps = 0.0;
  state_.right_tread_speed_mps = 0.0;
  state_.wheel_angular_velocity_radps = {{0.0, 0.0, 0.0, 0.0}};
  state_.wheel_effort_nm = {{0.0, 0.0, 0.0, 0.0}};
  state_.wheel_effort_valid = false;
  state_.valid = false;
}

void GazeboDynamicsStateProvider::UpdateReadyLocked() {
  state_.valid = DynamicStateValidLocked(ros::Time::now().toSec());
}

}  // namespace hexplore_energy
