#pragma once

#include <array>
#include <mutex>
#include <string>

#include <gazebo_msgs/ModelStates.h>
#include <ros/node_handle.h>
#include <ros/service_client.h>
#include <ros/subscriber.h>
#include <sensor_msgs/JointState.h>

#include "hexplore_energy/runtime_state_provider.hpp"

namespace hexplore_energy {

class GazeboDynamicsStateProvider final : public RuntimeStateProvider {
 public:
  GazeboDynamicsStateProvider(ros::NodeHandle& nh, ros::NodeHandle& private_nh);

  bool ready() const override;
  RuntimeState state() const override;
  std::string reason() const override;

 private:
  void ModelStatesCallback(const gazebo_msgs::ModelStates::ConstPtr& message);
  void JointStateCallback(const sensor_msgs::JointState::ConstPtr& message);
  void UpdateReadyLocked();
  void MaybeResolveModelInertials(double now_s);
  ModelInertialSummary ResolveModelInertials(std::string* reference_link);
  bool DynamicStateValidLocked(double now_s) const;
  void ResetDynamicStateLocked();
  void ApplyInertialSummaryLocked(const ModelInertialSummary& summary,
                                  const std::string& reference_link);

  ros::Subscriber model_states_subscriber_;
  ros::Subscriber joint_states_subscriber_;
  ros::ServiceClient get_model_properties_client_;
  ros::ServiceClient get_link_properties_client_;
  ros::ServiceClient get_link_state_client_;
  mutable std::mutex mutex_;
  RuntimeState state_;
  std::string model_name_;
  std::array<std::string, 4> wheel_joint_names_;
  std::array<double, 4> wheel_direction_signs_;
  double wheel_radius_m_ = 0.16459;
  double com_z_offset_m_ = 0.0;
  double maximum_state_pair_skew_s_ = 0.5;
  double maximum_state_age_s_ = 1.0;
  double inertial_retry_period_s_ = 1.0;
  double time_reset_tolerance_s_ = 1.0e-6;
  double model_state_stamp_s_ = 0.0;
  double wheel_state_stamp_s_ = 0.0;
  double last_inertial_attempt_s_ = -1.0;
  std::string inertial_reference_link_;
  std::string resolved_inertial_reference_link_;
  std::string inertial_status_{"Gazebo inertial resolution not attempted"};
  bool use_model_inertials_ = true;
  bool require_model_inertials_ = false;
  bool inertial_resolution_in_progress_ = false;
  bool inertial_resolution_attempted_ = false;
  bool model_inertials_resolved_ = false;
  bool model_state_received_ = false;
  bool wheel_state_received_ = false;
};

}  // namespace hexplore_energy
