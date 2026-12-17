#pragma once

#include <mutex>
#include <string>

#include <nav_msgs/Odometry.h>
#include <ros/node_handle.h>
#include <ros/subscriber.h>

#include "hexplore_energy/runtime_state_provider.hpp"

namespace hexplore_energy {

class AedeKinematicStateProvider final : public RuntimeStateProvider {
 public:
  AedeKinematicStateProvider(ros::NodeHandle& nh, ros::NodeHandle& private_nh);

  bool ready() const override;
  RuntimeState state() const override;
  std::string reason() const override;

 private:
  void OdometryCallback(const nav_msgs::Odometry::ConstPtr& message);
  bool StateFreshLocked(double now_s) const;

  ros::Subscriber odometry_subscriber_;
  mutable std::mutex mutex_;
  RuntimeState state_;
  std::string expected_navigation_frame_{"map"};
  double effective_icr_half_width_m_ = 0.42;
  double maximum_state_age_s_ = 1.0;
  double future_stamp_tolerance_s_ = 0.1;
  double previous_x_m_ = 0.0;
  double previous_y_m_ = 0.0;
  double previous_z_m_ = 0.0;
  double previous_yaw_rad_ = 0.0;
  double previous_stamp_s_ = 0.0;
  bool previous_pose_valid_ = false;
};

}  // namespace hexplore_energy
