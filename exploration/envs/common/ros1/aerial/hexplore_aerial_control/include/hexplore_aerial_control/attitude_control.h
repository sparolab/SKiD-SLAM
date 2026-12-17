#pragma once
#include <ignition/math/Matrix3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/math/Vector3.hh>

namespace hexplore_aerial_control {
// All errors, angular velocities, inertias and returned torques are WORLD-frame.
// Using Euler roll/pitch directly as world X/Y errors reverses the restoring
// feedback at yaw=pi. The body-up cross world-up error is independent of heading.
inline ignition::math::Vector3d levelTorque(
    const ignition::math::Quaterniond& orientation,
    const ignition::math::Vector3d& omega,
    const ignition::math::Matrix3d& inertia_world,
    double yaw_rate, double yaw_acceleration) {
  using Vec = ignition::math::Vector3d;
  const Vec up = orientation.RotateVector(Vec(0, 0, 1));
  Vec torque = 8.0 * up.Cross(Vec(0, 0, 1));
  torque += Vec(-1.5 * omega.X(), -1.5 * omega.Y(), .8 * (yaw_rate - omega.Z()));
  // The fixed sensor links are included in Gazebo's composite link inertia.
  // Its off-diagonal terms couple yaw to tilt; compensate in the same frame.
  torque += inertia_world * Vec(0, 0, yaw_acceleration);
  torque += omega.Cross(inertia_world * omega);
  return torque;
}
}
