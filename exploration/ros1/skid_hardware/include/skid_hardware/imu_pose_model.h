// What an IMU at a link measures, from the link's pose at every physics step (scout_ros_imu_sensor.cpp, <imuModel>
// pose_steps, SKID_IMU_MODEL). The engine's velocities are not used: at wheel contact they contain its contact corrections,
// which the pose does not follow. Measured with the Scout turning on the spot on uneven rock in the mine: summed over every step the engine's
// angular velocity is up to 33 deg off the true rotation within 1 s, standing still 0.1 to 0.5 deg/s.
//   gyro    the rotation between two samples / the interval, body axes: its integral is the true rotation
//   force   the change of the one-step velocity over the interval / the interval = the mean of the true acceleration,
//           minus gravity, in the body axes of mid-interval: impacts and vibration stay in
// No noise here; the plugin adds it, as to its other model. ROS-free.
#pragma once
#include <cmath>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/math/Vector3.hh>

namespace skid_hardware {

class ImuPoseModel {
 public:
  struct Sample {
    double stamp = 0;                       // the time of the last pose in it
    ignition::math::Vector3d gyro, force;   // rad/s, m/s^2, body axes
    ignition::math::Quaterniond orientation;
  };
  // one pose per physics step of `step` s, in order; true: `out` is a new sample (every 1 / rate_hz s; rate 0: every step)
  bool Add(double t, const ignition::math::Pose3d& p, double step, double rate_hz, const ignition::math::Vector3d& gravity,
           Sample& out) {
    if (seen_ > 0 && t <= t_) return false;   // the same step again, or the world was reset (then Reset())
    const ignition::math::Vector3d v = seen_ > 0 ? (p.Pos() - last_.Pos()) / step : ignition::math::Vector3d::Zero;
    last_ = p;
    t_ = t;
    if (++seen_ < 3) {   // the first one-step velocity is not known before the second pose
      from_ = p;
      v_from_ = v;
      n_ = 0;
      return false;
    }
    ++n_;
    if (rate_hz > 0 && n_ * step < 1.0 / rate_hz - 0.5 * step) return false;
    const double T = n_ * step;
    out.stamp = t;
    out.gyro = RotationVector(from_.Rot().Inverse() * p.Rot()) / T;
    out.force = ignition::math::Quaterniond::Slerp(0.5, from_.Rot(), p.Rot(), true)
                    .RotateVectorReverse((v - v_from_) / T - gravity);
    out.orientation = p.Rot();
    from_ = p;
    v_from_ = v;
    n_ = 0;
    return true;
  }
  void Reset() { *this = ImuPoseModel(); }
  // Exact for small angles too. ignition's Quaternion::ToAxis is not: below 0.002 rad it returns no rotation, which at
  // 200 Hz is every rate below 0.4 rad/s (the fault of <kinematicDerivatives>, SKID_IMU_FROM_POSE).
  static ignition::math::Vector3d RotationVector(ignition::math::Quaterniond q) {
    if (q.W() < 0) q = ignition::math::Quaterniond(-q.W(), -q.X(), -q.Y(), -q.Z());
    const ignition::math::Vector3d v(q.X(), q.Y(), q.Z());
    const double n = v.Length();
    return v * (n > 1e-12 ? 2.0 * std::atan2(n, q.W()) / n : 2.0);
  }

 private:
  ignition::math::Pose3d last_, from_;         // the pose of the last step; that of the last sample
  ignition::math::Vector3d v_from_;            // the one-step velocity at the last sample
  double t_ = 0;
  int seen_ = 0, n_ = 0;
};

}  // namespace skid_hardware
