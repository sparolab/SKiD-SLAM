#pragma once

#include <Eigen/Geometry>
#include <cmath>

namespace hexplore_aerial {
// Lower mapping sensor and upper planning-only sensor in BODY. The IMU and
// estimator reference remain level at the lower origin. Match drone URDF.
inline Eigen::Vector3d mid360Translation() { return Eigen::Vector3d(0, 0, -.20); }
inline Eigen::Vector3d topMid360Translation() { return Eigen::Vector3d(0, 0, .20); }
inline const Eigen::Matrix3d& mid360Rotation() {
  static const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
  return rotation;
}
inline bool mid360SelfReturn(const Eigen::Vector3d& body_point) {
  // Physical native housing [-.065,-.005] with 1 cm measurement tolerance.
  const auto housing=[](const Eigen::Vector3d& p) {
    return std::abs(p.x()) <= .055 && std::abs(p.y()) <= .055 &&
        p.z() >= -.075 && p.z() <= .005;
  };
  return housing(mid360Rotation().transpose() * (body_point - mid360Translation())) ||
      housing(body_point - topMid360Translation());
}
inline bool aerialSelfReturn(const Eigen::Vector3d& body_point) {
  return (body_point.head<2>().norm()<=.41 && std::abs(body_point.z())<=.07) ||
      mid360SelfReturn(body_point);
}
}  // namespace hexplore_aerial
