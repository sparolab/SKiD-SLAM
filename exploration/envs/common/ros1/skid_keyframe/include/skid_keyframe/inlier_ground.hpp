// The ground plane the keyframe adapter hands to InLiER's encoder (inlier::Encoder::Encode(points, plane)).
//
// InLiER takes the ground from a RANSAC plane of the scan itself. A sensor that sees little ground (the ANYmal's
// forward Avia) often gets a wall or a slope face instead, and the tokens of that keyframe then match nothing.
// The adapter knows a ground plane without the scan: its odometry frame is gravity-level, and the sensor's height
// above the ground is the platform's (config/navigation/<platform>.yaml). Setting inlier/ground_plane:
//   ransac   the encoder's own RANSAC plane (no plane is given: the encoder runs unchanged)
//   level    always the level plane under the sensor
//   attitude always the plane under the sensor that tilts with the robot (normal = the sensor's z axis): the
//            ground a wheeled robot stands on, wherever the odometry frame's vertical points
//   level_scan  the level plane at the height the scan itself gives: where the encoder's RANSAC plane lies under
//            the sensor. For a platform without a fixed height above the ground (a flying drone); the encoder's
//            own plane is kept when that plane is more than max_tilt_deg off the vertical (no ground seen).
//   measured the level plane at the height measured from the robot's own scans (inlier_measured_ground.hpp): ground
//            robots the median of their measured heights (the platform height until the first, and for 3 s), the
//            drone per keyframe with level_scan as its last fallback. The adapter runs it; choose() is not used.
//   guarded  the encoder's RANSAC plane where it is plausible -- within max_tilt_deg of the vertical and the
//            sensor within height_band_m of its platform height above it -- and the level plane otherwise.
//            A plausible keyframe is encoded exactly as with ransac (RansacPlane is seeded per call).
// No ROS here: the adapter and the offline re-encoding of a keyframe dump (test/inlier_ground_reencode.cpp) share it.
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <inlier_core/config.hpp>
#include <inlier_core/plane.hpp>
#include <inlier_core/types.hpp>

namespace skid_keyframe::ground {

enum class Mode { kRansac, kLevel, kAttitude, kLevelScan, kGuarded, kMeasured };

struct Setting {
  Mode mode{Mode::kRansac};
  double sensor_height_m{0.};   // sensor above the ground when the platform stands on it
  double max_tilt_deg{20.};     // guarded: RANSAC normal against the vertical
  double height_band_m{1.};     // guarded: |sensor above the RANSAC plane - sensor_height_m|
};

inline Mode mode(const std::string& name) {
  if(name=="ransac")return Mode::kRansac;
  if(name=="level")return Mode::kLevel;
  if(name=="attitude")return Mode::kAttitude;
  if(name=="level_scan")return Mode::kLevelScan;
  if(name=="guarded")return Mode::kGuarded;
  if(name=="measured")return Mode::kMeasured;
  throw std::runtime_error("inlier/ground_plane must be ransac, level, attitude, level_scan, guarded or measured");
}

inline void check(const Setting& s) {
  if(s.mode==Mode::kRansac)return;
  if(s.mode!=Mode::kLevelScan&&(!std::isfinite(s.sensor_height_m)||s.sensor_height_m<=0))
    throw std::runtime_error("inlier/ground_plane level|attitude|guarded needs the platform's sensor height above the ground (> 0)");
  if(!(s.max_tilt_deg>0&&s.max_tilt_deg<90)||!(s.height_band_m>0))
    throw std::runtime_error("invalid inlier ground guard (max_tilt_deg in (0, 90), height_band_m > 0)");
}

/// The level plane `height_m` under a sensor at pose `T_map_sensor` in a gravity-level map, in the sensor frame.
inline inlier::Plane level(const Eigen::Matrix4d& T_map_sensor,double height_m) {
  inlier::Plane plane;
  plane.normal=T_map_sensor.topLeftCorner<3,3>().transpose()*Eigen::Vector3d::UnitZ();
  plane.d=height_m;                                  // normal . x + d = 0; the sensor (x = 0) is d above it
  plane.point=-height_m*plane.normal;
  return plane;
}

/// The plane height_m under the sensor that tilts with it, in the sensor frame.
inline inlier::Plane attitude(double height_m) {
  inlier::Plane plane;
  plane.normal=Eigen::Vector3d::UnitZ();plane.d=height_m;plane.point=-height_m*plane.normal;
  return plane;
}

struct Choice {
  std::optional<inlier::Plane> plane;   // empty: the encoder's own RANSAC
  bool given{false};                    // the level (or attitude) plane was handed in
  double ransac_tilt_deg{NAN},ransac_height_m{NAN};   // guarded: what the RANSAC plane was
};

/// The plane for one keyframe: `points` as the encoder gets them (sensor frame), the sensor's pose in the map.
inline Choice choose(const Setting& s,const inlier::InLiERConfig& c,
                     const Eigen::Ref<const Eigen::Matrix<double,Eigen::Dynamic,3>>& points,
                     const Eigen::Matrix4d& T_map_sensor) {
  Choice out;
  if(s.mode==Mode::kRansac||points.rows()<3)return out;
  if(s.mode==Mode::kAttitude){out.plane=attitude(s.sensor_height_m);out.given=true;return out;}
  if(s.mode==Mode::kLevelScan) {
    const inlier::Plane own=inlier::RansacPlane(points,c.ransac_iters,c.ransac_dist_thresh,c.ransac_min_inliers);
    const Eigen::Vector3d up=T_map_sensor.topLeftCorner<3,3>().transpose()*Eigen::Vector3d::UnitZ();
    const double cosine=own.normal.dot(up);
    out.ransac_tilt_deg=std::acos(std::clamp(cosine,-1.,1.))*180./M_PI;
    out.ransac_height_m=own.d/cosine;                 // the RANSAC plane's distance under the sensor, along the vertical
    if(out.ransac_tilt_deg>s.max_tilt_deg||!(out.ransac_height_m>0))return out;
    out.plane=level(T_map_sensor,out.ransac_height_m);out.given=true;
    return out;
  }
  const inlier::Plane flat=level(T_map_sensor,s.sensor_height_m);
  if(s.mode==Mode::kGuarded) {
    inlier::Plane own=inlier::RansacPlane(points,c.ransac_iters,c.ransac_dist_thresh,c.ransac_min_inliers);
    out.ransac_tilt_deg=std::acos(std::clamp(own.normal.dot(flat.normal),-1.,1.))*180./M_PI;
    out.ransac_height_m=own.d;
    if(out.ransac_tilt_deg<=s.max_tilt_deg&&std::abs(own.d-s.sensor_height_m)<=s.height_band_m){out.plane=std::move(own);return out;}
  }
  out.plane=flat;out.given=true;
  return out;
}

}  // namespace skid_keyframe::ground
