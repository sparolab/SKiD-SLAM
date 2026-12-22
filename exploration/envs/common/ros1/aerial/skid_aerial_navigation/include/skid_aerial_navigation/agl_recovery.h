#pragma once

#include <skid_aerial_navigation/observed_map.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace skid_aerial {

// This exception applies only to a vertical ascent out of a SMALL measured
// minimum-AGL violation. It never classifies unknown or occupied space as
// free: every segment still uses the complete observed swept-body check.
inline bool AglRecoveryStep(const ObservedMap& map, const Vec& origin,
                            const Vec& previous, const Vec& next,
                            double maximum_deficit, bool& reached_legal) {
  const auto& cfg = map.config();
  if (!origin.allFinite() || !previous.allFinite() || !next.allFinite() ||
      !std::isfinite(maximum_deficit) || maximum_deficit <= 0. ||
      (next-origin).head<2>().norm() > cfg.resolution*.05 ||
      next.z() + 1e-6 < previous.z()) return false;
  const auto ground = map.ground(next);
  if (!ground.known || !std::isfinite(ground.z)) return false;
  const double agl = next.z()-ground.z;
  if (agl < cfg.min_agl-maximum_deficit-1e-6 || agl > cfg.max_agl+1e-6 ||
      (reached_legal && agl < cfg.min_agl-1e-6) ||
      !map.segmentCollisionFree(previous,next)) return false;
  if (agl >= cfg.min_agl-1e-6) {
    if (map.bodyState(next) != ObservedMap::FREE) return false;
    reached_legal = true;
  }
  return true;
}

inline bool AglRecoveryTarget(const ObservedMap& map, const Vec& body,
                              double maximum_deficit, double clearance,
                              Vec& target) {
  const auto& cfg = map.config();
  if (!body.allFinite() || !std::isfinite(maximum_deficit) || maximum_deficit <= 0. ||
      !std::isfinite(clearance) || clearance <= 0. ||
      map.bodyState(body) != ObservedMap::AGL_INVALID ||
      map.bodyCollisionState(body) != ObservedMap::FREE) return false;
  const auto ground = map.ground(body);
  if (!ground.known || !std::isfinite(ground.z)) return false;
  const double deficit = cfg.min_agl-(body.z()-ground.z);
  if (deficit <= 0. || deficit > maximum_deficit) return false;
  target = body;
  target.z() = ground.z + cfg.min_agl + clearance;
  if (target.z() > ground.z + cfg.max_agl || map.bodyState(target) != ObservedMap::FREE)
    return false;
  const int count = std::max(1, int(std::ceil((target-body).norm()/(cfg.resolution*.25))));
  Vec previous = body;
  bool reached_legal = false;
  for (int i=0; i<=count; ++i) {
    const Vec next = body+(target-body)*(double(i)/count);
    if (!AglRecoveryStep(map,body,previous,next,maximum_deficit,reached_legal)) return false;
    previous = next;
  }
  return reached_legal;
}

// SKID_AERIAL_BELOW_BAND_CLIMB: the same vertical ascent, offered when a goal is refused because the body
// rests below the height band (anchor_run_HvnWsl: AGL 0.49 m under min_agl 0.8 m, every start refused from
// 501.8 s on). It decides nothing by itself: the ascent is AglRecoveryTarget with a larger permitted deficit,
// so the body volume and every step of the column up to ground + min_agl + clearance must be observed free
// over measured ground. `why` names the first condition that fails; the numbers go into the event log.
struct BelowBandClimb {
  bool offered = false;
  const char* why = "";
  double ground_z = std::numeric_limits<double>::quiet_NaN();
  double agl = std::numeric_limits<double>::quiet_NaN();
  double deficit = std::numeric_limits<double>::quiet_NaN();
  Vec target = Vec::Zero();
};
inline BelowBandClimb PlanBelowBandClimb(const ObservedMap& map, const Vec& body,
                                         double maximum_deficit, double clearance) {
  BelowBandClimb plan;
  const auto& cfg = map.config();
  if (!body.allFinite() || !std::isfinite(maximum_deficit) || maximum_deficit <= 0. ||
      !std::isfinite(clearance) || clearance <= 0.) { plan.why = "invalid_input"; return plan; }
  const auto collision = map.bodyCollisionState(body);
  if (collision != ObservedMap::FREE) {
    plan.why = collision == ObservedMap::OCCUPIED ? "body_volume_occupied" : "body_volume_not_observed_free";
    return plan;
  }
  const auto ground = map.ground(body);
  if (!ground.known || !std::isfinite(ground.z)) { plan.why = "ground_unknown"; return plan; }
  plan.ground_z = ground.z;
  plan.agl = body.z()-ground.z;
  plan.deficit = cfg.min_agl-plan.agl;
  plan.target = body;
  plan.target.z() = ground.z + cfg.min_agl + clearance;
  if (plan.deficit <= 0. || map.bodyState(body) != ObservedMap::AGL_INVALID) { plan.why = "not_below_band"; return plan; }
  if (plan.deficit > maximum_deficit) { plan.why = "deficit_above_maximum"; return plan; }
  if (plan.target.z() > ground.z + cfg.max_agl) { plan.why = "target_above_band"; return plan; }
  if (map.bodyState(plan.target) != ObservedMap::FREE) { plan.why = "target_not_observed_free_in_band"; return plan; }
  Vec target;
  if (!AglRecoveryTarget(map, body, maximum_deficit, clearance, target)) {
    plan.why = "column_not_observed_free_over_measured_ground"; return plan;
  }
  plan.target = target;
  plan.offered = true;
  plan.why = "offered";
  return plan;
}
}  // namespace skid_aerial
