#pragma once

#include <skid_aerial_navigation/observed_map.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace skid_aerial {

// This exception applies only to a vertical ascent out of a SMALL measured
// minimum-AGL violation. It never classifies unknown or occupied space as
// free: every segment still uses the complete observed swept-body check.
// `descend` (SKID_DRONE_NEARBY_GROUND): the same downward, out of a height
// above the range.
inline bool AglRecoveryStep(const ObservedMap& map, const Vec& origin,
                            const Vec& previous, const Vec& next,
                            double maximum_deficit, bool& reached_legal, bool descend = false) {
  const auto& cfg = map.config();
  if (!origin.allFinite() || !previous.allFinite() || !next.allFinite() ||
      !std::isfinite(maximum_deficit) || maximum_deficit <= 0. ||
      (next-origin).head<2>().norm() > cfg.resolution*.05 ||
      (descend ? next.z() > previous.z() + 1e-6 : next.z() + 1e-6 < previous.z())) return false;
  const auto range = map.heightRange(next);
  if (!range.known || !std::isfinite(range.ground)) return false;
  const double agl = next.z()-range.ground;
  const bool legal = descend ? agl <= range.highest+1e-6 : agl >= range.lowest-1e-6;
  if ((descend ? agl > range.highest+maximum_deficit+1e-6 || agl < range.lowest-1e-6 :
                 agl < range.lowest-maximum_deficit-1e-6 || agl > range.highest+1e-6) ||
      (reached_legal && !legal) ||
      !map.segmentCollisionFree(previous,next)) return false;
  if (legal) {
    if (map.bodyState(next) != ObservedMap::FREE) return false;
    reached_legal = true;
  }
  return true;
}

// Where a recovery ends: `clearance` inside the range, or in its middle where a top leaves less than twice that.
inline double AglRecoveryHeight(const HeightRange& range, double clearance, bool descend) {
  if (range.over_top && range.highest-range.lowest < 2*clearance) return range.ground + .5*(range.lowest+range.highest);
  return descend ? range.ground + range.highest - clearance : range.ground + range.lowest + clearance;
}

inline bool AglRecoveryTarget(const ObservedMap& map, const Vec& body,
                              double maximum_deficit, double clearance,
                              Vec& target, bool descend = false) {
  const auto& cfg = map.config();
  if (!body.allFinite() || !std::isfinite(maximum_deficit) || maximum_deficit <= 0. ||
      !std::isfinite(clearance) || clearance <= 0. ||
      map.bodyState(body) != ObservedMap::AGL_INVALID ||
      map.bodyCollisionState(body) != ObservedMap::FREE) return false;
  const auto range = map.heightRange(body);
  if (!range.known || !std::isfinite(range.ground)) return false;
  const double agl = body.z()-range.ground, deficit = descend ? agl-range.highest : range.lowest-agl;
  if (deficit <= 0. || deficit > maximum_deficit) return false;
  target = body;
  target.z() = AglRecoveryHeight(range, clearance, descend);
  if (target.z() > range.ground + range.highest || (descend && target.z() < range.ground + range.lowest) ||
      map.bodyState(target) != ObservedMap::FREE)
    return false;
  const int count = std::max(1, int(std::ceil((target-body).norm()/(cfg.resolution*.25))));
  Vec previous = body;
  bool reached_legal = false;
  for (int i=0; i<=count; ++i) {
    const Vec next = body+(target-body)*(double(i)/count);
    if (!AglRecoveryStep(map,body,previous,next,maximum_deficit,reached_legal,descend)) return false;
    previous = next;
  }
  return reached_legal;
}

// SKID_AERIAL_BELOW_BAND_CLIMB: the same vertical ascent, offered when a goal is refused because the body
// rests below the height band. Without it every start is refused there (seen in simulation at AGL 0.49 m under
// a min_agl of 0.8 m). It decides nothing by itself: the ascent is AglRecoveryTarget with a larger permitted
// deficit, so the body volume and every step of the column up to ground + min_agl + clearance must be observed
// free over measured ground. `why` names the first condition that fails; the numbers go into the event log.
// SKID_DRONE_NEARBY_GROUND: also straight down (`descend`), from a height above the range. The deficit is then
// how much too high the body is; agl and ground_z count from the ground of the range, which over a top is the
// ground beside it.
// The largest climb, where none is set (parameter below_band_climb_maximum_deficit), is 0.6 m. With
// SKID_DRONE_NEARBY_GROUND it is min_agl - 0.25 m if that is more: with a min_agl of 1.7 m, a body 0.9 m above
// a roof is 0.8 m too low, and 0.6 m would leave it there.
inline double DefaultMaximumClimb(const MapConfig& cfg) { return cfg.nearby_ground ? std::max(.6, cfg.min_agl-.25) : .6; }
struct BelowBandClimb {
  bool offered = false;
  const char* why = "";
  double ground_z = std::numeric_limits<double>::quiet_NaN();
  double agl = std::numeric_limits<double>::quiet_NaN();
  double deficit = std::numeric_limits<double>::quiet_NaN();
  Vec target = Vec::Zero();
};
inline BelowBandClimb PlanBelowBandClimb(const ObservedMap& map, const Vec& body,
                                         double maximum_deficit, double clearance, bool descend = false) {
  BelowBandClimb plan;
  if (!body.allFinite() || !std::isfinite(maximum_deficit) || maximum_deficit <= 0. ||
      !std::isfinite(clearance) || clearance <= 0.) { plan.why = "invalid_input"; return plan; }
  const auto collision = map.bodyCollisionState(body);
  if (collision != ObservedMap::FREE) {
    plan.why = collision == ObservedMap::OCCUPIED ? "body_volume_occupied" : "body_volume_not_observed_free";
    return plan;
  }
  const auto range = map.heightRange(body);
  if (!range.known || !std::isfinite(range.ground)) { plan.why = "ground_unknown"; return plan; }
  plan.ground_z = range.ground;
  plan.agl = body.z()-range.ground;
  plan.deficit = descend ? plan.agl-range.highest : range.lowest-plan.agl;
  plan.target = body;
  if (range.empty()) { plan.why = "no_height_allowed_over_this_top"; return plan; }
  plan.target.z() = AglRecoveryHeight(range, clearance, descend);
  if (plan.deficit <= 0. || map.bodyState(body) != ObservedMap::AGL_INVALID) {
    plan.why = descend ? "not_above_band" : "not_below_band"; return plan;
  }
  if (plan.deficit > maximum_deficit) { plan.why = "deficit_above_maximum"; return plan; }
  if (plan.target.z() > range.ground + range.highest) { plan.why = "target_above_band"; return plan; }
  if (map.bodyState(plan.target) != ObservedMap::FREE) { plan.why = "target_not_observed_free_in_band"; return plan; }
  Vec target;
  if (!AglRecoveryTarget(map, body, maximum_deficit, clearance, target, descend)) {
    plan.why = "column_not_observed_free_over_measured_ground"; return plan;
  }
  plan.target = target;
  plan.offered = true;
  plan.why = "offered";
  return plan;
}
}  // namespace skid_aerial
