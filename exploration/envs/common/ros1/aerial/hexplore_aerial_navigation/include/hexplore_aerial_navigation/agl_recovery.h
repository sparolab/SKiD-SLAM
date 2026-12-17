#pragma once

#include <hexplore_aerial_navigation/observed_map.h>
#include <algorithm>
#include <cmath>

namespace hexplore_aerial {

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
}  // namespace hexplore_aerial
