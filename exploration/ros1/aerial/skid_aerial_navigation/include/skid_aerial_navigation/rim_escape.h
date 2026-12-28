#pragma once

#include <skid_aerial_navigation/observed_map.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace skid_aerial {

// SKID_AERIAL_RIM_ESCAPE: a body at rest whose own volume touches a blocked voxel (occupied or not observed free)
// at its rim is a refused start for every goal, and stays one for as long as it hovers there (a recorded run: one
// occupied voxel, 150 s to the end). This is the way out: a short straight flight that never comes nearer to any
// blocked voxel than the body already is, ends where the body is observed free, and is not offered at all when a
// blocked voxel lies deeper in the body than `maximum_depth`. Nothing is classified as free that is not.
struct VoxelGap { double horizontal = 0., vertical = 0.; };   // body centre to the nearest point of the voxel
inline VoxelGap GapToVoxel(const Key& k, double res, const Vec& p) {
  const auto gap = [res](int i, double v) { return std::max({i*res-v, v-(i+1)*res, 0.}); };
  return {std::hypot(gap(k.x,p.x()), gap(k.y,p.y())), gap(k.z,p.z())};
}

// Position `next` of an escape that began at `origin`. Every blocked voxel the body touches at `next` must be at
// least as far away as at `origin`, horizontally and vertically (so it was touched there too: a new contact is
// always a nearer one), up to `tolerance`, and none deeper than maximum_depth.
inline bool RimEscapeStep(const ObservedMap& map, const Vec& origin, const Vec& next,
                          double maximum_depth, double tolerance) {
  if (!origin.allFinite() || !next.allFinite() || !std::isfinite(maximum_depth) || maximum_depth <= 0.) return false;
  const auto& cfg = map.config();
  for (const Key& k : map.blockedBodyVoxels(next)) {
    const VoxelGap now = GapToVoxel(k,cfg.resolution,next), before = GapToVoxel(k,cfg.resolution,origin);
    if (now.horizontal < before.horizontal-tolerance || now.vertical < before.vertical-tolerance) return false;
    if (std::min(cfg.body_radius-now.horizontal, cfg.body_half_height-now.vertical) > maximum_depth+tolerance) return false;
  }
  return true;
}

struct RimEscape {
  bool offered = false;
  const char* why = "";
  Vec target = Vec::Zero();
  double length = std::numeric_limits<double>::quiet_NaN();
  double depth = 0.;          // of the deepest blocked voxel at the start
  int occupied = 0, unknown = 0;
};

// The shortest offered flight among 16 horizontal directions and straight up; `beyond` is flown on after the first
// free position, so that the next scan does not block the body again.
inline RimEscape PlanRimEscape(const ObservedMap& map, const Vec& body, double current_height, double maximum_depth,
                               double maximum_length, double beyond) {
  RimEscape plan;
  const auto& cfg = map.config();
  if (!body.allFinite() || !std::isfinite(maximum_depth) || maximum_depth <= 0. || !std::isfinite(maximum_length) ||
      maximum_length <= 0. || !std::isfinite(beyond) || beyond < 0.) { plan.why = "invalid_input"; return plan; }
  const auto blocked = map.blockedBodyVoxels(body);
  if (blocked.empty()) { plan.why = "body_not_blocked"; return plan; }
  for (const Key& k : blocked) {
    const VoxelGap g = GapToVoxel(k,cfg.resolution,body);
    plan.depth = std::max(plan.depth, std::min(cfg.body_radius-g.horizontal, cfg.body_half_height-g.vertical));
    ++(map.voxelOccupied(k) ? plan.occupied : plan.unknown);
  }
  if (plan.depth > maximum_depth) { plan.why = "blocked_voxel_too_deep_in_body"; return plan; }
  const double step = cfg.resolution*.125;
  double best = std::numeric_limits<double>::infinity();
  for (int i = 0; i <= 16; ++i) {
    const double a = i*M_PI/8.;
    const Vec dir = i == 16 ? Vec(0,0,1) : Vec(std::cos(a),std::sin(a),0);
    double free_since = -1.;
    for (int n = 1; n*step <= maximum_length+1e-9 && n*step < best; ++n) {
      const double s = n*step;
      const Vec p = body+dir*s;
      if (!RimEscapeStep(map,body,p,maximum_depth,1e-9)) break;
      if (map.bodyState(p,current_height) != ObservedMap::FREE) { free_since = -1.; continue; }
      if (free_since < 0.) free_since = s;
      if (s-free_since >= beyond-1e-9) { best = s; plan.target = p; plan.length = s; break; }
    }
  }
  plan.offered = std::isfinite(best);
  plan.why = plan.offered ? "offered" : "no_way_out_without_coming_nearer";
  return plan;
}
}  // namespace skid_aerial
