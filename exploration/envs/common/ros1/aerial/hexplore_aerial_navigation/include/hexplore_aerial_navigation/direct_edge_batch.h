#pragma once

#include <hexplore_aerial_navigation/observed_map.h>
#include <array>
#include <functional>
#include <string>
#include <unordered_map>

namespace hexplore_aerial {

// A QueryPaths batch uses one immutable map snapshot and one body height.
// Cache only exactly equal sample positions; neither direction nor collision
// volume is approximated, and no result survives into the next query.
class DirectEdgeBatch {
 public:
  explicit DirectEdgeBatch(const ObservedMap& map, std::size_t expected_edges = 0)
      : map_(map), height_(map.center().z()) {
    states_.reserve(std::min(expected_edges, kMaxStates / 8) * std::size_t(8));
  }

  bool query(const Vec& a, const Vec& b, std::string& reason) {
    if (!a.allFinite() || !b.allFinite()) { reason = "nonfinite_endpoint"; return false; }
    if (state(a) != ObservedMap::FREE) { reason = "start_not_observed_body_free_or_agl"; return false; }
    if (state(b) != ObservedMap::FREE) { reason = "goal_not_observed_body_free_or_agl"; return false; }
    if (sampleFreeSegment(a,b,map_.config().resolution,
                          [&](const Vec& p){ return state(p)==ObservedMap::FREE; })) {
      reason = "direct_swept_free";
      return true;
    }
    reason = "blocked_or_unknown_swept_edge";
    return false;
  }

 private:
  using Point = std::array<double,3>;
  struct PointHash {
    std::size_t operator()(const Point& point) const {
      std::size_t h = 0;
      for (double value : point) {
        const auto v = std::hash<double>{}(value);
        h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
      }
      return h;
    }
  };
  ObservedMap::State state(const Vec& p) {
    if (!p.allFinite()) return map_.bodyState(p,height_);
    const Point point{p.x(),p.y(),p.z()};
    const auto found = states_.find(point);
    if (found != states_.end()) return found->second;
    const auto result = map_.bodyState(p,height_);
    if (states_.size() < kMaxStates) states_.emplace(point,result);
    return result;
  }
  static constexpr std::size_t kMaxStates = 200000;
  const ObservedMap& map_;
  const double height_;
  std::unordered_map<Point,ObservedMap::State,PointHash> states_;
};

} // namespace hexplore_aerial
