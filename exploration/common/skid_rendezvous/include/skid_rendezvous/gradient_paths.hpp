#pragma once

#include <Eigen/Core>
#include <map>
#include <string>
#include <vector>

namespace skid_rendezvous {
namespace gradient_paths {
using Point = Eigen::Vector3d;
struct TerrainPoint { double x, y, height; };
struct Route {
  std::string id;
  double source_stamp_s{0};
  std::vector<Point> points;
  double length_m{0};
};
// Checks a route against the measured terrain: floor all along its corridor and no
// obstacle in it. rejection() returns the reason, empty for a supported route.
class TerrainSupport {
 public:
  explicit TerrainSupport(const std::vector<TerrainPoint>& points);
  std::string rejection(const std::vector<Point>& route) const;
 private:
  using Buckets = std::map<std::pair<int, int>, std::vector<Eigen::Vector2d>>;
  Buckets free_, obstacles_;
  bool near(const Buckets&, const Eigen::Vector2d&, double radius) const;
};
Route boundedPrefix(const Point& current, const Route& route, double maximum);
std::vector<Route> localCandidates(const Point& current,
                                 const std::vector<Route>& published_paths,
                                 double now, double maximum = 2.5);
struct GuidanceChoice {
  bool guided{false};
  Route route;
  double score{0};
  double directional_alignment{0};
  std::string reason;
};
// Explicit, bounded RSSI addition to continuity with the actual native local planner
// waypoint. This is NOT a reconstruction of the local planner's unavailable internal gain.
struct CueCandidateScore {
  std::string id;
  double local_continuity_score{0}, directional_alignment{0};
  double cue_contribution{0}, combined_score{0};
};
struct LocalCueChoice {
  bool changed_selection{false};
  Route route;
  std::string baseline_candidate_id, selected_candidate_id, reason;
  double cue_weight{0};
  std::vector<CueCandidateScore> scores;
};
LocalCueChoice chooseLocalCue(const std::vector<Route>& admitted,
                          const Eigen::Vector2d& native_local_displacement,
                          const std::vector<double>& angles,
                          const std::vector<double>& probabilities,
                          double cue_weight);
// Opt-in raw comparison only. Uses a normalized finite raw vector directly,
// without angular probabilities, significance gates or mixed-cue attenuation.
// Terrain-admitted reverse local planner paths remain candidates; continuity is a score,
// not a safety gate. score_weight has the fixed value 2.
LocalCueChoice chooseLocalRaw(const std::vector<Route>& admitted,
                          const Eigen::Vector2d& native_local_displacement,
                          const Eigen::Vector2d& raw_gradient,
                          double score_weight = 2.0);
GuidanceChoice chooseGuidance(const std::vector<Route>& admitted,
                             const std::vector<double>& angles,
                             const std::vector<double>& probabilities,
                             bool direction_valid);
}  // namespace gradient_paths
}  // namespace skid_rendezvous
