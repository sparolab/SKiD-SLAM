#include "skid_rendezvous/gradient_paths.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace skid_rendezvous {
namespace gradient_paths {
namespace {
std::pair<int, int> bucket(double x, double y) {
  return {static_cast<int>(std::floor(x / .45)), static_cast<int>(std::floor(y / .45))};
}
double distance(const Point& a, const Point& b) { return (a.head<2>()-b.head<2>()).norm(); }
}
TerrainSupport::TerrainSupport(const std::vector<TerrainPoint>& points) {
  for (const auto& p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.height) ||
        std::abs(p.x)>1e6 || std::abs(p.y)>1e6) continue;
    if (p.height > .20) obstacles_[bucket(p.x,p.y)].emplace_back(p.x,p.y);
    else if (p.height >= 0 && p.height <= .10) free_[bucket(p.x,p.y)].emplace_back(p.x,p.y);
  }
}
bool TerrainSupport::near(const Buckets& values, const Eigen::Vector2d& p, double r) const {
  const auto cell = bucket(p.x(),p.y());
  const int extent = static_cast<int>(std::ceil(r/.45));
  for (int x=-extent;x<=extent;++x) for (int y=-extent;y<=extent;++y) {
    const auto it=values.find({cell.first+x,cell.second+y});
    if (it==values.end()) continue;
    for (const auto& v:it->second) if ((v-p).squaredNorm()<=r*r) return true;
  }
  return false;
}
std::string TerrainSupport::rejection(const std::vector<Point>& route) const {
  if (route.size()<2) return "empty_route";
  bool sampled=false;
  for (std::size_t i=1;i<route.size();++i) {
    if (!route[i-1].allFinite() || !route[i].allFinite() ||
        route[i-1].head<2>().cwiseAbs().maxCoeff()>1e6 ||
        route[i].head<2>().cwiseAbs().maxCoeff()>1e6) return "nonfinite_route";
    const Eigen::Vector2d delta=route[i].head<2>()-route[i-1].head<2>();
    const double d=delta.norm();
    if (d<1e-8) continue;
    if (d>3.01) return "unbounded_route_segment";
    const Eigen::Vector2d normal(-delta.y()/d,delta.x()/d);
    const int n=static_cast<int>(std::ceil(d/.20));
    for (int j=1;j<=n;++j) {
      sampled=true;
      const Eigen::Vector2d p=route[i-1].head<2>()+delta*(double(j)/n);
      if (near(obstacles_,p,.45)) return "observed_obstacle_in_corridor";
      for (double offset : {-.45,0.,.45})
        if (!near(free_,p+offset*normal,.50)) return "unobserved_corridor";
    }
  }
  return sampled ? "" : "empty_route";
}
Route boundedPrefix(const Point& current, const Route& input, double maximum) {
  Route out; out.id=input.id; out.source_stamp_s=input.source_stamp_s;
  if (!current.allFinite() || !std::isfinite(maximum) || maximum<=0 || maximum>3.) return out;
  out.points.push_back(current);
  for (const auto& raw:input.points) {
    if (!raw.allFinite()) { out.points.clear(); out.length_m=0; return out; }
    Point p(raw.x(),raw.y(),current.z());
    double d=distance(p,out.points.back());
    if (d<.01) continue;
    if (d>12.) break;
    if (out.length_m+d>=maximum) {
      p=out.points.back()+(p-out.points.back())*((maximum-out.length_m)/d);
      d=maximum-out.length_m;
    }
    out.points.push_back(p); out.length_m+=d;
    if (out.length_m>=maximum-1e-8) break;
  }
  return out;
}
std::vector<Route> localCandidates(const Point& current, const std::vector<Route>& paths,
                                 double now, double maximum) {
  std::vector<Route> out;
  std::set<std::pair<int,int>> ends;
  if (!current.allFinite() || !std::isfinite(now)) return out;
  for (const auto& path:paths) {
    if (path.points.size()<2 || !std::isfinite(path.source_stamp_s) ||
        path.source_stamp_s<=0 || now<path.source_stamp_s || now-path.source_stamp_s>2.) continue;
    if (!std::all_of(path.points.begin(),path.points.end(),[](const Point& p){return p.allFinite();})) continue;
    auto nearest=std::min_element(path.points.begin(),path.points.end(),[&](const Point& a,const Point& b){return distance(a,current)<distance(b,current);});
    if (distance(*nearest,current)>.6) continue;
    const auto index=std::distance(path.points.begin(),nearest);
    for (int direction : {1,-1}) {
      Route raw; raw.id=path.id+(direction>0?"_forward":"_reverse"); raw.source_stamp_s=path.source_stamp_s;
      for (long j=index;j>=0 && j<static_cast<long>(path.points.size());j+=direction) raw.points.push_back(path.points[j]);
      auto candidate=boundedPrefix(current,raw,maximum);
      if (candidate.points.size()<2 || distance(current,candidate.points.back())<.5) continue;
      const auto& p=candidate.points.back();
      const std::pair<int,int> key{int(std::round(p.x()*10)),int(std::round(p.y()*10))};
      if (ends.insert(key).second) out.push_back(std::move(candidate));
    }
  }
  return out;
}
GuidanceChoice chooseGuidance(const std::vector<Route>& routes,const std::vector<double>& angles,
                             const std::vector<double>& probabilities,bool valid) {
  GuidanceChoice choice; choice.reason="LOCAL_PLANNER_FALLBACK_invalid_direction";
  if (!valid || angles.size()!=probabilities.size() || angles.empty()) return choice;
  Eigen::Vector2d mean=Eigen::Vector2d::Zero(); double mass=0;
  for (std::size_t i=0;i<angles.size();++i) {
    if (!std::isfinite(angles[i]) || !std::isfinite(probabilities[i]) || probabilities[i]<0) return choice;
    mass+=probabilities[i]; mean+=probabilities[i]*Eigen::Vector2d(std::cos(angles[i]),std::sin(angles[i]));
  }
  if (std::abs(mass-1.)>1e-6) return choice;
  choice.reason="LOCAL_PLANNER_FALLBACK_no_positive_feasible_cue";
  double best=-1e9;
  for (const auto& route:routes) {
    if (route.points.size()<2 || !std::isfinite(route.length_m) || route.length_m<=0) continue;
    const Eigen::Vector2d delta=route.points.back().head<2>()-route.points.front().head<2>();
    if (!delta.allFinite() || delta.norm()>route.length_m+1e-6) continue;
    const double alignment=mean.dot(delta)/route.length_m;
    const double score=alignment-.05*route.length_m;
    if (alignment>0 && (score>best+1e-12 || (std::abs(score-best)<=1e-12 && route.id<choice.route.id))) {
      best=score; choice.guided=true; choice.route=route; choice.score=score;
      choice.directional_alignment=alignment; choice.reason="positive_gradient_alignment_after_terrain_admission";
    }
  }
  return choice;
}

LocalCueChoice chooseLocalCue(const std::vector<Route>& routes,
                          const Eigen::Vector2d& native,
                          const std::vector<double>& angles,
                          const std::vector<double>& probabilities,double weight) {
  LocalCueChoice out; out.reason="LOCAL_PLANNER_FALLBACK_no_usable_mixed_motion_cue";
  if (!native.allFinite() || native.norm()<.25 || !std::isfinite(weight) ||
      weight<0 || weight>1 || angles.empty() || angles.size()!=probabilities.size()) return out;
  Eigen::Vector2d mean=Eigen::Vector2d::Zero();double mass=0;
  for(std::size_t i=0;i<angles.size();++i) {
    if(!std::isfinite(angles[i]) || !std::isfinite(probabilities[i]) || probabilities[i]<0)return out;
    mass+=probabilities[i];mean+=probabilities[i]*Eigen::Vector2d(std::cos(angles[i]),std::sin(angles[i]));
  }
  if(std::abs(mass-1.)>1e-6)return out;
  out.cue_weight=weight;
  double baseline=-std::numeric_limits<double>::infinity(),combined=baseline;
  const Route* selected=nullptr;
  for(const auto& route:routes) {
    if(route.points.size()<2 || !std::isfinite(route.length_m) || route.length_m<=0)continue;
    const Eigen::Vector2d delta=route.points.back().head<2>()-route.points.front().head<2>();
    if(!delta.allFinite() || delta.norm()<.25 || delta.norm()>route.length_m+1e-6)continue;
    const double continuity=native.normalized().dot(delta)/route.length_m;
    // Never turn a native exploration route backwards solely for radio ascent.
    if(continuity<=0)continue;
    CueCandidateScore score;score.id=route.id;
    score.local_continuity_score=continuity-.05*route.length_m;
    score.directional_alignment=mean.dot(delta)/route.length_m;
    score.cue_contribution=.35*weight*score.directional_alignment;
    score.combined_score=score.local_continuity_score+score.cue_contribution;
    out.scores.push_back(score);
    if(score.local_continuity_score>baseline+1e-12 ||
       (std::abs(score.local_continuity_score-baseline)<=1e-12 && route.id<out.baseline_candidate_id)) {
      baseline=score.local_continuity_score;out.baseline_candidate_id=route.id;
    }
    if(score.combined_score>combined+1e-12 ||
       (std::abs(score.combined_score-combined)<=1e-12 && route.id<out.selected_candidate_id)) {
      combined=score.combined_score;out.selected_candidate_id=route.id;selected=&route;
    }
  }
  if(selected)out.route=*selected;
  out.changed_selection=weight>0 && selected && out.baseline_candidate_id!=out.selected_candidate_id;
  out.reason=out.changed_selection?"bounded_RSSI_cue_changed_admitted_local_planner_candidate":
      "LOCAL_PLANNER_FALLBACK_RSSI_did_not_change_candidate_ranking";
  return out;
}

LocalCueChoice chooseLocalRaw(const std::vector<Route>& routes,const Eigen::Vector2d& native,
                          const Eigen::Vector2d& raw,double weight) {
  LocalCueChoice out;out.reason="LOCAL_PLANNER_FALLBACK_no_usable_raw_gradient";
  // The weight is the fixed value 2, not a tunable confidence or success probability.
  if(!native.allFinite() || !std::isfinite(native.norm()) || native.norm()<.25 || !raw.allFinite() ||
     !std::isfinite(raw.norm()) || raw.norm()<=1e-12 || !std::isfinite(weight) || weight!=2.) return out;
  const Eigen::Vector2d direction=raw.normalized();out.cue_weight=weight;
  double baseline=-std::numeric_limits<double>::infinity(),combined=baseline;
  const Route* selected=nullptr;
  for(const auto& route:routes) {
    if(route.points.size()<2 || !std::isfinite(route.length_m) || route.length_m<=0 ||
       !std::all_of(route.points.begin(),route.points.end(),[](const Point& p){return p.allFinite();})) continue;
    const Eigen::Vector2d delta=route.points.back().head<2>()-route.points.front().head<2>();
    if(!delta.allFinite() || delta.norm()<.25 || delta.norm()>route.length_m+1e-6)continue;
    CueCandidateScore score;score.id=route.id;
    score.local_continuity_score=native.normalized().dot(delta)/route.length_m-.05*route.length_m;
    score.directional_alignment=direction.dot(delta)/route.length_m;
    score.cue_contribution=weight*score.directional_alignment;
    score.combined_score=score.local_continuity_score+score.cue_contribution;
    out.scores.push_back(score);
    if(score.local_continuity_score>baseline+1e-12 ||
       (std::abs(score.local_continuity_score-baseline)<=1e-12 && route.id<out.baseline_candidate_id)) {
      baseline=score.local_continuity_score;out.baseline_candidate_id=route.id;
    }
    if(score.combined_score>combined+1e-12 ||
       (std::abs(score.combined_score-combined)<=1e-12 && route.id<out.selected_candidate_id)) {
      combined=score.combined_score;out.selected_candidate_id=route.id;selected=&route;
    }
  }
  if(selected)out.route=*selected;
  out.changed_selection=selected && out.baseline_candidate_id!=out.selected_candidate_id;
  out.reason=out.changed_selection?"raw_gradient_changed_admitted_local_planner_candidate":
      "LOCAL_PLANNER_FALLBACK_raw_gradient_did_not_change_candidate_ranking";
  return out;
}
}  // namespace gradient_paths
}  // namespace skid_rendezvous
