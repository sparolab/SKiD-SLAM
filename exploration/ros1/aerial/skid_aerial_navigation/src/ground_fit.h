#pragma once
// Private to the map's two source files: what the ground fits of one map update share.
#include <skid_aerial_navigation/observed_map.h>

namespace skid_aerial {
inline double cross2(const Eigen::Vector2d& a,const Eigen::Vector2d& b,const Eigen::Vector2d& c) {
  return (b.x()-a.x())*(c.y()-a.y())-(b.y()-a.y())*(c.x()-a.x());
}
inline bool insideSupport(const std::vector<Eigen::Vector2d>& hull,const Eigen::Vector2d& q) {
  if(hull.size()<3)return false;
  for(size_t i=0;i<hull.size();++i)if(cross2(hull[i],hull[(i+1)%hull.size()],q)<-1e-7)return false;
  return true;
}
// The return that stands for each fine cell. It is the same for every fit of a map update, and the fits of
// neighbouring places read almost the same cells, so each cell is looked up once. Repeated lookups would take
// about four fifths of the time of a fit.
class ObservedMap::GroundSamples {
 public:
  explicit GroundSamples(const ObservedMap& map)
      : map_(map), size_(std::min(.20,map.cfg_.ground_resolution/3.)),
        half_(int(std::ceil((NearbyGround::kRange+2*map.cfg_.ground_resolution+map.cfg_.ground_bootstrap_radius)/size_))),
        x0_(cell(map.body_.x())-half_), y0_(cell(map.body_.y())-half_), slot_(std::size_t(2*half_+1)*(2*half_+1),0) {}
  double size() const { return size_; }
  int cell(double v) const { return int(std::floor(v/size_)); }
  // The robot's own recent return, else the shared map's; null: neither. Valid until the next call.
  const GroundSample* any(int x,int y) {
    const int i=x-x0_,j=y-y0_,side=2*half_+1;
    if(i<0||j<0||i>=side||j>=side)return choose(x,y,outside_)?&outside_:nullptr;
    int& slot=slot_[std::size_t(i)*side+j];
    if(!slot) {
      GroundSample s;
      if(choose(x,y,s)){chosen_.push_back(s);slot=int(chosen_.size());}else slot=-1;
    }
    return slot<0?nullptr:&chosen_[slot-1];
  }
  const GroundSample* own(int x,int y) { const auto* s=any(x,y);return s&&!s->shared?s:nullptr; }
 private:
  bool choose(int x,int y,GroundSample& out) const {
    std::vector<GroundSample> recent;
    auto entry=map_.ground_samples_.find({x,y,0});
    if(entry!=map_.ground_samples_.end())
      for(const auto& sample:entry->second)if(map_.measurement_time_-sample.stamp<=map_.cfg_.ground_support_max_age)recent.push_back(sample);
    // The accumulated joint map has no per-point acquisition timestamps.
    // A fresh local return at the same XY cell therefore takes precedence;
    // otherwise a repeatedly republished, older low surface can bias the
    // lower-quartile fit against a newly observed higher floor or obstacle.
    if(recent.empty()) {
      auto shared=map_.shared_ground_samples_.find({x,y,0});
      if(shared!=map_.shared_ground_samples_.end() && map_.measurement_time_-shared->second.stamp<=map_.cfg_.ground_support_max_age)
        recent.push_back(shared->second);
    }
    if(recent.empty())return false;
    // Lower quartile rejects isolated elevated hits without preserving one
    // old downward outlier forever. The selected value is a real hit.
    std::sort(recent.begin(),recent.end(),[](const auto&a,const auto&b){return a.point.z()<b.point.z();});
    out=recent[recent.size()/4];
    return true;
  }
  const ObservedMap& map_;
  const double size_;
  const int half_,x0_,y0_;
  std::vector<int> slot_;                 // 0: not looked up, -1: none, else 1 + index in chosen_
  std::vector<GroundSample> chosen_;
  GroundSample outside_;
};
}  // namespace skid_aerial
