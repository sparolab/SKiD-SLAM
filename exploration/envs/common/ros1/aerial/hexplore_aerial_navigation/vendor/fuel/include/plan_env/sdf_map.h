#pragma once
// Hexplore adapter, not the upstream camera SDF map. A single observed map supplies
// both TARE and FUEL; unknown space and body/AGL checks have identical semantics.
#include <hexplore_aerial_navigation/observed_map.h>
#include <memory>
namespace fast_planner {
class SDFMap {
 public:
  enum { UNKNOWN = -1 };
  explicit SDFMap(const hexplore_aerial::ObservedMap* m) : map_(m) {}
  void setCurrentHeight(double height) { current_height_=height; }
  bool isInBox(const Eigen::Vector3d& p) const {
    return p.allFinite() && (p-map_->center()).norm() < map_->config().local_radius;
  }
  int getInflateOccupancy(const Eigen::Vector3d& p) const {
    return map_->bodyState(p,current_height_) == hexplore_aerial::ObservedMap::FREE ? 0 : 1;
  }
  int getOccupancy(const Eigen::Vector3d& p) const {
    return map_->bodyState(p,current_height_) == hexplore_aerial::ObservedMap::FREE ? 0 : UNKNOWN;
  }
  bool segmentFree(const Eigen::Vector3d& a, const Eigen::Vector3d& b) const {
    return map_->segmentFree(a,b,current_height_);
  }
  void getRegion(Eigen::Vector3d& origin, Eigen::Vector3d& size) const {
    origin.setConstant(-100000); size.setConstant(100000);
  }
 private:
  const hexplore_aerial::ObservedMap* map_;
  double current_height_=std::numeric_limits<double>::quiet_NaN();
};
}
