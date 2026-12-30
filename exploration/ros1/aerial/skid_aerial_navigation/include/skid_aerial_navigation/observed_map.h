#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <limits>
#include <memory>
#include <deque>
#include <string>
#include <algorithm>
#include <cmath>
#include <bitset>
#include <array>

namespace skid_aerial {
using Vec = Eigen::Vector3d;

// Keep the exact same swept-volume sampling for ordinary and batched queries.
template <typename IsFree>
bool sampleFreeSegment(const Vec& a, const Vec& b, double resolution, IsFree&& is_free) {
  if (!a.allFinite() || !b.allFinite()) return false;
  const int steps = std::max(1, int(std::ceil((b-a).norm()/(resolution*.25))));
  for (int i=0; i<=steps; ++i)
    if (!is_free(a+(b-a)*(double(i)/steps))) return false;
  return true;
}
struct Key {
  int x, y, z;
  bool operator==(const Key& k) const { return x == k.x && y == k.y && z == k.z; }
};
struct Hash {
  std::size_t operator()(const Key& k) const {
    // Identity integer hashes collapse nearby voxel coordinates into a few
    // hundred buckets. Mix all signed coordinates before the avalanche.
    uint64_t h=uint64_t(uint32_t(k.x))*0x9e3779b185ebca87ULL;
    h^=uint64_t(uint32_t(k.y))*0xc2b2ae3d27d4eb4fULL;
    h^=uint64_t(uint32_t(k.z))*0x165667b19e3779f9ULL;
    h^=h>>30;h*=0xbf58476d1ce4e5b9ULL;
    h^=h>>27;h*=0x94d049bb133111ebULL;
    return std::size_t(h^(h>>31));
  }
};
// Voxels in 16^3 blocks shared between the live map and its planning snapshots. Copying the store copies the
// block table only; a write to a block that a snapshot also holds clones that block first (copy on write). All
// copies and writes happen under the owner's map lock. Cloning the whole map instead takes up to 1.3 s of
// wall time over open ground and blocks scan integration for that long.
template <typename V>
class BlockVoxels {
 public:
  static constexpr int kBits = 4, kSide = 1<<kBits, kCount = kSide*kSide*kSide;
  const V* find(const Key& k) const {
    const auto b=blocks_.find(blockKey(k));
    if(b==blocks_.end()||!b->second->present[index(k)])return nullptr;
    return &b->second->voxels[index(k)];
  }
  bool contains(const Key& k) const { return find(k)!=nullptr; }
  // The voxel, default-constructed if absent.
  V& at(const Key& k) {
    auto& block=blocks_[blockKey(k)];
    if(!block)block=std::make_shared<Block>();
    else if(block.use_count()>1)block=std::make_shared<Block>(*block);
    const int i=index(k);
    if(!block->present[i]){block->present[i]=true;block->voxels[i]=V();++block->size;}
    return block->voxels[i];
  }
  template <typename F> void forEach(F&& f) const {
    for(const auto& b:blocks_) {
      const auto& block=*b.second;if(!block.size)continue;
      for(int i=0;i<kCount;++i)if(block.present[i])f(keyOf(b.first,i),block.voxels[i]);
    }
  }
  // classify(low, high) of a block's voxel key range: 0 keeps it, 1 drops it, 2 asks drop(key) per voxel.
  template <typename C, typename D> void eraseIf(C&& classify, D&& drop) {
    for(auto it=blocks_.begin();it!=blocks_.end();) {
      const Key low{it->first.x*kSide,it->first.y*kSide,it->first.z*kSide};
      const Key high{low.x+kSide-1,low.y+kSide-1,low.z+kSide-1};
      const int c=classify(low,high);
      if(c==1||!it->second->size){it=blocks_.erase(it);continue;}
      if(c==2) {
        bool any=false;
        for(int i=0;i<kCount&&!any;++i)any=it->second->present[i]&&drop(keyOf(it->first,i));
        if(any) {
          if(it->second.use_count()>1)it->second=std::make_shared<Block>(*it->second);
          auto& block=*it->second;
          for(int i=0;i<kCount;++i)if(block.present[i]&&drop(keyOf(it->first,i))){block.present[i]=false;--block.size;}
          if(!block.size){it=blocks_.erase(it);continue;}
        }
      }
      ++it;
    }
  }
 private:
  struct Block { std::array<V,kCount> voxels{}; std::bitset<kCount> present; int size = 0; };
  static Key blockKey(const Key& k) { return {k.x>>kBits,k.y>>kBits,k.z>>kBits}; }
  static int index(const Key& k) { return (k.x&(kSide-1))|((k.y&(kSide-1))<<kBits)|((k.z&(kSide-1))<<(2*kBits)); }
  static Key keyOf(const Key& b,int i) {
    return {b.x*kSide+(i&(kSide-1)),b.y*kSide+((i>>kBits)&(kSide-1)),b.z*kSide+(i>>(2*kBits))};
  }
  std::unordered_map<Key,std::shared_ptr<Block>,Hash> blocks_;
};
struct Ground {
  bool known = false;
  // Shared samples in this fit or its connection to the body make this
  // cache entry depend on the current shared-terrain snapshot.
  bool depends_on_shared = false;
  double z = std::numeric_limits<double>::quiet_NaN();
  double confidence = 0.0;
  Vec plane = Vec::Zero(); // z = ax + by + c
  double support_stamp = 0;
  std::shared_ptr<const std::vector<Eigen::Vector2d>> support_hull;
  double at(double x, double y) const { return plane.x()*x+plane.y()*y+plane.z(); }
};
// SKID_DRONE_NEARBY_GROUND: what the map remembers around the body, per ground cell: the ground there, and the top that
// stands on it (a car, a container). Both are measured planes, fitted by the rules of the ground under the body; an entry
// keeps its last value until its place is measured again or lies more than kRange from the body.
class NearbyGround {
 public:
  static constexpr double kRange = 6.;
  static constexpr double kStep = .25;      // a surface this much above or below the nearby ground is another surface
  struct Cell {
    Ground ground, top;
    double tested = -std::numeric_limits<double>::infinity();   // measurement time of the last fit tried here
  };
  // Centres the window on the body and drops what is now out of range.
  void moveTo(const Vec& body, double cell_size);
  void clear();
  bool empty() const { return !grounds_; }        // no ground is remembered
  Cell* find(const Key& k) { const int i=index(k); return i<0 ? nullptr : &cells_[i]; }
  const Cell* find(const Key& k) const { const int i=index(k); return i<0 ? nullptr : &cells_[i]; }
  void setGround(const Key& k, const Ground& g);  // an unknown one forgets the place
  void setTop(const Key& k, const Ground& g);
  // z at p of the nearest remembered ground, at most kRange away. `distance`: to the centre of its cell.
  bool height(const Vec& p, double& z, double* distance = nullptr) const;
  // The highest remembered top whose measured support contains p.
  bool top(const Vec& p, double& z) const;
  // z of the remembered ground if p itself lies in the support of a plane measured at `since` or later.
  bool measured(const Vec& p, double since, double& z) const;
  template <typename F> void forEach(F&& f) {     // f(key, cell, distance of the cell's centre from the body), in a fixed order
    for (std::size_t i=0; i<cells_.size(); ++i) {
      const Key k{low_.x+int(i)/side_, low_.y+int(i)%side_, 0};
      const double d=(centre(k)-body_).norm();
      if (d<=kRange) f(k, cells_[i], d);
    }
  }
  Eigen::Vector2d centre(const Key& k) const { return {(k.x+.5)*size_, (k.y+.5)*size_}; }
 private:
  int index(const Key& k) const {
    const int x=k.x-low_.x, y=k.y-low_.y;
    return x<0||y<0||x>=side_||y>=side_ ? -1 : x*side_+y;
  }
  Key keyAt(const Eigen::Vector2d& p) const { return {int(std::floor(p.x()/size_)), int(std::floor(p.y()/size_)), 0}; }
  std::vector<Cell> cells_;      // side_ x side_ cells from low_ on
  Key low_{0,0,0};
  int side_ = 0, grounds_ = 0;
  double size_ = 0.;
  Eigen::Vector2d body_ = Eigen::Vector2d::Zero();
};
// The heights the BODY may have at one place. The one rule for the start check, goals, paths, the check in flight, the
// recoveries and, through AerialStatus and QueryState, for the exploration bridge and the radio arrival.
struct HeightRange {
  bool known = false;       // false: no ground to count from, the rule for unknown ground applies (bodyState)
  bool measured = false;    // a surface is measured straight below, at z `below`
  bool over_top = false;    // that surface is a top standing on the ground the range counts from
  double ground = std::numeric_limits<double>::quiet_NaN(), below = std::numeric_limits<double>::quiet_NaN();
  double lowest = 0, highest = 0;     // above `ground`; lowest > highest: no height is allowed here
  double low() const { return ground+lowest; }
  double high() const { return ground+highest; }
  bool empty() const { return known && lowest>highest; }
  bool contains(double z) const { const double agl=z-ground; return !(agl<lowest-1e-6||agl>highest+1e-6); }
};
// What a path is judged with besides the range. `current`: the BODY height that stands in where no ground is known.
// The rest is the way out from a place that no climb and no descent leads away from (ObservedMap::heightException):
// nowhere farther outside the range than the body is (to 3 cm), nor lower than it if it is too low, nor higher if too high (to 5 cm).
struct PathHeights {
  double current = std::numeric_limits<double>::quiet_NaN();
  double under = 0, over = 0, body_z = std::numeric_limits<double>::quiet_NaN();
  PathHeights(double current_height = std::numeric_limits<double>::quiet_NaN()) : current(current_height) {}  // implicit: most callers only have the height
  bool exception() const { return under>0||over>0; }
  bool permit(const HeightRange& range, double z) const;
};
struct HeightReference {
  enum Mode : uint8_t { UNAVAILABLE = 0, MEASURED_GROUND = 1, CURRENT_HEIGHT = 2 };
  Mode mode = UNAVAILABLE;
  double z = std::numeric_limits<double>::quiet_NaN();
};
struct MapConfig {
  double resolution = .20, max_ray_length = 16, local_radius = 24;
  double body_radius = .55, body_half_height = .27;
  double min_agl = 1, nominal_agl = 2, max_agl = 3;
  double ground_resolution = .6, ground_fit_radius = 1.6, ground_bootstrap_radius = 3;
  double ground_max_slope = .58, ground_max_residual = .075;
  double ground_support_max_age = 3.;
  bool allow_unknown_ground = false;
  double current_height_tolerance = .20;
  // When enabled, observed-free 3-D paths may change height without a
  // ground fit. Bound each plan relative to its snapshot BODY height.
  bool allow_unknown_ground_vertical_motion = false;
  double unknown_ground_max_vertical_change = 5.;
  // Ignore a shared point inside the physical body at a recent measured pose.
  // Elsewhere in the current clearance envelope, shared occupancy is
  // overridden only by locally measured free space: either recent or anchored
  // to a continuously occupied body pose. Unknown and local hits stay blocked.
  bool shared_body_free_override = false;
  double shared_body_free_max_age = .75;
  // A body voxel can be hidden by the aircraft's own guards indefinitely
  // while hovering. Preserve its actual local free observation only while
  // the body remains near the pose where that observation was made.
  bool stationary_body_free_override = false;
  double stationary_body_anchor_max_distance = .15;
  bool stationary_body_anchor_recent_free = false;
  // SKID_DRONE_NEARBY_GROUND: heights count from the ground around the body, not from the top it is over (heightRange).
  bool nearby_ground = false;
};
class ObservedMap {
 public:
  enum State : uint8_t { UNKNOWN = 0, FREE = 1, OCCUPIED = 2, AGL_INVALID = 3 };
  explicit ObservedMap(const MapConfig& cfg = MapConfig()) : cfg_(cfg) {}
  struct PreparedScan {
    bool valid = false;
    Vec body = Vec::Zero();
    Eigen::Matrix3d body_rotation = Eigen::Matrix3d::Identity();
    double stamp = std::numeric_limits<double>::quiet_NaN();
    std::unordered_map<Key,Vec,Hash> ground;
    std::unordered_set<Key,Hash> hits, misses;
  };
  // Ray traversal depends only on the scan and fixed configuration. It can
  // be performed without holding the live map lock, then committed in order.
  static PreparedScan prepareScan(const MapConfig& cfg, const Vec& origin,
                 const std::vector<Vec>& endpoints, const Vec& body,
                 const std::vector<uint8_t>& beam_status,
                 const Eigen::Matrix3d& body_rotation, double measurement_stamp);
  void integratePrepared(const PreparedScan& scan);
  // One instantaneous sensor scan only; each free voxel has a real measured ray.
  void integrate(const Vec& origin, const std::vector<Vec>& endpoints, const Vec& body,
                 const std::vector<uint8_t>& beam_status = {},
                 const Eigen::Matrix3d& body_rotation = Eigen::Matrix3d::Identity(),
                 double measurement_stamp = std::numeric_limits<double>::quiet_NaN());
  // Classified measured points only; never raycast them into free space.
  void replaceSharedGround(const std::vector<Vec>& points, double stamp);
  void replaceSharedTerrain(const std::vector<Vec>& ground, const std::vector<Vec>& obstacles, double stamp);
  // A pose interpolated at the snapshot's stamp permits exact self-return
  // removal even when terrain analysis finishes after newer LiDAR scans.
  void replaceSharedTerrain(const std::vector<Vec>& ground, const std::vector<Vec>& obstacles, double stamp,
                            const Vec* body_at_stamp, const Eigen::Matrix3d* rotation_at_stamp);
  Ground ground(const Vec& point) const;
  // min_agl to max_agl above the measured ground straight below. With nearby_ground: over a top, min_agl above the top and
  // max_agl above the ground it stands on (nothing, if the top is too high for both); where nothing is measured below,
  // above the nearest ground within 6 m that the map remembers.
  HeightRange heightRange(const Vec& point) const;
  // `current` with, if the body is outside its range, what the way out may use.
  PathHeights heightException(const Vec& body, double current) const;
  // Unknown ground stays unknown. This is a flight-height reference, not terrain.
  HeightReference heightReference(const Vec& point) const;
  std::string groundDiagnostic(const Vec& point) const;
  // Planning uses observed terrain where available and the snapshot BODY height otherwise.
  State bodyState(const Vec& body, const PathHeights& heights = PathHeights()) const;
  // Execution rechecks the observed swept volume without imposing a new height reference.
  State bodyCollisionState(const Vec& body) const;
  // The voxels that keep bodyCollisionState(body) from being FREE at zero extra clearance.
  std::vector<Key> blockedBodyVoxels(const Vec& body) const;
  bool voxelOccupied(const Key& k) const;
  // Additional planning clearance; the ordinary measured-body check is unchanged.
  State bodyCollisionState(const Vec& body, double extra_clearance) const;
  // Diagnostic only: report which measured source blocks the clearance body.
  std::string bodyCollisionDiagnostic(const Vec& body) const;
  State occupancy(const Vec& point) const;
  bool segmentFree(const Vec& from, const Vec& to, const PathHeights& heights = PathHeights()) const;
  bool segmentCollisionFree(const Vec& from, const Vec& to) const;
  bool segmentCollisionFree(const Vec& from, const Vec& to, double extra_clearance) const;
  std::vector<Vec> occupiedPoints() const;
  std::vector<Vec> freePoints() const;
  std::vector<Vec> groundPoints() const;
  std::vector<Vec> frontierPoints() const;
  uint64_t revision() const { return revision_; }
  const MapConfig& config() const { return cfg_; }
  const Vec& center() const { return body_; }
  // Query-only copy: ground fits are immutable; raw fitting histories are not
  // needed by planners. The caller holds the live map lock only for this copy.
  std::shared_ptr<const ObservedMap> planningSnapshot() const { return planningSnapshot(0.); }
  std::shared_ptr<const ObservedMap> planningSnapshot(double extra_clearance) const {
    if(!std::isfinite(extra_clearance) || extra_clearance<0.) return {};
    MapConfig planning=cfg_;
    planning.body_radius+=extra_clearance;
    planning.body_half_height+=extra_clearance;
    auto copy=std::make_shared<ObservedMap>(planning);
    copy->body_=body_;copy->body_rotation_=body_rotation_;copy->revision_=revision_;copy->measurement_time_=measurement_time_;
    copy->voxels_=voxels_;copy->grounds_=grounds_;copy->nearby_=nearby_;copy->over_top_=over_top_;
    copy->body_free_anchors_=body_free_anchors_;
    copy->shared_obstacles_=shared_obstacles_;copy->shared_obstacle_stamp_=shared_obstacle_stamp_;
    return copy;
  }
  Key key(const Vec& p) const;
  Vec position(const Key& k) const;
 private:
  struct Voxel {
    float odds = 0;
    uint64_t observed = 0;
    double last_free_stamp = -std::numeric_limits<double>::infinity();
  };
  struct GroundSample { Vec point; double stamp; bool shared = false; };
  class GroundSamples;      // the samples that the fits of one map update share (src/ground_fit.h)
  // Places around the body measured anew per scan. A number, not a time: a replay gives the same map.
  static constexpr int kNearbyFits = 20;
  MapConfig cfg_;
  Vec body_ = Vec::Zero();
  Eigen::Matrix3d body_rotation_ = Eigen::Matrix3d::Identity();
  uint64_t revision_ = 0;
  double measurement_time_ = 0;
  std::size_t ground_refresh_cursor_ = 0;
  Ground last_body_ground_; // continuity reference only; never returned as fresh support
  BlockVoxels<Voxel> voxels_;
  // Sparse: at most the currently occupied clearance volume, not all rays.
  std::unordered_map<Key, Vec, Hash> body_free_anchors_;
  std::unordered_map<Key, std::deque<GroundSample>, Hash> ground_samples_;
  std::unordered_map<Key, GroundSample, Hash> shared_ground_samples_;
  std::unordered_set<Key, Hash> shared_obstacles_;
  double shared_obstacle_stamp_ = -std::numeric_limits<double>::infinity();
  std::unordered_map<Key, Ground, Hash> grounds_;
  NearbyGround nearby_;             // empty without cfg_.nearby_ground
  bool over_top_ = false;           // the surface that grounds_ holds is a top standing on nearby_
  Key groundKey(const Vec& p) const;
  bool sharedOccupied(const Key& k) const;
  Ground fitGround(GroundSamples& cells, const Vec& at, double radius, bool* insufficient = nullptr, double inner_radius = 0,
                   std::string* diagnostic = nullptr, bool include_shared = true) const;
  Ground fitTerrainGround(GroundSamples& cells, const Vec& at) const;
  // The ground under the body and what is connected to it, then (nearby_ground) what is remembered around it, with at
  // most `nearby_fits` places measured anew.
  void updateGround(int nearby_fits);
  void updateSurfaceBelow(GroundSamples& cells);
  void updateNearbyGround(GroundSamples& cells, int fits);
  void measureNearby(GroundSamples& cells, const Key& k);
  void rememberGround(GroundSamples& cells, const Key& k, const Ground& g);
  bool joinedToNearbyGround() const;
};
} // namespace skid_aerial
