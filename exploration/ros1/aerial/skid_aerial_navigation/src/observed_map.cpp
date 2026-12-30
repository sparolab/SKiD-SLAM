#include "ground_fit.h"
#include <skid_aerial_navigation/mid360_mount.h>
#include <plan_env/raycast.h>
#include <Eigen/Eigenvalues>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <sstream>

namespace skid_aerial {
Key ObservedMap::key(const Vec& p) const {
  return {int(std::floor(p.x()/cfg_.resolution)), int(std::floor(p.y()/cfg_.resolution)), int(std::floor(p.z()/cfg_.resolution))};
}
Vec ObservedMap::position(const Key& k) const {
  return cfg_.resolution * Vec(k.x+.5,k.y+.5,k.z+.5);
}
Key ObservedMap::groundKey(const Vec& p) const {
  return {int(std::floor(p.x()/cfg_.ground_resolution)), int(std::floor(p.y()/cfg_.ground_resolution)),0};
}
void ObservedMap::replaceSharedGround(const std::vector<Vec>& points, double stamp) {
  replaceSharedTerrain(points, {}, stamp);
}
void ObservedMap::replaceSharedTerrain(const std::vector<Vec>& points, const std::vector<Vec>& obstacles,
                                       double stamp) {
  replaceSharedTerrain(points,obstacles,stamp,nullptr,nullptr);
}
void ObservedMap::replaceSharedTerrain(const std::vector<Vec>& points, const std::vector<Vec>& obstacles,
                                       double stamp, const Vec* body_at_stamp,
                                       const Eigen::Matrix3d* rotation_at_stamp) {
  shared_ground_samples_.clear();
  shared_obstacles_.clear();
  shared_obstacle_stamp_ = -std::numeric_limits<double>::infinity();
  if (std::isfinite(stamp) && stamp <= measurement_time_ + 1.5 &&
      measurement_time_ - stamp <= cfg_.ground_support_max_age) {
    const double gr=std::min(.20,cfg_.ground_resolution/3.);
    for (const auto& p : points) {
      if (!p.allFinite() || (p-body_).head<2>().norm()>cfg_.local_radius ||
          p.z()>=body_.z()-cfg_.body_half_height-.03) continue;
      Key k{int(std::floor(p.x()/gr)),int(std::floor(p.y()/gr)),0};
      auto i=shared_ground_samples_.find(k);
      if(i==shared_ground_samples_.end()||p.z()<i->second.point.z())
        shared_ground_samples_[k]={p,std::min(stamp,measurement_time_),true};
    }
    for (const auto& p : obstacles) {
      if (!p.allFinite() || (p-body_).norm()>cfg_.local_radius) continue;
      // Other robots can put this drone's own guard or sensor housing into
      // their accumulated terrain. Exclude only the original shared point
      // inside the current physical model, not its whole inflated voxel or
      // the larger flight-clearance envelope. Local LiDAR hits still win.
      const bool matched_pose = body_at_stamp && rotation_at_stamp && body_at_stamp->allFinite() &&
                                rotation_at_stamp->allFinite();
      if (cfg_.shared_body_free_override &&
          ((matched_pose && aerialSelfReturn(rotation_at_stamp->transpose()*(p-*body_at_stamp))) ||
           (!matched_pose && std::isfinite(cfg_.shared_body_free_max_age) &&
            cfg_.shared_body_free_max_age >= 0 && stamp <= measurement_time_ + .1 &&
            measurement_time_ - stamp <= cfg_.shared_body_free_max_age &&
            aerialSelfReturn(body_rotation_.transpose()*(p-body_))))) continue;
      shared_obstacles_.insert(key(p));
    }
    shared_obstacle_stamp_=std::min(stamp,measurement_time_);
  }
  // A replacement invalidates every plane whose fit considered old shared
  // samples. Locally supported planes have their own measurement timestamps
  // and expiry, so clearing them on every 2 s joint-map crop would instead
  // make valid aerial viewpoints disappear until the cache grows back.
  for(auto it=grounds_.begin();it!=grounds_.end();)
    if(it->second.depends_on_shared || measurement_time_-it->second.support_stamp>cfg_.ground_support_max_age)
      it=grounds_.erase(it);else ++it;
  // A local fit is useful only while it remains connected to the body by
  // other retained local fits. A changed bridge must not leave a remote
  // patch looking like part of the current ground component.
  std::unordered_set<Key,Hash> connected;
  std::deque<Key> pending;
  const Key seed=groundKey(body_);
  if(grounds_.count(seed)){connected.insert(seed);pending.push_back(seed);}
  while(!pending.empty()) {
    const Key from=pending.front();pending.pop_front();
    const Ground& parent=grounds_.at(from);
    for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y) {
      if(!x&&!y)continue;
      const Key next{from.x+x,from.y+y,0};
      auto candidate=grounds_.find(next);
      if(candidate==grounds_.end()||connected.count(next))continue;
      const double px=(next.x+.5)*cfg_.ground_resolution,py=(next.y+.5)*cfg_.ground_resolution;
      const double first=parent.plane.x()*px+parent.plane.y()*py+parent.plane.z();
      const auto& plane=candidate->second.plane;
      const double second=plane.x()*px+plane.y()*py+plane.z();
      if(std::abs(first-second)>=.18+cfg_.ground_max_slope*cfg_.ground_resolution*.5)continue;
      connected.insert(next);pending.push_back(next);
    }
  }
  for(auto it=grounds_.begin();it!=grounds_.end();)
    if(!connected.count(it->first))it=grounds_.erase(it);else ++it;
  ++revision_;
  updateGround(0);
}
bool ObservedMap::sharedOccupied(const Key& k) const {
  if (measurement_time_-shared_obstacle_stamp_>cfg_.ground_support_max_age || !shared_obstacles_.count(k))
    return false;
  if (cfg_.shared_body_free_override && std::isfinite(cfg_.shared_body_free_max_age) &&
      cfg_.shared_body_free_max_age >= 0 && body_.allFinite()) {
    const double dx=std::max({k.x*cfg_.resolution-body_.x(),body_.x()-(k.x+1)*cfg_.resolution,0.});
    const double dy=std::max({k.y*cfg_.resolution-body_.y(),body_.y()-(k.y+1)*cfg_.resolution,0.});
    const bool intersects_body = dx*dx+dy*dy <= cfg_.body_radius*cfg_.body_radius &&
        k.z*cfg_.resolution <= body_.z()+cfg_.body_half_height &&
        (k.z+1)*cfg_.resolution >= body_.z()-cfg_.body_half_height;
    const auto* local=voxels_.find(k);
    if (intersects_body && local && local->odds<=-.2f &&
        local->last_free_stamp<=measurement_time_) {
      const bool recent=measurement_time_-local->last_free_stamp<=cfg_.shared_body_free_max_age;
      const auto anchor=body_free_anchors_.find(k);
      const bool stationary=cfg_.stationary_body_free_override &&
          std::isfinite(cfg_.stationary_body_anchor_max_distance) &&
          cfg_.stationary_body_anchor_max_distance>=0 && anchor!=body_free_anchors_.end() &&
          (body_-anchor->second).norm()<=cfg_.stationary_body_anchor_max_distance;
      if(recent || stationary)return false;
    }
  }
  return true;
}
void ObservedMap::integrate(const Vec& origin, const std::vector<Vec>& endpoints, const Vec& body, const std::vector<uint8_t>& beam_status, const Eigen::Matrix3d& body_rotation, double measurement_stamp) {
  integratePrepared(prepareScan(cfg_,origin,endpoints,body,beam_status,body_rotation,measurement_stamp));
}
ObservedMap::PreparedScan ObservedMap::prepareScan(const MapConfig& cfg, const Vec& origin,
    const std::vector<Vec>& endpoints, const Vec& body, const std::vector<uint8_t>& beam_status,
    const Eigen::Matrix3d& body_rotation, double measurement_stamp) {
  PreparedScan scan;scan.body=body;scan.body_rotation=body_rotation;scan.stamp=measurement_stamp;
  if (!origin.allFinite() || !body.allFinite() || !body_rotation.allFinite()) return scan;
  scan.valid=true;
  const ObservedMap geometry(cfg);
  std::unordered_set<Key,Hash> traced;
  RayCaster ray;
  for (std::size_t index=0;index<endpoints.size();++index) {
    const auto& p=endpoints[index];
    if(!beam_status.empty()&&(index>=beam_status.size()||(beam_status[index]!=1&&beam_status[index]!=2)))continue;
    if (!p.allFinite()) continue;
    Vec d=p-origin;
    const double distance=d.norm();
    if (!std::isfinite(distance) || distance < .05) continue;
    // Exact modeled self geometry plus 1 cm measurement tolerance. Only the
    // measured segment before a self hit is integrated; never raycast beyond it.
    const Vec self=body_rotation.transpose()*(p-body);
    const bool self_hit=aerialSelfReturn(self);
    const bool clipped=distance>cfg.max_ray_length;
    const bool measured_hit=beam_status.empty()||beam_status[index]==1;
    const bool hit=measured_hit&&!clipped&&!self_hit;
    Vec end=clipped ? origin+d*(cfg.max_ray_length/distance) : p;
    Key endpoint=geometry.key(end);
    if (traced.insert(endpoint).second) {
      // A finite ray crosses at most the Manhattan distance between endpoint
      // cells. Keep its free updates transactional: a numeric traversal fault
      // cannot allocate unbounded memory or clear cells beyond the measured ray.
      const Key start=geometry.key(origin);
      const int bound=std::abs(endpoint.x-start.x)+std::abs(endpoint.y-start.y)+std::abs(endpoint.z-start.z);
      std::vector<Key> cells;cells.reserve(bound);
      bool complete=start==endpoint;
      if(ray.setInput(origin/cfg.resolution,end/cfg.resolution)) {
        Vec cell;
        for(int step=0;step<=bound;++step) {
          const bool more=ray.step(cell);
          if(!cell.allFinite())break;
          const Key k{int(cell.x()),int(cell.y()),int(cell.z())};
          if(!more){complete=ray.reachedEnd()&&k==endpoint;break;}
          if(k.x<std::min(start.x,endpoint.x)||k.x>std::max(start.x,endpoint.x)||
             k.y<std::min(start.y,endpoint.y)||k.y>std::max(start.y,endpoint.y)||
             k.z<std::min(start.z,endpoint.z)||k.z>std::max(start.z,endpoint.z))break;
          cells.push_back(k);
        }
      }
      if(!complete)continue;
      scan.misses.insert(cells.begin(),cells.end());
    }
    if (hit) scan.hits.insert(endpoint);
    if (hit && p.z()<body.z()-cfg.body_half_height-.03) {
      const double gr=std::min(.20,cfg.ground_resolution/3.);
      Key gk{int(std::floor(p.x()/gr)),int(std::floor(p.y()/gr)),0};
      auto it=scan.ground.find(gk);
      if (it==scan.ground.end() || p.z()<it->second.z()) scan.ground[gk]=p;
    }
  }
  return scan;
}
void ObservedMap::integratePrepared(const PreparedScan& scan) {
  if(!scan.valid)return;
  ++revision_;
  // Production callers pass the original sensor acquisition time. The logical
  // clock is only for standalone deterministic sensor tests.
  const double measurement_stamp=std::isfinite(scan.stamp)?scan.stamp:measurement_time_+.1;
  const Vec& body=scan.body;
  // A delayed upper scan can arrive after a newer lower scan. Preserve the
  // latest BODY reference used by the unknown-ground height policy.
  if(measurement_stamp>=measurement_time_){body_=body;body_rotation_=scan.body_rotation;}
  measurement_time_=std::max(measurement_time_,measurement_stamp);
  // A stationary-body exception must never reappear after leaving and later
  // returning to an old pose, and an out-of-order scan cannot extend it.
  if(cfg_.stationary_body_free_override && std::isfinite(cfg_.stationary_body_anchor_max_distance) &&
     cfg_.stationary_body_anchor_max_distance>=0) {
    for(auto it=body_free_anchors_.begin();it!=body_free_anchors_.end();)
      if((body_-it->second).norm()>cfg_.stationary_body_anchor_max_distance)
        it=body_free_anchors_.erase(it);else ++it;
  } else body_free_anchors_.clear();
  // One actual lowest hit per XY cell per instantaneous scan, followed by a
  // bounded recent history. An old low return is never an immutable floor.
  for(const auto& entry:scan.ground) {
    auto& history=ground_samples_[entry.first];
    history.push_back({entry.second,measurement_stamp});
    std::sort(history.begin(),history.end(),[](const auto&a,const auto&b){return a.stamp<b.stamp;});
    while(!history.empty()&&(history.size()>9||measurement_time_-history.front().stamp>cfg_.ground_support_max_age))history.pop_front();
  }
  // One update per voxel per instantaneous scan; hit always wins a miss from
  // another beam in this scan. No clearing beyond the first physical return.
  for (const auto& k : scan.misses) {
    if (scan.hits.count(k)) continue;
    auto& v=voxels_.at(k); v.odds=std::max(-3.f,v.odds-.4f); v.observed=revision_;
    v.last_free_stamp=std::max(v.last_free_stamp,measurement_stamp);
    if(cfg_.stationary_body_free_override && measurement_stamp>=measurement_time_ &&
       v.odds<=-.2f) {
      const double dx=std::max({k.x*cfg_.resolution-body.x(),body.x()-(k.x+1)*cfg_.resolution,0.});
      const double dy=std::max({k.y*cfg_.resolution-body.y(),body.y()-(k.y+1)*cfg_.resolution,0.});
      if(dx*dx+dy*dy<=cfg_.body_radius*cfg_.body_radius &&
         k.z*cfg_.resolution<=body.z()+cfg_.body_half_height &&
         (k.z+1)*cfg_.resolution>=body.z()-cfg_.body_half_height)
        body_free_anchors_[k]=body;
    }
  }
  for (const auto& k : scan.hits) {
    auto& v=voxels_.at(k); v.odds=std::min(3.f,std::max(.85f,v.odds+.85f)); v.observed=revision_;
    body_free_anchors_.erase(k);
  }
  // The moving body can enter a recently ray-cleared voxel just before a
  // stop, after which its own housing hides that voxel from both sensors.
  // Remember that measured free evidence at the current pose, never unknown
  // voxels or local hits. Movement beyond the configured anchor invalidates
  // it, and old free evidence cannot create a new anchor.
  if (cfg_.stationary_body_free_override && cfg_.stationary_body_anchor_recent_free &&
      std::isfinite(cfg_.shared_body_free_max_age) && cfg_.shared_body_free_max_age>=0 &&
      measurement_stamp>=measurement_time_) {
    const Key low=key(body-Vec(cfg_.body_radius,cfg_.body_radius,cfg_.body_half_height));
    const Key high=key(body+Vec(cfg_.body_radius,cfg_.body_radius,cfg_.body_half_height));
    for(int x=low.x;x<=high.x;++x)for(int y=low.y;y<=high.y;++y)for(int z=low.z;z<=high.z;++z) {
      const Key k{x,y,z};
      const double dx=std::max({x*cfg_.resolution-body.x(),body.x()-(x+1)*cfg_.resolution,0.});
      const double dy=std::max({y*cfg_.resolution-body.y(),body.y()-(y+1)*cfg_.resolution,0.});
      if(dx*dx+dy*dy>cfg_.body_radius*cfg_.body_radius || body_free_anchors_.count(k))continue;
      const auto* local=voxels_.find(k);
      if(local && local->odds<=-.2f &&
         local->last_free_stamp<=measurement_time_ &&
         measurement_time_-local->last_free_stamp<=cfg_.shared_body_free_max_age)
        body_free_anchors_[k]=body;
    }
  }
  if (revision_%20==0) {
    // A voxel is dropped when its centre lies beyond local_radius. Decided per block where the whole block is
    // inside or outside.
    const double r=cfg_.local_radius,res=cfg_.resolution;
    voxels_.eraseIf([&](const Key& lo,const Key& hi){
      Vec near,far;
      for(int a=0;a<3;++a) {
        const double l=((a==0?lo.x:a==1?lo.y:lo.z)+.5)*res,u=((a==0?hi.x:a==1?hi.y:hi.z)+.5)*res,b=body[a];
        near[a]=std::min(std::max(b,l),u);far[a]=std::abs(b-l)>std::abs(b-u)?l:u;
      }
      if((near-body).norm()>r)return 1;
      if((far-body).norm()<=r)return 0;
      return 2;
    },[&](const Key& k){return (position(k)-body).norm()>r;});
    for(auto it=ground_samples_.begin();it!=ground_samples_.end();) {
      auto& history=it->second;
      while(!history.empty()&&measurement_time_-history.front().stamp>cfg_.ground_support_max_age)history.pop_front();
      if(history.empty()||(history.back().point-body).head<2>().norm()>cfg_.local_radius) it=ground_samples_.erase(it); else ++it;
    }
    for(auto it=grounds_.begin();it!=grounds_.end();) {
      Vec p((it->first.x+.5)*cfg_.ground_resolution,(it->first.y+.5)*cfg_.ground_resolution,body.z());
      if((p-body).norm()>cfg_.local_radius) it=grounds_.erase(it); else ++it;
    }
  }
  updateGround(kNearbyFits);
}

namespace {
std::vector<Eigen::Vector2d> supportHull(std::vector<Eigen::Vector2d> points) {
  if(points.size()<6) return {};
  std::sort(points.begin(),points.end(),[](const Eigen::Vector2d&a,const Eigen::Vector2d&b){return a.x()<b.x()||(a.x()==b.x()&&a.y()<b.y());});
  std::vector<Eigen::Vector2d> hull;
  for(auto& p:points) { while(hull.size()>1&&cross2(hull[hull.size()-2],hull.back(),p)<=0)hull.pop_back();hull.push_back(p); }
  auto lower=hull.size();
  for(int i=int(points.size())-2;i>=0;--i) { auto p=points[i];while(hull.size()>lower&&cross2(hull[hull.size()-2],hull.back(),p)<=0)hull.pop_back();hull.push_back(p); }
  if(hull.size()<4)return {};
  hull.pop_back();
  return hull;
}
}
Ground ObservedMap::fitGround(GroundSamples& cells,const Vec& at,double radius,bool* insufficient,double inner_radius,
                              std::string* diagnostic,bool include_shared) const {
  Ground unknown;
  std::vector<GroundSample> samples;
  auto fail=[&](const std::string& why){if(diagnostic)*diagnostic=why+";samples="+std::to_string(samples.size());return unknown;};
  if(insufficient)*insufficient=false;
  const double gr=cells.size();
  // When current local returns already support a valid enclosing plane, do
  // not let a larger historical map outvote that plane just because it has
  // more occupied cells. If local support is insufficient, the normal mixed
  // fit below may still use the shared map to fill the sensor's blind area.
  if(include_shared && !shared_ground_samples_.empty()) {
    int local_cells=0;
    for(int x=int(std::floor((at.x()-radius)/gr));x<=int(std::floor((at.x()+radius)/gr)) && local_cells<12;++x)
      for(int y=int(std::floor((at.y()-radius)/gr));y<=int(std::floor((at.y()+radius)/gr)) && local_cells<12;++y) {
        if(!cells.own(x,y))continue;
        for(const auto& sample:ground_samples_.at({x,y,0})) {
          const double d2=(sample.point-at).head<2>().squaredNorm();
          if(measurement_time_-sample.stamp<=cfg_.ground_support_max_age &&
             d2<=radius*radius && d2>=inner_radius*inner_radius) {++local_cells;break;}
        }
      }
    if(local_cells>=12) {
      std::string local_diagnostic;
      Ground local=fitGround(cells,at,radius,nullptr,inner_radius,diagnostic?&local_diagnostic:nullptr,false);
      if(local.known) {
        if(diagnostic)*diagnostic="local_only;"+local_diagnostic;
        return local;
      }
    }
  }
  for(int x=int(std::floor((at.x()-radius)/gr));x<=int(std::floor((at.x()+radius)/gr));++x)
    for(int y=int(std::floor((at.y()-radius)/gr));y<=int(std::floor((at.y()+radius)/gr));++y) {
      const auto* chosen=include_shared?cells.any(x,y):cells.own(x,y);
      if(!chosen)continue;
      const auto& sample=*chosen;
      const double distance2=(sample.point-at).head<2>().squaredNorm();
      if(distance2<=radius*radius&&distance2>=inner_radius*inner_radius)samples.push_back(sample);
    }
  if(samples.size()<12){if(insufficient)*insufficient=true;return fail("insufficient");}
  // Deterministic RANSAC over actual lowest returns in fine XY cells. Intensity,
  // environment meshes, spawn coordinates and Gazebo truth never enter here.
  uint32_t rng=5381;
  auto draw=[&](){rng=1664525*rng+1013904223;return rng%samples.size();};
  std::vector<GroundSample> best;
  double best_z=std::numeric_limits<double>::infinity();
  for(int trial=0;trial<40;++trial) {
    const Vec a=samples[draw()].point,b=samples[draw()].point,c=samples[draw()].point;
    Vec n=(b-a).cross(c-a);
    if(n.norm()<.01||std::abs(n.z())/n.norm()<1./std::sqrt(1+cfg_.ground_max_slope*cfg_.ground_max_slope))continue;
    const Vec plane(-n.x()/n.z(),-n.y()/n.z(),n.dot(a)/n.z());
    double z=plane.x()*at.x()+plane.y()*at.y()+plane.z();
    // Ground is a measured lower surface, not a desired flight height. Keeping
    // min_agl here would censor the correct floor precisely during a violation.
    if(z>body_.z()-cfg_.body_half_height-.03)continue;
    const auto inlier=[&](const GroundSample& sample){const auto& p=sample.point;return std::abs(p.z()-plane.x()*p.x()-plane.y()*p.y()-plane.z())<cfg_.ground_max_residual;};
    const std::size_t inliers=std::count_if(samples.begin(),samples.end(),inlier);
    if(inliers>best.size() || (inliers==best.size()&&z<best_z)) {
      best.clear();std::copy_if(samples.begin(),samples.end(),std::back_inserter(best),inlier);best_z=z;
    }
  }
  if(best.size()<12 || best.size()<samples.size()/3)return fail("no_plane;inliers="+std::to_string(best.size()));
  Eigen::Matrix3d a=Eigen::Matrix3d::Zero();Vec b=Vec::Zero();
  std::vector<Eigen::Vector2d> support;
  double support_stamp=measurement_time_;
  for(const auto& sample:best){const auto& p=sample.point;Vec row(p.x()-at.x(),p.y()-at.y(),1);a+=row*row.transpose();b+=row*p.z();support.emplace_back(p.head<2>());support_stamp=std::min(support_stamp,sample.stamp);}
  auto hull=supportHull(std::move(support));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(a);
  if(eig.eigenvalues()[0]<.03){if(insufficient)*insufficient=true;return fail("degenerate_support");}
  if(!insideSupport(hull,at.head<2>())){if(insufficient)*insufficient=true;return fail("outside_support_hull;inliers="+std::to_string(best.size()));}
  Vec local=a.ldlt().solve(b);
  if(!local.allFinite() || local.head<2>().norm()>cfg_.ground_max_slope)return fail("slope_or_nonfinite");
  double residual=0;
  for(const auto& sample:best){const auto& p=sample.point;residual+=std::pow(p.z()-local.x()*(p.x()-at.x())-local.y()*(p.y()-at.y())-local.z(),2);}
  residual=std::sqrt(residual/best.size());
  if(residual>cfg_.ground_max_residual*.75)return fail("residual="+std::to_string(residual));
  Ground g;g.known=true;g.z=local.z();g.plane=Vec(local.x(),local.y(),local.z()-local.x()*at.x()-local.y()*at.y());
  g.depends_on_shared=std::any_of(samples.begin(),samples.end(),[](const auto& sample){return sample.shared;});
  g.confidence=std::min(1.,best.size()/30.)*std::max(0.,1.-residual/cfg_.ground_max_residual);
  if(g.confidence<.60)return fail("confidence="+std::to_string(g.confidence));
  g.support_stamp=support_stamp;g.support_hull=std::make_shared<const std::vector<Eigen::Vector2d>>(std::move(hull));
  if(diagnostic)*diagnostic="known;z="+std::to_string(g.z)+";inliers="+std::to_string(best.size())+";samples="+std::to_string(samples.size());
  return g;
}
Ground ObservedMap::fitTerrainGround(GroundSamples& cells,const Vec& p) const {
  // A single 3.2 m diameter plane can reject gently curved measured terrain.
  // Retry smaller patches with the SAME sample count, slope, residual,
  // confidence and enclosing-support requirements. No height is fabricated.
  bool sparse=false;
  Ground g=fitGround(cells,p,cfg_.ground_fit_radius,&sparse);
  if(g.known)return g;
  for(double scale:{.75,.5}) {
    const double radius=cfg_.ground_fit_radius*scale;
    if(radius<cfg_.body_radius+cfg_.ground_resolution*.25)continue;
    g=fitGround(cells,p,radius);
    if(g.known)return g;
  }
  // Real surrounding returns can close a narrow sensor's nadir/support gap.
  // An actually one-sided wide scan still fails the convex-hull requirement.
  return sparse?fitGround(cells,p,cfg_.ground_bootstrap_radius):Ground();
}
std::string ObservedMap::groundDiagnostic(const Vec& p) const {
  if(!p.allFinite())return "nonfinite_query";
  std::ostringstream s;s<<"p="<<p.transpose()<<";time="<<measurement_time_;
  const auto resolved=ground(p);s<<";resolved_known="<<resolved.known<<";resolved_z="<<resolved.z;
  const auto it=grounds_.find(groundKey(p));
  if(it==grounds_.end())s<<";cache=missing";
  else s<<";cache_age="<<measurement_time_-it->second.support_stamp<<";hull="<<(it->second.support_hull&&insideSupport(*it->second.support_hull,p.head<2>()));
  std::string local,wide;
  GroundSamples cells(*this);
  fitGround(cells,p,cfg_.ground_fit_radius,nullptr,0,&local);
  fitGround(cells,p,cfg_.ground_bootstrap_radius,nullptr,0,&wide);
  s<<";local={"<<local<<"};wide={"<<wide<<"}";
  return s.str();
}
void ObservedMap::updateGround(int nearby_fits) {
  GroundSamples cells(*this);
  updateSurfaceBelow(cells);
  if(cfg_.nearby_ground)updateNearbyGround(cells,nearby_fits);
}
void ObservedMap::updateSurfaceBelow(GroundSamples& cells) {
  // Only bootstrap directly under the physical body from a surrounding measured
  // lower surface. Later patches must connect to this component with bounded
  // elevation/slope; isolated roofs, vehicle tops and unseen ground are rejected.
  const Key seed=groundKey(body_);
  for(auto it=grounds_.begin();it!=grounds_.end();) {
    if(measurement_time_-it->second.support_stamp>cfg_.ground_support_max_age)it=grounds_.erase(it);else ++it;
  }
  Ground current=fitTerrainGround(cells,body_);
  auto previous=grounds_.find(seed);
  if(current.known) {
    bool correction=false;
    if(last_body_ground_.known) {
      const auto& p=last_body_ground_.plane;
      correction=std::abs(current.z-(p.x()*body_.x()+p.y()*body_.y()+p.z()))>.25;
    }
    if(correction) {
      // A raised isolated top may fit the local patch just as well as a floor.
      // A large correction additionally needs fresh surrounding real hits on
      // the same surface, outside the local fit. Keep the old reference solely
      // to prevent repeated UNKNOWN/rebootstrap cycles bypassing this check.
      Ground surrounding=fitGround(cells,body_,cfg_.ground_bootstrap_radius,nullptr,cfg_.ground_fit_radius);
      grounds_.clear();
      if(!surrounding.known||std::abs(surrounding.z-current.z)>.18||
         (surrounding.plane-current.plane).head<2>().norm()>.2)return;
    }
    grounds_[seed]=current;last_body_ground_=current;
  } else if(previous!=grounds_.end()) {
    // A body patch cannot stay known from stale or newly one-sided evidence.
    grounds_.erase(previous);
  }
  if(grounds_.empty())return;
  std::vector<std::pair<double,Key>> candidates;
  const int range=int(std::ceil(6./cfg_.ground_resolution));
  for(int x=-range;x<=range;++x)for(int y=-range;y<=range;++y) {
    Key k{seed.x+x,seed.y+y,0};Vec p((k.x+.5)*cfg_.ground_resolution,(k.y+.5)*cfg_.ground_resolution,body_.z());
    candidates.push_back({(p-body_).squaredNorm(),k});
  }
  std::sort(candidates.begin(),candidates.end(),[](const auto&a,const auto&b){return a.first<b.first;});
  // Re-fit a bounded rotating subset. An early mixed/noisy plane is not an
  // immutable terrain oracle: new measured support can correct it or make it
  // unknown, which immediately invalidates dependent flight trajectories.
  if(!candidates.empty()) {
    for(int n=0;n<20;++n) {
      const auto& item=candidates[ground_refresh_cursor_++%candidates.size()];
      if(item.second==seed)continue; // freshly fitted at the actual body XY above
      auto existing=grounds_.find(item.second);if(existing==grounds_.end())continue;
      Vec p((item.second.x+.5)*cfg_.ground_resolution,(item.second.y+.5)*cfg_.ground_resolution,body_.z());
      Ground updated=fitTerrainGround(cells,p);
      if(!updated.known){grounds_.erase(existing);continue;}
      double old_z=existing->second.plane.x()*p.x()+existing->second.plane.y()*p.y()+existing->second.plane.z();
      if(std::abs(updated.z-old_z)>.25){grounds_.erase(existing);continue;}
      // A locally refitted patch may still be connected to the body only via
      // older shared-derived patches. Keep that dependency until the region
      // is rebuilt from the current body component.
      updated.depends_on_shared = updated.depends_on_shared || existing->second.depends_on_shared;
      existing->second=updated;
    }
  }
  int tested=0;
  for(const auto& item:candidates) {
    const Key k=item.second;
    if(grounds_.count(k))continue;
    bool has_neighbor=false;
    for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)if(grounds_.count({k.x+x,k.y+y,0}))has_neighbor=true;
    if(!has_neighbor)continue;
    if(++tested>40)break;
    Vec p((k.x+.5)*cfg_.ground_resolution,(k.y+.5)*cfg_.ground_resolution,body_.z());
    Ground g=fitTerrainGround(cells,p);
    if(!g.known)continue;
    bool connected=false, connected_without_shared=false;
    for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y) {
      auto prev=grounds_.find({k.x+x,k.y+y,0});if(prev==grounds_.end())continue;
      double expected=prev->second.plane.x()*p.x()+prev->second.plane.y()*p.y()+prev->second.plane.z();
      // Small slope changes are permitted, steps/overhanging independent tops are not.
      if(std::abs(g.z-expected)<.18+cfg_.ground_max_slope*cfg_.ground_resolution*.5) {
        connected=true;
        if(!prev->second.depends_on_shared)connected_without_shared=true;
      }
    }
    if(connected) {
      g.depends_on_shared = g.depends_on_shared || !connected_without_shared;
      grounds_[k]=g;
    }
  }
}
Ground ObservedMap::ground(const Vec& p) const {
  if(!p.allFinite())return Ground();
  const Key cell=groundKey(p);
  const auto supported=[&](const Key& k) {
    auto it=grounds_.find(k);if(it==grounds_.end())return Ground();
    Ground g=it->second;
    if(measurement_time_-g.support_stamp>cfg_.ground_support_max_age||!g.support_hull||
       !insideSupport(*g.support_hull,p.head<2>()))return Ground();
    g.z=g.plane.x()*p.x()+g.plane.y()*p.y()+g.plane.z();return g;
  };
  Ground g=supported(cell);if(g.known)return g;
  // Cache cells index overlapping measured patches, not exclusive terrain
  // ownership. A body-centered fit can cover only part of its own cell; use a
  // fresh connected neighbour ONLY when its actual inlier hull contains p.
  // This neither extrapolates a plane nor retains expired/one-sided support.
  double closest=std::numeric_limits<double>::infinity();
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)if(x||y) {
    const Key k{cell.x+x,cell.y+y,0};Ground candidate=supported(k);
    const double distance=std::pow((k.x+.5)*cfg_.ground_resolution-p.x(),2)+
                          std::pow((k.y+.5)*cfg_.ground_resolution-p.y(),2);
    if(candidate.known&&distance<closest){g=candidate;closest=distance;}
  }
  return g;
}
ObservedMap::State ObservedMap::occupancy(const Vec& p) const {
  const Key k=key(p);
  if(sharedOccupied(k))return OCCUPIED;
  const auto* it=voxels_.find(k);
  if(!it)return UNKNOWN;
  if(it->odds>=.7f)return OCCUPIED;
  if(it->odds<=-.2f)return FREE;
  return UNKNOWN;
}
HeightRange ObservedMap::heightRange(const Vec& p) const {
  HeightRange range;
  if(!p.allFinite())return range;
  const auto from=[&](double z){range.known=true;range.ground=z;range.lowest=cfg_.min_agl;range.highest=cfg_.max_agl;};
  const Ground g=ground(p);
  if(g.known){range.measured=true;range.below=g.z;}
  if(!cfg_.nearby_ground) {
    if(g.known)from(g.z);
    return range;
  }
  double z=0,near=0;
  bool on_top=g.known&&over_top_;
  if(nearby_.top(p,z)&&(!g.known||z>g.z)){range.measured=on_top=true;range.below=z;}
  if(!nearby_.height(p,near)) {
    if(range.measured)from(range.below);        // nothing it could stand on is known: it is the ground, as without the switch
    return range;
  }
  if(on_top&&range.below-near>NearbyGround::kStep) {
    from(near);range.over_top=true;range.lowest=range.below-near+cfg_.min_agl;
  } else if(g.known)from(g.z);
  else {
    if(nearby_.measured(p,measurement_time_-cfg_.ground_support_max_age,z)){range.measured=true;range.below=z;}
    if(range.measured||cfg_.allow_unknown_ground)from(near);
  }
  return range;
}
PathHeights ObservedMap::heightException(const Vec& body,double current) const {
  PathHeights heights(current);
  const HeightRange range=heightRange(body);
  if(!range.known||range.contains(body.z()))return heights;
  heights.under=std::max(0.,range.low()-body.z());heights.over=std::max(0.,body.z()-range.high());
  heights.body_z=body.z();
  return heights;
}
bool PathHeights::permit(const HeightRange& range,double z) const {
  if(range.contains(z))return true;
  if(!exception())return false;
  // A few centimetres: the range moves with every fit of the surfaces it counts from, and a flown path has its own error.
  const double low=range.low()-z,high=z-range.high();
  return (low<=1e-6||(under>0&&low<=under+.03&&z>=body_z-.05))&&(high<=1e-6||(over>0&&high<=over+.03&&z<=body_z+.05));
}
HeightReference ObservedMap::heightReference(const Vec& p) const {
  if(!p.allFinite())return {};
  const HeightRange range=heightRange(p);
  if(range.known&&!cfg_.nearby_ground)return {HeightReference::MEASURED_GROUND,range.ground+cfg_.nominal_agl};
  if(range.empty())return {};
  if(range.known)return {HeightReference::MEASURED_GROUND,std::min(std::max(range.ground+cfg_.nominal_agl,range.low()),range.high())};
  if(cfg_.allow_unknown_ground&&revision_&&std::isfinite(cfg_.current_height_tolerance)&&cfg_.current_height_tolerance>=0)
    return {HeightReference::CURRENT_HEIGHT,body_.z()};
  return {};
}
ObservedMap::State ObservedMap::bodyState(const Vec& p,const PathHeights& heights) const {
  if(!p.allFinite())return UNKNOWN;
  const HeightRange range=heightRange(p);
  if(range.known) {
    if(!heights.permit(range,p.z()))return AGL_INVALID;
  } else {
    const auto reference=heightReference(p);
    if(reference.mode!=HeightReference::CURRENT_HEIGHT)return UNKNOWN;
    const double current_height=std::isnan(heights.current)?reference.z:heights.current;
    const double limit=cfg_.allow_unknown_ground_vertical_motion ?
        cfg_.unknown_ground_max_vertical_change : cfg_.current_height_tolerance;
    if(!std::isfinite(current_height)||!std::isfinite(limit)||limit<0||
       std::abs(p.z()-current_height)>limit+1e-6)return AGL_INVALID;
  }
  return bodyCollisionState(p);
}
ObservedMap::State ObservedMap::bodyCollisionState(const Vec& p) const {
  return bodyCollisionState(p,0.);
}
ObservedMap::State ObservedMap::bodyCollisionState(const Vec& p,double extra_clearance) const {
  if(!p.allFinite()||!std::isfinite(extra_clearance)||extra_clearance<0.)return UNKNOWN;
  const double radius=cfg_.body_radius+extra_clearance, half_height=cfg_.body_half_height+extra_clearance;
  const Key low=key(p-Vec(radius,radius,half_height));
  const Key high=key(p+Vec(radius,radius,half_height));
  bool unknown=false;
  for(int x=low.x;x<=high.x;++x)for(int y=low.y;y<=high.y;++y)for(int z=low.z;z<=high.z;++z) {
    // Exact cylinder/axis-aligned voxel XY intersection. Every touched voxel
    // must be observed free, including boundary cells; no center-only shortcut.
    double dx=std::max({x*cfg_.resolution-p.x(),p.x()-(x+1)*cfg_.resolution,0.});
    double dy=std::max({y*cfg_.resolution-p.y(),p.y()-(y+1)*cfg_.resolution,0.});
    if(dx*dx+dy*dy>radius*radius)continue;
    const Key k{x,y,z};
    if(sharedOccupied(k))return OCCUPIED;
    const auto* it=voxels_.find(k);
    if(it&&it->odds>=.7f)return OCCUPIED;
    if(!it||it->odds>-.2f)unknown=true;
  }
  return unknown?UNKNOWN:FREE;
}
bool ObservedMap::voxelOccupied(const Key& k) const {
  if(sharedOccupied(k))return true;
  const auto* it=voxels_.find(k);
  return it&&it->odds>=.7f;
}
std::vector<Key> ObservedMap::blockedBodyVoxels(const Vec& p) const {
  std::vector<Key> out;
  if(!p.allFinite())return out;
  const Vec extent(cfg_.body_radius,cfg_.body_radius,cfg_.body_half_height);
  const Key low=key(p-extent), high=key(p+extent);
  for(int x=low.x;x<=high.x;++x)for(int y=low.y;y<=high.y;++y)for(int z=low.z;z<=high.z;++z) {
    const double dx=std::max({x*cfg_.resolution-p.x(),p.x()-(x+1)*cfg_.resolution,0.});
    const double dy=std::max({y*cfg_.resolution-p.y(),p.y()-(y+1)*cfg_.resolution,0.});
    if(dx*dx+dy*dy>cfg_.body_radius*cfg_.body_radius)continue;
    const Key k{x,y,z};
    const auto* it=voxels_.find(k);
    if(voxelOccupied(k)||!it||it->odds>-.2f)out.push_back(k);
  }
  return out;
}
std::string ObservedMap::bodyCollisionDiagnostic(const Vec& p) const {
  if (!p.allFinite()) return "nonfinite_body";
  const Key low=key(p-Vec(cfg_.body_radius,cfg_.body_radius,cfg_.body_half_height));
  const Key high=key(p+Vec(cfg_.body_radius,cfg_.body_radius,cfg_.body_half_height));
  int local_hits=0, shared_hits=0, unknown=0;
  double nearest=std::numeric_limits<double>::infinity();
  Key nearest_key{};
  for(int x=low.x;x<=high.x;++x)for(int y=low.y;y<=high.y;++y)for(int z=low.z;z<=high.z;++z) {
    const double dx=std::max({x*cfg_.resolution-p.x(),p.x()-(x+1)*cfg_.resolution,0.});
    const double dy=std::max({y*cfg_.resolution-p.y(),p.y()-(y+1)*cfg_.resolution,0.});
    if(dx*dx+dy*dy>cfg_.body_radius*cfg_.body_radius)continue;
    const Key k{x,y,z};
    const bool shared=sharedOccupied(k);
    const auto* it=voxels_.find(k);
    const bool local=it&&it->odds>=.7f;
    shared_hits+=shared;local_hits+=local;
    if(!shared&&!local&&(!it||it->odds>-.2f))++unknown;
    const double distance=(position(k)-p).norm();
    if((shared||local)&&distance<nearest){nearest=distance;nearest_key=k;}
  }
  std::ostringstream detail;
  detail<<"local_hits="<<local_hits<<";shared_hits="<<shared_hits<<";unknown="<<unknown;
  if(std::isfinite(nearest)) {
    const auto pos=position(nearest_key);
    const auto* local=voxels_.find(nearest_key);
    detail<<";nearest="<<pos.transpose()<<";nearest_distance="<<nearest
          <<";nearest_shared="<<sharedOccupied(nearest_key);
    if(local)detail<<";nearest_odds="<<local->odds
       <<";nearest_free_age="<<(measurement_time_-local->last_free_stamp);
  }
  return detail.str();
}
bool ObservedMap::segmentFree(const Vec& a,const Vec& b,const PathHeights& heights) const {
  return sampleFreeSegment(a,b,cfg_.resolution,
      [&](const Vec& p){ return bodyState(p,heights)==FREE; });
}
bool ObservedMap::segmentCollisionFree(const Vec& a,const Vec& b) const {
  return segmentCollisionFree(a,b,0.);
}
bool ObservedMap::segmentCollisionFree(const Vec& a,const Vec& b,double extra_clearance) const {
  if(!a.allFinite()||!b.allFinite())return false;
  const int steps=std::max(1,int(std::ceil((b-a).norm()/(cfg_.resolution*.25))));
  for(int i=0;i<=steps;++i)if(bodyCollisionState(a+(b-a)*(double(i)/steps),extra_clearance)!=FREE)return false;
  return true;
}
std::vector<Vec> ObservedMap::occupiedPoints() const {
  std::vector<Vec> p;
  voxels_.forEach([&](const Key& k,const Voxel& v){if(v.odds>=.7f)p.push_back(position(k));});
  for(const auto& k:shared_obstacles_)if(sharedOccupied(k)) {
    const auto* e=voxels_.find(k);
    if(!e||e->odds<.7f)p.push_back(position(k));
  }
  return p;
}
std::vector<Vec> ObservedMap::freePoints() const {std::vector<Vec> p;voxels_.forEach([&](const Key& k,const Voxel& v){if(v.odds<=-.2f&&!sharedOccupied(k))p.push_back(position(k));});return p;}
std::vector<Vec> ObservedMap::groundPoints() const {std::vector<Vec> p;for(auto&e:grounds_){Vec q((e.first.x+.5)*cfg_.ground_resolution,(e.first.y+.5)*cfg_.ground_resolution,0);auto g=ground(q);if(g.known){q.z()=g.z;p.push_back(q);}}return p;}
std::vector<Vec> ObservedMap::frontierPoints() const {
  std::vector<Vec> out;
  const int offsets[6][3]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
  voxels_.forEach([&](const Key& at,const Voxel& v) {
    if(v.odds>-.2f||sharedOccupied(at))return;
    for(const auto& d:offsets) {
      const Key k{at.x+d[0],at.y+d[1],at.z+d[2]};
      if(!voxels_.contains(k)&&!sharedOccupied(k)){out.push_back(position(at));break;}
    }
  });
  return out;
}
}
