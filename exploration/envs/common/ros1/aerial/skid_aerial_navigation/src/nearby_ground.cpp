// SKID_DRONE_NEARBY_GROUND: the ground around the body and the tops that stand on it (observed_map.h, NearbyGround).
#include "ground_fit.h"
#include <algorithm>
#include <cmath>
#include <tuple>

namespace skid_aerial {
void NearbyGround::moveTo(const Vec& body,double cell_size) {
  size_=cell_size;body_=body.head<2>();
  const int half=int(std::ceil(kRange/size_))+1,side=2*half+1;
  const Key at=keyAt(body_),low{at.x-half,at.y-half,0};
  if(side!=side_||!(low==low_)) {
    std::vector<Cell> moved(std::size_t(side)*side);
    for(std::size_t i=0;i<cells_.size();++i) {
      const int x=low_.x+int(i)/side_-low.x,y=low_.y+int(i)%side_-low.y;
      if(x>=0&&y>=0&&x<side&&y<side)moved[std::size_t(x)*side+y]=std::move(cells_[i]);
    }
    cells_=std::move(moved);side_=side;low_=low;
  }
  grounds_=0;
  for(std::size_t i=0;i<cells_.size();++i) {
    if((centre({low_.x+int(i)/side_,low_.y+int(i)%side_,0})-body_).norm()>kRange)cells_[i]=Cell();
    grounds_+=cells_[i].ground.known;
  }
}
void NearbyGround::clear() {
  std::fill(cells_.begin(),cells_.end(),Cell());grounds_=0;
}
void NearbyGround::setGround(const Key& k,const Ground& g) {
  Cell* cell=find(k);
  if(!cell||(centre(k)-body_).norm()>kRange)return;
  grounds_+=int(g.known)-int(cell->ground.known);
  cell->ground=g;
  // What was taken for a top and is now joined to the ground is ground.
  const auto at=centre(k);
  if(g.known&&cell->top.known&&cell->top.at(at.x(),at.y())-g.at(at.x(),at.y())<=kStep)cell->top=Ground();
}
void NearbyGround::setTop(const Key& k,const Ground& g) {
  Cell* cell=find(k);
  if(cell&&(centre(k)-body_).norm()<=kRange)cell->top=g;
}
bool NearbyGround::height(const Vec& p,double& z,double* distance) const {
  if(!grounds_)return false;
  const Eigen::Vector2d q=p.head<2>();
  const Key at=keyAt(q);
  const Cell* nearest=nullptr;Eigen::Vector2d centre_of=Eigen::Vector2d::Zero();double best=kRange;
  const auto look=[&](int x,int y) {
    const Cell* cell=find({x,y,0});
    if(!cell||!cell->ground.known)return;
    const auto c=centre({x,y,0});const double d=(c-q).norm();
    if(d<=best&&(d<best||!nearest)){best=d;nearest=cell;centre_of=c;}
  };
  // Ring by ring around the place's own cell, whose own measurement counts first. No centre on ring r is nearer than
  // (r-1/2) cells.
  look(at.x,at.y);
  if(!nearest)for(int r=1;(r-.5)*size_<best;++r)
    for(int i=-r;i<=r;++i) {
      if(i==-r||i==r){for(int j=-r;j<=r;++j)look(at.x+i,at.y+j);continue;}
      look(at.x+i,at.y-r);look(at.x+i,at.y+r);
    }
  if(!nearest)return false;
  // A plane says little about places beyond the widest fit it can come from: from there on its height stays.
  constexpr double reach=3.;
  const Eigen::Vector2d on=best<=reach?q:Eigen::Vector2d(centre_of+(q-centre_of)*(reach/best));
  z=nearest->ground.at(on.x(),on.y());
  if(distance)*distance=best;
  return true;
}
bool NearbyGround::top(const Vec& p,double& z) const {
  if(!grounds_)return false;
  const Key at=keyAt(p.head<2>());
  bool found=false;
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y) {
    const Cell* cell=find({at.x+x,at.y+y,0});
    if(!cell||!cell->top.known||!cell->top.support_hull||!insideSupport(*cell->top.support_hull,p.head<2>()))continue;
    const double here=cell->top.at(p.x(),p.y());
    if(!found||here>z)z=here;
    found=true;
  }
  return found;
}
bool NearbyGround::measured(const Vec& p,double since,double& z) const {
  const Key at=keyAt(p.head<2>());
  double best=std::numeric_limits<double>::infinity();
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y) {
    const Key k{at.x+x,at.y+y,0};
    const Cell* cell=find(k);
    if(!cell||!cell->ground.known||cell->ground.support_stamp<since||!cell->ground.support_hull||
       !insideSupport(*cell->ground.support_hull,p.head<2>()))continue;
    const double d=(centre(k)-p.head<2>()).norm();
    if(d<best){best=d;z=cell->ground.at(p.x(),p.y());}
  }
  return std::isfinite(best);
}

// The step by which one ground patch may differ from what its neighbour predicts (updateSurfaceBelow).
static double groundStep(const MapConfig& cfg) { return .18+cfg.ground_max_slope*cfg.ground_resolution*.5; }

// The surface under the body is the remembered ground itself where both hold the same freshly measured place.
bool ObservedMap::joinedToNearbyGround() const {
  for(const auto& e:grounds_) {
    const auto* cell=nearby_.find(e.first);
    if(!cell||!cell->ground.known||measurement_time_-cell->ground.support_stamp>cfg_.ground_support_max_age)continue;
    const auto at=nearby_.centre(e.first);
    if(std::abs(e.second.at(at.x(),at.y())-cell->ground.at(at.x(),at.y()))<.18)return true;
  }
  return false;
}
void ObservedMap::updateNearbyGround(GroundSamples& cells,int fits) {
  nearby_.moveTo(body_,cfg_.ground_resolution);
  // What is the surface under the body? Higher than the ground around and not joined to it: a top. Lower: the ground,
  // and what was remembered is none (its fit has passed the ring check of updateSurfaceBelow).
  const auto below=grounds_.find(groundKey(body_));
  if(grounds_.empty())over_top_=false;
  else if(below!=grounds_.end()) {
    double near=0;
    const double step=nearby_.height(body_,near)?below->second.at(body_.x(),body_.y())-near:0.;
    if(step<-NearbyGround::kStep&&!below->second.depends_on_shared)nearby_.clear();
    over_top_=step>NearbyGround::kStep&&!joinedToNearbyGround();
  }
  // What has just been measured there is remembered. The shared map is the view of other robots and may lie some
  // centimetres off this one: it is used where it is, never remembered.
  for(const auto& e:grounds_) {
    auto* cell=nearby_.find(e.first);
    if(!cell||e.second.depends_on_shared)continue;
    if(over_top_)nearby_.setTop(e.first,e.second);else rememberGround(cells,e.first,e.second);
    cell->tested=measurement_time_;
  }
  if(nearby_.empty()||fits<=0)return;
  // The rest around the body: the places that were not looked at for the longest time, at most once a second.
  struct Place { double tested,distance;Key key; };
  std::vector<Place> due;
  nearby_.forEach([&](const Key& k,const NearbyGround::Cell& cell,double distance) {
    if(measurement_time_-cell.tested>=1.)due.push_back({cell.tested,distance,k});
  });
  const auto count=std::min(due.size(),std::size_t(fits));
  std::partial_sort(due.begin(),due.begin()+count,due.end(),[](const Place& a,const Place& b) {
    return std::tie(a.tested,a.distance,a.key.x,a.key.y)<std::tie(b.tested,b.distance,b.key.x,b.key.y);
  });
  for(std::size_t i=0;i<count;++i)measureNearby(cells,due[i].key);
}
void ObservedMap::rememberGround(GroundSamples& cells,const Key& k,const Ground& g) {
  nearby_.setGround(k,g);
  if(!nearby_.find(k)->top.known)return;
  // A top that was remembered here is gone only if the place itself shows the ground: at the edge of a car a fit can
  // find the road while the car still stands there.
  int seen=0;
  const auto at=nearby_.centre(k);
  const int x0=cells.cell(at.x()),y0=cells.cell(at.y());
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y) {
    const auto* sample=cells.own(x0+x,y0+y);
    seen+=sample&&std::abs(sample->point.z()-g.at(sample->point.x(),sample->point.y()))<2*cfg_.ground_max_residual;
  }
  if(seen>=5)nearby_.setTop(k,Ground());
}
// One place: ground if it continues the remembered ground beside it, a top if it stands above it, otherwise unchanged.
void ObservedMap::measureNearby(GroundSamples& cells,const Key& k) {
  auto* cell=nearby_.find(k);
  cell->tested=measurement_time_;
  const Eigen::Vector2d at=nearby_.centre(k);
  const Ground fit=fitTerrainGround(cells,Vec(at.x(),at.y(),body_.z()));
  if(!fit.known||fit.depends_on_shared)return;
  bool joined=cell->ground.known&&std::abs(fit.z-cell->ground.at(at.x(),at.y()))<=NearbyGround::kStep;
  bool beside=false,on_top=false;
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y) {
    const auto* next=x||y?nearby_.find({k.x+x,k.y+y,0}):nullptr;
    if(!next)continue;
    if(next->ground.known){beside=true;joined|=std::abs(fit.z-next->ground.at(at.x(),at.y()))<groundStep(cfg_);}
    on_top|=next->top.known&&std::abs(fit.z-next->top.at(at.x(),at.y()))<groundStep(cfg_);
  }
  if(joined){rememberGround(cells,k,fit);return;}
  double near=0,distance=0;
  if(!nearby_.height(Vec(at.x(),at.y(),0),near,&distance))return;
  const double rise=fit.z-near;
  // Beside the ground a step is enough. Farther away the ground itself may have risen as steeply as ground may.
  if(rise>NearbyGround::kStep&&(on_top||beside||rise>.18+cfg_.ground_max_slope*distance))nearby_.setTop(k,fit);
  else if(rise<-NearbyGround::kStep&&cell->ground.known)nearby_.setGround(k,Ground());
}
}  // namespace skid_aerial
