#pragma once
#include <skid_aerial_navigation/observed_map.h>
#include <algorithm>
#include <cmath>

namespace skid_aerial {
// The ground that goals and path shapes count from: what the height range at p counts from (over a car that is the road
// beside it), so that a path comes down again behind it. `connected_only`: known only where ground(p) is, the surface that is
// connected with the one under the body, as without SKID_DRONE_NEARBY_GROUND.
inline Ground pathGround(const ObservedMap& map,const Vec& p,bool connected_only=false) {
  if(!map.config().nearby_ground)return map.ground(p);
  const auto range=map.heightRange(p);
  Ground g;g.known=range.known&&(!connected_only||map.ground(p).known);g.z=range.ground;return g;
}
// A geometric preference, constructed before polynomial optimization. Ground
// and snapshot BODY height are used per position, without inventing terrain.
struct GroundFollowingProfile {
  Vec start, goal;
  double start_agl=2, goal_agl=2, nominal_agl=2;
  double tolerance=.15;
  bool uses_current_height=false;
  double current_height=std::numeric_limits<double>::quiet_NaN();
  bool uses_unknown_ground=false;
  bool connected_ground_only=false;   // see pathGround
  double desiredAGL(const Vec& p) const {
    const Eigen::Vector2d delta=goal.head<2>()-start.head<2>();
    const double length=delta.norm();
    if(length<.05)return start_agl; // Pure vertical recovery is handled separately.
    const double along=std::clamp((p.head<2>()-start.head<2>()).dot(delta)/length,0.,length);
    const double transition=std::min(1.5,length*.5);
    const auto fade=[&](double distance){double u=std::clamp(distance/transition,0.,1.);return 1-u*u*(3-2*u);};
    return nominal_agl+(start_agl-nominal_agl)*fade(along)+(goal_agl-nominal_agl)*fade(length-along);
  }
  double desiredHeight(const ObservedMap& map,const Vec& p) const {
    const auto g=pathGround(map,p,connected_ground_only);
    if(g.known)return g.z+desiredAGL(p);
    if(!map.config().allow_unknown_ground)return std::numeric_limits<double>::quiet_NaN();
    if(!map.config().allow_unknown_ground_vertical_motion)return current_height;
    const Eigen::Vector2d delta=goal.head<2>()-start.head<2>();
    const double length2=delta.squaredNorm();
    const double t=length2>1e-8 ? std::clamp((p.head<2>()-start.head<2>()).dot(delta)/length2,0.,1.) : 0.;
    return start.z()+t*(goal.z()-start.z());
  }
  // Preference only; collision and height are separately checked during planning.
  bool nearPreferredHeight(const ObservedMap& map,const Vec& p) const {
    if(!p.allFinite())return false;
    const double height=desiredHeight(map,p);
    return std::isfinite(height)&&std::abs(p.z()-height)<=tolerance;
  }
};

inline bool pathHasKnownGround(const ObservedMap& map,const Vec& a,const Vec& b) {
  if(!a.allFinite()||!b.allFinite())return false;
  const int count=std::max(1,static_cast<int>(std::ceil((b-a).head<2>().norm()/.10)));
  for(int i=0;i<=count;++i)if(pathGround(map,a+(b-a)*(double(i)/count)).known)return true;
  return false;
}

inline GroundFollowingProfile currentHeightProfile(const ObservedMap& map,const Vec& a,const Vec& b,
                                                   double height) {
  const double nominal=map.config().nominal_agl;
  return {a,b,nominal,nominal,nominal,.15,true,height,true};
}

// Is a path steeper than `gradient` between two samples of which one has no connected ground (pathGround)?
inline bool steepOverNearbyGround(const ObservedMap& map,const std::vector<Vec>& samples,double gradient) {
  if(!map.config().nearby_ground)return false;
  bool before=true;
  for(size_t i=0;i<samples.size();++i) {
    const bool connected=map.ground(samples[i]).known;
    if(i&&!(connected&&before)) {
      const Vec step=samples[i]-samples[i-1];
      if(std::abs(step.z())>gradient*step.head<2>().norm()+1e-8)return true;
    }
    before=connected;
  }
  return false;
}

inline bool groundFollowingPath(const ObservedMap& map,const Vec& a,const Vec& b,
                                std::vector<Vec>& out,GroundFollowingProfile& profile,bool connected_ground_only=false) {
  out.clear();
  if(!a.allFinite()||!b.allFinite()||map.bodyState(a)!=ObservedMap::FREE||map.bodyState(b)!=ObservedMap::FREE)return false;
  const auto ga=pathGround(map,a,connected_ground_only),gb=pathGround(map,b,connected_ground_only);
  if((b-a).head<2>().norm()<.05)return false;
  // Cruise at the selected terrain-relative layer. TARE prefers nominal AGL
  // among feasible layers; a higher fallback goal must not cause a needless
  // descent to nominal followed by a climb back to the same layer.
  const double nominal=map.config().nominal_agl;
  const double cruise=gb.known?b.z()-gb.z:(ga.known?a.z()-ga.z:nominal);
  profile={a,b,ga.known?a.z()-ga.z:cruise,gb.known?b.z()-gb.z:cruise,
           cruise,.15,false,map.center().z()};
  profile.connected_ground_only=connected_ground_only;
  const int count=std::max(1,static_cast<int>(std::ceil((b-a).head<2>().norm()/.20)));
  std::vector<Vec> samples;samples.reserve(count+1);samples.push_back(a);
  std::vector<bool> known{ga.known};
  for(int i=1;i<count;++i){
    Vec p=a+(b-a)*(double(i)/count);
    p.z()=profile.desiredHeight(map,p);
    if(!p.allFinite())return false;
    samples.push_back(p);known.push_back(pathGround(map,p,connected_ground_only).known);
  }
  samples.push_back(b);known.push_back(gb.known);
  const double max_gradient=.65;
  // The nearby ground (SKID_DRONE_NEARBY_GROUND) is no single surface: where the nearest patch changes, its height can jump by
  // a metre, and a path with such a step is flown from stop to stop (measured: 94 s for 6.5 m). It shapes a path only inside
  // the gradient that holds over unknown ground, else the path is shaped as without the switch.
  if(!connected_ground_only&&steepOverNearbyGround(map,samples,max_gradient))return groundFollowingPath(map,a,b,out,profile,true);
  const bool any_known=std::any_of(known.begin(),known.end(),[](bool v){return v;});
  const bool any_unknown=std::any_of(known.begin(),known.end(),[](bool v){return !v;});
  profile.uses_current_height=!any_known && !map.config().allow_unknown_ground_vertical_motion;
  profile.uses_unknown_ground=any_unknown;
  if(any_known&&any_unknown) {
    // Blend inside the measured portion before a missing-ground segment.
    // Unknown samples follow the requested height transition when enabled;
    // endpoints are never rewritten. Do not invent a terrain surface.
    const double inf=std::numeric_limits<double>::infinity();
    std::vector<double> low(samples.size(),-inf),high(samples.size(),inf);
    for(size_t i=0;i<samples.size();++i)if(!known[i])
      low[i]=high[i]=profile.desiredHeight(map,samples[i]);
    low.front()=high.front()=a.z();low.back()=high.back()=b.z();
    for(size_t i=1;i<samples.size();++i){
      const double dz=max_gradient*(samples[i]-samples[i-1]).head<2>().norm();
      low[i]=std::max(low[i],low[i-1]-dz);high[i]=std::min(high[i],high[i-1]+dz);
    }
    for(size_t i=samples.size()-1;i>0;--i){
      const double dz=max_gradient*(samples[i]-samples[i-1]).head<2>().norm();
      low[i-1]=std::max(low[i-1],low[i]-dz);high[i-1]=std::min(high[i-1],high[i]+dz);
    }
    for(size_t i=0;i<samples.size();++i){
      if(i){
        const double dz=max_gradient*(samples[i]-samples[i-1]).head<2>().norm();
        low[i]=std::max(low[i],samples[i-1].z()-dz);
        high[i]=std::min(high[i],samples[i-1].z()+dz);
      }
      if(low[i]>high[i]+1e-8)return false;
      samples[i].z()=std::clamp(samples[i].z(),low[i],high[i]);
    }
  }
  for(size_t i=1;i<samples.size();++i)
    if(!map.segmentFree(samples[i-1],samples[i],profile.current_height))return false;
  // Remove grid-like bends only where a swept chord stays close to the measured
  // surface profile. Flat floors and planes reduce to diagonal straight paths.
  out.push_back(a);size_t i=0;
  while(i+1<samples.size()){
    size_t j=samples.size()-1;
    for(;j>i+1;--j){
      bool follows=true;
      for(size_t k=i+1;k<j&&follows;++k){
        const Vec p=samples[i]+(samples[j]-samples[i])*(double(k-i)/(j-i));
        follows=std::abs(p.z()-samples[k].z())<=.04;
      }
      if(follows&&map.segmentFree(samples[i],samples[j]))break;
    }
    out.push_back(samples[j]);i=j;
  }
  return true;
}
} // namespace skid_aerial
