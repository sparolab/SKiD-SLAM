// SKID_DRONE_NEARBY_GROUND: which heights the map allows over and beside objects, and the ways back into them. Made scenes: a road at z 0
// with boxes on it, seen all round from 52 deg below to 52 deg above the horizon, as by the drone's two LiDARs together.
#include <gtest/gtest.h>
#include <skid_aerial_navigation/agl_recovery.h>
#include <skid_aerial_navigation/ground_following.h>
#include <cmath>
#include <functional>
using namespace skid_aerial;

namespace {
constexpr double kMin=1.7,kMax=5.;
MapConfig config(bool nearby=true) {
  MapConfig c;c.body_radius=.7;c.min_agl=kMin;c.max_agl=kMax;c.nearby_ground=nearby;c.max_ray_length=9.;
  c.allow_unknown_ground=c.allow_unknown_ground_vertical_motion=true;c.stationary_body_free_override=c.stationary_body_anchor_recent_free=true;
  return c;
}
struct Box {
  Vec low,high;double slope=0;                 // slope: of the top, along x from low.x on (a ramp is seen from above only)
  double top(double x) const { return high.z()+slope*(x-low.x()); }
};
struct Scene {
  std::vector<Box> boxes;double road=0.;
  double range(const Vec& o,const Vec& d) const {
    double best=d.z()<-1e-9?(road-o.z())/d.z():1e9;
    for(const auto& b:boxes) {
      if(b.slope!=0.) {
        const double t=(b.top(o.x())-o.z())/(d.z()-b.slope*d.x());const Vec q=o+t*d;
        if(t>0&&q.x()>=b.low.x()&&q.x()<=b.high.x()&&q.y()>=b.low.y()&&q.y()<=b.high.y())best=std::min(best,t);
        continue;
      }
      double near=0,far=1e9;
      for(int i=0;i<3&&near<=far;++i) {
        if(std::abs(d[i])<1e-12){if(o[i]<b.low[i]||o[i]>b.high[i])far=-1;continue;}
        const double u=(b.low[i]-o[i])/d[i],v=(b.high[i]-o[i])/d[i];near=std::max(near,std::min(u,v));far=std::min(far,std::max(u,v));
      }
      if(near<=far&&near>0)best=std::min(best,near);
    }
    return best;
  }
};
struct Drone {
  const Scene& scene;std::vector<ObservedMap*> maps;
  bool space=true;                             // false: only the ground samples of the scans, enough for heights and much quicker
  Vec body=Vec::Zero();double t=10.;int azimuths=120;
  void scan() {
    t+=.1;
    const Vec sensor=body+Vec(0,0,.15);std::vector<Vec> ends;std::vector<uint8_t> status;
    ObservedMap::PreparedScan samples;samples.valid=true;samples.body=body;samples.stamp=t;
    for(int a=0;a<azimuths;++a)for(int e=0;e<34;++e) {      // 2.5 deg apart below the horizon, 4.5 deg above
      const double az=a*2*M_PI/azimuths,el=(e<24?-52.+2.5*e:5.5+4.65*(e-23))*M_PI/180.;const Vec d(std::cos(el)*std::cos(az),std::cos(el)*std::sin(az),std::sin(el));
      const double r=scene.range(sensor,d);const Vec p=sensor+d*std::min(r,30.);ends.push_back(p);status.push_back(r<30.?1:2);
      if(r>9.||p.z()>=body.z()-.3)continue;                 // as ObservedMap::prepareScan takes them
      auto& sample=samples.ground.emplace(Key{int(std::floor(p.x()/.2)),int(std::floor(p.y()/.2)),0},p).first->second;
      if(p.z()<sample.z())sample=p;
    }
    for(auto* map:maps)
      if(space)map->integrate(sensor,ends,body,status,Eigen::Matrix3d::Identity(),t);else map->integratePrepared(samples);
  }
  void hover(int scans) { for(int i=0;i<scans;++i)scan(); }
  // in a straight line, a scan every 0.1 m
  void fly(const Vec& to,const std::function<void()>& look=[]{}) {
    const Vec from=body;const int n=std::max(1,int(std::ceil((to-from).norm()/.1)));
    for(int i=1;i<=n;++i){body=from+(to-from)*(double(i)/n);scan();look();}
  }
};
Scene object(double height,double length=5.,double width=2.4) { return {{{Vec(0,-width/2,0),Vec(length,width/2,height)}}}; }
bool same(double a,double b) { return a==b||(std::isnan(a)&&std::isnan(b)); }
}

TEST(NearbyGround, OrdinaryGroundIsAsWithoutTheSwitch) {
  for(const auto& scene:{Scene{},Scene{{{Vec(-20,-20,-4),Vec(20,20,-4),.2}},-9.}}) {     // a level road, a slope of 11 deg
    ObservedMap off(config(false)),on(config());Drone drone{scene,{&off,&on}};
    const auto over=[&](double x){return scene.boxes.empty()?0.:scene.boxes[0].top(x);};
    drone.body=Vec(-4,0,over(-4)+2.5);drone.hover(5);int measured=0;
    for(int leg=0;leg<4;++leg) {
      const double x=-4+2.*(leg+1);drone.fly(Vec(x,0,over(x)+2.5));
      EXPECT_FALSE(on.heightRange(drone.body).over_top);
      for(double px=x-5;px<=x+5;px+=.7)for(double py=-5;py<=5;py+=.7) {
        const Vec p(px,py,0);const Ground a=off.ground(p),b=on.ground(p);
        ASSERT_TRUE(a.known==b.known&&same(a.z,b.z)&&same(a.confidence,b.confidence));
        if(!a.known)continue;
        ++measured;
        for(double agl=.5;agl<6;agl+=.35)ASSERT_EQ(off.bodyState(Vec(px,py,a.z+agl)),on.bodyState(Vec(px,py,a.z+agl)))<<px<<" "<<py<<" "<<agl;
        ASSERT_DOUBLE_EQ(off.heightReference(p).z,on.heightReference(p).z);
      }
    }
    EXPECT_GT(measured,100);
  }
}

// A van 2.8 m high, a container 2.4 m high and a plate of 0.6 m. Without the switch a drone can get stuck above the first two.
TEST(NearbyGround, OverAVanAndAContainerHeightsCountFromTheRoad) {
  for(double height:{2.8,2.4,.6}) {
    const Scene scene=object(height);
    ObservedMap off(config(false)),on(config());Drone drone{scene,{&off,&on},false};
    drone.body=Vec(-7,0,3.);drone.hover(5);
    const auto checks=[&]{
      const auto range=on.heightRange(drone.body);
      ASSERT_TRUE(range.known);EXPECT_NEAR(range.ground,0.,.1);EXPECT_LE(range.high(),kMax+.1);
    };
    drone.fly(Vec(-2,0,height+1.9),checks);drone.space=true;drone.fly(Vec(2.5,0,height+1.9),checks);drone.space=false;
    const auto range=on.heightRange(drone.body);
    EXPECT_TRUE(range.over_top);EXPECT_NEAR(range.below,height,.08);
    EXPECT_NEAR(range.low(),height+kMin,.12);EXPECT_NEAR(range.high(),kMax,.1);
    EXPECT_DOUBLE_EQ(on.heightReference(drone.body).z,range.low());              // the nominal height lies below the range here
    EXPECT_EQ(on.bodyState(drone.body),ObservedMap::FREE);
    EXPECT_EQ(on.bodyState(Vec(2.5,0,height+1.4)),ObservedMap::AGL_INVALID);     // nearer than min_agl to the top
    if(height>1.)EXPECT_NEAR(off.ground(drone.body).z,height,.08);               // without the switch the top is the ground
    // Behind it the road counts: what was a permitted height above the roof is too high there, and the drone comes down.
    drone.fly(Vec(9,0,height+1.9),checks);
    const auto behind=on.heightRange(drone.body);
    EXPECT_FALSE(behind.over_top);EXPECT_NEAR(behind.low(),kMin,.1);
    EXPECT_NEAR(on.heightReference(drone.body).z,on.config().nominal_agl,.1);
  }
}

TEST(NearbyGround, OverATopThatIsTooHighNoHeightIsAllowed) {
  const Scene scene=object(3.6);
  ObservedMap map(config());Drone drone{scene,{&map}};
  drone.body=Vec(-6,0,3.);drone.hover(5);drone.fly(Vec(-2.5,0,4.9));drone.hover(25);
  // Seen from beside it, before anything has flown there.
  const auto ahead=map.heightRange(Vec(1.5,0,4.9));
  ASSERT_TRUE(ahead.known);EXPECT_TRUE(ahead.over_top);EXPECT_TRUE(ahead.empty());
  drone.fly(Vec(2.5,0,5.3));
  const auto range=map.heightRange(drone.body);
  EXPECT_TRUE(range.empty());EXPECT_NEAR(range.high(),kMax,.1);
  for(double z=3.;z<8.;z+=.1)EXPECT_EQ(map.bodyState(Vec(2.5,0,z)),ObservedMap::AGL_INVALID)<<z;
  EXPECT_EQ(map.heightReference(drone.body).mode,HeightReference::UNAVAILABLE);
  for(double z:{4.,4.9,5.3,6.})EXPECT_FALSE(map.segmentFree(Vec(-2.5,0,4.9),Vec(2.5,0,z)))<<z;
  // Neither a climb nor a descent leads into a range that is empty.
  for(bool descend:{false,true})EXPECT_STREQ(PlanBelowBandClimb(map,drone.body,10.,.25,descend).why,"no_height_allowed_over_this_top");
  bool legal=false;                                                                    // and one that has begun does not go on
  EXPECT_FALSE(AglRecoveryStep(map,drone.body,drone.body,drone.body-Vec(0,0,.1),1e3,legal,true));
}

TEST(NearbyGround, WhereACarHasDrivenAwayTheRoadCountsAgain) {
  Scene scene=object(1.8);
  ObservedMap map(config());Drone drone{scene,{&map},false};
  drone.body=Vec(-2.5,0,3.);drone.hover(20);
  const Vec place(1.,0,3.);
  EXPECT_TRUE(map.heightRange(place).over_top);EXPECT_NEAR(map.heightRange(place).low(),1.8+kMin,.12);
  scene.boxes.clear();                                 // the returns from its roof count for 3 s; the drone moves, so that these few rays reach every place
  drone.fly(Vec(-1.5,0,3.));drone.fly(Vec(-2.5,0,3.));drone.fly(Vec(-1.5,0,3.));drone.fly(Vec(-2.5,0,3.));
  EXPECT_FALSE(map.heightRange(place).over_top);EXPECT_NEAR(map.heightRange(place).low(),kMin,.1);
}

TEST(NearbyGround, ARampIsGround) {
  const Scene scene{{{Vec(0,-6,0),Vec(12,6,0),.25},{Vec(12,-6,0),Vec(30,6,3.)}}};      // 14 deg up to a floor 3 m higher
  ObservedMap map(config());Drone drone{scene,{&map},false};
  const auto truth=[](double x){return x<0?0.:x<12?.25*x:3.;};
  drone.body=Vec(-5,0,2.5);drone.hover(5);
  const auto follows=[&]{
    const auto range=map.heightRange(drone.body);
    if(!range.known)return;
    EXPECT_FALSE(range.over_top)<<drone.body.x();EXPECT_NEAR(range.ground,truth(drone.body.x()),.25)<<drone.body.x();
  };
  drone.fly(Vec(0,0,2.5),follows);drone.fly(Vec(12,0,5.5),follows);drone.fly(Vec(20,0,5.5),follows);
  EXPECT_NEAR(map.heightRange(drone.body).ground,3.,.1);
}

TEST(NearbyGround, ATerraceBecomesGroundOnceNoLowerGroundIsWithinSixMetres) {
  const Scene scene{{{Vec(0,-30,0),Vec(60,30,1.2)}}};
  ObservedMap map(config());Drone drone{scene,{&map},false};
  drone.body=Vec(-6,0,3.1);drone.hover(5);
  drone.fly(Vec(2,0,3.1));
  EXPECT_TRUE(map.heightRange(drone.body).over_top);EXPECT_NEAR(map.heightRange(drone.body).ground,0.,.1);
  double becomes=-1.;
  drone.fly(Vec(12,0,3.1),[&]{if(becomes<0&&!map.heightRange(drone.body).over_top)becomes=drone.body.x();});
  EXPECT_GT(becomes,4.);EXPECT_LT(becomes,7.);
  const auto range=map.heightRange(drone.body);
  EXPECT_FALSE(range.over_top);EXPECT_NEAR(range.ground,1.2,.1);EXPECT_NEAR(range.high(),1.2+kMax,.1);
}

TEST(NearbyGround, ATerraceWithARampBesideTheWayIsGroundAtOnce) {
  const Scene scene{{{Vec(1.3,.75,0),Vec(7.6,5,0),.44},{Vec(7.6,-20,0),Vec(40,20,2.77)}}};
  ObservedMap map(config());Drone drone{scene,{&map},false};
  drone.body=Vec(-6.7,-.6,4.4);drone.hover(3);drone.fly(Vec(.3,-.6,4.4));drone.fly(Vec(7.6,-1.2,5.5));
  drone.fly(Vec(10,-1.2,5.5),[&]{
    const auto range=map.heightRange(drone.body);
    EXPECT_FALSE(range.over_top)<<drone.body.x();EXPECT_NEAR(range.ground,2.77,.1)<<drone.body.x();
  });
}

TEST(NearbyGround, ALowerYardBehindIsTheGroundOnceItIsMeasuredStraightBelow) {
  const Scene scene{{{Vec(-60,-30,-1.5),Vec(0,30,0)}},-1.5};
  ObservedMap map(config());Drone drone{scene,{&map},false};
  drone.body=Vec(-6,0,2.);drone.hover(5);
  EXPECT_NEAR(map.heightRange(drone.body).ground,0.,.1);
  double changes=-1.;
  const auto look=[&]{const auto r=map.heightRange(drone.body);if(changes<0&&r.known&&r.ground<-1.)changes=drone.body.x();};
  drone.fly(Vec(3,0,2.),look);
  EXPECT_GT(changes,0.);EXPECT_LT(changes,3.);
  // The road behind now stands on the yard: the lowest height over it is the same, the highest one counts from the yard.
  const auto road=map.heightRange(Vec(-1.5,0,2.));
  EXPECT_TRUE(road.over_top);EXPECT_NEAR(road.low(),kMin,.1);EXPECT_NEAR(road.high(),-1.5+kMax,.1);
  drone.fly(Vec(6,0,2.));
  const auto range=map.heightRange(drone.body);
  EXPECT_FALSE(range.over_top);EXPECT_NEAR(range.ground,-1.5,.1);
}

TEST(NearbyGround, RestartedAboveARoofTheRoofIsTheGroundUntilTheRoadIsMeasuredBelow) {
  const Scene scene=object(2.45,12.);
  ObservedMap map(config());Drone drone{scene,{&map}};                                 // nothing was measured before
  drone.body=Vec(2,0,2.45+.9);drone.fly(Vec(6,0,2.45+.9));drone.hover(5);
  const auto above=map.heightRange(drone.body);
  ASSERT_TRUE(above.known);EXPECT_FALSE(above.over_top);EXPECT_NEAR(above.ground,2.45,.1);
  // 0.8 m is missing: too much for the climb of 0.6 m, not for the one that belongs to the switch.
  EXPECT_STREQ(PlanBelowBandClimb(map,drone.body,.6,.25).why,"deficit_above_maximum");
  EXPECT_DOUBLE_EQ(DefaultMaximumClimb(map.config()),1.45);
  drone.fly(drone.body+Vec(0,0,1.05));
  EXPECT_EQ(map.bodyState(drone.body),ObservedMap::FREE);
  drone.fly(Vec(17,0,drone.body.z()));
  const auto beside=map.heightRange(drone.body);
  ASSERT_TRUE(beside.known);EXPECT_FALSE(beside.over_top);EXPECT_NEAR(beside.ground,0.,.1);
}

TEST(NearbyGround, WithoutAnyGroundTheRuleForUnknownGroundHolds) {
  Scene scene;scene.road=-40.;                                                         // out of sight
  MapConfig strict=config();strict.allow_unknown_ground=false;
  ObservedMap map(config()),none(strict);Drone drone{scene,{&map,&none}};
  drone.hover(5);drone.fly(Vec(1,0,0));
  EXPECT_FALSE(map.heightRange(drone.body).known);EXPECT_EQ(map.bodyState(drone.body),ObservedMap::FREE);
  EXPECT_EQ(map.heightReference(drone.body).mode,HeightReference::CURRENT_HEIGHT);
  EXPECT_EQ(none.bodyState(drone.body),ObservedMap::UNKNOWN);
}

TEST(NearbyGround, WhereNothingIsMeasuredTheGroundWithinSixMetresStandsIn) {
  // From 4.5 m the hovering drone sees no ground within the reach of a fit: the rule for unknown ground then allows 5 m up from the body.
  const Scene scene;
  ObservedMap off(config(false)),on(config());Drone drone{scene,{&off,&on}};
  drone.body=Vec(0,0,3.);drone.hover(20);drone.fly(Vec(0,0,4.5));drone.hover(45);
  ASSERT_FALSE(off.ground(drone.body).known);
  EXPECT_FALSE(off.heightRange(drone.body).known);
  const auto range=on.heightRange(drone.body);
  ASSERT_TRUE(range.known);EXPECT_FALSE(range.measured);EXPECT_NEAR(range.high(),kMax,.1);
  EXPECT_EQ(on.bodyState(Vec(0,0,4.5)),ObservedMap::FREE);
  EXPECT_EQ(on.bodyState(Vec(0,0,5.3)),ObservedMap::AGL_INVALID);
  EXPECT_FALSE(on.heightRange(Vec(13,0,4.5)).known);                                   // more than 6 m from any remembered ground
  // Without the permission to fly over unknown ground it does not stand in.
  MapConfig strict=config();strict.allow_unknown_ground=false;
  ObservedMap none(strict);Drone other{scene,{&none},false};
  other.body=Vec(0,0,3.);other.hover(20);EXPECT_TRUE(none.heightRange(other.body).measured);
  other.fly(Vec(0,0,4.5));other.hover(45);EXPECT_FALSE(none.heightRange(other.body).known);
}

// A slope that ends above a drop: the ground remembered at its end goes on rising for 3 m only.
TEST(NearbyGround, AFittedPlaneIsExtendedByThreeMetres) {
  const Scene scene{{{Vec(-20,-20,-6),Vec(0,20,-6),.3}},-40.};
  ObservedMap map(config());Drone drone{scene,{&map},false};
  drone.body=Vec(-5,0,1.);drone.hover(5);drone.fly(Vec(0,0,2.5));drone.fly(Vec(4.5,0,2.5));
  const auto range=map.heightRange(drone.body);
  ASSERT_TRUE(range.known);EXPECT_FALSE(range.measured);
  EXPECT_NEAR(range.ground,.3*2.7,.1);                                                 // the last place has its centre at x -0.3
}

TEST(NearbyGround, ClimbsFromAboveARoofAndLeavesAlongAPathWhereItCannot) {
  for(bool lid:{false,true}) {
    Scene scene=object(2.8);
    if(lid)scene.boxes.push_back({Vec(-1,-3,4.3),Vec(6,3,4.5)});                       // something 1.5 m above the roof
    ObservedMap map(config());Drone drone{scene,{&map}};
    drone.body=Vec(-6,0,3.);drone.hover(5);drone.fly(Vec(-2,0,3.7));drone.fly(Vec(2.5,0,3.7));drone.hover(5);
    const auto range=map.heightRange(drone.body);
    ASSERT_TRUE(range.over_top);ASSERT_EQ(map.bodyState(drone.body),ObservedMap::AGL_INVALID);
    ASSERT_EQ(map.bodyCollisionState(drone.body),ObservedMap::FREE);
    const auto climb=PlanBelowBandClimb(map,drone.body,DefaultMaximumClimb(map.config()),.25);
    EXPECT_EQ(climb.offered,!lid)<<climb.why;
    EXPECT_NEAR(climb.deficit,2.8+kMin-3.7,.12);
    if(!lid){EXPECT_NEAR(climb.target.z(),2.8+kMin+.25,.12);EXPECT_LE(climb.target.z(),kMax+.1);continue;}
    // The way out: at this height, not lower and not toward the lid; beside the van it is an ordinary height.
    const Vec beside(2.5,-3.5,drone.body.z());
    EXPECT_FALSE(map.segmentFree(drone.body,beside));
    const auto out=map.heightException(drone.body,drone.body.z());
    ASSERT_TRUE(out.exception());EXPECT_GT(out.under,.6);EXPECT_EQ(out.over,0.);
    EXPECT_TRUE(map.segmentFree(drone.body,beside,out));
    EXPECT_EQ(map.bodyState(drone.body-Vec(0,0,.2),out),ObservedMap::AGL_INVALID);
  }
}

TEST(NearbyGround, TheLargestClimbGrowsWithTheLowerLimitOnlyWithTheSwitch) {
  MapConfig campus=config();campus.min_agl=.8;
  EXPECT_DOUBLE_EQ(DefaultMaximumClimb(config()),1.45);EXPECT_DOUBLE_EQ(DefaultMaximumClimb(campus),.6);
  EXPECT_DOUBLE_EQ(DefaultMaximumClimb(config(false)),.6);
}

TEST(NearbyGround, ANarrowRangeIsEnteredToItsMiddle) {
  HeightRange range;range.known=range.over_top=true;range.ground=1.;range.lowest=4.7;range.highest=5.;                 // over a top of 3 m
  for(bool descend:{false,true})EXPECT_NEAR(AglRecoveryHeight(range,.25,descend),5.85,1e-9);
  range.lowest=4.1;
  EXPECT_NEAR(AglRecoveryHeight(range,.25,false),5.35,1e-9);EXPECT_NEAR(AglRecoveryHeight(range,.25,true),5.75,1e-9);
}

TEST(NearbyGround, DescendsIntoTheRangeFromAboveIt) {
  const Scene scene;
  ObservedMap map(config());Drone drone{scene,{&map}};
  drone.body=Vec(-5,0,3.);drone.hover(5);drone.fly(Vec(0,0,5.6));drone.hover(3);
  EXPECT_EQ(map.bodyState(drone.body),ObservedMap::AGL_INVALID);
  EXPECT_STREQ(PlanBelowBandClimb(map,drone.body,1.45,.25).why,"not_below_band");
  const auto down=PlanBelowBandClimb(map,drone.body,1e3,.25,true);
  ASSERT_TRUE(down.offered)<<down.why;
  EXPECT_NEAR(down.deficit,.6,.1);EXPECT_NEAR(down.target.z(),kMax-.25,.1);
  EXPECT_DOUBLE_EQ(down.target.x(),drone.body.x());EXPECT_DOUBLE_EQ(down.target.y(),drone.body.y());
  // Never upward, never sideways, and nothing that is not observed free.
  bool legal=false;
  EXPECT_FALSE(AglRecoveryStep(map,drone.body,drone.body,drone.body+Vec(0,0,.05),1e3,legal,true));
  EXPECT_FALSE(AglRecoveryStep(map,drone.body,drone.body,drone.body+Vec(.05,0,-.05),1e3,legal,true));
  map.replaceSharedTerrain({},{Vec(.3,.3,4.9)},drone.t);
  EXPECT_FALSE(PlanBelowBandClimb(map,drone.body,1e3,.25,true).offered);
}

TEST(NearbyGround, TheWayOutGetsNowhereFartherOutside) {
  HeightRange range;range.known=true;range.ground=0.;range.lowest=4.5;range.highest=5.;
  PathHeights out(3.7);out.under=.8;out.body_z=3.7;
  EXPECT_FALSE(PathHeights(3.7).permit(range,3.7));
  EXPECT_TRUE(out.permit(range,3.7));EXPECT_TRUE(out.permit(range,4.8));EXPECT_TRUE(out.permit(range,4.2));
  EXPECT_FALSE(out.permit(range,3.6));                       // nearer to the top
  EXPECT_FALSE(out.permit(range,5.2));                       // too low is no reason to be too high
  range.lowest=4.9;EXPECT_FALSE(out.permit(range,3.7));      // a higher top on the way
  range.lowest=4.2;EXPECT_TRUE(out.permit(range,3.7));EXPECT_FALSE(out.permit(range,3.5));       // a lower one is no reason to sink
  range.lowest=1.7;EXPECT_TRUE(out.permit(range,3.7));       // past it
  PathHeights down(5.6);down.over=.6;down.body_z=5.6;
  EXPECT_TRUE(down.permit(range,5.6));EXPECT_TRUE(down.permit(range,5.2));
  EXPECT_FALSE(down.permit(range,5.7));EXPECT_FALSE(down.permit(range,1.5));
  range.highest=5.4;EXPECT_TRUE(down.permit(range,5.6));EXPECT_FALSE(down.permit(range,5.8));    // nor higher ground one to climb
  range.highest=4.7;EXPECT_TRUE(down.permit(range,5.3));EXPECT_FALSE(down.permit(range,5.5));    // lower ground on the way
}

TEST(NearbyGround, GoalsAndPathsComeDownBehindAnObject) {
  const Scene scene=object(2.4);
  ObservedMap map(config());Drone drone{scene,{&map},false};
  drone.body=Vec(-6,0,3.);drone.hover(5);drone.fly(Vec(-2,0,4.4));drone.fly(Vec(6,0,4.4));
  drone.space=true;drone.azimuths=240;drone.fly(Vec(8.5,0,4.4));
  EXPECT_NEAR(pathGround(map,Vec(2.5,0,0)).z,0.,.1);
  std::vector<Vec> path;GroundFollowingProfile profile;const Vec goal(11.5,0,3.);
  ASSERT_EQ(map.bodyState(drone.body),ObservedMap::FREE);ASSERT_EQ(map.bodyState(goal),ObservedMap::FREE);
  ASSERT_TRUE(groundFollowingPath(map,drone.body,goal,path,profile));
  for(size_t i=1;i<path.size();++i)EXPECT_LE(path[i].z(),path[i-1].z()+.05);
}

// A level floor and a slope beside it, both cut off at x 0 above a drop: ahead of the edge the nearest remembered patch changes from the one to the other,
// and the height that is remembered there by more than a metre.
TEST(NearbyGround, APathMakesNoStepWhereRememberedPatchesDisagree) {
  const Scene scene{{{Vec(-12,-8,-4),Vec(0,0,0)},{Vec(-12,0,-6),Vec(0,8,-6),.5}},-30.};
  MapConfig low=config();low.min_agl=.8;                                               // leaves room for a path with a step
  ObservedMap map(low);Drone drone{scene,{&map},false};
  drone.body=Vec(-5,-1.2,3.);drone.hover(3);drone.fly(Vec(0,-1.2,3.));
  drone.space=true;drone.azimuths=240;drone.fly(Vec(1.4,-.8,3.));drone.fly(Vec(.4,-1.2,3.2));
  const Vec goal(4.4,1.2,3.9),along=goal-drone.body;
  double step=0;
  for(double u=.01;u<=1.;u+=.01)step=std::max(step,std::abs(pathGround(map,drone.body+u*along).z-pathGround(map,drone.body+(u-.01)*along).z));
  ASSERT_GT(step,1.);                                                                  // what the path has to cope with
  std::vector<Vec> path;GroundFollowingProfile profile;
  ASSERT_TRUE(groundFollowingPath(map,drone.body,goal,path,profile));
  EXPECT_TRUE(profile.uses_unknown_ground);
  for(size_t i=1;i<path.size();++i)
    EXPECT_LE(std::abs(path[i].z()-path[i-1].z()),.65*(path[i]-path[i-1]).head<2>().norm()+1e-6)<<path[i].transpose();
}

TEST(NearbyGround, TheSharedMapIsUsedButNotRemembered) {
  const Scene scene;
  ObservedMap map(config());Drone drone{scene,{&map}};
  drone.body=Vec(0,0,2.5);drone.hover(20);
  std::vector<Vec> shared;for(double x=-8;x<=8;x+=.2)for(double y=-8;y<=8;y+=.2)shared.push_back(Vec(x,y,.6));
  map.replaceSharedTerrain(shared,{},drone.t);drone.hover(5);
  EXPECT_NEAR(map.heightRange(drone.body).ground,0.,.1);
  map.replaceSharedTerrain({},{},std::numeric_limits<double>::quiet_NaN());drone.hover(5);
  for(double x=-5;x<=5;x+=.5) {const auto range=map.heightRange(Vec(x,0,2.5));if(range.known)EXPECT_NEAR(range.ground,0.,.1)<<x;}
  // The same where only the others see the ground straight below, 17 cm off: from 4.5 m the drone does not.
  ObservedMap high(config());Drone above{scene,{&high},false};
  above.body=Vec(0,0,3.);above.hover(20);above.fly(Vec(0,0,4.5));above.hover(45);
  shared.clear();for(double x=-1.6;x<=1.6;x+=.2)for(double y=-1.6;y<=1.6;y+=.2)shared.push_back(Vec(x,y,.17));
  high.replaceSharedTerrain(shared,{},above.t);above.hover(5);
  EXPECT_NEAR(high.heightRange(above.body).ground,.17,.03);
  high.replaceSharedTerrain({},{},std::numeric_limits<double>::quiet_NaN());above.hover(5);
  EXPECT_NEAR(high.heightRange(above.body).ground,0.,.05);
}

TEST(NearbyGround, TheSameScansGiveTheSameMap) {
  const Scene scene=object(2.4);
  ObservedMap a(config()),b(config());
  for(auto* map:{&a,&b}){Drone drone{scene,{map}};drone.body=Vec(-4,.4,3.);drone.hover(3);drone.fly(Vec(1,.4,4.3));}
  const auto view=a.planningSnapshot();
  for(double x=-6;x<=7;x+=.5)for(double y=-5;y<=5;y+=.5) {
    const Vec p(x,y,4.3);const auto r=a.heightRange(p),s=b.heightRange(p),v=view->heightRange(p);
    ASSERT_TRUE(r.known==s.known&&same(r.ground,s.ground)&&r.lowest==s.lowest&&r.highest==s.highest);
    ASSERT_TRUE(r.known==v.known&&same(r.ground,v.ground)&&r.lowest==v.lowest&&r.over_top==v.over_top);
  }
}

int main(int argc,char** argv) { testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS(); }
