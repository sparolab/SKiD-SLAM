#include <gtest/gtest.h>
#include <skid_aerial_navigation/observed_map.h>
#include <skid_aerial_navigation/ground_following.h>
#include <skid_aerial_navigation/agl_recovery.h>
#include <skid_aerial_navigation/rim_escape.h>
#include <skid_aerial_navigation/stuck_watch.h>
#include <skid_aerial_navigation/direct_edge_batch.h>
#include <skid_aerial_navigation/mid360_mount.h>
#include <skid_aerial_navigation/pending_scans.h>
#include <poly_traj/polynomial_traj.h>
#include <cmath>
#include <fstream>
#include <sstream>
#include <Eigen/Geometry>
#include <skid_aerial_navigation/derivative_estimator.h>
using skid_aerial::Vec;
using skid_aerial::ObservedMap;

TEST(AerialSensorTiming, SlightlyNewerSecondaryScansWaitForRealPoseBrackets) {
  skid_aerial::PendingScans<std::shared_ptr<double>> pending;
  int old_slot_integrations=0,integrations=0;
  for(int cycle=0;cycle<40;++cycle) {
    // The upper sensor's timestamps are about 7 ms after each 10 Hz registered scan and pose. Mapping runs after
    // the newer scan arrives.
    const double latest_pose=10.+cycle*.1;
    auto newest=std::make_shared<double>(latest_pose+.007);
    pending.push(newest,*newest);
    if(*newest<=latest_pose)++old_slot_integrations;
    auto scan=pending.takeNewestReady(10.,latest_pose+.02,.5,
        [&](const std::shared_ptr<double>& p){return *p<=latest_pose&&*p>=latest_pose-.1;});
    if(cycle==0){EXPECT_FALSE(scan);continue;}
    ASSERT_TRUE(scan);
    EXPECT_NEAR(*scan,latest_pose-.1+.007,1e-12); // unchanged acquisition time
    EXPECT_LT(*scan,latest_pose); // a real later pose exists, no extrapolation
    ++integrations;
  }
  EXPECT_EQ(old_slot_integrations,0);
  EXPECT_EQ(integrations,39);
}
TEST(AerialSensorTiming, PrimaryRequiresExactPoseAndUnreadyScansExpire) {
  skid_aerial::PendingScans<std::shared_ptr<double>> pending;
  pending.push(std::make_shared<double>(1.1),1.1);
  pending.push(std::make_shared<double>(1.2),1.2);
  auto exact=[&](const std::shared_ptr<double>& p){return *p==1.1;};
  auto scan=pending.takeNewestReady(1.,1.3,.5,exact);
  ASSERT_TRUE(scan);EXPECT_DOUBLE_EQ(*scan,1.1);EXPECT_EQ(pending.size(),1u);
  EXPECT_FALSE(pending.takeNewestReady(1.,1.8,.5,exact));
  EXPECT_EQ(pending.size(),0u);
  pending.push(std::make_shared<double>(1.9),1.9);
  EXPECT_FALSE(pending.takeNewestReady(2.,2.,.5,[](const auto&){return true;}));
}
TEST(AerialSensorTiming, ConcurrentArrivalsMergeIntoABoundedQueue) {
  skid_aerial::PendingScans<std::shared_ptr<double>> pending,waiting;
  for(int i=0;i<20;++i)pending.push(std::make_shared<double>(i*.1),i*.1);
  EXPECT_EQ(pending.size(),4u);
  waiting.push(std::make_shared<double>(1.5),1.5);
  waiting.push(std::make_shared<double>(1.75),1.75);
  pending.merge(waiting);EXPECT_EQ(pending.size(),4u);
  auto scan=pending.takeNewestReady(0.,2.,.5,[](const auto& p){return *p<1.8;});
  ASSERT_TRUE(scan);EXPECT_DOUBLE_EQ(*scan,1.75);
  EXPECT_EQ(pending.size(),2u); // newer scans still await their own poses
}

// An actual synthetic sensor model: finite endpoints on a room's floor,
// ceiling and four walls. Map setup always uses ray measurements, never a free
// volume insertion API. It is deliberately independent of the planner logic.
std::vector<Vec> roomScan(const Vec& origin,bool wall=false,double slope=0) {
  std::vector<Vec> out;
  for(int az=0;az<720;++az)for(int el=-89;el<=89;++el) {
    const double a=az*M_PI/360.,e=el*M_PI/180.;Vec d(std::cos(e)*std::cos(a),std::cos(e)*std::sin(a),std::sin(e));
    double t=1e6;
    for(int axis=0;axis<2;++axis)if(std::abs(d[axis])>1e-8) {double u=((d[axis]>0?5.:-5.)-origin[axis])/d[axis];if(u>0)t=std::min(t,u);}
    if(d.z()>1e-8)t=std::min(t,(5.-origin.z())/d.z());
    double denominator=d.z()-slope*d.x();if(denominator< -1e-8)t=std::min(t,(slope*origin.x()-origin.z())/denominator);
    if(wall&&std::abs(d.x())>1e-8) {double tw=(1.-origin.x())/d.x();Vec q=origin+tw*d;if(tw>0&&std::abs(q.y())<1.&&q.z()<2.6)t=std::min(t,tw);}
    if(t<1e5)out.push_back(origin+t*d);
  }return out;
}

// Free space around a body without any ground return: the room's rays, all counted as misses.
void observeWithoutGroundAt(ObservedMap& map,const Vec& body) {
  const Vec sensor=body+Vec(0,0,.12);
  const auto endpoints=roomScan(sensor);
  map.integrate(sensor,endpoints,body,std::vector<uint8_t>(endpoints.size(),2),Eigen::Matrix3d::Identity(),488.6);
}

TEST(AerialObservedMap, OptionalPlanningClearanceBlocksNearbyObstacleWithoutChangingBodyState) {
  skid_aerial::MapConfig cfg;
  const Vec body(0,0,2), sensor=body+Vec(0,0,.12);
  ObservedMap map(cfg);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  // The physical body top is z=2.27; this measured voxel starts at z=2.4.
  // A 15 cm expanded plan must reject it while the actual body remains free.
  map.replaceSharedTerrain({}, {Vec(.1,.1,2.41)}, 10.);
  ASSERT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_EQ(map.bodyCollisionState(body,.15),ObservedMap::OCCUPIED);
  EXPECT_TRUE(map.segmentCollisionFree(body,body));
  EXPECT_FALSE(map.segmentCollisionFree(body,body,.15));
  const auto original=map.planningSnapshot(), expanded=map.planningSnapshot(.15);
  ASSERT_TRUE(original);ASSERT_TRUE(expanded);
  EXPECT_EQ(original->bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_EQ(expanded->bodyCollisionState(body),ObservedMap::OCCUPIED);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_DOUBLE_EQ(map.config().body_radius,cfg.body_radius);
  EXPECT_DOUBLE_EQ(map.config().body_half_height,cfg.body_half_height);
  EXPECT_FALSE(map.planningSnapshot(-.01));
  ObservedMap unknown(cfg);
  EXPECT_EQ(unknown.bodyCollisionState(body,.15),ObservedMap::UNKNOWN);
  EXPECT_FALSE(unknown.segmentCollisionFree(body,body,.15));
}

namespace {
ObservedMap rimMap(const Vec& body) {
  skid_aerial::MapConfig cfg; cfg.min_agl=.8; cfg.max_agl=5.;
  ObservedMap map(cfg); const Vec sensor=body+Vec(0,0,.12);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  return map;
}
}

TEST(AerialRimEscape, LeavesOneOccupiedVoxelWithoutComingNearer) {
  const Vec body(0,0,2); ObservedMap map=rimMap(body);
  EXPECT_FALSE(skid_aerial::PlanRimEscape(map,body,2.,.15,.8,.1).offered);   // free body: nothing to escape from
  map.replaceSharedTerrain({}, {Vec(.5,.1,2.)}, 10.);                          // voxel from x=0.4: 0.15 m deep
  ASSERT_EQ(map.bodyCollisionState(body),ObservedMap::OCCUPIED);
  const auto plan=skid_aerial::PlanRimEscape(map,body,2.,.151,.8,.1);
  ASSERT_TRUE(plan.offered)<<plan.why;
  EXPECT_EQ(plan.occupied,1); EXPECT_NEAR(plan.depth,.15,1e-6);
  EXPECT_LE(plan.length,.5);
  EXPECT_EQ(map.bodyState(plan.target,2.),ObservedMap::FREE);
  double last=0.;
  for(int i=0;i<=50;++i){
    const Vec p=body+(plan.target-body)*(i/50.);
    const double d=std::hypot(std::max(.4-p.x(),0.),std::max({-p.y(),p.y()-.2,0.}));
    EXPECT_GE(d+1e-9,last); last=d;
    EXPECT_TRUE(skid_aerial::RimEscapeStep(map,body,p,.151,1e-9));
  }
  // toward the voxel, by any amount over the tolerance, is refused
  EXPECT_FALSE(skid_aerial::RimEscapeStep(map,body,body+Vec(.02,0,0),.3,.005));
}

TEST(AerialRimEscape, RefusesDeepVoxelTrapAndNewContact) {
  const Vec body(0,0,2);
  ObservedMap deep=rimMap(body);
  deep.replaceSharedTerrain({}, {Vec(.3,.1,2.)}, 10.);                         // from x=0.2: 0.35 m deep
  EXPECT_STREQ(skid_aerial::PlanRimEscape(deep,body,2.,.15,.8,.1).why,"blocked_voxel_too_deep_in_body");
  ObservedMap trap=rimMap(body);                                               // closed in on four sides and above
  trap.replaceSharedTerrain({}, {Vec(.5,.1,2.),Vec(-.5,.1,2.),Vec(.1,.5,2.),Vec(.1,-.5,2.),Vec(.1,.1,2.25)}, 10.);
  const auto closed=skid_aerial::PlanRimEscape(trap,body,2.,.3,.8,.1);
  EXPECT_FALSE(closed.offered);
  ObservedMap other=rimMap(body);                                              // a second object 0.7 m behind: never touched
  std::vector<Vec> wall; for(double y=-1.5;y<=1.5;y+=.1)for(double z=1.5;z<=2.5;z+=.1)wall.push_back(Vec(-.7,y,z));
  wall.push_back(Vec(.5,.1,2.)); other.replaceSharedTerrain({}, wall, 10.);
  const auto between=skid_aerial::PlanRimEscape(other,body,2.,.151,.8,.1);
  if(between.offered)for(int i=0;i<=50;++i)
    EXPECT_GE((body+(between.target-body)*(i/50.)).x(),-.6+other.config().body_radius-1e-6);
  EXPECT_FALSE(skid_aerial::RimEscapeStep(other,body,body-Vec(.2,0,0),.3,.005));
  ObservedMap unseen{skid_aerial::MapConfig()};                                // nothing observed: no way out
  EXPECT_FALSE(skid_aerial::PlanRimEscape(unseen,body,2.,.15,.8,.1).offered);
}

// SKID_AERIAL_ESCAPE_BY_TIME at places where the drone was blocked in simulation (data/blocked_hover_cases.txt): where the escape has a
// way it is offered at the first attempt; where the blocked voxel is too deep it is refused every time, and after 10 s the drone is stuck.
TEST(AerialEscapeByTime, PlacesOfRecordedFlights) {
  std::ifstream file(AERIAL_TEST_DATA "/blocked_hover_cases.txt"); std::string line; int ways=0,deep=0;
  while(std::getline(file,line)) {
    if(line.empty()||line[0]=='#')continue;
    std::istringstream in(line); std::string name,wanted; double radius,x,y; Vec body;
    ASSERT_TRUE(in>>name>>radius>>wanted>>body.x()>>body.y()>>body.z());
    skid_aerial::MapConfig cfg; cfg.min_agl=.8; cfg.max_agl=5.; cfg.body_radius=radius;
    const Vec shift(std::floor(body.x()/cfg.resolution)*cfg.resolution,std::floor(body.y()/cfg.resolution)*cfg.resolution,0.);   // whole voxels
    std::vector<Vec> blocked;
    while(in>>x>>y)for(int k=-1;k<=1;++k)
      blocked.push_back(Vec(x,y,(std::floor(body.z()/cfg.resolution)+k+.5)*cfg.resolution)-shift);
    body-=shift;
    ObservedMap map(cfg); const Vec sensor=body+Vec(0,0,.12);
    map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
    map.replaceSharedTerrain({},blocked,10.);
    ASSERT_NE(map.bodyCollisionState(body),ObservedMap::FREE)<<name;
    skid_aerial::StuckWatch watch; double last=-1e9; int refused=0; bool offered=false,begun=false;
    for(double t=0;t<15.&&!offered;t+=.1) {
      skid_aerial::StuckInput now; now.now=t; now.known=now.blocked=now.at_rest=true; now.due=t-last>=1.-1e-9;
      const auto out=watch.step(now); begun|=out.begin;
      if(!out.attempt)continue;
      last=t; const auto plan=skid_aerial::PlanRimEscape(map,body,body.z(),.15,.8,.1);
      if(plan.offered) {
        offered=true; EXPECT_LT(t,1.)<<name; EXPECT_EQ(map.bodyState(plan.target,body.z()),ObservedMap::FREE)<<name;
        for(int i=0;i<=80;++i)EXPECT_TRUE(skid_aerial::RimEscapeStep(map,body,body+(plan.target-body)*(i/80.),.15,1e-9))<<name;
      } else {++refused; EXPECT_STREQ(plan.why,"blocked_voxel_too_deep_in_body")<<name; EXPECT_GT(plan.depth,.15)<<name; watch.refused(plan.why);}
    }
    if(wanted=="way") {++ways; EXPECT_TRUE(offered)<<name; EXPECT_FALSE(begun)<<name;}
    else {++deep; EXPECT_FALSE(offered)<<name; EXPECT_TRUE(begun)<<name; EXPECT_GE(refused,14)<<name;}
  }
  EXPECT_EQ(ways,2); EXPECT_EQ(deep,5);
}

TEST(AerialMinimumAglRecovery, MeasuredFreeVerticalAscentOnly) {
  skid_aerial::MapConfig cfg; cfg.min_agl=1.; cfg.nominal_agl=2.; cfg.max_agl=3.;
  const Vec body(0,0,.95),sensor=body+Vec(0,0,.12);
  ObservedMap map(cfg);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  ASSERT_TRUE(map.ground(body).known);
  ASSERT_EQ(map.bodyState(body),ObservedMap::AGL_INVALID);
  ASSERT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  Vec target;
  ASSERT_TRUE(skid_aerial::AglRecoveryTarget(map,body,.1,.25,target));
  EXPECT_NEAR(target.x(),body.x(),1e-9);
  EXPECT_NEAR(target.y(),body.y(),1e-9);
  EXPECT_EQ(map.bodyState(target),ObservedMap::FREE);
  EXPECT_TRUE(map.segmentCollisionFree(body,target));
  bool legal=false;
  EXPECT_FALSE(skid_aerial::AglRecoveryStep(map,body,body,body+Vec(.05,0,.02),.1,legal));
  EXPECT_FALSE(skid_aerial::AglRecoveryStep(map,body,body+Vec(0,0,.1),body+Vec(0,0,.05),.1,legal));
  EXPECT_FALSE(skid_aerial::AglRecoveryTarget(map,body,.01,.25,target));
  EXPECT_FALSE(skid_aerial::AglRecoveryTarget(map,Vec(0,0,2),.1,.25,target));
}

TEST(AerialMinimumAglRecovery, RejectsUnknownSpaceAndMeasuredObstacle) {
  skid_aerial::MapConfig cfg; cfg.min_agl=1.; cfg.nominal_agl=2.; cfg.max_agl=3.;
  const Vec body(0,0,.95),sensor=body+Vec(0,0,.12);
  Vec target;
  ObservedMap unknown(cfg);
  EXPECT_FALSE(skid_aerial::AglRecoveryTarget(unknown,body,.1,.25,target));
  ObservedMap map(cfg);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  ASSERT_TRUE(skid_aerial::AglRecoveryTarget(map,body,.1,.25,target));
  // An obstacle that intersects the destination envelope must reject ascent.
  map.replaceSharedTerrain({}, {body+Vec(0,0,.48)}, 10.);
  EXPECT_FALSE(skid_aerial::AglRecoveryTarget(map,body,.1,.25,target));
}
// A drone resting below its height band. The numbers come from a simulated flight, with the measured ground moved
// to z 0 (there: body z 0.584, ground 0.093, AGL 0.491; min_agl 0.8, max_agl 5.0, unknown ground allowed, 5 m
// vertical). The backend's own checks, in the order the node applies them: the start is refused for its height
// alone, the minimum-AGL recovery (deficit <= 0.10 m) does not apply, the below-band climb is offered, every step
// of it passes the swept-body check, and at its end the body state is FREE (what the bridge's ready_to_fly needs).
skid_aerial::MapConfig belowBandConfig() {
  skid_aerial::MapConfig cfg;cfg.min_agl=.8;cfg.nominal_agl=2.;cfg.max_agl=5.;
  cfg.allow_unknown_ground=true;cfg.allow_unknown_ground_vertical_motion=true;cfg.unknown_ground_max_vertical_change=5.;
  cfg.stationary_body_free_override=true;cfg.stationary_body_anchor_max_distance=.23;cfg.stationary_body_anchor_recent_free=true;
  cfg.shared_body_free_max_age=5.;
  return cfg;
}
TEST(AerialBelowBandClimb, StartRefusedThenClimbOfferedAndBodyFreeAfterIt) {
  const auto cfg=belowBandConfig();
  const Vec body(0,0,.491),sensor=body+Vec(0,0,.12);
  ObservedMap map(cfg);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),501.6);
  // 1. The refusal: measured ground, AGL 0.49 < 0.8, the body volume observed free.
  ASSERT_TRUE(map.ground(body).known);
  EXPECT_NEAR(body.z()-map.ground(body).z,.491,.03);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_EQ(map.bodyCollisionDiagnostic(body),"local_hits=0;shared_hits=0;unknown=0");
  ASSERT_EQ(map.bodyState(body,map.center().z()),ObservedMap::AGL_INVALID);   // start_not_observed_body_free_or_agl
  // A goal 1.34 m higher (the planner's was 1.886) does not help: the start itself is refused.
  EXPECT_FALSE(map.segmentFree(body,body+Vec(0,0,.3),map.center().z()));
  // 2. The minimum-AGL recovery does not apply (deficit 0.31 > 0.10).
  Vec old_target;
  EXPECT_FALSE(skid_aerial::AglRecoveryTarget(map,body,.10,.25,old_target));
  // 3. The below-band climb is offered with these numbers.
  const auto plan=skid_aerial::PlanBelowBandClimb(map,body,.6,.25);
  ASSERT_TRUE(plan.offered)<<plan.why;
  EXPECT_NEAR(plan.agl,.491,.03);
  EXPECT_NEAR(plan.deficit,.309,.03);
  EXPECT_LE(plan.deficit,.6);
  EXPECT_NEAR(plan.target.z(),plan.ground_z+.8+.25,1e-9);
  EXPECT_NEAR(plan.target.x(),body.x(),1e-12);EXPECT_NEAR(plan.target.y(),body.y(),1e-12);
  // A smaller permitted deficit refuses it and says why.
  const auto small=skid_aerial::PlanBelowBandClimb(map,body,.3,.25);
  EXPECT_FALSE(small.offered);EXPECT_STREQ(small.why,"deficit_above_maximum");
  // 4. Each step of the ascent (a quarter voxel, as the node samples it) passes the recovery rule and the swept
  // body check; it is below the band first and legal from some step on, never below again.
  const int count=std::max(1,int(std::ceil((plan.target-body).norm()/(cfg.resolution*.25))));
  Vec previous=body;bool legal=false;int below=0;
  for(int i=0;i<=count;++i) {
    const Vec next=body+(plan.target-body)*(double(i)/count);
    ASSERT_TRUE(skid_aerial::AglRecoveryStep(map,body,previous,next,.6,legal))<<"step "<<i;
    ASSERT_TRUE(map.segmentCollisionFree(previous,next))<<"step "<<i;
    if(!legal)++below;
    previous=next;
  }
  EXPECT_TRUE(legal);EXPECT_GT(below,0);
  // The limit of the minimum-AGL recovery refuses the first step of the same ascent.
  bool old_legal=false;
  EXPECT_FALSE(skid_aerial::AglRecoveryStep(map,body,body,body+Vec(0,0,.05),.10,old_legal));
  // 5. After the climb: FREE in the planning snapshot and in the map with the scan taken there.
  EXPECT_EQ(map.bodyState(plan.target),ObservedMap::FREE);
  const Vec up_sensor=plan.target+Vec(0,0,.12);
  map.integrate(up_sensor,roomScan(up_sensor),plan.target,{},Eigen::Matrix3d::Identity(),505.);
  ASSERT_TRUE(map.ground(plan.target).known);
  EXPECT_NEAR(plan.target.z()-map.ground(plan.target).z,1.05,.03);
  EXPECT_EQ(map.bodyState(plan.target),ObservedMap::FREE);
  // From there a start is no longer refused, and no further climb is offered.
  const auto again=skid_aerial::PlanBelowBandClimb(map,plan.target,.6,.25);
  EXPECT_FALSE(again.offered);EXPECT_STREQ(again.why,"not_below_band");
}
TEST(AerialBelowBandClimb, RefusedWhenTheColumnAboveIsNotObservedFree) {
  const auto cfg=belowBandConfig();
  const Vec body(0,0,.491),sensor=body+Vec(0,0,.12);
  // (a) Nothing observed above z 0.9: every ray is cut there and counts as a miss (free up to the cut, no hit).
  // The body volume (top 0.76) is observed free, the volume at the climb's end (0.78..1.32) is not.
  {
    auto endpoints=roomScan(sensor);std::vector<uint8_t> status(endpoints.size(),1);
    for(size_t i=0;i<endpoints.size();++i)if(endpoints[i].z()>.9) {
      const Vec d=endpoints[i]-sensor;endpoints[i]=sensor+d*((.9-sensor.z())/d.z());status[i]=2;
    }
    ObservedMap map(cfg);
    map.integrate(sensor,endpoints,body,status,Eigen::Matrix3d::Identity(),501.6);
    ASSERT_TRUE(map.ground(body).known);
    ASSERT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
    ASSERT_EQ(map.bodyState(body),ObservedMap::AGL_INVALID);
    const auto plan=skid_aerial::PlanBelowBandClimb(map,body,.6,.25);
    EXPECT_FALSE(plan.offered);
    EXPECT_STREQ(plan.why,"target_not_observed_free_in_band");
    EXPECT_NEAR(plan.deficit,.309,.03);          // the numbers are still there for the log
    Vec target;EXPECT_FALSE(skid_aerial::AglRecoveryTarget(map,body,.6,.25,target));
  }
  // (b) A measured obstacle in the column (a branch 0.9 m above the body centre, over the climb's end volume).
  {
    ObservedMap map(cfg);
    map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),501.6);
    ASSERT_TRUE(skid_aerial::PlanBelowBandClimb(map,body,.6,.25).offered);
    map.replaceSharedTerrain({}, {body+Vec(.1,.1,.75)}, 501.6);
    const auto plan=skid_aerial::PlanBelowBandClimb(map,body,.6,.25);
    EXPECT_FALSE(plan.offered);
    EXPECT_STREQ(plan.why,"target_not_observed_free_in_band");
  }
  // (c) Free at both ends, blocked between them only: a longer ascent (clearance 1.2 m) with an obstacle half way.
  {
    ObservedMap map(cfg);
    map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),501.6);
    ASSERT_TRUE(skid_aerial::PlanBelowBandClimb(map,body,.6,1.2).offered);
    map.replaceSharedTerrain({}, {body+Vec(.1,.1,.85)}, 501.6);
    const auto plan=skid_aerial::PlanBelowBandClimb(map,body,.6,1.2);
    EXPECT_FALSE(plan.offered);
    EXPECT_STREQ(plan.why,"column_not_observed_free_over_measured_ground");
  }
}
TEST(AerialBelowBandClimb, OtherRefusalsNameTheirCondition) {
  const auto cfg=belowBandConfig();
  ObservedMap empty(cfg);
  EXPECT_STREQ(skid_aerial::PlanBelowBandClimb(empty,Vec(0,0,.491),.6,.25).why,"body_volume_not_observed_free");
  const Vec body(0,0,.491),sensor=body+Vec(0,0,.12);
  ObservedMap map(cfg);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),501.6);
  EXPECT_STREQ(skid_aerial::PlanBelowBandClimb(map,body,0.,.25).why,"invalid_input");
  EXPECT_STREQ(skid_aerial::PlanBelowBandClimb(map,body,.6,0.).why,"invalid_input");
  // An obstacle inside the body volume: never a climb.
  map.replaceSharedTerrain({}, {body+Vec(.1,.1,.1)}, 501.6);
  EXPECT_STREQ(skid_aerial::PlanBelowBandClimb(map,body,.6,.25).why,"body_volume_occupied");
  // Inside the band: nothing to do.
  const Vec high(0,0,2.),high_sensor=high+Vec(0,0,.12);
  ObservedMap legal(cfg);
  legal.integrate(high_sensor,roomScan(high_sensor),high,{},Eigen::Matrix3d::Identity(),10.);
  ASSERT_EQ(legal.bodyState(high),ObservedMap::FREE);
  EXPECT_STREQ(skid_aerial::PlanBelowBandClimb(legal,high,.6,.25).why,"not_below_band");
}
// SKID_AERIAL_INFLIGHT_HEIGHT: the ground under a flight planned over unknown ground becomes measured, AGL 0.68
// (numbers of the same simulated flight). The occupancy-only recheck (switch off) lets the flight go on; the height
// recheck refuses the remaining trajectory, and the below-band climb is offered from where the body stops.
TEST(AerialBelowBandClimb, InFlightHeightCheckStopsWhereTheOccupancyCheckDoesNotAndTheClimbFollows) {
  const auto cfg=belowBandConfig();
  ObservedMap map(cfg);
  const Vec body(0,0,.68),ahead=body+Vec(.3,0,-.02);
  observeWithoutGroundAt(map,body);
  const auto planned=map.planningSnapshot();
  ASSERT_FALSE(planned->ground(body).known);
  ASSERT_TRUE(planned->segmentFree(body,ahead,body.z()));            // as planned: unknown ground, current height
  const Vec sensor=body+Vec(0,0,.12);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),492.6);
  ASSERT_TRUE(map.ground(body).known);
  EXPECT_NEAR(body.z()-map.ground(body).z,.68,.03);
  EXPECT_TRUE(map.segmentCollisionFree(body,ahead));                 // check_height false: the flight goes on
  EXPECT_FALSE(map.segmentFree(body,ahead,body.z()));                // check_height true: stopped here
  const auto plan=skid_aerial::PlanBelowBandClimb(map,body,.6,.25);
  ASSERT_TRUE(plan.offered)<<plan.why;
  EXPECT_NEAR(plan.deficit,.12,.03);
  EXPECT_EQ(map.bodyState(plan.target),ObservedMap::FREE);
}
TEST(AerialDirectEdgeBatch, MatchesIndividualChecksInBothDirectionsAndAcrossSnapshots) {
  skid_aerial::MapConfig config;
  config.allow_unknown_ground=true;
  config.allow_unknown_ground_vertical_motion=true;
  const Vec body(0,0,2),sensor(0,0,2.12);
  ObservedMap map(config);
  map.integrate(sensor,roomScan(sensor,true),body,{},Eigen::Matrix3d::Identity(),10.);
  const auto first=map.planningSnapshot();
  auto compare = [&](const ObservedMap& snapshot) {
    skid_aerial::DirectEdgeBatch batch(snapshot,1000);
    const double height=snapshot.center().z();
    const auto original = [&](const Vec& a,const Vec& b,std::string& reason) {
      if(!a.allFinite()||!b.allFinite()){reason="nonfinite_endpoint";return false;}
      if(snapshot.bodyState(a,height)!=ObservedMap::FREE){reason="start_not_observed_body_free_or_agl";return false;}
      if(snapshot.bodyState(b,height)!=ObservedMap::FREE){reason="goal_not_observed_body_free_or_agl";return false;}
      if(snapshot.segmentFree(a,b,height)){reason="direct_swept_free";return true;}
      reason="blocked_or_unknown_swept_edge";return false;
    };
    int free=0, blocked=0;
    for(int x=-3;x<=3;++x)for(int y=-3;y<=3;++y)for(int z=0;z<3;++z) {
      const Vec a(x*.55,y*.55,1.25+z*.55);
      for(const Vec& delta : std::vector<Vec>{{.55,0,0},{0,.55,0},{.55,.55,.375}}) {
        const Vec b=a+delta;
        for(bool reverse : {false,true}) {
          const Vec& start=reverse?b:a;const Vec& goal=reverse?a:b;
          std::string expected_reason,actual_reason;
          const bool expected=original(start,goal,expected_reason);
          const bool actual=batch.query(start,goal,actual_reason);
          EXPECT_EQ(actual,expected);EXPECT_EQ(actual_reason,expected_reason);
          expected ? ++free : ++blocked;
        }
      }
    }
    std::string reason;
    EXPECT_FALSE(batch.query(Vec(std::numeric_limits<double>::quiet_NaN(),0,0),body,reason));
    EXPECT_EQ(reason,"nonfinite_endpoint");
    EXPECT_GT(free,0);EXPECT_GT(blocked,0);
  };
  compare(*first);
  map.replaceSharedTerrain({}, {Vec(.5,0,2)}, 10.);
  const auto changed=map.planningSnapshot();
  compare(*changed);
  // The original immutable snapshot and its checks remain valid after the
  // live map acquires an obstacle; a new batch must use the new snapshot.
  compare(*first);
}
TEST(AerialObservedMap, UnknownIsBlockedAndGroundNeedsSupport) {
  ObservedMap map;EXPECT_EQ(map.bodyState(Vec(0,0,2)),ObservedMap::UNKNOWN);EXPECT_FALSE(map.ground(Vec::Zero()).known);
  map.integrate(Vec(0,0,2.12),{Vec(1,0,0),Vec(1,.1,0),Vec(1,-.1,0)},Vec(0,0,2));
  EXPECT_FALSE(map.ground(Vec(0,0,2)).known);EXPECT_EQ(map.occupancy(Vec(0,3,3)),ObservedMap::UNKNOWN);
}
TEST(AerialObservedMap, SharedMeasuredGroundDoesNotCreateFreeSpaceAndCanBeInvalidated) {
  ObservedMap map; const Vec body(0,0,2);
  map.integrate(body,{body+Vec(5,0,0)},body,{2},Eigen::Matrix3d::Identity(),10.);
  ASSERT_FALSE(map.ground(body).known);
  std::vector<Vec> measured;
  for(int x=-7;x<=7;++x)for(int y=-7;y<=7;++y) measured.emplace_back(.2*x,.2*y,0.);
  const auto before=map.occupancy(Vec(0,2,2));
  map.replaceSharedGround(measured,10.);
  ASSERT_TRUE(map.ground(body).known);
  EXPECT_NEAR(map.ground(body).z,0.,.05);
  EXPECT_EQ(map.occupancy(Vec(0,2,2)),before);
  map.replaceSharedGround({},std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(map.ground(body).known);
  EXPECT_EQ(map.occupancy(Vec(0,2,2)),before);
}
TEST(AerialObservedMap, SharedObstacleBlocksObservedFreeSpaceWithoutCreatingFreeRays) {
  ObservedMap map;const Vec body(0,0,2),sensor=body+Vec(0,0,.12),obstacle(.2,0,2);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  ASSERT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  ASSERT_EQ(map.occupancy(obstacle),ObservedMap::FREE);
  const Vec unknown(12,12,2);
  ASSERT_EQ(map.occupancy(unknown),ObservedMap::UNKNOWN);
  map.replaceSharedTerrain({}, {obstacle}, 10.);
  EXPECT_EQ(map.occupancy(obstacle),ObservedMap::OCCUPIED);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::OCCUPIED);
  EXPECT_FALSE(map.segmentCollisionFree(body,body+Vec(.5,0,0)));
  EXPECT_EQ(map.occupancy(unknown),ObservedMap::UNKNOWN);
  const auto snapshot=map.planningSnapshot();
  EXPECT_EQ(snapshot->bodyCollisionState(body),ObservedMap::OCCUPIED);
  map.replaceSharedTerrain({}, {}, std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(map.occupancy(obstacle),ObservedMap::FREE);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_EQ(snapshot->bodyCollisionState(body),ObservedMap::OCCUPIED);
  map.replaceSharedTerrain({}, {obstacle}, 10.);
  map.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),14.);
  EXPECT_EQ(map.occupancy(obstacle),ObservedMap::FREE);
  const Vec local_obstacle=sensor+Vec(2,0,0);
  map.integrate(sensor,{local_obstacle},body,{},Eigen::Matrix3d::Identity(),14.1);
  ASSERT_EQ(map.occupancy(local_obstacle),ObservedMap::OCCUPIED);
  map.replaceSharedTerrain({}, {obstacle}, 14.1);
  map.replaceSharedTerrain({}, {}, std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(map.occupancy(local_obstacle),ObservedMap::OCCUPIED);
}
TEST(AerialObservedMap, RecentLocalFreeEvidenceCanResolveSharedBodyGhost) {
  skid_aerial::MapConfig config;
  config.shared_body_free_override=true;
  config.shared_body_free_max_age=.75;
  ObservedMap map(config);
  // Inside the clearance cylinder, but outside the physical rotor guard.
  const Vec body(0,0,2),sensor=body+Vec(0,0,.12),inside(.5,0,2),outside(1.,0,2);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  ASSERT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  ASSERT_EQ(map.occupancy(inside),ObservedMap::FREE);
  map.replaceSharedTerrain({}, {inside,outside}, 10.);
  EXPECT_EQ(map.occupancy(inside),ObservedMap::FREE);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_EQ(map.occupancy(outside),ObservedMap::OCCUPIED);
  EXPECT_FALSE(map.segmentCollisionFree(body,outside));
  const auto snapshot=map.planningSnapshot();
  EXPECT_EQ(snapshot->bodyCollisionState(body),ObservedMap::FREE);
  // Empty later scans do not extend the lifetime of old free evidence.
  map.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),11.);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::OCCUPIED);
  EXPECT_EQ(snapshot->bodyCollisionState(body),ObservedMap::FREE);

  // No local free observation, or a current local hit, must never be erased.
  ObservedMap unknown(config);
  ObservedMap::PreparedScan scan;
  scan.valid=true;scan.body=body;scan.stamp=10.;
  unknown.integratePrepared(scan);
  unknown.replaceSharedTerrain({}, {inside},10.);
  EXPECT_EQ(unknown.occupancy(inside),ObservedMap::OCCUPIED);
  scan.stamp=10.1;scan.hits.insert(unknown.key(inside));
  unknown.integratePrepared(scan);
  EXPECT_EQ(unknown.occupancy(inside),ObservedMap::OCCUPIED);
}
TEST(AerialObservedMap, SharedSelfReturnUsesPhysicalBodyNotClearanceEnvelope) {
  skid_aerial::MapConfig config; config.shared_body_free_override=true;
  ObservedMap map(config); const Vec body(0,0,2), self(.2,0,2), margin(.5,0,2);
  ObservedMap::PreparedScan scan;scan.valid=true;scan.body=body;scan.stamp=10.;
  map.integratePrepared(scan);
  map.replaceSharedTerrain({}, {self,margin},10.);
  EXPECT_EQ(map.occupancy(self),ObservedMap::UNKNOWN);
  EXPECT_EQ(map.occupancy(margin),ObservedMap::OCCUPIED);
  // Removing a shared self return must not erase a measured local hit.
  scan.stamp=10.1;scan.hits.insert(map.key(self));map.integratePrepared(scan);
  EXPECT_EQ(map.occupancy(self),ObservedMap::OCCUPIED);
  // A tilted guard is checked in its actual BODY orientation.
  ObservedMap tilted(config); scan.hits.clear();scan.stamp=20.;
  scan.body_rotation=Eigen::AngleAxisd(.5,Vec::UnitY()).toRotationMatrix();
  tilted.integratePrepared(scan);
  const Vec rotated=body+scan.body_rotation*Vec(.3,0,0);
  tilted.replaceSharedTerrain({}, {rotated},20.);
  EXPECT_EQ(tilted.occupancy(rotated),ObservedMap::UNKNOWN);
  // A shared observation too old to correlate with the current body pose
  // cannot be dismissed just because it intersects the present physical body.
  ObservedMap stale(config);scan.body_rotation=Eigen::Matrix3d::Identity();
  stale.integratePrepared(scan);
  stale.replaceSharedTerrain({}, {self},19.);
  EXPECT_EQ(stale.occupancy(self),ObservedMap::OCCUPIED);
  // When a real pose at the cloud timestamp is available, a delayed terrain
  // update can remove only its physical self return without clearing nearby
  // obstacle points or local LiDAR hits.
  ObservedMap delayed(config);scan.hits.clear();scan.stamp=20.;
  delayed.integratePrepared(scan);
  const auto rotation=Eigen::Matrix3d::Identity().eval();
  delayed.replaceSharedTerrain({}, {self,margin},19.,&body,&rotation);
  EXPECT_EQ(delayed.occupancy(self),ObservedMap::UNKNOWN);
  EXPECT_EQ(delayed.occupancy(margin),ObservedMap::OCCUPIED);
  scan.stamp=20.1;scan.hits.insert(delayed.key(self));delayed.integratePrepared(scan);
  EXPECT_EQ(delayed.occupancy(self),ObservedMap::OCCUPIED);
}
TEST(AerialObservedMap, TerrainUpdateWindowKeepsRecentLocallyFreeBodyOnly) {
  skid_aerial::MapConfig config;
  config.shared_body_free_override=true;config.shared_body_free_max_age=3.;
  ObservedMap map(config);
  const Vec body(0,0,2), sensor=body+Vec(0,0,.12), inside(.5,0,2), outside(1.,0,2);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  map.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),12.);
  map.replaceSharedTerrain({}, {inside,outside},12.);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_EQ(map.occupancy(outside),ObservedMap::OCCUPIED);
  // A later shared obstacle is no longer overridden once the real local
  // free measurement expires; repeating an empty scan does not renew it.
  map.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),13.1);
  map.replaceSharedTerrain({}, {inside,outside},13.1);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::OCCUPIED);

  ObservedMap local_hit(config);
  local_hit.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  local_hit.integrate(sensor,{inside},body,{},Eigen::Matrix3d::Identity(),10.1);
  local_hit.replaceSharedTerrain({}, {inside},10.1);
  EXPECT_EQ(local_hit.bodyCollisionState(body),ObservedMap::OCCUPIED);
}
TEST(AerialObservedMap, HoverKeepsMeasuredBodyFreeEvidenceUntilMovementOrLocalHit) {
  skid_aerial::MapConfig config;
  config.shared_body_free_override=true;config.shared_body_free_max_age=3.;
  config.stationary_body_free_override=true;config.stationary_body_anchor_max_distance=.15;
  const Vec body(0,0,2), sensor=body+Vec(0,0,.12), inside(.5,0,2), outside(1.,0,2);
  ObservedMap map(config);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  ASSERT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  // No new rays through this blind part of the body for three minutes.
  map.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),190.);
  map.replaceSharedTerrain({}, {inside,outside},190.);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_EQ(map.occupancy(outside),ObservedMap::OCCUPIED);
  EXPECT_EQ(map.planningSnapshot()->bodyCollisionState(body),ObservedMap::FREE);
  // Leaving the anchored pose invalidates it permanently, even on return.
  const Vec moved=body+Vec(.16,0,0);
  map.integrate(sensor,{},moved,{},Eigen::Matrix3d::Identity(),191.);
  map.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),192.);
  map.replaceSharedTerrain({}, {inside},192.);
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::OCCUPIED);
  // An actual new local hit always blocks, including at the anchored pose.
  ObservedMap hit(config);
  hit.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  hit.integrate(sensor,{inside},body,{},Eigen::Matrix3d::Identity(),190.);
  hit.replaceSharedTerrain({}, {inside},190.);
  EXPECT_EQ(hit.bodyCollisionState(body),ObservedMap::OCCUPIED);
  // No local free measurement means there is never an override.
  ObservedMap unknown(config);ObservedMap::PreparedScan scan;
  scan.valid=true;scan.body=body;scan.stamp=190.;unknown.integratePrepared(scan);
  unknown.replaceSharedTerrain({}, {inside},190.);
  EXPECT_EQ(unknown.occupancy(inside),ObservedMap::OCCUPIED);
}
TEST(AerialObservedMap, ObservedSlopeUsesElevationNotIntensityOrZero) {
  ObservedMap map;Vec body(0,0,2);map.integrate(body+Vec(0,0,.12),roomScan(body+Vec(0,0,.12),false,.2),body);
  auto here=map.ground(body);ASSERT_TRUE(here.known);EXPECT_NEAR(here.z,0,.05);
  auto uphill=map.ground(Vec(1.5,0,2.3));ASSERT_TRUE(uphill.known);EXPECT_NEAR(uphill.z,.3,.08);
  EXPECT_EQ(map.bodyState(Vec(1.5,0,.8)),ObservedMap::AGL_INVALID);
  EXPECT_EQ(map.bodyState(Vec(1.5,0,3.5)),ObservedMap::AGL_INVALID);
  EXPECT_FALSE(map.ground(Vec(15,0,0)).known);
}
TEST(AerialObservedMap, FreeEndpointsDoNotApproveWallOrUnknownEdge) {
  ObservedMap map;Vec left(0,0,2),right(2,0,2);
  auto l=roomScan(left+Vec(0,0,.12),true);auto r=roomScan(right+Vec(0,0,.12),true);
  map.integrate(left+Vec(0,0,.12),l,left);map.integrate(right+Vec(0,0,.12),r,right);
  ASSERT_EQ(map.bodyState(left),ObservedMap::FREE);
  ASSERT_EQ(map.bodyState(right),ObservedMap::FREE);
  EXPECT_FALSE(map.segmentFree(left,right));
  EXPECT_TRUE(map.segmentFree(Vec(0,0,2.95),Vec(2,0,2.95)));
  EXPECT_FALSE(map.segmentFree(left,Vec(15,0,2)));
  EXPECT_NE(map.bodyState(Vec(1,0,2)),ObservedMap::FREE);
  EXPECT_NE(map.bodyState(Vec(1,0,3.5)),map.bodyState(Vec(1,0,2)));
}
TEST(AerialObservedMap, ExplicitMissClearsOnlyItsMeasuredRayAndInvalidDoesNotClear) {
  ObservedMap map;
  map.integrate(Vec(0,0,.12),{Vec(5,0,.12),Vec(0,5,.12)},Vec::Zero(),{2,0});
  EXPECT_EQ(map.occupancy(Vec(2,0,.12)),ObservedMap::FREE);
  EXPECT_EQ(map.occupancy(Vec(5,0,.12)),ObservedMap::UNKNOWN);
  EXPECT_EQ(map.occupancy(Vec(0,2,.12)),ObservedMap::UNKNOWN);
  EXPECT_TRUE(map.occupiedPoints().empty());
}
TEST(AerialSensorContract, DualMid360HousingAndRemovedSideSensorRegion) {
  ObservedMap map;
  const Eigen::Matrix3d rotation=(Eigen::AngleAxisd(.7,Vec::UnitZ())*Eigen::AngleAxisd(.2,Vec::UnitX())).toRotationMatrix();
  const Vec body(1,2,3),sensor=body+rotation*Vec(0,0,-.20);
  // Inverted housing: optical z=-.20 plus native -Z housing offset of 35 mm.
  const Vec housing_center(0,0,-.165);
  map.integrate(sensor,{body+rotation*housing_center},body,{1},rotation);
  map.integrate(body+rotation*skid_aerial::topMid360Translation(),
      {body+rotation*Vec(0,0,.165)},body,{1},rotation);
  EXPECT_TRUE(map.occupiedPoints().empty());
  EXPECT_EQ(map.occupancy(body+rotation*Vec(0,0,.4)),ObservedMap::UNKNOWN);
  // A return beside the body, outside both housings, is environment and never masked.
  const Vec outside(.4668,0,.1725);
  map.integrate(sensor,{body+rotation*outside},body,{1},rotation);
  ASSERT_EQ(map.occupiedPoints().size(),1u);
  EXPECT_EQ(map.occupancy(body+rotation*outside),ObservedMap::OCCUPIED);
}
TEST(AerialSensorContract, DelayedUpperAcquisitionDoesNotMoveCurrentHeightBackwards) {
  skid_aerial::MapConfig config;config.allow_unknown_ground=true;
  ObservedMap map(config);
  const Vec current(12,-4,3.4),older(12,-4,3.35);
  map.integrate(current+skid_aerial::mid360Translation(),{current+Vec(5,0,-.2)},current,{2},Eigen::Matrix3d::Identity(),10.2);
  map.integrate(older+skid_aerial::topMid360Translation(),{older+Vec(5,0,.2)},older,{2},Eigen::Matrix3d::Identity(),10.1);
  EXPECT_DOUBLE_EQ(map.heightReference(current).z,current.z());
}
TEST(AerialSensorContract, InvertedOpticalAxesMatchPhysicalJoint) {
  const auto& rotation=skid_aerial::mid360Rotation();
  EXPECT_LT((skid_aerial::mid360Translation()-Vec(0,0,-.20)).norm(),1e-12);
  EXPECT_LT((rotation*Vec::UnitX()-Vec::UnitX()).norm(),1e-12);
  EXPECT_LT((rotation*Vec::UnitY()+Vec::UnitY()).norm(),1e-12);
  EXPECT_LT((rotation*Vec::UnitZ()+Vec::UnitZ()).norm(),1e-12);
}
TEST(AerialObservedMap, SelfReturnNeverClearsSpaceBehindBody) {
  ObservedMap map;
  map.integrate(Vec(0,0,.12),{Vec(.30,0,.06)},Vec::Zero(),{1});
  EXPECT_EQ(map.occupancy(Vec(1.2,0,-.12)),ObservedMap::UNKNOWN);
  EXPECT_TRUE(map.occupiedPoints().empty());
}
TEST(AerialObservedMap, SelfPayloadUsesEstimatorBodyOrientation) {
  ObservedMap map;const Eigen::Matrix3d rotation=Eigen::AngleAxisd(M_PI/4,Vec::UnitZ()).toRotationMatrix();
  const Vec measured_payload=rotation*Vec(.045,.045,-.15);
  map.integrate(Vec(0,0,-.30),{measured_payload},Vec::Zero(),{1},rotation);
  EXPECT_TRUE(map.occupiedPoints().empty());
  EXPECT_EQ(map.occupancy(Vec(0,.5,.3)),ObservedMap::UNKNOWN);
}
TEST(FuelPolynomial, SingleSegmentPreservesThreeDimensionalBoundaryDerivatives) {
  Eigen::MatrixXd points(2,3);points<<0,0,2,1,.4,2.8;Eigen::VectorXd times(1);times<<4;
  Vec v(.1,.03,.05),a(.02,0,.01);fast_planner::PolynomialTraj traj;
  fast_planner::PolynomialTraj::waypointsTraj(points,v,Vec::Zero(),a,Vec::Zero(),times,traj);
  EXPECT_LT((traj.evaluate(0,0)-Vec(0,0,2)).norm(),1e-10);
  EXPECT_LT((traj.evaluate(0,1)-v).norm(),1e-10);EXPECT_LT((traj.evaluate(0,2)-a).norm(),1e-10);
  EXPECT_LT((traj.evaluate(4,0)-Vec(1,.4,2.8)).norm(),1e-9);
  EXPECT_LT(traj.evaluate(4,1).norm(),1e-9);EXPECT_LT(traj.evaluate(4,2).norm(),1e-9);
  EXPECT_GT(traj.evaluate(2,0).z(),2.2);
}
TEST(AerialDerivatives, ConstantVelocityAndAccelerationUseOriginalTimestamps) {
  skid_aerial::DerivativeEstimator fit;
  Vec velocity(.3,-.1,.15),acceleration(.04,.02,-.03);
  for(int i=0;i<=50;++i){double t=.1*i;auto e=fit.update(t,Vec(1,2,3)+velocity*t+.5*acceleration*t*t);
    if(i>=6){ASSERT_TRUE(e.valid);EXPECT_LT((e.velocity-velocity-acceleration*t).norm(),1e-8);EXPECT_LT((e.acceleration-acceleration).norm(),1e-8);}}
  fit.reset();for(int i=0;i<=40;++i){double t=.1*i;auto e=fit.update(t,Vec(1,2,3)+velocity*t);if(i>=6){ASSERT_TRUE(e.valid);EXPECT_LT((e.velocity-velocity).norm(),1e-8);EXPECT_LT(e.acceleration.norm(),1e-8);}}
}
TEST(AerialDerivatives, NoiseIsReducedWithoutClampingAndGapsInvalidateHistory) {
  skid_aerial::DerivativeEstimator fit;double raw_error=0,fit_error=0,previous=0;int count=0;
  for(int i=0;i<=150;++i){double t=.1*i;double z=.2*t+.03*std::sin(17*t)+.015*std::cos(31*t);auto e=fit.update(t,Vec(0,0,z));
    if(i>30){ASSERT_TRUE(e.valid);raw_error+=std::pow((z-previous)/.1-.2,2);fit_error+=std::pow(e.velocity.z()-.2,2);++count;}previous=z;}
  ASSERT_GT(count,100);EXPECT_LT(fit_error,raw_error*.1);
  EXPECT_FALSE(fit.update(15,Vec(0,0,3)).valid); // duplicate timestamp rejected
  EXPECT_FALSE(fit.update(16,Vec(0,0,3.2)).valid); // acquisition gap clears support
  EXPECT_FALSE(fit.update(16.1,Vec(0,0,3.22)).valid);
  for(int i=2;i<=6;++i){auto e=fit.update(16+.1*i,Vec(0,0,3.2+.02*i));if(i==6){ASSERT_TRUE(e.valid);EXPECT_NEAR(e.velocity.z(),.2,1e-8);}}
}
// Deterministic measured ground returns, independent of the cache internals.
std::vector<Vec> floorHits(double z,double low=-2.,double high=2.,double xoffset=0) {
  std::vector<Vec> hits;
  for(double x=low;x<=high+1e-6;x+=.12)for(double y=low;y<=high+1e-6;y+=.12)hits.emplace_back(x+xoffset,y,z);
  return hits;
}
void measuredFloor(ObservedMap& map,const Vec& body,const std::vector<Vec>& hits,double stamp) {
  map.integrate(body+Vec(0,0,-.22),hits,body,{},Eigen::Matrix3d::Identity(),stamp);
}
TEST(AerialGroundRecovery, JointTerrainRefreshPreservesFreshLocalOnlyGround) {
  skid_aerial::MapConfig config; config.allow_unknown_ground=true;
  ObservedMap map(config); const Vec body(0,0,2.5);
  ObservedMap::PreparedScan scan; scan.valid=true; scan.body=body;
  for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y) {
    scan.ground[{x,y,0}]=Vec((x+.25)*.2,(y+.25)*.2,0);
    for(int z=7;z<=15;++z)scan.misses.insert({x,y,z});
  }
  for(int i=0;i<8;++i) {scan.stamp=10.+i*.1;map.integratePrepared(scan);}
  const Vec candidate(3.,0.,2.);
  ASSERT_TRUE(map.ground(candidate).known);
  ASSERT_EQ(map.bodyState(candidate),ObservedMap::FREE);
  map.replaceSharedGround({},scan.stamp);
  EXPECT_TRUE(map.ground(candidate).known)
      << "a shared-map refresh erased ground supported entirely by current local measurements";
  EXPECT_EQ(map.bodyState(candidate),ObservedMap::FREE)
      << "the ground-cache reset needlessly removed an otherwise valid aerial viewpoint";
}
TEST(AerialGroundRecovery, ChangedJointTerrainInvalidatesSharedDependentGround) {
  ObservedMap map; const Vec body(0,0,2.5), candidate(.6,0,2.);
  map.integrate(body,{body+Vec(5,0,0)},body,{2},Eigen::Matrix3d::Identity(),10.);
  map.replaceSharedGround(floorHits(0.,-3.,3.),10.);
  ASSERT_TRUE(map.ground(candidate).known);
  ASSERT_NEAR(map.ground(candidate).z,0.,1e-8);
  map.replaceSharedGround(floorHits(.6,-3.,3.),10.);
  const auto updated=map.ground(candidate);
  EXPECT_TRUE(!updated.known || std::abs(updated.z-.6)<1e-8)
      << "a cached plane survived after its shared support changed";
}
TEST(AerialGroundRecovery, LocallyFittedPatchLosesConnectionWhenSharedBridgeDisappears) {
  ObservedMap map; const Vec body(0,0,2.5), candidate(3.,0.,2.);
  ObservedMap::PreparedScan scan; scan.valid=true; scan.body=body; scan.stamp=10.;
  // Local returns only to one side cannot establish a supported body floor.
  for(int x=5;x<=20;++x)for(int y=-20;y<=20;++y)
    scan.ground[{x,y,0}]=Vec((x+.25)*.2,(y+.25)*.2,0);
  map.integratePrepared(scan);
  ASSERT_FALSE(map.ground(body).known);
  // Shared support encloses the body but does not reach the distant patch.
  map.replaceSharedGround(floorHits(0.,-1.3,1.3),scan.stamp);
  for(int i=0;i<8;++i) {scan.stamp=10.1+i*.1;map.integratePrepared(scan);}
  ASSERT_TRUE(map.ground(candidate).known);
  ASSERT_TRUE(map.ground(candidate).depends_on_shared);
  map.replaceSharedGround({},scan.stamp);
  EXPECT_FALSE(map.ground(candidate).known)
      << "a locally fitted patch remained connected through an invalidated shared-only bridge";
}
TEST(AerialGroundRecovery, CurrentObservationOverridesConflictingHistoricalJointMap) {
  ObservedMap map; const Vec body(0,0,2);
  measuredFloor(map,body,floorHits(.6,-3.,3.),10.);
  ASSERT_TRUE(map.ground(body).known);
  ASSERT_NEAR(map.ground(body).z,.6,1e-8);
  map.replaceSharedGround(floorHits(0.,-3.,3.),10.);
  ASSERT_TRUE(map.ground(body).known);
  EXPECT_NEAR(map.ground(body).z,.6,1e-8)
      << "old joint-map ground must not replace a conflicting current local observation";
}
TEST(AerialGroundRecovery, SupportedLocalPatchBeatsLargerStaleJointSurface) {
  ObservedMap map; const Vec body(0,0,2);
  measuredFloor(map,body,floorHits(.6,-.65,.65),10.);
  ASSERT_TRUE(map.ground(body).known);
  map.replaceSharedGround(floorHits(0.,-3.,3.),10.);
  ASSERT_TRUE(map.ground(body).known);
  EXPECT_NEAR(map.ground(body).z,.6,1e-8)
      << "a dense old map must not outvote a fully supported current local patch";
}
TEST(AerialGroundRecovery, RecentConsistentHigherFloorReplacesOldLowBias) {
  ObservedMap map;const Vec body(0,0,2);
  for(int i=0;i<9;++i)measuredFloor(map,body,floorHits(0,-3.,3.),1.+.1*i);
  ASSERT_TRUE(map.ground(body).known);EXPECT_NEAR(map.ground(body).z,0,1e-8);
  for(int i=0;i<10;++i)measuredFloor(map,body,floorHits(.6,-3.,3.),2.+.1*i);
  ASSERT_TRUE(map.ground(body).known);EXPECT_NEAR(map.ground(body).z,.6,1e-8);
  auto neighbor=map.ground(Vec(.8,0,2));ASSERT_TRUE(neighbor.known);EXPECT_NEAR(neighbor.z,.6,1e-8);
}
TEST(AerialGroundRecovery, CorrectLowAglFloorIsEstimatedThenRejectedByFlightValidity) {
  ObservedMap map;const Vec body(0,0,2);
  measuredFloor(map,body,floorHits(0),1.);
  for(int i=0;i<10;++i)measuredFloor(map,body,floorHits(1.4,-3.,3.),2.+.1*i);
  auto g=map.ground(body);ASSERT_TRUE(g.known);EXPECT_NEAR(g.z,1.4,1e-8);
  EXPECT_EQ(map.bodyState(body),ObservedMap::AGL_INVALID);
}
TEST(AerialGroundRecovery, UnobservedSupportExpiresWhileOtherSensorsKeepUpdating) {
  ObservedMap map;const Vec body(0,0,2);measuredFloor(map,body,floorHits(0),1.);
  ASSERT_TRUE(map.ground(body).known);
  // A real lateral miss updates map time, but supplies no floor evidence.
  map.integrate(body,{body+Vec(5,0,0)},body,{2},Eigen::Matrix3d::Identity(),4.1);
  EXPECT_FALSE(map.ground(body).known);EXPECT_FALSE(map.ground(Vec(.8,0,2)).known);
  EXPECT_EQ(map.bodyState(body),ObservedMap::UNKNOWN);
}
TEST(AerialGroundRecovery, QueryCannotExtrapolateOutsideMeasuredSupportHull) {
  ObservedMap map;const Vec body(0,0,2);measuredFloor(map,body,floorHits(0,-.48,.48),1.);
  ASSERT_TRUE(map.ground(body).known);
  // Both positions share the same 0.6 m ground cell; only one is supported.
  EXPECT_TRUE(map.ground(Vec(.2,.2,2)).known);
  EXPECT_FALSE(map.ground(Vec(.55,.2,2)).known);
  std::vector<Vec> one_sided;for(const auto& p:floorHits(0))if(p.x()>.3)one_sided.push_back(p);
  measuredFloor(map,body,one_sided,4.2);EXPECT_FALSE(map.ground(body).known);
}
TEST(AerialGroundRecovery, IsolatedRaisedTopDoesNotJoinConnectedGround) {
  ObservedMap map;const Vec body(0,0,2);
  measuredFloor(map,body,floorHits(0,-3.,3.),1.);
  // A wide raised top surrounds the body inside the local radius, but fresh
  // annular floor returns show it is an independent elevated surface.
  auto hits=floorHits(0,-3.,3.);
  for(auto& p:hits)if(p.head<2>().norm()<1.7)p.z()=1.;
  for(int i=0;i<15;++i)measuredFloor(map,body,hits,1.1+.1*i);
  EXPECT_FALSE(map.ground(body).known);
  EXPECT_EQ(map.bodyState(body),ObservedMap::UNKNOWN);
}
TEST(AerialGroundRecovery, FreshMeasuredFloorRingRefreshesRegardlessOfExistingCache) {
  ObservedMap map;const Vec body(0,0,2.8);
  std::vector<Vec> ring;
  for(const auto& hit:floorHits(0,-3.,3.)) {
    const double radius=hit.head<2>().norm();
    if(radius>2.1&&radius<2.9)ring.push_back(hit);
  }
  // The lower Mid360 can see this ring while the 1.6 m local fit has no
  // nadir returns. Every accepted plane uses the real 3 m support and hull.
  for(int i=0;i<6;++i) {
    measuredFloor(map,body,ring,1.+.1*i);
    ASSERT_TRUE(map.ground(body).known) << "scan " << i;
    EXPECT_NEAR(map.ground(body).z,0.,1e-8);
  }
  // Fresh one-sided observations cannot replace the surrounding support once
  // it expires. A larger radius does not waive the actual convex-hull test.
  std::vector<Vec> one_sided;
  for(const auto& hit:ring)if(hit.x()>.5)one_sided.push_back(hit);
  measuredFloor(map,body,one_sided,4.6);
  EXPECT_FALSE(map.ground(body).known);
  EXPECT_EQ(map.bodyState(body),ObservedMap::UNKNOWN);
}
TEST(AerialGroundRecovery, CurvedMeasuredTerrainUsesSupportedLocalPatch) {
  ObservedMap map;const Vec body(0,0,2);
  auto hits=floorHits(0,-3.,3.);
  for(auto& p:hits)p.z()=.14*p.x()*p.x()+.08*p.y()*p.y();
  for(int i=0;i<50;++i) {
    measuredFloor(map,body,hits,1.+i*.1);
    ASSERT_TRUE(map.ground(body).known) << i;
    EXPECT_NEAR(map.ground(body).z,0.,.12);
  }
  // A valid nearby fit does not supply ground beyond its actual support.
  EXPECT_FALSE(map.ground(Vec(10,0,2)).known);
}
TEST(AerialGroundRecovery, PartialNearSupportCanUseMeasuredEnclosingRing) {
  ObservedMap map;const Vec body(0,0,2.8);std::vector<Vec> hits;
  for(const auto& p:floorHits(0,-3.,3.))
    if((p.head<2>().norm()>2.1&&p.head<2>().norm()<2.9)||
       (p.x()>.8&&p.x()<1.4&&std::abs(p.y())<.5))hits.push_back(p);
  for(int i=0;i<40;++i) {
    measuredFloor(map,body,hits,1.+i*.1);
    ASSERT_TRUE(map.ground(body).known) << i;
    EXPECT_NEAR(map.ground(body).z,0.,1e-8);
  }
}
int main(int argc,char**argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}

TEST(AerialGroundFollowing, FlatSurfaceRemovesGridBendsAndKeepsNominalAGL) {
  ObservedMap map;Vec body(0,0,2);
  map.integrate(body+Vec(0,0,.12),roomScan(body+Vec(0,0,.12)),body);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,body,Vec(1,1,2),path,profile));
  ASSERT_EQ(path.size(),2u);EXPECT_LT((path.back()-Vec(1,1,2)).norm(),1e-9);
  EXPECT_TRUE(profile.nearPreferredHeight(map,Vec(.5,.5,2)));
  EXPECT_FALSE(profile.nearPreferredHeight(map,Vec(.5,.5,2.5)));
  EXPECT_FALSE(profile.nearPreferredHeight(map,Vec(NAN,0,2)));
}
TEST(AerialGroundFollowing, SlopeFollowsMeasuredElevationAndPreservesEndpoints) {
  ObservedMap map;Vec body(0,0,2);
  map.integrate(body+Vec(0,0,.12),roomScan(body+Vec(0,0,.12),false,.2),body);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,body,Vec(1.5,0,2.3),path,profile));
  EXPECT_LT((path.front()-body).norm(),1e-9);EXPECT_LT((path.back()-Vec(1.5,0,2.3)).norm(),1e-9);
  for(const auto& p:path){ASSERT_TRUE(map.ground(p).known);EXPECT_NEAR(p.z()-map.ground(p).z,2,.08);}
  EXPECT_TRUE(profile.nearPreferredHeight(map,Vec(1,0,2.2)));
  EXPECT_FALSE(profile.nearPreferredHeight(map,Vec(1,0,2.7)));
}
TEST(AerialGroundFollowing, WallAndUnknownNeverBecomeSurfaceShortcuts) {
  ObservedMap map;Vec a(0,0,2),b(2,0,2);
  map.integrate(a+Vec(0,0,.12),roomScan(a+Vec(0,0,.12),true),a);
  map.integrate(b+Vec(0,0,.12),roomScan(b+Vec(0,0,.12),true),b);
  ASSERT_EQ(map.bodyState(a),ObservedMap::FREE);ASSERT_EQ(map.bodyState(b),ObservedMap::FREE);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  EXPECT_FALSE(skid_aerial::groundFollowingPath(map,a,b,path,profile));
  EXPECT_FALSE(skid_aerial::groundFollowingPath(map,a,Vec(20,0,2),path,profile));
  EXPECT_FALSE(profile.nearPreferredHeight(map,Vec(20,0,2)));
}
TEST(AerialGroundFollowing, EntryHeightBlendsBeforeNominalSurfaceCruise) {
  ObservedMap map;Vec a(0,0,2.7);
  map.integrate(a+Vec(0,0,.12),roomScan(a+Vec(0,0,.12)),a);
  // Observe the whole route from two sensor positions; do not assume one scan
  // certifies every body voxel at the far end of a descending trajectory.
  const Vec b(2.5,0,2);
  map.integrate(b+Vec(0,0,.12),roomScan(b+Vec(0,0,.12)),b);
  ASSERT_EQ(map.bodyState(a),ObservedMap::FREE);
  ASSERT_EQ(map.bodyState(b),ObservedMap::FREE);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,a,Vec(2.5,0,2),path,profile));
  EXPECT_LT((path.front()-a).norm(),1e-9);EXPECT_NEAR(profile.desiredAGL(Vec(1.5,0,2)),2,1e-9);
  for(const auto& p:path){EXPECT_TRUE(map.segmentFree(a,p));EXPECT_TRUE(profile.nearPreferredHeight(map,p));}
}
TEST(AerialGroundFollowing, FeasibleHigherLayerDoesNotDipAndClimbUnnecessarily) {
  ObservedMap map;const Vec a(0,0,2.75),b(1,1,2.75);
  map.integrate(a+Vec(0,0,.12),roomScan(a+Vec(0,0,.12)),a);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,a,b,path,profile));
  ASSERT_EQ(path.size(),2u);
  EXPECT_NEAR(profile.desiredAGL(Vec(.5,.5,2.75)),2.75,1e-8);
  EXPECT_TRUE(profile.nearPreferredHeight(map,Vec(.5,.5,2.75)));
  EXPECT_FALSE(profile.nearPreferredHeight(map,Vec(.5,.5,2)));
}

TEST(AerialSnapshot, LiveUpdatesDoNotChangePinnedGroundOrCollisionResults) {
  ObservedMap map;const Vec body(0,0,2),sensor=body+Vec(0,0,.12);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),1.);
  const auto frozen=map.planningSnapshot();const auto revision=frozen->revision();
  ASSERT_EQ(frozen->bodyState(body),ObservedMap::FREE);
  ASSERT_TRUE(frozen->ground(body).known);
  // New obstacle returns change the live volume, never the frozen cycle.
  std::vector<Vec> obstacle(30,Vec(1.2,.4,2));
  map.integrate(sensor,obstacle,body,{},Eigen::Matrix3d::Identity(),1.1);
  EXPECT_GT(map.revision(),revision);EXPECT_EQ(frozen->revision(),revision);
  EXPECT_EQ(map.occupancy(Vec(1.2,.4,2)),ObservedMap::OCCUPIED);
  EXPECT_EQ(frozen->occupancy(Vec(1.2,.4,2)),ObservedMap::FREE);
  EXPECT_EQ(frozen->bodyState(body),ObservedMap::FREE);
  EXPECT_FALSE(frozen->ground(Vec(20,0,2)).known);
}
TEST(AerialGroundFollowing, NominalErrorIsSeparateFromHardBodyAndAGLLimits) {
  ObservedMap map;const Vec body(0,0,2),sensor=body+Vec(0,0,.12);
  map.integrate(sensor,roomScan(sensor),body);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,body,Vec(1,1,2),path,profile));
  for(double agl:{2.16,2.30,2.50}) {
    const Vec p(.5,.5,agl);
    EXPECT_FALSE(profile.nearPreferredHeight(map,p));
    EXPECT_EQ(map.bodyState(p),ObservedMap::FREE);
    EXPECT_TRUE(map.segmentFree(body,p));
  }
  EXPECT_EQ(map.bodyState(Vec(.5,.5,.8)),ObservedMap::AGL_INVALID);
  EXPECT_EQ(map.bodyState(Vec(.5,.5,3.2)),ObservedMap::AGL_INVALID);
  EXPECT_FALSE(map.segmentFree(body,Vec(20,0,2)));
}
TEST(AerialGroundFollowing, WiderConfiguredAglAcceptsThreeMetersButKeepsHardBounds) {
  skid_aerial::MapConfig config; config.min_agl=.8; config.max_agl=5.;
  ObservedMap map(config); const Vec body(0,0,2),sensor=body+Vec(0,0,.12);
  map.integrate(sensor,roomScan(sensor),body);
  ASSERT_TRUE(map.ground(body).known);
  EXPECT_EQ(map.bodyState(Vec(.5,.5,3.001)),ObservedMap::FREE);
  EXPECT_EQ(map.bodyState(Vec(.5,.5,.79)),ObservedMap::AGL_INVALID);
  EXPECT_EQ(map.bodyState(Vec(.5,.5,5.01)),ObservedMap::AGL_INVALID);
}

// A completed range-only scan provides free-space evidence but no surface hits.
// The fixture deliberately separates occupancy support from terrain support.
void observeWithoutGround(ObservedMap& map,const Vec& body) {
  auto endpoints=roomScan(Vec(0,0,2.12));
  for(auto& p:endpoints)p+=body-Vec(0,0,2);
  map.integrate(body+Vec(0,0,.12),endpoints,body,std::vector<uint8_t>(endpoints.size(),2));
}
TEST(AerialUnknownGround, LevelPathUsesCurrentHeightWithoutInventingGround) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;
  ObservedMap relaxed(cfg),strict;const Vec body(0,0,2),goal(1,1,2);
  observeWithoutGround(relaxed,body);observeWithoutGround(strict,body);
  ASSERT_FALSE(relaxed.ground(goal).known);EXPECT_TRUE(std::isnan(relaxed.ground(goal).z));
  EXPECT_EQ(strict.bodyState(body),ObservedMap::UNKNOWN);
  ASSERT_EQ(relaxed.bodyState(body),ObservedMap::FREE);
  ASSERT_EQ(relaxed.bodyState(goal),ObservedMap::FREE);
  const auto reference=relaxed.heightReference(goal);
  EXPECT_EQ(reference.mode,skid_aerial::HeightReference::CURRENT_HEIGHT);EXPECT_DOUBLE_EQ(reference.z,2);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(relaxed,body,goal,path,profile));
  EXPECT_TRUE(profile.uses_current_height);ASSERT_EQ(path.size(),2u);
  for(const auto& p:path)EXPECT_DOUBLE_EQ(p.z(),2);
  EXPECT_FALSE(relaxed.segmentFree(body,goal+Vec(0,0,.21)));
  EXPECT_FALSE(relaxed.segmentFree(body,goal-Vec(0,0,.21)));
}
TEST(AerialUnknownGround, ObservedFreeThreeDimensionalPathCanChangeAltitude) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;
  cfg.allow_unknown_ground_vertical_motion=true;cfg.unknown_ground_max_vertical_change=2.;
  ObservedMap map(cfg);const Vec body(0,0,2),goal(1.,.5,3.);
  observeWithoutGround(map,body);observeWithoutGround(map,goal);
  ASSERT_FALSE(map.ground(goal).known);
  ASSERT_EQ(map.bodyState(body),ObservedMap::FREE);
  ASSERT_EQ(map.bodyState(goal),ObservedMap::FREE);
  ASSERT_TRUE(map.segmentFree(body,goal));
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,body,goal,path,profile));
  EXPECT_LT((path.back()-goal).norm(),1e-8);
  for(size_t i=1;i<path.size();++i)EXPECT_TRUE(map.segmentFree(path[i-1],path[i]));
  EXPECT_EQ(map.bodyState(Vec(1,.5,4.1),body.z()),ObservedMap::AGL_INVALID);
  EXPECT_EQ(map.bodyState(Vec(20,0,3)),ObservedMap::UNKNOWN);
  map.integrate(body+Vec(0,0,.12),{Vec(.5,.25,2.5)},body,{1});
  EXPECT_FALSE(map.segmentFree(body,goal));
}
TEST(AerialObservedMap, RecentlyClearedBodyVolumeSurvivesHoverButNotMotionOrHit) {
  skid_aerial::MapConfig cfg;cfg.shared_body_free_override=true;cfg.shared_body_free_max_age=5.;
  cfg.stationary_body_free_override=true;cfg.stationary_body_anchor_recent_free=true;
  cfg.stationary_body_anchor_max_distance=.15;
  ObservedMap map(cfg);const Vec old_body(0,0,2),new_body(.35,0,2),cell(.8,0,2);
  const Vec sensor=old_body+Vec(0,0,.12);
  map.integrate(sensor,roomScan(sensor),old_body,{},Eigen::Matrix3d::Identity(),10.);
  // A prior free ray intersects the later body, but no new ray traverses it.
  map.integrate(sensor,{},new_body,{},Eigen::Matrix3d::Identity(),13.2);
  map.integrate(sensor,{},new_body,{},Eigen::Matrix3d::Identity(),30.);
  map.replaceSharedTerrain({}, {cell},30.);
  EXPECT_EQ(map.bodyCollisionState(new_body),ObservedMap::FREE);
  map.integrate(sensor,{cell},new_body,{},Eigen::Matrix3d::Identity(),30.1);
  EXPECT_EQ(map.bodyCollisionState(new_body),ObservedMap::OCCUPIED);
  ObservedMap moved(cfg);
  moved.integrate(sensor,roomScan(sensor),old_body,{},Eigen::Matrix3d::Identity(),10.);
  moved.integrate(sensor,{},new_body,{},Eigen::Matrix3d::Identity(),13.2);
  moved.integrate(sensor,{},new_body+Vec(.16,0,0),{},Eigen::Matrix3d::Identity(),30.);
  moved.integrate(sensor,{},new_body,{},Eigen::Matrix3d::Identity(),30.1);
  moved.replaceSharedTerrain({}, {cell},30.1);
  EXPECT_EQ(moved.bodyCollisionState(new_body),ObservedMap::OCCUPIED);
}
TEST(AerialObservedMap, MineHoverJitterRetainsMeasuredClearanceButNotHitsOrTravel) {
  skid_aerial::MapConfig cfg;cfg.shared_body_free_override=true;cfg.shared_body_free_max_age=5.;
  cfg.stationary_body_free_override=true;cfg.stationary_body_anchor_recent_free=true;
  cfg.stationary_body_anchor_max_distance=.23;
  const Vec body(0,0,2), sensor=body+Vec(0,0,.12), jitter(.14,.13,.04), inside(.5,-.2,2);
  const Vec hovering=body+jitter;
  ObservedMap map(cfg);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  ASSERT_EQ(map.occupancy(inside),ObservedMap::FREE);
  map.integrate(sensor,{},hovering,{},Eigen::Matrix3d::Identity(),10.1);
  map.integrate(sensor,{},hovering,{},Eigen::Matrix3d::Identity(),30.);
  map.replaceSharedTerrain({}, {inside},30.);
  EXPECT_EQ(map.occupancy(inside),ObservedMap::FREE);
  map.integrate(sensor,{inside},hovering,{},Eigen::Matrix3d::Identity(),30.1);
  EXPECT_EQ(map.occupancy(inside),ObservedMap::OCCUPIED);
  ObservedMap moved(cfg);
  moved.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),10.);
  moved.integrate(sensor,{},body+Vec(.24,0,0),{},Eigen::Matrix3d::Identity(),10.1);
  moved.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),30.);
  moved.replaceSharedTerrain({}, {inside},30.);
  EXPECT_EQ(moved.occupancy(inside),ObservedMap::OCCUPIED);
}
TEST(AerialUnknownGround, AppliesAwayFromStartAndPinsPlanningAndExecutionHeight) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;ObservedMap map(cfg);
  observeWithoutGround(map,Vec(0,0,2));const auto initial=map.planningSnapshot();
  const Vec body(12,4,4),goal(13,5,4);observeWithoutGround(map,body);
  ASSERT_FALSE(map.ground(goal).known);ASSERT_TRUE(map.segmentFree(body,goal));
  EXPECT_DOUBLE_EQ(map.heightReference(goal).z,4);
  EXPECT_DOUBLE_EQ(initial->heightReference(goal).z,2);
  const auto planned=map.planningSnapshot();
  // Live BODY moves while a mixed known/unknown route is executing. Its already
  // accepted unknown-ground segment retains the original plan's height.
  map.integrate(body+Vec(0,0,.6),{},body+Vec(0,0,.6));
  EXPECT_DOUBLE_EQ(map.heightReference(goal).z,4.6);
  EXPECT_DOUBLE_EQ(planned->heightReference(goal).z,4);
  EXPECT_FALSE(map.segmentFree(body,goal));
  EXPECT_TRUE(map.segmentFree(body,goal,4));
  EXPECT_TRUE(planned->segmentFree(body,goal));
}
TEST(AerialUnknownGround, MeasuredSlopeAndUnknownSectionsUseTheirOwnHeightReferences) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;ObservedMap map(cfg);
  const Vec body(0,0,2.7),goal(3.2,0,2.7);observeWithoutGround(map,body);
  std::vector<Vec> floor;
  for(int x=-15;x<=15;++x)for(int y=-15;y<=15;++y)floor.emplace_back(x*.1,y*.1,x*.025);
  map.integrate(body+Vec(0,0,.12),floor,body);
  ASSERT_TRUE(map.ground(body).known);ASSERT_FALSE(map.ground(goal).known);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,body,goal,path,profile));
  EXPECT_FALSE(profile.uses_current_height);
  EXPECT_TRUE(profile.uses_unknown_ground);
  EXPECT_LT((path.front()-body).norm(),1e-8);
  EXPECT_LT((path.back()-goal).norm(),1e-8);
  for(size_t i=1;i<path.size();++i)EXPECT_TRUE(map.segmentFree(path[i-1],path[i]));
  ASSERT_TRUE(map.ground(Vec(.6,0,2.7)).known);
  EXPECT_GT(map.ground(Vec(.6,0,2.7)).z,.10);
  EXPECT_GT(profile.desiredHeight(map,Vec(.6,0,2.7)),2.8);
  EXPECT_NEAR(profile.desiredHeight(map,goal),2.7,1e-8);
  bool climbs_on_measured_slope=false;
  for(const auto& p:path)if(map.ground(p).known&&p.z()>body.z()+.04)climbs_on_measured_slope=true;
  EXPECT_TRUE(climbs_on_measured_slope);
}
TEST(AerialUnknownGround, UnknownGapDoesNotRewriteMeasuredDestinationHeight) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;ObservedMap map(cfg);
  const Vec body(0,0,2.3),goal(9,0,2.6);
  // Two actual synthetic acquisition locations provide free ray evidence;
  // separate measured floor patches leave the center without terrain support.
  observeWithoutGround(map,body);observeWithoutGround(map,goal);
  measuredFloor(map,body,floorHits(0,-1.5,1.5),1.);
  measuredFloor(map,goal,floorHits(0,-1.5,1.5,9.),1.1);
  measuredFloor(map,body,floorHits(0,-1.5,1.5),1.2);
  ASSERT_TRUE(map.ground(body).known);ASSERT_TRUE(map.ground(goal).known);
  ASSERT_FALSE(map.ground(Vec(4.5,0,2.3)).known);
  ASSERT_EQ(map.bodyState(body),ObservedMap::FREE);
  ASSERT_EQ(map.bodyState(goal),ObservedMap::FREE);
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,body,goal,path,profile));
  EXPECT_TRUE(profile.uses_unknown_ground);
  EXPECT_LT((path.front()-body).norm(),1e-8);
  EXPECT_LT((path.back()-goal).norm(),1e-8);
  bool checked_gap=false;
  for(size_t i=1;i<path.size();++i){
    EXPECT_TRUE(map.segmentFree(path[i-1],path[i]));
    if(path[i-1].x()<=4.5&&path[i].x()>=4.5){
      const double u=(4.5-path[i-1].x())/(path[i].x()-path[i-1].x());
      EXPECT_NEAR((path[i-1]+u*(path[i]-path[i-1])).z(),body.z(),.05);
      checked_gap=true;
    }
  }
  EXPECT_TRUE(checked_gap);
  EXPECT_DOUBLE_EQ(profile.desiredHeight(map,Vec(4.5,0,2.3)),body.z());
  EXPECT_NEAR(profile.desiredHeight(map,goal),goal.z(),1e-8);
}
TEST(AerialUnknownGround, UnknownOccupancyAndMeasuredObstaclesStillBlock) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;ObservedMap map(cfg);
  const Vec body(0,0,2),goal(2,0,2);
  EXPECT_EQ(map.heightReference(body).mode,skid_aerial::HeightReference::UNAVAILABLE);
  map.integrate(body+Vec(0,0,.12),{},body);
  EXPECT_EQ(map.bodyState(body),ObservedMap::UNKNOWN);
  observeWithoutGround(map,body);observeWithoutGround(map,goal);
  ASSERT_TRUE(map.segmentFree(body,goal));
  EXPECT_EQ(map.bodyState(Vec(20,0,2)),ObservedMap::UNKNOWN);
  map.integrate(body+Vec(0,0,.12),{Vec(1,0,2)},body,{1});
  ASSERT_EQ(map.bodyState(body),ObservedMap::FREE);ASSERT_EQ(map.bodyState(goal),ObservedMap::FREE);
  EXPECT_EQ(map.bodyState(Vec(1,0,2)),ObservedMap::OCCUPIED);
  EXPECT_FALSE(map.segmentFree(body,goal));
  EXPECT_FALSE(map.segmentCollisionFree(body,goal));
  EXPECT_EQ(map.bodyCollisionState(Vec(20,0,2)),ObservedMap::UNKNOWN);
}
TEST(AerialUnknownGround, NewMeasuredGroundOverridesFallbackIncludingAGLViolations) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;ObservedMap map(cfg);
  const Vec body(0,0,3.4),sensor=body+Vec(0,0,.12);
  observeWithoutGround(map,body);const auto before=map.planningSnapshot();
  ASSERT_EQ(before->bodyState(body),ObservedMap::FREE);
  map.integrate(sensor,roomScan(sensor),body);
  ASSERT_TRUE(map.ground(body).known);
  EXPECT_EQ(map.heightReference(body).mode,skid_aerial::HeightReference::MEASURED_GROUND);
  EXPECT_NEAR(map.heightReference(body).z,2,.05);
  EXPECT_EQ(map.bodyState(body,3.4),ObservedMap::AGL_INVALID);
  EXPECT_EQ(map.bodyState(Vec(0,0,.8),3.4),ObservedMap::AGL_INVALID);
  EXPECT_FALSE(map.segmentFree(body,body+Vec(.1,0,0),3.4));
  // Height policy is a planning constraint; live following still enforces the
  // actual observed swept body and does not stop merely because AGL changed.
  EXPECT_EQ(map.bodyCollisionState(body),ObservedMap::FREE);
  EXPECT_TRUE(map.segmentCollisionFree(body,body+Vec(.1,0,0)));
  EXPECT_EQ(before->bodyState(body),ObservedMap::FREE);
}
TEST(AerialUnknownGround, ExpiredGroundUsesHeightHoldWithoutRestoringOldPlane) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;ObservedMap map(cfg);
  const Vec body(0,0,2),sensor=body+Vec(0,0,.12);
  map.integrate(sensor,roomScan(sensor),body,{},Eigen::Matrix3d::Identity(),1.);
  ASSERT_TRUE(map.ground(body).known);
  map.integrate(sensor,{},body,{},Eigen::Matrix3d::Identity(),5.);
  EXPECT_FALSE(map.ground(body).known);EXPECT_TRUE(std::isnan(map.ground(body).z));
  EXPECT_EQ(map.heightReference(body).mode,skid_aerial::HeightReference::CURRENT_HEIGHT);
  EXPECT_EQ(map.bodyState(body),ObservedMap::FREE);
}
TEST(AerialUnknownGround, NewPlanUsesCurrentHeightAfterSupportIsLost) {
  skid_aerial::MapConfig cfg;cfg.allow_unknown_ground=true;ObservedMap map(cfg);
  const Vec start(0,0,2),body(.2,0,2.4),goal(1.4,0,2.4);
  map.integrate(start+Vec(0,0,.12),roomScan(start+Vec(0,0,.12)),start,{},Eigen::Matrix3d::Identity(),1.);
  ASSERT_TRUE(map.ground(start).known);
  map.integrate(body+Vec(0,0,.12),{},body,{},Eigen::Matrix3d::Identity(),5.);
  ASSERT_FALSE(map.ground(body).known);
  EXPECT_FALSE(map.segmentFree(body,goal,start.z())); // With the pinned Z of the flight.
  std::vector<Vec> path;skid_aerial::GroundFollowingProfile profile;
  ASSERT_TRUE(skid_aerial::groundFollowingPath(map,body,goal,path,profile));
  ASSERT_TRUE(profile.uses_current_height);
  for(const auto& p:path)EXPECT_DOUBLE_EQ(p.z(),body.z());
  EXPECT_TRUE(map.segmentFree(body,goal,profile.current_height));
}

TEST(BlockVoxels, CopyOnWriteKeepsCopiesAndMatchesPerVoxelPruning) {
  struct V { float odds = 0; };
  using skid_aerial::Key;
  skid_aerial::BlockVoxels<V> live;
  std::vector<Key> keys;
  for(int x=-40;x<=40;x+=3)for(int y=-35;y<=35;y+=5)for(int z=-17;z<=17;z+=4)keys.push_back({x,y,z});
  for(const auto& k:keys)live.at(k).odds=1;
  const auto copy=live;  // a planning snapshot
  live.at(keys.front()).odds=2;
  live.at({1000,1000,1000}).odds=3;
  ASSERT_NE(copy.find(keys.front()),nullptr);
  EXPECT_EQ(copy.find(keys.front())->odds,1);
  EXPECT_EQ(live.find(keys.front())->odds,2);
  EXPECT_EQ(copy.find({1000,1000,1000}),nullptr);
  EXPECT_EQ(live.find({0,0,1}),nullptr);
  int n=0;live.forEach([&](const Key&,const V&){++n;});
  EXPECT_EQ(n,int(keys.size())+1);
  // Pruning by block must equal the per-voxel rule, and must not touch the copy.
  const double r=4.7;const Vec c(.3,-1.1,.8);
  auto centre=[](const Key& k){return Vec((k.x+.5)*.2,(k.y+.5)*.2,(k.z+.5)*.2);};
  auto pruned=live;
  pruned.eraseIf([&](const Key& lo,const Key& hi){
    Vec nr,fr;
    for(int a=0;a<3;++a){const double l=((a==0?lo.x:a==1?lo.y:lo.z)+.5)*.2,u=((a==0?hi.x:a==1?hi.y:hi.z)+.5)*.2;
      nr[a]=std::min(std::max(c[a],l),u);fr[a]=std::abs(c[a]-l)>std::abs(c[a]-u)?l:u;}
    return (nr-c).norm()>r?1:(fr-c).norm()<=r?0:2;},[&](const Key& k){return (centre(k)-c).norm()>r;});
  int kept=0,expected=0;
  pruned.forEach([&](const Key& k,const V&){++kept;EXPECT_LE((centre(k)-c).norm(),r);});
  live.forEach([&](const Key& k,const V&){expected+=(centre(k)-c).norm()<=r;});
  EXPECT_EQ(kept,expected);
  EXPECT_GT(expected,0);
  int still=0;live.forEach([&](const Key&,const V&){++still;});
  EXPECT_EQ(still,int(keys.size())+1);
}
