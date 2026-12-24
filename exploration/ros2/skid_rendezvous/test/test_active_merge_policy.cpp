// ROS 2 copy of exploration/envs/common/ros1/skid_rendezvous/test/test_active_merge_policy.cpp: the same tests on
// the ROS 2 messages. Changes: ros::Time -> builtin_interfaces::msg::Time built and read with stamp.hpp
// (ros::Time::fromSec / toSec arithmetic), geometry_msgs::Transform and sensor_msgs::PointField -> ::msg::.
// The recorded-run replays read ACTIVE_MERGE_REPLAY_ROOT / ACTIVE_MERGE_CAMPUS_REPLAY_RUN as in ROS 1.
#include "skid_rendezvous/active_merge_policy.hpp"
#include "skid_rendezvous/fleet_merge_evidence.hpp"
#include "skid_rendezvous/experiment_controls.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <sstream>

namespace am=skid_rendezvous::active_merge;
using namespace skid_rendezvous;
namespace {
builtin_interfaces::msg::Time stamp(double value) { return stampFromSec(value); }
Json::Value parse(const std::string& text) {
  Json::CharReaderBuilder builder; std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value out; std::string error;
  if(!reader->parse(text.data(),text.data()+text.size(),&out,&error)) throw std::runtime_error(error);
  return out;
}
builtin_interfaces::msg::Time jsonTime(const Json::Value& v) { return stampOf(v["secs"].asUInt(),v["nsecs"].asUInt()); }
CommergeDescriptor descriptor(const std::string& robot,unsigned scan,double source,double x,double y=0) {
  CommergeDescriptor d; d.robot_id=robot; d.local_map_frame=robot+"/map"; d.sensor_frame=robot+"/velodyne";
  d.pose_reference_mode="local_origin"; d.origin_epoch=1; d.origin_source_stamp=stamp(1);
  d.keyframe_id=scan; d.source_stamp=stamp(source); d.header.stamp=d.source_stamp; d.header.frame_id=d.local_map_frame;
  d.local_sensor_pose.position.x=x; d.local_sensor_pose.position.y=y; d.local_sensor_pose.orientation.w=1;
  d.descriptor_backend="solid"; d.point_count=100; d.cached_scan_bytes=1600; d.submap_scan_count=10;
  d.solid_range={1}; d.solid_angle={1}; return d;
}
Json::Value observation(const CommergeDescriptor& d) {
  Json::Value j; j["robot_id"]=d.robot_id; j["map_frame"]=d.local_map_frame; j["sensor_frame"]=d.sensor_frame;
  j["pose_reference_mode"]=d.pose_reference_mode; j["origin_epoch"]=Json::UInt64(d.origin_epoch);
  j["origin_source_stamp_s"]=stampSec(d.origin_source_stamp); j["scan_id"]=Json::UInt64(d.keyframe_id);
  j["stamp_s"]=stampSec(d.source_stamp); j["local_x"]=d.local_sensor_pose.position.x; j["local_y"]=d.local_sensor_pose.position.y;
  const auto& q=d.local_sensor_pose.orientation;
  j["local_yaw"]=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)); j["backend"]="solid"; return j;
}
struct Fixture {
  am::OwnStates states; am::DescriptorCache cache; Json::Value native;
  Fixture(double a=4,double b=.005,double minimum_travel=3.) {
    native["schema"]="native_sequence_state_v1"; native["authority"]="patched_online_matcher_first_anchor";
    native["publish_stamp_s"]=10.; native["state_input_stamp_s"]=10.; native["sequence"]=10; native["instance"]=1;
    auto& c=native["config"]; c["minimum_sequence_travel_m"]=minimum_travel; c["similarity_threshold"]=.65; c["confirmation_count"]=3;
    c["sequence_translation_tolerance_m"]=3.; c["sequence_rotation_tolerance_rad"]=.35;
    Json::Value t; t["robot_a"]="robot1"; t["robot_b"]="robot2"; t["confirmations"]=5; t["similarity"]=.7;
    t["track_generation"]=1; t["gates"]["similarity_pass"]=true; t["gates"]["confirmation_count_pass"]=true;
    Json::Value h; h["x"]=0.; h["y"]=0.; h["yaw"]=0.; t["hypotheses"].append(h);
    for(const auto& item:std::vector<std::tuple<std::string,std::string,double>>{{"a","robot1",a},{"b","robot2",b}}) {
      const auto suffix=std::get<0>(item), robot=std::get<1>(item); const auto x=std::get<2>(item);
      auto anchor=descriptor(robot,1,2,0), match=descriptor(robot,8,10,x);
      cache[am::descriptorKey(anchor)]=anchor; cache[am::descriptorKey(match)]=match;
      t["anchor_"+suffix]=observation(anchor); t["matched_"+suffix]=observation(match);
      t["travel_"+suffix+"_m"]=x; t["gates"]["travel_"+suffix+"_pass"]=x>=minimum_travel;
      am::OwnState state; state.robot_id=robot; state.frame_id=robot+"/map"; state.origin_epoch=1; state.origin_stamp_s=1;
      state.x=x; state.source_stamp_s=10; state.receipt_stamp_s=10; state.safe=true; state.remaining_distance_m=16;
      states[robot]=state;
    }
    native["tracks"].append(t);
  }
  am::PathCandidate path(const std::string& robot,double step,const std::string& id="path") const {
    am::PathCandidate c; const auto& s=states.at(robot); c.robot_id=robot; c.id=id; c.frame_id=s.frame_id;
    c.origin_epoch=1; c.origin_stamp_s=1; c.points={{{s.x,s.y}},{{s.x+step,s.y}}}; c.length_m=std::abs(step); c.feasible=true; return c;
  }
};
CommergeScanRequest request(const Fixture& f,unsigned id=1,unsigned scan=8) {
  CommergeScanRequest r; r.request_id=id; r.header.stamp=stamp(10.1); r.header.frame_id="robot1/map";
  r.target_robot_id="robot1"; r.target_pose_reference_mode="local_origin"; r.target_origin_epoch=1;
  r.target_origin_source_stamp=stamp(1); r.target_keyframe_id=scan; r.target_source_stamp=stamp(10);
  r.target_map_frame="robot1/map"; r.target_sensor_frame="robot1/velodyne";
  r.source_robot_id="robot2"; r.source_pose_reference_mode="local_origin"; r.source_origin_epoch=1;
  r.source_origin_source_stamp=stamp(1); r.source_keyframe_id=scan; r.source_source_stamp=stamp(10);
  r.source_map_frame="robot2/map"; r.source_sensor_frame="robot2/velodyne";
  r.descriptor_similarity=.7; r.sequence_confirmations=5; (void)f; return r;
}
CommergeRegistrationResult result(const CommergeScanRequest& r,bool accepted) {
  CommergeRegistrationResult v; v.header=r.header; v.header.stamp=stamp(stampSec(r.header.stamp)+.1); v.request_id=r.request_id;
#define COPY(F) v.F=r.F
  COPY(target_robot_id); COPY(target_pose_reference_mode); COPY(target_origin_epoch); COPY(target_origin_source_stamp);
  COPY(target_keyframe_id); COPY(target_source_stamp); COPY(target_map_frame); COPY(target_sensor_frame);
  COPY(source_robot_id); COPY(source_pose_reference_mode); COPY(source_origin_epoch); COPY(source_origin_source_stamp);
  COPY(source_keyframe_id); COPY(source_source_stamp); COPY(source_map_frame); COPY(source_sensor_frame);
#undef COPY
  v.accepted=accepted; v.terminal_stage="GEOMETRY"; v.geometry_solver_called=true; v.target_scan_received=true; v.source_scan_received=true;
  v.target_point_count=100; v.source_point_count=100; v.coarse_inliers=accepted?13:9; v.fitness=.8; v.reverse_fitness=.24;
  v.failure_reason=accepted?"":"kiss_coarse_rejected"; v.transform_semantics="p_target_map = T_target_map_source_map * p_source_map";
  v.transform_source_map_to_target_map.rotation.w=1; v.transform_source_map_to_target_map.translation.x=5; return v;
}
CommergeMapMergeState relation(const CommergeRegistrationResult& accepted) {
  CommergeMapMergeState s; s.header.stamp=stamp(10.3); s.header.frame_id="fleet/map"; s.accepted_alignment_count=1;
  s.aligned_robots={"robot1","robot2"}; s.pose_reference_modes={"local_origin","local_origin"}; s.origin_epochs={1,1};
  s.origin_source_stamps={stamp(1),stamp(1)}; s.local_map_frames={"robot1/map","robot2/map"};
  geometry_msgs::msg::Transform identity; identity.rotation.w=1;
  s.transforms_common_from_local={identity,accepted.transform_source_map_to_target_map}; return s;
}
CommergeMapDisplaySnapshot mapSnapshot(const CommergeMapMergeState& s) {
  CommergeMapDisplaySnapshot m; m.header=s.header; m.header.stamp=stamp(10.4); m.state=s;
  m.ros_run_id="test-run"; m.snapshot_id=1; m.contributing_robot_ids={"robot1","robot2"};
  auto& c=m.cloud; c.header=m.header; c.width=1; c.height=1; c.point_step=12; c.row_step=12; c.data.resize(12);
  for(unsigned i=0;i<3;++i) { sensor_msgs::msg::PointField field; field.name=std::vector<std::string>{"x","y","z"}[i];
    field.offset=i*4; field.datatype=7; field.count=1; c.fields.push_back(field); }
  return m;
}

struct FleetFixture {
  Fixture f;
  am::FleetMergeEvidence fleet{{"robot1","robot2","robot3"}};
  FleetFixture() {
    auto own=f.states.at("robot2");own.robot_id="robot3";own.frame_id="robot3/map";f.states["robot3"]=own;
    auto d=descriptor("robot3",8,10,0);f.cache[am::descriptorKey(d)]=d;
    for(auto& item:f.cache) {
      auto& v=item.second;v.descriptor_backend="solid_official_v2";v.submap_scan_count=1;
      v.solid_range.assign(40,1);v.solid_angle.assign(60,1);
    }
  }
  CommergeScanRequest q(unsigned id,const std::string& a="robot1",const std::string& b="robot2") {
    auto v=request(f,id);v.sequence_confirmations=0;v.target_robot_id=a;v.source_robot_id=b;
    v.header.frame_id=v.target_map_frame=a+"/map";v.source_map_frame=b+"/map";
    v.target_sensor_frame=a+"/velodyne";v.source_sensor_frame=b+"/velodyne";return v;
  }
  CommergeMapDisplaySnapshot completeSnapshot() {
    auto s=relation(result(q(1),true));s.aligned_robots.push_back("robot3");s.pose_reference_modes.push_back("local_origin");
    s.origin_epochs.push_back(1);s.origin_source_stamps.push_back(stamp(1));s.local_map_frames.push_back("robot3/map");
    auto t=s.transforms_common_from_local.back();t.translation.x=10.;s.transforms_common_from_local.push_back(t);
    s.accepted_alignment_count=2;auto m=mapSnapshot(s);m.contributing_robot_ids.push_back("robot3");return m;
  }
  void acceptChain() {
    for(const auto& v:{q(1),q(2,"robot2","robot3")}) {
      ASSERT_TRUE(fleet.observeOfficialRequest(v,f.states,f.cache,10.1));
      ASSERT_TRUE(fleet.observeResult(result(v,true),10.2));
    }
  }
};
TEST(FleetMerge, PairAcceptanceCannotEndThreeRobotGuidance) {
  FleetFixture x;auto q=x.q(1);ASSERT_TRUE(x.fleet.observeOfficialRequest(q,x.f.states,x.f.cache,10.1));
  EXPECT_EQ(x.fleet.decide(10.1,x.f.states).mode,"WAIT_RESULT");
  ASSERT_TRUE(x.fleet.observeResult(result(q,true),10.2));
  EXPECT_FALSE(x.fleet.acceptedConnected());EXPECT_EQ(x.fleet.decide(10.3,x.f.states).mode,"LOCAL_PLANNER");
  EXPECT_FALSE(x.fleet.observeMap(mapSnapshot(relation(result(q,true))),x.f.states,"test-run").empty());
  // Even a claimed third cloud without an actual second accepted edge fails.
  EXPECT_FALSE(x.fleet.observeMap(x.completeSnapshot(),x.f.states,"test-run").empty());
  EXPECT_FALSE(x.fleet.complete());
  auto q23=x.q(2,"robot2","robot3");ASSERT_TRUE(x.fleet.observeOfficialRequest(q23,x.f.states,x.f.cache,10.1));
  ASSERT_TRUE(x.fleet.observeResult(result(q23,true),10.2));
  EXPECT_TRUE(x.fleet.acceptedConnected());EXPECT_EQ(x.fleet.decide(10.3,x.f.states).mode,"WAIT_MAP");
  EXPECT_TRUE(x.fleet.observeMap(x.completeSnapshot(),x.f.states,"test-run").empty());
  EXPECT_TRUE(x.fleet.complete());EXPECT_EQ(x.fleet.acceptanceCount(),2U);
}
TEST(FleetMerge, OfficialSceneKissThresholdIsSharedByAdmissionAndMapVerification) {
  FleetFixture x;
  am::PolicyConfig config; config.minimum_kiss_inliers=5;
  am::FleetMergeEvidence fleet({"robot1","robot2","robot3"},config);
  for (const auto& request : {x.q(1),x.q(2,"robot2","robot3")}) {
    ASSERT_TRUE(fleet.observeOfficialRequest(request,x.f.states,x.f.cache,10.1));
    auto accepted=result(request,true); accepted.coarse_inliers=request.request_id==1 ? 9 : 5;
    ASSERT_TRUE(fleet.observeResult(accepted,10.2));
  }
  ASSERT_TRUE(fleet.acceptedConnected());
  EXPECT_TRUE(fleet.observeMap(x.completeSnapshot(),x.f.states,"test-run").empty());

  // A server result that does not satisfy the configured geometry contract
  // resolves its request, but must never enter the accepted fleet graph.
  am::FleetMergeEvidence rejected({"robot1","robot2","robot3"},config);
  const auto request=x.q(3);
  ASSERT_TRUE(rejected.observeOfficialRequest(request,x.f.states,x.f.cache,10.1));
  auto too_few=result(request,true); too_few.coarse_inliers=4;
  ASSERT_TRUE(rejected.observeResult(too_few,10.2));
  EXPECT_EQ(rejected.acceptanceCount(),0U);
  EXPECT_EQ(rejected.rejectionCount(),1U);
  EXPECT_FALSE(rejected.acceptedConnected());
}
TEST(FleetMerge, SameSnapshotContributorsOriginsAndTransformsRequired) {
  FleetFixture x;x.acceptChain();const auto good=x.completeSnapshot();auto bad=good;
  bad.contributing_robot_ids.pop_back();EXPECT_FALSE(x.fleet.observeMap(bad,x.f.states,"test-run").empty());
  bad=good;bad.state.origin_epochs[2]=2;EXPECT_FALSE(x.fleet.observeMap(bad,x.f.states,"test-run").empty());
  bad=good;bad.state.transforms_common_from_local[2].translation.x+=1;
  EXPECT_FALSE(x.fleet.observeMap(bad,x.f.states,"test-run").empty());
  bad=good;bad.ros_run_id="different-run";EXPECT_FALSE(x.fleet.observeMap(bad,x.f.states,"test-run").empty());
  bad=good;bad.cloud.data.clear();EXPECT_FALSE(x.fleet.observeMap(bad,x.f.states,"test-run").empty());
  EXPECT_FALSE(x.fleet.complete());EXPECT_TRUE(x.fleet.observeMap(good,x.f.states,"test-run").empty());
  // A subsequent snapshot must be checked again even though completion is
  // latched. A global shift preserves the accepted pairwise relations.
  EXPECT_TRUE(x.fleet.verifyMap(good,x.f.states,"test-run").empty());
  bad=good;bad.state.transforms_common_from_local[2].translation.x+=1;
  EXPECT_FALSE(x.fleet.verifyMap(bad,x.f.states,"test-run").empty());
  bad=good;
  for(auto& transform:bad.state.transforms_common_from_local)transform.translation.x+=4;
  EXPECT_TRUE(x.fleet.verifyMap(bad,x.f.states,"test-run").empty());
  EXPECT_FALSE(x.fleet.verifyMap(bad,x.f.states,"different-run").empty());
}
TEST(FleetMerge, InFlightThirdEdgeCanVerifyChangedSpanningTree) {
  FleetFixture x;x.acceptChain();
  // The third request can be sent just before the complete-map lock arrives.
  const auto pending=x.q(3,"robot1","robot3");
  ASSERT_TRUE(x.fleet.observeOfficialRequest(pending,x.f.states,x.f.cache,10.1));
  auto initial=x.completeSnapshot();
  ASSERT_TRUE(x.fleet.observeMap(initial,x.f.states,"test-run").empty());
  auto changed=initial;
  changed.snapshot_id=2;
  changed.state.transforms_common_from_local[2].translation.x=10.3;
  EXPECT_FALSE(x.fleet.verifyMap(changed,x.f.states,"test-run").empty());
  auto accepted=result(pending,true);
  accepted.transform_source_map_to_target_map.translation.x=10.3;
  ASSERT_TRUE(x.fleet.observeResult(accepted,10.2));
  EXPECT_TRUE(x.fleet.verifyMap(changed,x.f.states,"test-run").empty());
  changed.state.transforms_common_from_local[2].translation.x=10.4;
  EXPECT_FALSE(x.fleet.verifyMap(changed,x.f.states,"test-run").empty());
}
TEST(FleetMerge, LivoxAccumulatedKeyframesReachVerifiedThreeRobotMap) {
  FleetFixture x;
  for(auto& item:x.f.cache) {
    auto& d=item.second;
    d.descriptor_backend="solid_official_v2+inlier_515759c";
    d.submap_scan_count=d.robot_id=="robot1"?1:10;
  }
  x.acceptChain();
  EXPECT_EQ(x.fleet.requestCount(),2U);
  EXPECT_EQ(x.fleet.acceptanceCount(),2U);
  EXPECT_TRUE(x.fleet.acceptedConnected());
  EXPECT_FALSE(x.fleet.complete());
  auto snapshot=x.completeSnapshot();
  auto incomplete=snapshot;incomplete.contributing_robot_ids.pop_back();
  EXPECT_FALSE(x.fleet.observeMap(incomplete,x.f.states,"test-run").empty());
  EXPECT_TRUE(x.fleet.observeMap(snapshot,x.f.states,"test-run").empty());
  EXPECT_TRUE(x.fleet.complete());
}
TEST(FleetMerge, AccumulationBoundsAndObservationIdentityStillRequired) {
  for(unsigned count:{0U,65U}) {
    FleetFixture x;
    for(auto& item:x.f.cache)if(item.second.robot_id=="robot2")item.second.submap_scan_count=count;
    EXPECT_FALSE(x.fleet.observeOfficialRequest(x.q(1),x.f.states,x.f.cache,10.1));
    EXPECT_EQ(x.fleet.requestCount(),0U);
  }
  for(unsigned count:{2U,64U}) {
    FleetFixture x;
    for(auto& item:x.f.cache)if(item.second.robot_id=="robot2")item.second.submap_scan_count=count;
    EXPECT_TRUE(x.fleet.observeOfficialRequest(x.q(1),x.f.states,x.f.cache,10.1));
  }
  for(const std::string fault:{"origin","payload","frame"}) {
    FleetFixture x;
    for(auto& item:x.f.cache) {
      auto& d=item.second;d.submap_scan_count=10;
      if(fault=="payload")d.cached_scan_bytes=0;
      if(fault=="frame")d.header.frame_id="world";
    }
    auto q=x.q(1);if(fault=="origin")q.source_origin_epoch=2;
    EXPECT_FALSE(x.fleet.observeOfficialRequest(q,x.f.states,x.f.cache,10.1));
  }
}
TEST(FleetMerge, ExactRequestRoutingAndThirdDescriptorRequired) {
  FleetFixture x;auto q=x.q(1);ASSERT_TRUE(x.fleet.observeOfficialRequest(q,x.f.states,x.f.cache,10.1));
  EXPECT_FALSE(x.fleet.observeOfficialRequest(x.q(1,"robot2","robot3"),x.f.states,x.f.cache,10.1));
  EXPECT_FALSE(x.fleet.observeResult(result(x.q(1,"robot2","robot3"),true),10.2));
  ASSERT_TRUE(x.fleet.observeResult(result(q,true),10.2));
  auto cache=x.f.cache;auto d=descriptor("robot3",8,10,0);cache.erase(am::descriptorKey(d));
  EXPECT_FALSE(x.fleet.observeOfficialRequest(x.q(2,"robot2","robot3"),x.f.states,cache,10.1));
  x.fleet.finish("test_stop");EXPECT_FALSE(x.fleet.observeOfficialRequest(x.q(2,"robot2","robot3"),x.f.states,x.f.cache,10.1));
}

TEST(ActiveMerge, ThreeDistinctGatesAndActualRetainedTravel) {
  Fixture f; am::ActiveMergePolicy policy;
  EXPECT_EQ(policy.decide(10,f.states,{f.path("robot2",2)}).mode,"LOCAL_PLANNER");
  auto e=policy.observeNative(f.native,f.states,f.cache,10);
  ASSERT_TRUE(e.common_observation); EXPECT_FALSE(e.registration_ready);
  auto d=policy.decide(10,f.states,{f.path("robot1",2),f.path("robot2",2)});
  EXPECT_EQ(d.mode,"OBSERVE"); EXPECT_EQ(d.robot_id,"robot2"); EXPECT_TRUE(d.success_not_guaranteed);
  EXPECT_FALSE(policy.observeRequest(request(f),10.1));
  f.native["tracks"][0]["travel_b_m"]=8.;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
}
TEST(ActiveMerge, OfficialACUsesActualSelectedDescriptorsAndKeepsJointMapGate) {
  Fixture f(.01,.02);am::ActiveMergePolicy p;ExperimentControls controls;
  controls.gradient_only_premerge=true;controls.gradient_estimator="grid";controls.stop_on_first_merged_map=false;
  for(auto& item:f.cache) {
    auto& d=item.second;d.descriptor_backend="solid_official_v2";d.submap_scan_count=1;
    d.solid_range.assign(40,1);d.solid_angle.assign(60,1);
  }
  auto r=request(f);r.sequence_confirmations=0;r.descriptor_similarity=.99;
  auto wrong=r;wrong.source_origin_epoch=2;
  EXPECT_FALSE(p.observeOfficialRequest(wrong,f.states,f.cache,10.1));
  wrong=r;wrong.sequence_confirmations=3;
  EXPECT_FALSE(p.observeOfficialRequest(wrong,f.states,f.cache,10.1));
  auto invalid=f.cache;invalid.begin()->second.descriptor_backend="solid";
  for(auto& item:invalid)item.second.descriptor_backend="solid";
  EXPECT_FALSE(p.observeOfficialRequest(r,f.states,invalid,10.1));
  EXPECT_TRUE(p.observeOfficialRequest(r,f.states,f.cache,10.1));
  EXPECT_FALSE(p.observeOfficialRequest(r,f.states,f.cache,10.1));
  EXPECT_EQ(p.decide(10.1,f.states,{}).mode,"WAIT_RESULT");
  auto accepted=result(r,true);accepted.sequence_confirmations=0;
  ASSERT_TRUE(p.observeResult(accepted,10.2));
  EXPECT_TRUE(controls.gradientOnlyActive(p.complete()));
  const auto s=relation(accepted);ASSERT_TRUE(p.observeRelation(s,f.states).empty());
  auto m=mapSnapshot(s);m.contributing_robot_ids={"robot1"};
  EXPECT_FALSE(p.observeMap(m,f.states,"test-run").empty());
  ASSERT_TRUE(p.observeMap(mapSnapshot(s),f.states,"test-run").empty());
  EXPECT_FALSE(controls.gradientOnlyActive(p.complete()));
  EXPECT_EQ("LOCAL_PLANNER",controls.motionMode(p.decide(11,f.states,{}).mode));
}
TEST(ActiveMerge, SingleSimilarityOrMissingActualCloudCannotEnterCommonPhase) {
  Fixture f;
  f.native["tracks"][0]["confirmations"]=1;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).common_observation);
  f=Fixture(); f.cache.begin()->second.point_count=0;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
  f=Fixture(); f.native["config"]["minimum_sequence_travel_m"]=2.9;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
  f.native["config"]["confirmation_count"]=Json::Value(Json::arrayValue);
  EXPECT_NO_THROW(am::parseNativeEvidence(f.native,f.states,f.cache,10));
}
TEST(ActiveMerge, DeficientAOrBothAndSafetyDominatesProgress) {
  Fixture f(.1,4); am::ActiveMergePolicy p; p.observeNative(f.native,f.states,f.cache,10);
  EXPECT_EQ(p.decide(10,f.states,{f.path("robot1",2),f.path("robot2",2)}).robot_id,"robot1");
  f=Fixture(.1,.1); am::ActiveMergePolicy both; both.observeNative(f.native,f.states,f.cache,10);
  auto unsafe=f.path("robot1",2.5); unsafe.feasible=false;
  EXPECT_EQ(both.decide(10,f.states,{unsafe,f.path("robot2",1)}).robot_id,"robot2");
  f.states["robot2"].remaining_distance_m=.2;
  EXPECT_EQ(both.decide(10,f.states,{unsafe,f.path("robot2",1)}).mode,"LOCAL_PLANNER");
  f.states["robot1"].segment_active=true;
  EXPECT_EQ(both.decide(10,f.states,{}).mode,"CONTINUE_SEGMENT");
}
TEST(ActiveMerge, SufficientHistoryNeedsNoPhysicalApproachAndRejectDoesNotFinish) {
  Fixture f(4,3.2); am::ActiveMergePolicy p; p.observeNative(f.native,f.states,f.cache,10);
  EXPECT_EQ(p.decide(10,f.states,{}).mode,"WAIT_NATIVE");
  auto r=request(f); ASSERT_TRUE(p.observeRequest(r,10.1)); EXPECT_FALSE(p.observeRequest(r,10.1));
  EXPECT_EQ(p.decide(10.1,f.states,{}).mode,"WAIT_RESULT");
  EXPECT_TRUE(p.observeResult(result(r,false),10.2)); EXPECT_FALSE(p.complete());
  EXPECT_EQ(p.decide(10.2,f.states,{}).mode,"WAIT_NATIVE");
  auto wrong=result(r,true); wrong.target_keyframe_id=99;
  EXPECT_FALSE(p.observeResult(wrong,10.2));
}
TEST(ActiveMerge, AcceptanceThenExactRelationThenActualContributedMap) {
  Fixture f(4,3.2); am::ActiveMergePolicy p; p.observeNative(f.native,f.states,f.cache,10);
  auto r=request(f); ASSERT_TRUE(p.observeRequest(r,10.1)); const auto accepted=result(r,true);
  ASSERT_TRUE(p.observeResult(accepted,10.2)); EXPECT_EQ(p.decide(10.2,f.states,{}).mode,"WAIT_RELATION");
  auto s=relation(accepted); auto wrong=s; wrong.transforms_common_from_local[1].translation.x+=.01;
  EXPECT_FALSE(p.observeRelation(wrong,f.states).empty()); EXPECT_FALSE(p.complete());
  EXPECT_TRUE(p.observeRelation(s,f.states).empty()); EXPECT_EQ(p.decide(10.3,f.states,{}).mode,"WAIT_MAP");
  auto m=mapSnapshot(s); EXPECT_FALSE(p.observeMap(m,f.states,"different-run").empty());
  m.contributing_robot_ids={"robot1"}; EXPECT_FALSE(p.observeMap(m,f.states,"test-run").empty());
  m=mapSnapshot(s); m.cloud.data.clear(); EXPECT_FALSE(p.observeMap(m,f.states,"test-run").empty());
  m=mapSnapshot(s); ASSERT_TRUE(p.observeMap(m,f.states,"test-run").empty()); EXPECT_TRUE(p.complete());
  EXPECT_EQ(p.decide(11,f.states,{}).mode,"COMPLETE"); EXPECT_EQ(p.acceptanceCount(),1U);
  EXPECT_FALSE(p.observeMap(m,f.states,"test-run").empty());
}
TEST(ActiveMerge, InvalidApprovalAndOriginChangeCannotComplete) {
  Fixture f(4,3.2); auto r=request(f); auto accepted=result(r,true); auto s=relation(accepted);
  accepted.coarse_inliers=9; EXPECT_FALSE(am::validateAcceptedRelation(s,accepted,f.states).empty());
  accepted=result(r,true); accepted.reverse_fitness=1.5001;
  EXPECT_FALSE(am::validateAcceptedRelation(s,accepted,f.states).empty());
  accepted=result(r,true); f.states["robot2"].origin_epoch=2;
  EXPECT_FALSE(am::validateAcceptedRelation(s,accepted,f.states).empty());
  am::ActiveMergePolicy p; p.finish("safety_stop");
  EXPECT_FALSE(p.observeRequest(r,10.1)); EXPECT_FALSE(p.observeResult(accepted,10.2));
  EXPECT_EQ(p.decide(11,f.states,{}).mode,"STOPPED");
}
TEST(ActiveMerge, GradientOnlyPhaseNeedsVerifiedJointMapNotCandidateOrApproval) {
  Fixture f(4,3.2);am::ActiveMergePolicy p;ExperimentControls controls;
  controls.gradient_only_premerge=true;controls.gradient_estimator="grid";
  controls.stop_on_first_merged_map=false;controls.validate();
  ASSERT_TRUE(p.observeNative(f.native,f.states,f.cache,10).common_observation);
  EXPECT_TRUE(controls.gradientOnlyActive(p.complete()));
  EXPECT_EQ("LOCAL_PLANNER",controls.motionMode(p.decide(10,f.states,{}).mode));
  const auto r=request(f);ASSERT_TRUE(p.observeRequest(r,10.1));
  EXPECT_EQ("WAIT_RESULT",p.decide(10.1,f.states,{}).mode);
  EXPECT_EQ("LOCAL_PLANNER",controls.motionMode(p.decide(10.1,f.states,{}).mode));
  const auto accepted=result(r,true);ASSERT_TRUE(p.observeResult(accepted,10.2));
  EXPECT_TRUE(controls.gradientOnlyActive(p.complete()));
  EXPECT_EQ("WAIT_RELATION",p.decide(10.2,f.states,{}).mode);
  EXPECT_EQ("LOCAL_PLANNER",controls.motionMode(p.decide(10.2,f.states,{}).mode));
  auto s=relation(accepted);auto stale=s;stale.header.stamp=stamp(10.1);
  EXPECT_FALSE(p.observeRelation(stale,f.states).empty());
  auto wrong=s;wrong.transforms_common_from_local[1].translation.x+=1.;
  EXPECT_FALSE(p.observeRelation(wrong,f.states).empty());
  EXPECT_TRUE(controls.gradientOnlyActive(p.complete()));
  ASSERT_TRUE(p.observeRelation(s,f.states).empty());
  EXPECT_EQ("WAIT_MAP",p.decide(10.3,f.states,{}).mode);
  EXPECT_EQ("LOCAL_PLANNER",controls.motionMode(p.decide(10.3,f.states,{}).mode));
  auto map=mapSnapshot(s);map.contributing_robot_ids={"robot1"};
  EXPECT_FALSE(p.observeMap(map,f.states,"test-run").empty());
  EXPECT_TRUE(controls.gradientOnlyActive(p.complete()));
  ASSERT_TRUE(p.observeMap(mapSnapshot(s),f.states,"test-run").empty());
  EXPECT_FALSE(controls.gradientOnlyActive(p.complete()));
  EXPECT_EQ("POST_MERGE_LOCAL",controls.explorationPhase(p.complete()));
  EXPECT_EQ("LOCAL_PLANNER",controls.motionMode(p.decide(11,f.states,{}).mode));
  EXPECT_FALSE(controls.observationBudgetActive(p.complete()));
}
TEST(ActiveMerge, RepeatedMessagesDoNotCreateProgressOrReobservation) {
  Fixture f(4,3.2); am::ActiveMergePolicy p;
  p.observeNative(f.native,f.states,f.cache,10);
  for(int i=0;i<15;++i) p.observeNative(f.native,f.states,f.cache,10);
  EXPECT_EQ(p.decide(10,f.states,{f.path("robot2",1)}).mode,"WAIT_NATIVE");
  EXPECT_EQ(p.requestCount(),0U);
}
TEST(ActiveMerge, TwoDistinctStaticRejectionsChooseNewLocationNotNewKeyframeOnly) {
  Fixture f(4,3.2); am::ActiveMergePolicy p; p.observeNative(f.native,f.states,f.cache,10);
  auto r=request(f); ASSERT_TRUE(p.observeRequest(r,10.1)); ASSERT_TRUE(p.observeResult(result(r,false),10.2));
  for(const auto* robot:{"robot1","robot2"}) {
    auto d=descriptor(robot,9,10.3,f.states.at(robot).x+.01); f.cache[am::descriptorKey(d)]=d;
  }
  f.native["publish_stamp_s"]=10.3; f.native["state_input_stamp_s"]=10.3; f.native["sequence"]=11;
  p.observeNative(f.native,f.states,f.cache,10.3);
  r=request(f,2,9); r.header.stamp=stamp(10.4); r.target_source_stamp=stamp(10.3); r.source_source_stamp=stamp(10.3);
  ASSERT_TRUE(p.observeRequest(r,10.4)); ASSERT_TRUE(p.observeResult(result(r,false),10.5));
  for(auto& own:f.states) own.second.source_stamp_s=own.second.receipt_stamp_s=10.5;
  auto d=p.decide(10.5,f.states,{f.path("robot1",1),f.path("robot2",1)});
  EXPECT_EQ(d.mode,"OBSERVE"); EXPECT_EQ(d.reason,"distinct_rejections_same_view_new_location");
  EXPECT_GE(d.minimum_observation_distance_m,.5); EXPECT_LE(d.path_length_m,1.);
  EXPECT_EQ(p.rejectionCount(),2U); EXPECT_EQ(p.acceptanceCount(),0U);
}
TEST(ActiveMerge, FreshDescriptorsButUnchangedRetainedPairTriggersShortAction) {
  Fixture f; am::ActiveMergePolicy p; p.observeNative(f.native,f.states,f.cache,10);
  for(unsigned i=9;i<=11;++i) { auto d=descriptor("robot2",i,10.+i,.1*(i-8)); f.cache[am::descriptorKey(d)]=d; }
  f.native["publish_stamp_s"]=22.; f.native["state_input_stamp_s"]=22.; f.native["sequence"]=22;
  for(auto& own:f.states) own.second.source_stamp_s=own.second.receipt_stamp_s=22;
  p.observeNative(f.native,f.states,f.cache,22);
  auto d=p.decide(22,f.states,{f.path("robot2",1)});
  EXPECT_EQ(d.mode,"OBSERVE"); EXPECT_EQ(d.reason,"new_descriptors_no_retained_progress");
  EXPECT_LE(d.path_length_m,1.);
  EXPECT_EQ(p.requestCount(),0U);  // collecting evidence does not fabricate a request
}
TEST(ActiveMerge, NonfiniteCloudAndStaleOwnPoseCannotAuthorizeProgress) {
  Fixture f; am::ActiveMergePolicy p; p.observeNative(f.native,f.states,f.cache,10);
  EXPECT_EQ(p.decide(11,f.states,{f.path("robot2",1)}).mode,"LOCAL_PLANNER");
  Fixture ready(4,3.2); auto accepted=result(request(ready),true); auto m=mapSnapshot(relation(accepted));
  const float nan=std::numeric_limits<float>::quiet_NaN();
  std::memcpy(m.cloud.data.data(),&nan,4);
  EXPECT_EQ(am::validateActualJointMap(m,accepted,ready.states,"test-run"),"joint_map_has_no_finite_xyz");
}
TEST(ActiveMerge, ClearedNativeDiagnosticRetainsRequestIdentityButNotMotionAuthority) {
  Fixture f(4,3.2); am::ActiveMergePolicy p; p.observeNative(f.native,f.states,f.cache,10);
  // Actual matcher clears its tracks after accepting geometry. ROS callback
  // order can expose that diagnostic before request/result callbacks arrive.
  auto cleared=f.native; cleared["tracks"]=Json::Value(Json::arrayValue); cleared["sequence"]=11;
  p.observeNative(cleared,f.states,f.cache,10.1);
  EXPECT_FALSE(p.evidence().valid);
  EXPECT_EQ(p.decide(10.1,f.states,{f.path("robot1",1)}).mode,"LOCAL_PLANNER");
  auto r=request(f); ASSERT_TRUE(p.observeRequest(r,10.1));
  ASSERT_TRUE(p.observeResult(result(r,true),10.2));
  EXPECT_EQ(p.decide(10.2,f.states,{}).mode,"WAIT_RELATION");
  am::ActiveMergePolicy changed; changed.observeNative(f.native,f.states,f.cache,10);
  f.states["robot2"].origin_epoch=2;
  changed.observeNative(cleared,f.states,f.cache,10.1);
  EXPECT_FALSE(changed.observeRequest(r,10.1));
}

TEST(ActiveMergeZeroTravel, DistinctSamePositionObservationsReachActualMapLifecycle) {
  // Distinct keyframes can share a position. Zero distance alone does not
  // fabricate common observations, a request, approval or an actual joint map.
  Fixture f(0.,.05,0.); am::ActiveMergePolicy p;
  const auto e=p.observeNative(f.native,f.states,f.cache,10);
  ASSERT_TRUE(e.valid); ASSERT_TRUE(e.common_observation); ASSERT_TRUE(e.registration_ready);
  EXPECT_DOUBLE_EQ(e.minimum_sequence_travel_m,0.);
  EXPECT_DOUBLE_EQ(e.matched_displacements.at("robot1"),0.);
  EXPECT_NEAR(e.matched_displacements.at("robot2"),.05,1e-12);
  EXPECT_EQ(p.decide(10,f.states,{f.path("robot1",1),f.path("robot2",1)}).mode,"WAIT_NATIVE");
  EXPECT_EQ(p.requestCount(),0U); EXPECT_FALSE(p.complete());
  const auto r=request(f); ASSERT_TRUE(p.observeRequest(r,10.1));
  EXPECT_FALSE(p.observeRequest(r,10.1));
  EXPECT_EQ(p.decide(10.1,f.states,{}).mode,"WAIT_RESULT");
  const auto approved=result(r,true); ASSERT_TRUE(p.observeResult(approved,10.2));
  EXPECT_EQ(p.decide(10.2,f.states,{}).mode,"WAIT_RELATION");
  EXPECT_FALSE(p.complete());
  const auto s=relation(approved); ASSERT_TRUE(p.observeRelation(s,f.states).empty());
  EXPECT_EQ(p.decide(10.3,f.states,{}).mode,"WAIT_MAP");
  auto m=mapSnapshot(s); m.contributing_robot_ids={"robot1"};
  EXPECT_FALSE(p.observeMap(m,f.states,"test-run").empty()); EXPECT_FALSE(p.complete());
  ASSERT_TRUE(p.observeMap(mapSnapshot(s),f.states,"test-run").empty());
  EXPECT_TRUE(p.complete()); EXPECT_EQ(p.acceptanceCount(),1U);
}

TEST(ActiveMergeZeroTravel, LegacyThreeMetreContractStillRejectsLowDistanceRequest) {
  Fixture f(0.,.05); am::ActiveMergePolicy p;
  auto e=p.observeNative(f.native,f.states,f.cache,10);
  ASSERT_TRUE(e.valid); EXPECT_TRUE(e.common_observation); EXPECT_FALSE(e.registration_ready);
  EXPECT_DOUBLE_EQ(e.minimum_sequence_travel_m,3.);
  EXPECT_FALSE(p.observeRequest(request(f),10.1));
  EXPECT_EQ(p.requestCount(),0U);
  EXPECT_EQ(p.decide(10,f.states,{f.path("robot2",1)}).mode,"OBSERVE");
}

TEST(ActiveMergeZeroTravel, DistancesGateValuesCloudsAndChronologyRemainVerified) {
  Fixture f(.1,.2,0.);
  f.native["tracks"][0]["travel_b_m"]=.4;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
  f=Fixture(.1,.2,0.); f.native["tracks"][0]["gates"]["travel_b_pass"]=false;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
  f=Fixture(.1,.2,0.); f.native["tracks"][0]["travel_a_m"]=-.1;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
  f=Fixture(.1,.2,0.); f.cache.begin()->second.point_count=0;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
  f=Fixture(.1,.2,0.); f.native["tracks"][0]["confirmations"]=2;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).registration_ready);
  f=Fixture(.1,.2,0.); f.native["tracks"][0]["similarity"]=.64;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).registration_ready);
  f=Fixture(.1,.2,0.);
  f.native["tracks"][0]["matched_a"]=f.native["tracks"][0]["anchor_a"];
  f.native["tracks"][0]["travel_a_m"]=0.;
  EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).common_observation);

  f=Fixture(0.,.05,0.); am::ActiveMergePolicy p;
  ASSERT_TRUE(p.observeNative(f.native,f.states,f.cache,10).registration_ready);
  auto old=request(f,1,1); old.target_source_stamp=stamp(2); old.source_source_stamp=stamp(2);
  EXPECT_FALSE(p.observeRequest(old,10.1));  // anchor is not a new matched scan
  auto wrong=request(f); wrong.source_origin_epoch=2;
  EXPECT_FALSE(p.observeRequest(wrong,10.1));
  auto missing=request(f,1,99); EXPECT_FALSE(p.observeRequest(missing,10.1));
  EXPECT_TRUE(p.observeRequest(request(f),10.1));
}

TEST(ActiveMergeZeroTravel, UnsupportedOrNonfiniteTravelContractsAreRejected) {
  for(double value:{-1.,.1,1.,2.9,3.1,std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::quiet_NaN()}) {
    Fixture f(.1,.2,0.); f.native["config"]["minimum_sequence_travel_m"]=value;
    EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid)<<value;
  }
  for(const auto& value:{Json::Value(),Json::Value("0"),Json::Value(false),Json::Value(Json::arrayValue)}) {
    Fixture f(.1,.2,0.); f.native["config"]["minimum_sequence_travel_m"]=value;
    EXPECT_FALSE(am::parseNativeEvidence(f.native,f.states,f.cache,10).valid);
  }
}

TEST(ActiveMergeZeroTravel, GeometryThresholdsRemainTenInliersAndBidirectionalOnePointFive) {
  // A server acceptance outside the policy geometry contract is never approved,
  // but it resolves the request as a rejection so the fleet does not wait forever.
  const auto check=[](const std::function<void(CommergeRegistrationResult&)>& edit,bool approve) {
    Fixture f(0.,.05,0.); am::ActiveMergePolicy p;
    EXPECT_TRUE(p.observeNative(f.native,f.states,f.cache,10).registration_ready);
    const auto r=request(f); EXPECT_TRUE(p.observeRequest(r,10.1));
    auto a=result(r,true); edit(a);
    EXPECT_TRUE(p.observeResult(a,10.2));
    EXPECT_EQ(p.acceptanceCount(),approve?1U:0U);
    EXPECT_EQ(p.rejectionCount(),approve?0U:1U);
    EXPECT_FALSE(p.complete());  // approval alone still does not complete mapping
    EXPECT_FALSE(p.observeResult(a,10.3));  // a resolved request takes no second result
  };
  check([](CommergeRegistrationResult& a){a.coarse_inliers=9;},false);
  check([](CommergeRegistrationResult& a){a.fitness=1.5001;},false);
  check([](CommergeRegistrationResult& a){a.reverse_fitness=1.5001;},false);
  check([](CommergeRegistrationResult& a){a.fitness=std::numeric_limits<double>::quiet_NaN();},false);
  check([](CommergeRegistrationResult& a){a.coarse_inliers=10;a.fitness=1.5;a.reverse_fitness=1.5;},true);
}

TEST(ActiveMergeZeroTravel, ClearedNativeStateKeepsZeroThresholdForDelayedRequestOnly) {
  Fixture f(.1,.2,0.); am::ActiveMergePolicy p;
  ASSERT_TRUE(p.observeNative(f.native,f.states,f.cache,10).registration_ready);
  auto cleared=f.native; cleared["tracks"]=Json::Value(Json::arrayValue); cleared["sequence"]=11;
  p.observeNative(cleared,f.states,f.cache,10.1);
  EXPECT_FALSE(p.evidence().valid);
  EXPECT_EQ(p.decide(10.1,f.states,{f.path("robot1",1)}).mode,"LOCAL_PLANNER");
  EXPECT_TRUE(p.observeRequest(request(f),10.1));
}

TEST(ActiveMergeZeroTravel, StaticRejectionReobservationCanRemainInsideThreeMetres) {
  Fixture f(.1,.2,0.); am::ActiveMergePolicy p;
  ASSERT_TRUE(p.observeNative(f.native,f.states,f.cache,10).registration_ready);
  auto r=request(f); ASSERT_TRUE(p.observeRequest(r,10.1));
  ASSERT_TRUE(p.observeResult(result(r,false),10.2));
  for(const auto* robot:{"robot1","robot2"}) {
    auto d=descriptor(robot,9,10.3,f.states.at(robot).x+.01); f.cache[am::descriptorKey(d)]=d;
  }
  f.native["publish_stamp_s"]=10.3; f.native["state_input_stamp_s"]=10.3; f.native["sequence"]=11;
  ASSERT_TRUE(p.observeNative(f.native,f.states,f.cache,10.3).registration_ready);
  r=request(f,2,9); r.header.stamp=stamp(10.4); r.target_source_stamp=stamp(10.3); r.source_source_stamp=stamp(10.3);
  ASSERT_TRUE(p.observeRequest(r,10.4)); ASSERT_TRUE(p.observeResult(result(r,false),10.5));
  for(auto& own:f.states) own.second.source_stamp_s=own.second.receipt_stamp_s=10.5;
  const auto d=p.decide(10.5,f.states,{f.path("robot1",1),f.path("robot2",1)});
  ASSERT_EQ(d.mode,"OBSERVE"); EXPECT_EQ(d.reason,"distinct_rejections_same_view_new_location");
  EXPECT_GE(d.minimum_observation_distance_m,.5); EXPECT_LT(d.prospective_anchor_displacement_m,3.);
  EXPECT_LE(d.path_length_m,1.); EXPECT_EQ(p.rejectionCount(),2U);
  auto unsafe=f.path("robot1",1); unsafe.feasible=false;
  EXPECT_EQ(p.decide(10.5,f.states,{unsafe}).mode,"LOCAL_PLANNER");
}

TEST(ActiveMergeZeroTravel, FreshInputsWithStalledCorrespondenceStillPermitShortReobservation) {
  Fixture f(.1,.2,0.); am::ActiveMergePolicy p;
  ASSERT_TRUE(p.observeNative(f.native,f.states,f.cache,10).registration_ready);
  for(unsigned i=9;i<=11;++i) {
    auto d=descriptor("robot2",i,10.+i,.2+.01*(i-8)); f.cache[am::descriptorKey(d)]=d;
  }
  f.native["publish_stamp_s"]=22.; f.native["state_input_stamp_s"]=22.; f.native["sequence"]=22;
  for(auto& own:f.states) own.second.source_stamp_s=own.second.receipt_stamp_s=22.;
  ASSERT_TRUE(p.observeNative(f.native,f.states,f.cache,22).registration_ready);
  const auto d=p.decide(22,f.states,{f.path("robot2",1)});
  ASSERT_EQ(d.mode,"OBSERVE"); EXPECT_EQ(d.reason,"new_descriptors_no_retained_progress");
  EXPECT_LT(d.prospective_anchor_displacement_m,3.); EXPECT_GE(d.minimum_observation_distance_m,.5);
  EXPECT_EQ(p.requestCount(),0U); EXPECT_FALSE(p.complete());
  f.states["robot2"].safe=false;
  EXPECT_EQ(p.decide(22,f.states,{f.path("robot2",1)}).mode,"LOCAL_PLANNER");
}

// Read-only actual saved native events + actual descriptor metadata. Descriptor
// arrays omitted by the compact recorder are restored from that SAME native
// input's recorded SOLiD vectors, never from a synthetic value or truth file.
CommergeDescriptor recordedDescriptor(const Json::Value& j) {
  CommergeDescriptor d; d.robot_id=j["robot_id"].asString(); d.local_map_frame=j["local_map_frame"].asString();
  d.sensor_frame=j["sensor_frame"].asString(); d.pose_reference_mode=j["pose_reference_mode"].asString();
  d.origin_epoch=j["origin_epoch"].asUInt64(); d.origin_source_stamp=jsonTime(j["origin_source_stamp"]);
  d.keyframe_id=j["keyframe_id"].asUInt64(); d.source_stamp=jsonTime(j["source_stamp"]);
  d.descriptor_backend=j["descriptor_backend"].asString(); d.point_count=j["point_count"].asUInt();
  d.cached_scan_bytes=j["cached_scan_bytes"].asUInt64(); d.submap_scan_count=j["submap_scan_count"].asUInt();
  const auto& p=j["local_sensor_pose"]; d.local_sensor_pose.position.x=p["position"]["x"].asDouble();
  d.local_sensor_pose.position.y=p["position"]["y"].asDouble(); d.local_sensor_pose.position.z=p["position"]["z"].asDouble();
  d.local_sensor_pose.orientation.x=p["orientation"]["x"].asDouble(); d.local_sensor_pose.orientation.y=p["orientation"]["y"].asDouble();
  d.local_sensor_pose.orientation.z=p["orientation"]["z"].asDouble(); d.local_sensor_pose.orientation.w=p["orientation"]["w"].asDouble();
  return d;
}
template<typename Message> Message recordedIdentity(const Json::Value& j) {
  Message m; m.header.stamp=jsonTime(j["header"]["stamp"]); m.header.frame_id=j["header"]["frame_id"].asString();
  m.request_id=j["request_id"].asUInt64();
#define TEXT(F) m.F=j[#F].asString()
#define ID(F) m.F=j[#F].asUInt64()
#define TIME(F) m.F=jsonTime(j[#F])
  TEXT(target_robot_id); TEXT(target_pose_reference_mode); ID(target_origin_epoch); TIME(target_origin_source_stamp);
  ID(target_keyframe_id); TIME(target_source_stamp); TEXT(target_map_frame); TEXT(target_sensor_frame);
  TEXT(source_robot_id); TEXT(source_pose_reference_mode); ID(source_origin_epoch); TIME(source_origin_source_stamp);
  ID(source_keyframe_id); TIME(source_source_stamp); TEXT(source_map_frame); TEXT(source_sensor_frame);
#undef TEXT
#undef ID
#undef TIME
  m.descriptor_similarity=j["descriptor_similarity"].asDouble(); m.sequence_confirmations=j["sequence_confirmations"].asUInt();
  return m;
}
geometry_msgs::msg::Transform recordedTransform(const Json::Value& j) {
  geometry_msgs::msg::Transform t;
  t.translation.x=j["translation"]["x"].asDouble(); t.translation.y=j["translation"]["y"].asDouble(); t.translation.z=j["translation"]["z"].asDouble();
  t.rotation.x=j["rotation"]["x"].asDouble(); t.rotation.y=j["rotation"]["y"].asDouble();
  t.rotation.z=j["rotation"]["z"].asDouble(); t.rotation.w=j["rotation"]["w"].asDouble(); return t;
}
CommergeRegistrationResult recordedResult(const Json::Value& j) {
  auto r=recordedIdentity<CommergeRegistrationResult>(j);
  r.accepted=j["accepted"].asBool(); r.failure_reason=j["failure_reason"].asString(); r.terminal_stage=j["terminal_stage"].asString();
  r.geometry_solver_called=j["geometry_solver_called"].asBool(); r.target_scan_received=j["target_scan_received"].asBool();
  r.source_scan_received=j["source_scan_received"].asBool(); r.target_point_count=j["target_point_count"].asUInt();
  r.source_point_count=j["source_point_count"].asUInt(); r.coarse_inliers=j["coarse_inliers"].asUInt();
  r.fitness=j["fitness"].isNumeric()?j["fitness"].asDouble():std::numeric_limits<double>::quiet_NaN();
  r.reverse_fitness=j["reverse_fitness"].isNumeric()?j["reverse_fitness"].asDouble():std::numeric_limits<double>::quiet_NaN();
  r.transform_semantics=j["transform_semantics"].asString(); r.transform_source_map_to_target_map=recordedTransform(j["transform_source_map_to_target_map"]);
  return r;
}
CommergeMapMergeState recordedRelation(const Json::Value& j) {
  CommergeMapMergeState s; s.header.frame_id=j["header"]["frame_id"].asString(); s.header.stamp=jsonTime(j["header"]["stamp"]);
  s.accepted_alignment_count=j["accepted_alignment_count"].asUInt64();
  for(const auto& x:j["aligned_robots"]) s.aligned_robots.push_back(x.asString());
  for(const auto& x:j["pose_reference_modes"]) s.pose_reference_modes.push_back(x.asString());
  for(const auto& x:j["origin_epochs"]) s.origin_epochs.push_back(x.asUInt64());
  for(const auto& x:j["origin_source_stamps"]) s.origin_source_stamps.push_back(jsonTime(x));
  for(const auto& x:j["local_map_frames"]) s.local_map_frames.push_back(x.asString());
  for(const auto& x:j["transforms_common_from_local"]) s.transforms_common_from_local.push_back(recordedTransform(x));
  return s;
}
TEST(ActiveMergeSavedEvents, Run05Run07Run08Run09ActualNativeDeficits) {
  const char* env=std::getenv("ACTIVE_MERGE_REPLAY_ROOT");
  if(!env) GTEST_SKIP()<<"Set ACTIVE_MERGE_REPLAY_ROOT to results/observation_task_execution_20261110 for saved-event checks";
  for(const auto* run:{"run_05","run_07","run_08","run_09_long"}) {
    std::ifstream input(std::string(env)+"/"+run+"/recording/trace.jsonl"); ASSERT_TRUE(input.good())<<run;
    am::DescriptorCache cache; am::OwnStates states; std::size_t common=0,ready=0,b_deficit=0;
    std::string line; am::NativeEvidence last; am::ActiveMergePolicy policy;
    std::map<std::uint64_t,CommergeScanRequest> pending_requests;
    std::map<std::uint64_t,CommergeRegistrationResult> pending_results;
    CommergeMapMergeState latest_relation; bool seen_relation=false;
    while(std::getline(input,line)) {
      const auto row=parse(line); const auto topic=row["topic"].asString(); const auto& j=row["message"];
      if(topic.find("descriptors_out")!=std::string::npos) {
        auto d=recordedDescriptor(j); cache[am::descriptorKey(d)]=d;
        am::OwnState state; state.robot_id=d.robot_id; state.frame_id=d.local_map_frame;
        state.origin_epoch=d.origin_epoch; state.origin_stamp_s=stampSec(d.origin_source_stamp); states[d.robot_id]=state;
      } else if(topic.find("native_sequence_state")!=std::string::npos) {
        const auto& native_input=j["input"];
        if(native_input.isObject()) {
          for(auto& item:cache) if(item.second.robot_id==native_input["robot_id"].asString() &&
              item.second.keyframe_id==native_input["scan_id"].asUInt64()) {
            for(const auto& x:native_input["solid_range"]) item.second.solid_range.push_back(x.asFloat());
            for(const auto& x:native_input["solid_angle"]) item.second.solid_angle.push_back(x.asFloat());
          }
        }
        auto evidence=am::parseNativeEvidence(j,states,cache,row["receipt_stamp_s"].asDouble());
        policy.observeNative(j,states,cache,row["receipt_stamp_s"].asDouble());
        if(evidence.common_observation) {
          ++common; ready+=evidence.registration_ready;
          if(evidence.matched_displacements.at("robot2")<3) ++b_deficit;
          last=evidence;
        }
      } else if(topic=="/fleet/commerge_transport/server/scan_requests") {
        auto r=recordedIdentity<CommergeScanRequest>(j); pending_requests[r.request_id]=r;
      } else if(topic=="/fleet/commerge_transport/server/registration_results") {
        auto r=recordedResult(j); pending_results[r.request_id]=r;
      } else if(topic=="/fleet/map_merge/state") {
        latest_relation=recordedRelation(j); seen_relation=true;
      }
      // Callback ordering may deliver request/results before diagnostic/cache.
      // Retry only already-received messages; never inject a future event.
      const double now=row["receipt_stamp_s"].asDouble();
      for(auto it=pending_requests.begin();it!=pending_requests.end();)
        if(policy.observeRequest(it->second,now)) it=pending_requests.erase(it); else ++it;
      for(auto it=pending_results.begin();it!=pending_results.end();)
        if(policy.observeResult(it->second,now)) it=pending_results.erase(it); else ++it;
      if(seen_relation) policy.observeRelation(latest_relation,states);
    }
    EXPECT_GT(common,0U)<<run; EXPECT_GT(b_deficit,0U)<<run;
    if(std::string(run)=="run_08") { EXPECT_EQ(ready,0U); EXPECT_NEAR(last.matched_displacements.at("robot2"),2.512124,1e-4); }
    else EXPECT_GT(ready,0U)<<run;
    const bool no_request=std::string(run)=="run_08";
    const unsigned expected_requests=no_request?0:(std::string(run)=="run_07"?7:2);
    EXPECT_EQ(policy.requestCount(),expected_requests)<<run;
    EXPECT_EQ(policy.rejectionCount(),no_request?0:expected_requests-1)<<run;
    EXPECT_EQ(policy.acceptanceCount(),no_request?0U:1U)<<run;
    EXPECT_FALSE(policy.complete())<<"Actual cloud payload is not reconstructed by this test";
    if(!no_request) { EXPECT_EQ(policy.decide(100,states,{}).mode,"WAIT_MAP")<<run; }
    RecordProperty(std::string(run)+"_common_native_events",static_cast<int>(common));
    RecordProperty(std::string(run)+"_ready_native_events",static_cast<int>(ready));
  }
}

TEST(ActiveMergeSavedEvents, CampusOFFActualCommonObservationsWithExplicitZeroThresholdAdapter) {
  const char* env=std::getenv("ACTIVE_MERGE_CAMPUS_REPLAY_RUN");
  if(!env) GTEST_SKIP()<<"Set ACTIVE_MERGE_CAMPUS_REPLAY_RUN to the preserved Campus OFF run for the saved-event check";
  std::ifstream input(std::string(env)+"/recording/trace.jsonl"); ASSERT_TRUE(input.good());
  am::DescriptorCache cache; am::OwnStates states;
  std::string line; bool checked=false; std::size_t line_number=0;
  while(std::getline(input,line)) {
    ++line_number;
    const auto row=parse(line); const auto topic=row["topic"].asString(); const auto& j=row["message"];
    if(topic.find("descriptors_out")!=std::string::npos) {
      auto d=recordedDescriptor(j); cache[am::descriptorKey(d)]=d;
      am::OwnState state; state.robot_id=d.robot_id; state.frame_id=d.local_map_frame;
      state.origin_epoch=d.origin_epoch; state.origin_stamp_s=stampSec(d.origin_source_stamp);
      state.x=d.local_sensor_pose.position.x; state.y=d.local_sensor_pose.position.y;
      state.source_stamp_s=stampSec(d.source_stamp); state.receipt_stamp_s=row["receipt_stamp_s"].asDouble();
      state.safe=true; state.remaining_distance_m=16.; states[d.robot_id]=state;
    } else if(topic.find("native_sequence_state")!=std::string::npos) {
      const auto& native_input=j["input"];
      if(native_input.isObject()) {
        for(auto& item:cache) if(item.second.robot_id==native_input["robot_id"].asString() &&
            item.second.keyframe_id==native_input["scan_id"].asUInt64()) {
          item.second.solid_range.clear(); item.second.solid_angle.clear();
          for(const auto& x:native_input["solid_range"]) item.second.solid_range.push_back(x.asFloat());
          for(const auto& x:native_input["solid_angle"]) item.second.solid_angle.push_back(x.asFloat());
        }
      }
      const double now=row["receipt_stamp_s"].asDouble();
      const auto legacy=am::parseNativeEvidence(j,states,cache,now);
      if(!legacy.common_observation) continue;
      ASSERT_TRUE(legacy.valid); EXPECT_DOUBLE_EQ(legacy.minimum_sequence_travel_m,3.);
      ASSERT_FALSE(legacy.registration_ready);
      EXPECT_LT(legacy.matched_displacements.at("robot1"),3.);
      EXPECT_LT(legacy.matched_displacements.at("robot2"),3.);

      // The underlying RF/SLAM/descriptor positions, ids, timestamps, similarity,
      // confirmations and hypotheses remain the actual saved event. Only the
      // explicitly requested threshold and its derived boolean gates are
      // adapted. This is NOT a request or success observed in the original run.
      auto zero=j; zero["config"]["minimum_sequence_travel_m"]=0.;
      for(auto& track:zero["tracks"]) for(const auto* suffix:{"a","b"})
        track["gates"][std::string("travel_")+suffix+"_pass"]=
            track[std::string("travel_")+suffix+"_m"].asDouble()>=0.;
      am::ActiveMergePolicy policy;
      const auto adapted=policy.observeNative(zero,states,cache,now);
      ASSERT_TRUE(adapted.valid); ASSERT_TRUE(adapted.common_observation);
      EXPECT_TRUE(adapted.registration_ready); EXPECT_DOUBLE_EQ(adapted.minimum_sequence_travel_m,0.);
      EXPECT_EQ(adapted.progress_key,legacy.progress_key);
      EXPECT_EQ(adapted.session_key,legacy.session_key);
      EXPECT_EQ(adapted.matched_displacements,legacy.matched_displacements);
      EXPECT_EQ(policy.decide(now,states,{}).mode,"WAIT_NATIVE");
      EXPECT_EQ(policy.requestCount(),0U); EXPECT_FALSE(policy.complete());
      RecordProperty("actual_saved_native_trace_line",static_cast<int>(line_number));
      RecordProperty("actual_saved_common_receipt_ms",static_cast<int>(now*1000));
      RecordProperty("zero_threshold_is_explicit_offline_adapter_not_original_run",1);
      checked=true; break;
    }
  }
  ASSERT_TRUE(checked)<<"No actual confirmed common event with recoverable descriptor metadata";
}
}  // namespace
