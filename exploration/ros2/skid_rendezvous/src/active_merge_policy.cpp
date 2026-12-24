// ROS 2 copy of exploration/envs/common/ros1/skid_rendezvous/src/active_merge_policy.cpp. Changes: the ROS 2
// messages (skid_msgs::msg, geometry_msgs::msg, sensor_msgs::msg) and the ros::Time operations on their stamps
// (toSec, isZero, <, >) as the equivalent functions of stamp.hpp (ROS 1 arithmetic). The policy is unchanged.
#include "skid_rendezvous/active_merge_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <Eigen/Geometry>

namespace skid_rendezvous {
namespace active_merge {
namespace {
constexpr double kLegacyTravel = 3.0;
constexpr const char* kSemantics = "p_target_map = T_target_map_source_map * p_source_map";
bool finite(double v) { return std::isfinite(v); }
bool near(double a, double b, double epsilon = 1e-6) {
  return finite(a) && finite(b) && std::abs(a - b) <= epsilon;
}
bool number(const Json::Value& value) { return value.isNumeric() && finite(value.asDouble()); }
double distance(const XY& a, const XY& b) { return std::hypot(a[0]-b[0], a[1]-b[1]); }
bool identity(const OwnState& s) {
  return !s.robot_id.empty() && s.frame_id == s.robot_id + "/map" &&
      s.origin_epoch > 0 && finite(s.origin_stamp_s) && s.origin_stamp_s > 0;
}
bool sameOrigin(const OwnState& s, const MatchedObservation& o) {
  return identity(s) && s.robot_id == o.robot_id && s.frame_id == o.frame_id &&
      s.origin_epoch == o.origin_epoch && near(s.origin_stamp_s, o.origin_stamp_s);
}
std::string observationKey(const MatchedObservation& o) {
  std::ostringstream out;
  out << o.robot_id << ':' << o.frame_id << ':' << o.sensor_frame << ':' <<
      o.origin_epoch << ':' << std::llround(o.origin_stamp_s*1e9) << ':' <<
      o.scan_id << ':' << std::llround(o.source_stamp_s*1e9);
  return out.str();
}
MatchedObservation fromDescriptor(const CommergeDescriptor& d) {
  MatchedObservation o;
  o.robot_id=d.robot_id; o.frame_id=d.local_map_frame; o.sensor_frame=d.sensor_frame;
  o.origin_epoch=d.origin_epoch; o.origin_stamp_s=stampSec(d.origin_source_stamp);
  o.scan_id=d.keyframe_id; o.source_stamp_s=stampSec(d.source_stamp);
  o.x=d.local_sensor_pose.position.x; o.y=d.local_sensor_pose.position.y;
  const auto& q=d.local_sensor_pose.orientation;
  o.yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
  return o;
}
bool parseObservation(const Json::Value& j, MatchedObservation& o) {
  for (const auto* key : {"local_x","local_y","local_yaw","stamp_s","origin_source_stamp_s"})
    if (!number(j[key])) return false;
  if (!j["robot_id"].isString() || !j["map_frame"].isString() ||
      !j["sensor_frame"].isString() || !j["scan_id"].isUInt64() ||
      !j["origin_epoch"].isUInt64() || j["backend"].asString() != "solid" ||
      j["pose_reference_mode"].asString() != "local_origin") return false;
  o.robot_id=j["robot_id"].asString(); o.frame_id=j["map_frame"].asString();
  o.sensor_frame=j["sensor_frame"].asString(); o.scan_id=j["scan_id"].asUInt64();
  o.origin_epoch=j["origin_epoch"].asUInt64();
  o.origin_stamp_s=j["origin_source_stamp_s"].asDouble(); o.source_stamp_s=j["stamp_s"].asDouble();
  o.x=j["local_x"].asDouble(); o.y=j["local_y"].asDouble(); o.yaw=j["local_yaw"].asDouble();
  return o.scan_id>0 && o.origin_epoch>0 && o.origin_stamp_s>0 &&
      o.source_stamp_s>=o.origin_stamp_s && o.frame_id==o.robot_id+"/map" &&
      o.sensor_frame.find(o.robot_id+"/")==0;
}
bool actualDescriptor(const MatchedObservation& o, const DescriptorCache& cache) {
  const auto it=cache.find(observationKey(o));
  if (it==cache.end()) return false;
  const auto& d=it->second;
  const auto observed=fromDescriptor(d);
  return d.pose_reference_mode=="local_origin" && d.descriptor_backend=="solid" &&
      d.point_count>0 && d.cached_scan_bytes>0 && d.submap_scan_count>0 &&
      !d.solid_range.empty() && !d.solid_angle.empty() &&
      near(o.x,observed.x,1e-5) && near(o.y,observed.y,1e-5) &&
      std::abs(std::remainder(o.yaw-observed.yaw,2*M_PI))<1e-5;
}
template <typename M> MatchedObservation sideObservation(const M& m, bool target) {
  MatchedObservation o;
  if (target) {
    o.robot_id=m.target_robot_id; o.frame_id=m.target_map_frame; o.sensor_frame=m.target_sensor_frame;
    o.origin_epoch=m.target_origin_epoch; o.origin_stamp_s=stampSec(m.target_origin_source_stamp);
    o.scan_id=m.target_keyframe_id; o.source_stamp_s=stampSec(m.target_source_stamp);
  } else {
    o.robot_id=m.source_robot_id; o.frame_id=m.source_map_frame; o.sensor_frame=m.source_sensor_frame;
    o.origin_epoch=m.source_origin_epoch; o.origin_stamp_s=stampSec(m.source_origin_source_stamp);
    o.scan_id=m.source_keyframe_id; o.source_stamp_s=stampSec(m.source_source_stamp);
  }
  return o;
}
std::string pairKey(const CommergeScanRequest& r) {
  return observationKey(sideObservation(r,true))+"|"+observationKey(sideObservation(r,false));
}
bool rigid(const geometry_msgs::msg::Transform& t, Eigen::Isometry3d& out) {
  const Eigen::Vector3d p(t.translation.x,t.translation.y,t.translation.z);
  Eigen::Quaterniond q(t.rotation.w,t.rotation.x,t.rotation.y,t.rotation.z);
  if (!p.allFinite() || !q.coeffs().allFinite() || q.norm()<1e-9) return false;
  q.normalize(); out=Eigen::Isometry3d::Identity(); out.linear()=q.toRotationMatrix(); out.translation()=p;
  return true;
}
bool acceptedGeometry(const CommergeRegistrationResult& a, int minimum_kiss_inliers) {
  Eigen::Isometry3d transform;
  return a.accepted && a.failure_reason.empty() && a.terminal_stage=="GEOMETRY" &&
      a.geometry_solver_called && a.target_scan_received && a.source_scan_received &&
      a.target_point_count>0 && a.source_point_count>0 && minimum_kiss_inliers>0 &&
      a.coarse_inliers>=static_cast<std::uint32_t>(minimum_kiss_inliers) &&
      finite(a.fitness) && a.fitness<=1.5 && a.fitness>=0 &&
      finite(a.reverse_fitness) && a.reverse_fitness<=1.5 && a.reverse_fitness>=0 &&
      a.transform_semantics==kSemantics && rigid(a.transform_source_map_to_target_map,transform);
}
double readScalar(const std::uint8_t* ptr, bool big, unsigned bytes) {
  std::array<std::uint8_t,8> data{};
  const std::uint16_t endian=1;
  const bool host_big=*reinterpret_cast<const std::uint8_t*>(&endian)==0;
  for(unsigned k=0;k<bytes;++k) data[k]=ptr[(big==host_big)?k:bytes-1-k];
  if(bytes==4) { float value; std::memcpy(&value,data.data(),4); return value; }
  double value; std::memcpy(&value,data.data(),8); return value;
}
}  // namespace

std::string descriptorKey(const CommergeDescriptor& d) { return observationKey(fromDescriptor(d)); }

NativeEvidence parseNativeEvidence(const Json::Value& envelope, const OwnStates& states,
    const DescriptorCache& descriptors, double now) {
  NativeEvidence e;
  try {
  e.reason="no_valid_native_evidence";
  if (envelope["schema"].asString()!="native_sequence_state_v1" ||
      envelope["authority"].asString()!="patched_online_matcher_first_anchor") {
    e.reason="native_authority_mismatch"; return e;
  }
  if (!number(envelope["publish_stamp_s"]) || !number(envelope["state_input_stamp_s"]) ||
      !finite(now) || now-envelope["publish_stamp_s"].asDouble()<0 ||
      now-envelope["publish_stamp_s"].asDouble()>3 ||
      now-envelope["state_input_stamp_s"].asDouble()<0 ||
      now-envelope["state_input_stamp_s"].asDouble()>3) {
    e.reason="native_state_stale_or_future"; return e;
  }
  const auto& config=envelope["config"];
  if (!number(config["minimum_sequence_travel_m"]) ||
      (config["minimum_sequence_travel_m"].asDouble()!=0.0 &&
       !near(config["minimum_sequence_travel_m"].asDouble(),kLegacyTravel)) ||
      !number(config["similarity_threshold"]) || !near(config["similarity_threshold"].asDouble(),.65) ||
      config["confirmation_count"].asInt()!=3 ||
      !number(config["sequence_translation_tolerance_m"]) ||
      !near(config["sequence_translation_tolerance_m"].asDouble(),3) ||
      !number(config["sequence_rotation_tolerance_rad"]) ||
      !near(config["sequence_rotation_tolerance_rad"].asDouble(),.35)) {
    e.reason="native_threshold_contract_changed"; return e;
  }
  // Follow the explicitly configured native request gate, including the new
  // no-travel prerequisite. Keep legacy 3m evidence replayable, and reject
  // unrequested threshold variants rather than silently accepting any value.
  e.minimum_sequence_travel_m=config["minimum_sequence_travel_m"].asDouble();
  e.source_stamp_s=envelope["state_input_stamp_s"].asDouble(); e.receipt_stamp_s=now;
  e.sequence=envelope["sequence"].asUInt64(); e.instance_key=envelope["instance"].asString();
  e.native_candidate_emitted=envelope["native_candidate"].isObject();
  if(!envelope["tracks"].isArray()) return e;
  for(const auto& track:envelope["tracks"]) {
    const auto a=track["robot_a"].asString(), b=track["robot_b"].asString();
    if(a==b || !states.count(a) || !states.count(b)) continue;
    e.anchors.clear(); e.retained.clear(); e.matched_displacements.clear();
    bool valid=true;
    for(const auto& side:std::vector<std::pair<std::string,std::string>>{{"a",a},{"b",b}}) {
      MatchedObservation anchor,matched;
      if(!parseObservation(track["anchor_"+side.first],anchor) ||
          !parseObservation(track["matched_"+side.first],matched) ||
          anchor.robot_id!=side.second || matched.robot_id!=side.second ||
          !sameOrigin(states.at(side.second),anchor) || !sameOrigin(states.at(side.second),matched) ||
          matched.source_stamp_s>now || matched.scan_id<anchor.scan_id ||
          matched.source_stamp_s<anchor.source_stamp_s ||
          !actualDescriptor(anchor,descriptors) || !actualDescriptor(matched,descriptors)) { valid=false; break; }
      const double travel=std::hypot(matched.x-anchor.x,matched.y-anchor.y);
      if(!number(track["travel_"+side.first+"_m"]) ||
          !near(travel,track["travel_"+side.first+"_m"].asDouble(),1e-5) ||
          !track["gates"]["travel_"+side.first+"_pass"].isBool() ||
          track["gates"]["travel_"+side.first+"_pass"].asBool()!=
              (travel>=e.minimum_sequence_travel_m)) { valid=false; break; }
      e.anchors[side.second]=anchor; e.retained[side.second]=matched;
      e.matched_displacements[side.second]=travel;
    }
    if(!valid) { e.reason="native_observation_identity_cloud_or_travel_mismatch"; continue; }
    e.valid=true; e.confirmations=track["confirmations"].asUInt();
    e.common_observation=track["gates"]["similarity_pass"].asBool() &&
        track["gates"]["confirmation_count_pass"].asBool() && e.confirmations>=3 &&
        number(track["similarity"]) && track["similarity"].asDouble()>=.65 &&
        track["hypotheses"].isArray() && !track["hypotheses"].empty();
    for(const auto& item:e.anchors) {
      e.session_key+=observationKey(item.second)+"|";
      e.progress_key+=observationKey(e.retained.at(item.first))+"|";
      if(e.retained.at(item.first).scan_id<=item.second.scan_id) e.common_observation=false;
    }
    for(const auto& h:track["hypotheses"])
      if(!number(h["x"])||!number(h["y"])||!number(h["yaw"])) e.common_observation=false;
    e.session_key+=e.instance_key+":"+track["track_generation"].asString();
    e.registration_ready=e.common_observation;
    for(const auto& item:e.matched_displacements)
      e.registration_ready&=(item.second>=e.minimum_sequence_travel_m);
    for(const auto& item:descriptors) {
      const auto observation=fromDescriptor(item.second);
      const auto own=states.find(observation.robot_id);
      if(own!=states.end() && sameOrigin(own->second,observation) &&
          observation.source_stamp_s<=now)
        e.descriptor_ids[observation.robot_id].insert(item.first);
    }
    for(const auto& row:envelope["shortlist_before_add"]) {
      if(!number(row["similarity"]) || row["similarity"].asDouble()<.65) continue;
      MatchedObservation row_a,row_b;
      if(!parseObservation(row["a"],row_a)||!parseObservation(row["b"],row_b)||
          row_a.robot_id!=a||row_b.robot_id!=b||!sameOrigin(states.at(a),row_a)||
          !sameOrigin(states.at(b),row_b)||row_a.source_stamp_s>now||
          row_b.source_stamp_s>now) continue;
      if(row["a_id_advances"].asBool() && !row["b_id_advances"].asBool()) e.peer_needs_new_view.insert(b);
      if(row["b_id_advances"].asBool() && !row["a_id_advances"].asBool()) e.peer_needs_new_view.insert(a);
      if(row["a_id_advances"].asBool() && row["b_id_advances"].asBool())
        e.both_new_candidates_unretained=true;
    }
    e.reason=e.registration_ready ? "actual_native_registration_gates_ready" :
        (e.common_observation ? "confirmed_common_track_needs_retained_baseline" : "native_similarity_or_sequence_pending");
    return e;
  }
  return e;
  } catch (const std::exception&) {
    e.valid=false; e.common_observation=false; e.registration_ready=false;
    e.reason="malformed_native_json"; return e;
  }
}

std::string validateAcceptedRelation(const CommergeMapMergeState& state,
    const CommergeRegistrationResult& approved, const OwnStates& robots, int minimum_kiss_inliers) {
  if(!acceptedGeometry(approved,minimum_kiss_inliers)) return "registration_not_accepted_geometry";
  if(approved.target_robot_id==approved.source_robot_id ||
      !robots.count(approved.target_robot_id)||!robots.count(approved.source_robot_id)) return "registration_robot_pair_mismatch";
  const auto n=state.aligned_robots.size();
  if(std::set<std::string>(state.aligned_robots.begin(),state.aligned_robots.end()).size()!=n ||
      state.pose_reference_modes.size()!=n || state.origin_epochs.size()!=n ||
      state.origin_source_stamps.size()!=n || state.local_map_frames.size()!=n ||
      state.transforms_common_from_local.size()!=n) return "malformed_map_relationship_rows";
  if(state.header.frame_id.empty() || state.accepted_alignment_count<1 || stampIsZero(approved.header.stamp) ||
      stampBefore(state.header.stamp,approved.header.stamp)) return "map_relationship_predates_or_missing_approval";
  std::map<std::string,Eigen::Isometry3d> transforms;
  for(bool target:{true,false}) {
    const auto observation=sideObservation(approved,target);
    const auto it=std::find(state.aligned_robots.begin(),state.aligned_robots.end(),observation.robot_id);
    if(it==state.aligned_robots.end()) return "both_robot_relationships_not_present";
    const auto index=static_cast<std::size_t>(it-state.aligned_robots.begin());
    if(!sameOrigin(robots.at(observation.robot_id),observation) ||
        (target?approved.target_pose_reference_mode:approved.source_pose_reference_mode)!="local_origin" ||
        state.pose_reference_modes[index]!="local_origin" || state.origin_epochs[index]!=observation.origin_epoch ||
        !near(stampSec(state.origin_source_stamps[index]),observation.origin_stamp_s,1e-9) ||
        state.local_map_frames[index]!=observation.frame_id) return "map_relationship_origin_mismatch";
    Eigen::Isometry3d transform;
    if(!rigid(state.transforms_common_from_local[index],transform)) return "invalid_map_relationship_transform";
    transforms[observation.robot_id]=transform;
  }
  Eigen::Isometry3d approved_transform;
  rigid(approved.transform_source_map_to_target_map,approved_transform);
  const auto relative=transforms.at(approved.target_robot_id).inverse()*transforms.at(approved.source_robot_id);
  if((relative.matrix()-approved_transform.matrix()).cwiseAbs().maxCoeff()>1e-8)
    return "map_relationship_transform_mismatch";
  return {};
}

std::string validateActualJointMap(const CommergeMapDisplaySnapshot& snapshot,
    const CommergeRegistrationResult& approved, const OwnStates& robots, const std::string& run_id,
    int minimum_kiss_inliers) {
  if(run_id.empty()||snapshot.ros_run_id!=run_id) return "joint_map_runtime_mismatch";
  const auto relation=validateAcceptedRelation(snapshot.state,approved,robots,minimum_kiss_inliers);
  if(!relation.empty()) return relation;
  for(const auto& robot:{approved.target_robot_id,approved.source_robot_id})
    if(std::find(snapshot.contributing_robot_ids.begin(),snapshot.contributing_robot_ids.end(),robot)==snapshot.contributing_robot_ids.end())
      return "both_robot_cloud_contributions_not_present";
  const auto& cloud=snapshot.cloud;
  if(snapshot.snapshot_id==0 || snapshot.header.frame_id.empty() || snapshot.header.frame_id!=snapshot.state.header.frame_id ||
      cloud.header.frame_id!=snapshot.header.frame_id || cloud.header.stamp!=snapshot.header.stamp ||
      stampBefore(snapshot.header.stamp,snapshot.state.header.stamp)) return "joint_map_header_or_state_mismatch";
  if(!cloud.width||!cloud.height||!cloud.point_step ||
      std::uint64_t(cloud.row_step)<std::uint64_t(cloud.width)*cloud.point_step ||
      std::uint64_t(cloud.data.size())!=std::uint64_t(cloud.row_step)*cloud.height)
    return "joint_map_point_payload_missing_or_malformed";
  std::vector<std::pair<unsigned,unsigned>> layout;
  for(const auto* axis:{"x","y","z"}) {
    const auto field=std::find_if(cloud.fields.begin(),cloud.fields.end(),[axis](const sensor_msgs::msg::PointField& f){return f.name==axis;});
    if(field==cloud.fields.end() || field->count!=1 || (field->datatype!=7 && field->datatype!=8)) return "joint_map_xyz_layout_invalid";
    const unsigned size=field->datatype==7?4:8;
    if(std::uint64_t(field->offset)+size>cloud.point_step) return "joint_map_xyz_layout_invalid";
    layout.emplace_back(field->offset,size);
  }
  for(std::size_t row=0;row<cloud.height;++row) for(std::size_t col=0;col<cloud.width;++col) {
    const auto* point=cloud.data.data()+row*cloud.row_step+col*cloud.point_step;
    bool good=true;
    for(const auto& field:layout) good&=finite(readScalar(point+field.first,cloud.is_bigendian,field.second));
    if(good) return {};
  }
  return "joint_map_has_no_finite_xyz";
}

ActiveMergePolicy::ActiveMergePolicy(const PolicyConfig& config):config_(config) {
  if(config_.minimum_kiss_inliers<1) throw std::invalid_argument("minimum KISS inliers must be positive");
}
NativeEvidence ActiveMergePolicy::observeNative(const Json::Value& envelope,
    const OwnStates& states, const DescriptorCache& descriptors, double now) {
  if(ended_||complete_) return evidence_;
  auto next=parseNativeEvidence(envelope,states,descriptors,now);
  descriptors_=descriptors;
  for(const auto& item:request_reference_.anchors) {
    const auto own=states.find(item.first);
    if(own==states.end()||!sameOrigin(own->second,item.second)) {
      request_reference_=NativeEvidence{}; break;
    }
  }
  if(next.valid && evidence_.valid && next.instance_key==evidence_.instance_key && next.sequence<=evidence_.sequence)
    return evidence_;  // repeated diagnostics do not reset progress
  if(next.valid && (!evidence_.valid || next.session_key!=evidence_.session_key)) {
    rejected_poses_.clear(); progress_descriptor_ids_=next.descriptor_ids; last_progress_s_=now;
  } else if(next.valid && next.progress_key!=evidence_.progress_key) {
    progress_descriptor_ids_=next.descriptor_ids; last_progress_s_=now;
  }
  evidence_=next;
  if(next.valid && next.common_observation) request_reference_=next;
  return evidence_;
}

bool ActiveMergePolicy::observeRequest(const CommergeScanRequest& request,double now) {
  if(ended_||complete_||have_approval_ || !request_reference_.common_observation || request.request_id==0 || requests_.count(request.request_id) ||
      request.target_robot_id==request.source_robot_id || stampIsZero(request.header.stamp) ||
      stampSec(request.header.stamp)>now || request.target_pose_reference_mode!="local_origin" ||
      request.source_pose_reference_mode!="local_origin" || request.sequence_confirmations<3 ||
      !finite(request.descriptor_similarity)||request.descriptor_similarity<.65) return false;
  RequestRecord record; record.request=request;
  for(bool target:{true,false}) {
    const auto observation=sideObservation(request,target);
    const auto anchor=request_reference_.anchors.find(observation.robot_id);
    if(anchor==request_reference_.anchors.end() || observation.origin_epoch!=anchor->second.origin_epoch ||
        !near(observation.origin_stamp_s,anchor->second.origin_stamp_s,1e-9) ||
        observation.frame_id!=anchor->second.frame_id || observation.sensor_frame!=anchor->second.sensor_frame ||
        observation.scan_id==0 || observation.source_stamp_s>stampSec(request.header.stamp) ||
        observation.source_stamp_s<observation.origin_stamp_s) return false;
    const auto descriptor=descriptors_.find(observationKey(observation));
    if(descriptor==descriptors_.end()) return false;
    const auto actual=fromDescriptor(descriptor->second);
    if(!actualDescriptor(actual,descriptors_) ||
        actual.scan_id<=anchor->second.scan_id ||
        actual.source_stamp_s<anchor->second.source_stamp_s ||
        std::hypot(actual.x-anchor->second.x,actual.y-anchor->second.y)<
            request_reference_.minimum_sequence_travel_m) return false;
    record.observations[observation.robot_id]=actual;
  }
  const auto key=pairKey(request);
  if(requested_pairs_.count(key)) return false;
  requested_pairs_.insert(key); requests_[request.request_id]=record; last_progress_s_=now;
  return true;
}
bool ActiveMergePolicy::observeResult(const CommergeRegistrationResult& result,double now) {
  if(ended_||complete_||have_approval_ || !finite(now) || stampSec(result.header.stamp)>now) return false;
  const auto found=requests_.find(result.request_id);
  if(found==requests_.end() || found->second.resolved) return false;
  const auto& request=found->second.request;
  if(stampBefore(result.header.stamp,request.header.stamp) || result.target_pose_reference_mode!=request.target_pose_reference_mode ||
      result.source_pose_reference_mode!=request.source_pose_reference_mode ||
      observationKey(sideObservation(result,true))!=observationKey(sideObservation(request,true)) ||
      observationKey(sideObservation(result,false))!=observationKey(sideObservation(request,false))) return false;
  // A server acceptance that fails this policy's geometry contract still resolves
  // the request (as a rejection); leaving it unresolved held the fleet in
  // WAIT_RESULT for the rest of the run (TUNNEL_12).
  const bool accepted=result.accepted && acceptedGeometry(result,config_.minimum_kiss_inliers);
  found->second.resolved=true; last_progress_s_=now;
  if(accepted) { approved_=result; have_approval_=true; ++acceptance_count_; }
  else {
    ++rejection_count_;
    if(found->second.observations.size()==2) rejected_poses_.push_back(found->second.observations);
  }
  return true;
}
bool ActiveMergePolicy::observeOfficialRequest(const CommergeScanRequest& request,
    const OwnStates& states,const DescriptorCache& descriptors,double now) {
  if(ended_||complete_||have_approval_||!finite(now)||!request.request_id||requests_.count(request.request_id)||
      request.target_robot_id==request.source_robot_id||stampIsZero(request.header.stamp)||stampSec(request.header.stamp)>now||
      request.header.frame_id!=request.target_map_frame||
      request.target_pose_reference_mode!="local_origin"||request.source_pose_reference_mode!="local_origin"||
      request.sequence_confirmations!=0||!finite(request.descriptor_similarity)||
      request.descriptor_similarity<0||request.descriptor_similarity>1)return false;
  RequestRecord record;record.request=request;
  for(bool target:{true,false}) {
    const auto o=sideObservation(request,target);
    const auto own=states.find(o.robot_id);const auto d=descriptors.find(observationKey(o));
    if(own==states.end()||!sameOrigin(own->second,o)||d==descriptors.end())return false;
    const auto& actual=d->second;
    // One selected keyframe can contain several sensor scans (Livox uses 10).
    // Match the official server's 1..64 scan contract, including warm-up frames.
    if(actual.pose_reference_mode!="local_origin"||actual.descriptor_backend.rfind("solid_official_v2",0)!=0||  // +inlier_<commit> when InLiER tokens ride along
       actual.submap_scan_count<1||actual.submap_scan_count>64||
       actual.solid_range.size()!=40||actual.solid_angle.size()!=60||
       !actual.scan_context.empty()||!actual.point_count||!actual.cached_scan_bytes||
       !o.scan_id||o.source_stamp_s<o.origin_stamp_s||o.source_stamp_s>stampSec(request.header.stamp)||
       actual.sensor_frame!=o.sensor_frame||actual.local_map_frame!=o.frame_id)return false;
    if(actual.header.frame_id!=actual.local_map_frame||actual.header.stamp!=actual.source_stamp||
       actual.local_map_frame!=actual.robot_id+"/map"||actual.sensor_frame!=actual.robot_id+"/velodyne")return false;
    const auto& q=actual.local_sensor_pose.orientation;
    const double qnorm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if(!finite(qnorm)||std::abs(qnorm-1.)>1e-3||!finite(actual.local_sensor_pose.position.z))return false;
    double norm=0;for(float v:actual.solid_range){if(!finite(v))return false;norm+=v*v;}
    for(float v:actual.solid_angle)if(!finite(v))return false;
    if(norm<=0)return false;
    const auto measured=fromDescriptor(actual);
    if(!finite(measured.x)||!finite(measured.y)||!finite(measured.yaw))return false;
    record.observations[o.robot_id]=measured;
  }
  // Aggregate submaps can change while their representative pair stays equal;
  // upstream request IDs identify attempts, not the representative pair alone.
  requests_[request.request_id]=record;last_progress_s_=now;descriptors_=descriptors;
  evidence_=NativeEvidence{};evidence_.valid=true;evidence_.common_observation=true;
  evidence_.registration_ready=true;evidence_.native_candidate_emitted=true;
  evidence_.reason="official_AC_selected_scan_exchange";evidence_.minimum_sequence_travel_m=0;
  evidence_.source_stamp_s=stampSec(request.header.stamp);evidence_.receipt_stamp_s=now;
  evidence_.anchors=record.observations;evidence_.retained=record.observations;
  return true;
}
std::string ActiveMergePolicy::observeRelation(const CommergeMapMergeState& state,const OwnStates& robots) {
  if(ended_||complete_) return "terminal_state_ignores_late_relation";
  if(!have_approval_) return "no_accepted_registration";
  const auto reason=validateAcceptedRelation(state,approved_,robots,config_.minimum_kiss_inliers);
  if(reason.empty()) relation_seen_=true;
  return reason;
}
std::string ActiveMergePolicy::observeMap(const CommergeMapDisplaySnapshot& snapshot,
    const OwnStates& robots,const std::string& expected_run_id) {
  if(ended_||complete_) return "terminal_state_ignores_late_map";
  if(!have_approval_) return "no_accepted_registration";
  const auto reason=validateActualJointMap(snapshot,approved_,robots,expected_run_id,config_.minimum_kiss_inliers);
  if(reason.empty()) { relation_seen_=true; complete_=true; terminal_reason_="actual_joint_map_correctness_requires_posthoc_evaluation"; }
  return reason;
}

Decision ActiveMergePolicy::decide(double now,const OwnStates& states,const std::vector<PathCandidate>& candidates) const {
  Decision d; d.matched_displacements=evidence_.matched_displacements;
  if(complete_) { d.mode="COMPLETE"; d.reason=terminal_reason_; return d; }
  if(ended_) { d.mode="STOPPED"; d.reason=terminal_reason_; return d; }
  if(have_approval_) { d.mode=relation_seen_?"WAIT_MAP":"WAIT_RELATION"; d.reason="native_accepted_not_yet_actual_joint_map"; return d; }
  for(const auto& item:requests_) if(!item.second.resolved) {
    d.mode="WAIT_RESULT"; d.reason="actual_native_request_unresolved"; return d;
  }
  if(!evidence_.valid || !evidence_.common_observation || !finite(now) ||
      now<evidence_.source_stamp_s || now-evidence_.source_stamp_s>3) {
    d.reason=evidence_.reason.empty()?"common_evidence_unavailable_continue_local_planner":evidence_.reason; return d;
  }
  for(const auto& item:evidence_.anchors) {
    const auto state=states.find(item.first);
    if(state==states.end()||!sameOrigin(state->second,item.second)) { d.reason="current_origin_changed_continue_local_planner"; return d; }
    if(state->second.segment_active) {
      d.mode=state->second.safe?"CONTINUE_SEGMENT":"STOPPED";
      d.reason=state->second.safe?"preserve_current_safe_segment":"active_segment_safety_invalid"; return d;
    }
  }
  bool repeated_static_rejection=false;
  if(rejected_poses_.size()>=2) {
    const auto& earlier=rejected_poses_[rejected_poses_.size()-2]; const auto& later=rejected_poses_.back();
    repeated_static_rejection=true;
    for(const auto& item:earlier) {
      const auto& other=later.at(item.first);
      repeated_static_rejection&=std::hypot(item.second.x-other.x,item.second.y-other.y)<config_.rejection_position_change_m &&
          std::abs(std::remainder(item.second.yaw-other.yaw,2*M_PI))<config_.rejection_yaw_change_rad;
    }
  }
  bool new_inputs=false;
  for(const auto& item:evidence_.descriptor_ids) {
    std::size_t fresh=0; const auto old=progress_descriptor_ids_.find(item.first);
    for(const auto& id:item.second) if(old==progress_descriptor_ids_.end() || !old->second.count(id)) ++fresh;
    new_inputs|=fresh>=config_.stall_new_descriptors;
  }
  const bool stalled=now-std::max(last_progress_s_,last_action_s_)>=config_.stall_s && new_inputs;
  const bool reobserve=repeated_static_rejection || stalled;
  const double minimum_travel=evidence_.minimum_sequence_travel_m;
  std::set<std::string> missing;
  for(const auto& item:evidence_.matched_displacements)
    if(item.second<minimum_travel) missing.insert(item.first);
  if(missing.empty()&&!reobserve) {
    d.mode="WAIT_NATIVE";
    d.reason=minimum_travel==0.0 ? "common_observation_wait_actual_native_request" :
        "retained_baselines_sufficient_wait_actual_native_request";
    return d;
  }
  struct Ranked { const PathCandidate* path; double progress,novelty,anchor; int peer_priority; };
  std::vector<Ranked> ranked;
  for(const auto& c:candidates) {
    const auto state=states.find(c.robot_id);
    const auto anchor=evidence_.anchors.find(c.robot_id);
    if(state==states.end()||anchor==evidence_.anchors.end()) continue;
    const auto& own=state->second;
    if(!c.feasible||!own.safe||!sameOrigin(own,anchor->second)||c.frame_id!=own.frame_id ||
        c.origin_epoch!=own.origin_epoch||!near(c.origin_stamp_s,own.origin_stamp_s) ||
        !finite(own.x)||!finite(own.y)||!finite(own.source_stamp_s)||!finite(own.receipt_stamp_s) ||
        now<own.source_stamp_s||now-own.source_stamp_s>config_.pose_max_age_s ||
        now<own.receipt_stamp_s||now-own.receipt_stamp_s>config_.pose_max_age_s ||
        c.points.size()<2||!finite(c.length_m)||c.length_m<=0||!finite(own.remaining_distance_m) ||
        c.length_m>own.remaining_distance_m||c.length_m>(reobserve?config_.reobservation_path_max_m:config_.ordinary_path_max_m)) continue;
    if(!reobserve&&!missing.count(c.robot_id)) continue;
    bool finite_path=true; double length=0;
    for(std::size_t i=0;i<c.points.size();++i) {
      finite_path&=finite(c.points[i][0])&&finite(c.points[i][1]);
      if(i) length+=distance(c.points[i],c.points[i-1]);
    }
    if(!finite_path||distance(c.points.front(),XY{{own.x,own.y}})>.05 || !near(length,c.length_m,1e-5)) continue;
    const XY fixed{{anchor->second.x,anchor->second.y}};
    const auto& end=c.points.back(); const double after=distance(end,fixed);
    const double before=distance(XY{{own.x,own.y}},fixed);
    const double progress=std::min(minimum_travel,after)-std::min(minimum_travel,before);
    if(missing.count(c.robot_id) &&
        (reobserve ? after-before<.5 : (before<minimum_travel && progress<1e-6))) continue;
    if(!missing.count(c.robot_id) && after<minimum_travel) continue;
    double novelty=std::numeric_limits<double>::infinity();
    for(const auto& item:descriptors_) {
      const auto observation=fromDescriptor(item.second);
      if(observation.robot_id==c.robot_id && sameOrigin(own,observation) && observation.source_stamp_s<=now)
        novelty=std::min(novelty,distance(end,XY{{observation.x,observation.y}}));
    }
    if(!finite(novelty)||((reobserve||before>=minimum_travel)&&novelty<config_.novelty_m)) continue;
    ranked.push_back({&c,progress,novelty,after,reobserve&&evidence_.peer_needs_new_view.count(c.robot_id)?1:0});
  }
  if(ranked.empty()) { d.reason="no_feasible_observation_candidate_continue_local_planner"; return d; }
  std::sort(ranked.begin(),ranked.end(),[reobserve](const Ranked& a,const Ranked& b) {
    if(reobserve && a.peer_priority!=b.peer_priority) return a.peer_priority>b.peer_priority;
    if(!reobserve && a.progress!=b.progress) return a.progress>b.progress;
    const auto na=std::min(1.,a.novelty), nb=std::min(1.,b.novelty);
    if(na!=nb) return na>nb;
    if(a.path->length_m!=b.path->length_m) return a.path->length_m<b.path->length_m;
    return std::tie(a.path->robot_id,a.path->id)<std::tie(b.path->robot_id,b.path->id);
  });
  const auto& chosen=ranked.front(); d.mode="OBSERVE"; d.robot_id=chosen.path->robot_id;
  d.candidate_id=chosen.path->id; d.path=chosen.path->points; d.path_length_m=chosen.path->length_m;
  d.prospective_anchor_displacement_m=chosen.anchor; d.minimum_observation_distance_m=chosen.novelty;
  d.reason=repeated_static_rejection?"distinct_rejections_same_view_new_location":
      (stalled?(evidence_.peer_needs_new_view.empty()?"new_descriptors_no_retained_progress":"new_descriptors_match_old_peer_views"):
      "selected_robot_actual_retained_baseline_below_3m");
  d.missing_information=missing.count(d.robot_id)?"new_maintained_match_at_required_own_anchor_displacement":"new_view_after_unproductive_observations";
  d.expected_observation_change="new_own_sensor_location; new_structure_and_match_are_unverified";
  return d;
}
void ActiveMergePolicy::actionIssued(const std::string&,double now) {
  if(ended_||complete_) return;
  last_action_s_=now; rejected_poses_.clear(); progress_descriptor_ids_=evidence_.descriptor_ids;
}
void ActiveMergePolicy::finish(const std::string& reason) { ended_=true; terminal_reason_=reason; }

}  // namespace active_merge
}  // namespace skid_rendezvous
