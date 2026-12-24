#pragma once
// ROS 2 copy of exploration/envs/common/ros1/skid_rendezvous/include/skid_rendezvous/active_merge_policy.hpp. The
// ROS 1 header includes ROS 1 messages; this one the ROS 2 skid_msgs messages (skid_msgs::msg, used unqualified as in
// ROS 1). Otherwise unchanged. It has the ROS 1 header's name on purpose: the ROS 1 fleet_merge_evidence.hpp, compiled
// in place, includes "skid_rendezvous/active_merge_policy.hpp", and this package's include directory comes first.

// Pure, opt-in policy. This module never publishes scan requests, changes a
// native geometric threshold, reads truth, or interprets a proxy as probability.
#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <json/json.h>
#include <skid_msgs/msg/commerge_descriptor.hpp>
#include <skid_msgs/msg/commerge_map_display_snapshot.hpp>
#include <skid_msgs/msg/commerge_map_merge_state.hpp>
#include <skid_msgs/msg/commerge_registration_result.hpp>
#include <skid_msgs/msg/commerge_scan_request.hpp>
#include "skid_rendezvous/stamp.hpp"

namespace skid_rendezvous {
// The merge messages (skid_msgs) are used unqualified in this package.
using namespace skid_msgs::msg;
namespace active_merge {

using XY = std::array<double, 2>;
struct OwnState {
  std::string robot_id, frame_id;
  std::uint64_t origin_epoch{0};
  double origin_stamp_s{0}, x{0}, y{0}, yaw{0};
  double source_stamp_s{0}, receipt_stamp_s{0};
  bool safe{false}, segment_active{false};
  double remaining_distance_m{0};
};
using OwnStates = std::map<std::string, OwnState>;
using DescriptorCache = std::map<std::string, CommergeDescriptor>;
std::string descriptorKey(const CommergeDescriptor& descriptor);

struct MatchedObservation {
  std::string robot_id, frame_id, sensor_frame;
  std::uint64_t origin_epoch{0}, scan_id{0};
  double origin_stamp_s{0}, source_stamp_s{0}, x{0}, y{0}, yaw{0};
};
struct NativeEvidence {
  bool valid{false}, common_observation{false}, registration_ready{false};
  bool native_candidate_emitted{false};
  std::string reason, session_key, progress_key, instance_key;
  double source_stamp_s{0}, receipt_stamp_s{0};
  // Actual native matcher request gate. Zero disables only the historical
  // displacement prerequisite; it does not bypass LiDAR or geometry checks.
  double minimum_sequence_travel_m{3.0};
  std::uint64_t sequence{0};
  std::map<std::string, MatchedObservation> anchors, retained;
  std::map<std::string, double> matched_displacements;
  std::map<std::string, std::set<std::string>> descriptor_ids;
  // A new descriptor selecting old B evidence suggests observing B, not A.
  std::set<std::string> peer_needs_new_view;
  bool both_new_candidates_unretained{false};
  std::uint32_t confirmations{0};
};
NativeEvidence parseNativeEvidence(const Json::Value& envelope,
    const OwnStates& states, const DescriptorCache& descriptors, double now);

struct PathCandidate {
  std::string robot_id, id, frame_id;
  std::uint64_t origin_epoch{0};
  double origin_stamp_s{0};
  std::vector<XY> points;
  double length_m{0};
  // Caller has checked the whole path against fresh own terrain and budgets.
  bool feasible{false};
  // Minimum endpoint distance to ACTUAL own descriptor positions, not a
  // predicted structure gain. The policy recomputes this from its own cache.
  double minimum_observation_distance_m{0};
};
struct Decision {
  std::string mode{"LOCAL_PLANNER"}, robot_id, candidate_id, reason;
  std::string missing_information, expected_observation_change;
  std::vector<XY> path;
  std::map<std::string, double> matched_displacements;
  double path_length_m{0}, prospective_anchor_displacement_m{0};
  double minimum_observation_distance_m{0};
  bool success_not_guaranteed{true};
};
struct PolicyConfig {
  // The official backend's scene-specific KISS threshold; the legacy policy
  // keeps its original default of ten when no official setting is supplied.
  int minimum_kiss_inliers{10};
  double stall_s{10};
  std::size_t stall_new_descriptors{3};
  double novelty_m{0.5}, reobservation_path_max_m{1.0};
  double ordinary_path_max_m{2.5}, pose_max_age_s{0.5};
  double rejection_position_change_m{0.5};
  double rejection_yaw_change_rad{0.39269908169872414};
};

// Empty string means valid. These functions validate existing evidence only.
std::string validateAcceptedRelation(const CommergeMapMergeState& state,
    const CommergeRegistrationResult& approved, const OwnStates& robots, int minimum_kiss_inliers = 10);
std::string validateActualJointMap(const CommergeMapDisplaySnapshot& snapshot,
    const CommergeRegistrationResult& approved, const OwnStates& robots,
    const std::string& expected_run_id, int minimum_kiss_inliers = 10);

class ActiveMergePolicy {
 public:
  explicit ActiveMergePolicy(const PolicyConfig& config = PolicyConfig());
  NativeEvidence observeNative(const Json::Value& envelope,
      const OwnStates& states, const DescriptorCache& descriptors, double now);
  // Only actual received native requests/results enter these callbacks.
  bool observeRequest(const CommergeScanRequest& request, double now);
  // Official AC has no legacy three-confirmation/anchor-travel gate. Only the
  // explicitly selected backend may use this exact-origin descriptor contract.
  bool observeOfficialRequest(const CommergeScanRequest& request,
      const OwnStates& states, const DescriptorCache& descriptors, double now);
  bool observeResult(const CommergeRegistrationResult& result, double now);
  std::string observeRelation(const CommergeMapMergeState& state,
      const OwnStates& robots);
  std::string observeMap(const CommergeMapDisplaySnapshot& snapshot,
      const OwnStates& robots, const std::string& expected_run_id);
  Decision decide(double now, const OwnStates& states,
      const std::vector<PathCandidate>& candidates) const;
  // Call only after a selected candidate actually reaches the command sink.
  void actionIssued(const std::string& robot_id, double now);
  void finish(const std::string& reason);  // terminal; late events cannot reopen
  const NativeEvidence& evidence() const { return evidence_; }
  std::size_t requestCount() const { return requests_.size(); }
  std::size_t rejectionCount() const { return rejection_count_; }
  std::size_t acceptanceCount() const { return acceptance_count_; }
  bool complete() const { return complete_; }
 private:
  struct RequestRecord {
    CommergeScanRequest request;
    std::map<std::string, MatchedObservation> observations;
    bool resolved{false};
  };
  PolicyConfig config_;
  NativeEvidence evidence_;
  // Historical confirmed native anchor supports delayed real request identity
  // admission only. It is NEVER consulted by decide() to authorize motion.
  NativeEvidence request_reference_;
  DescriptorCache descriptors_;
  std::map<std::uint64_t, RequestRecord> requests_;
  std::set<std::string> requested_pairs_;
  std::vector<std::map<std::string, MatchedObservation>> rejected_poses_;
  std::map<std::string, std::set<std::string>> progress_descriptor_ids_;
  double last_progress_s_{0}, last_action_s_{0};
  std::size_t rejection_count_{0}, acceptance_count_{0};
  bool have_approval_{false}, relation_seen_{false}, complete_{false}, ended_{false};
  std::string terminal_reason_;
  CommergeRegistrationResult approved_;
};

}  // namespace active_merge
}  // namespace skid_rendezvous
