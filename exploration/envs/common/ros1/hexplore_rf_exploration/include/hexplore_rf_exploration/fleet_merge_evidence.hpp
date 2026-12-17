#pragma once

// Multi-pair lifecycle/evidence routing, not a registration or motion algorithm.
// Reuses the exact existing request/result/origin/actual-cloud validators.
#include <algorithm>
#include <stdexcept>
#include "hexplore_rf_exploration/active_merge_policy.hpp"

namespace hexplore_rf_exploration::active_merge {
class FleetMergeEvidence {
  using Pair=std::pair<std::string,std::string>;
 public:
  explicit FleetMergeEvidence(const std::vector<std::string>& robots, const PolicyConfig& config = PolicyConfig())
      :robots_(robots.begin(),robots.end()), minimum_kiss_inliers_(config.minimum_kiss_inliers) {
    if(robots_!=std::set<std::string>{"robot1","robot2","robot3"} || robots.size()!=3)
      throw std::invalid_argument("explicit three-Scout evidence scope required");
    for(auto a=robots_.begin();a!=robots_.end();++a)for(auto b=std::next(a);b!=robots_.end();++b)
      policies_.try_emplace(Pair{*a,*b},config);
  }
  bool observeOfficialRequest(const CommergeScanRequest& q,const OwnStates& own,
      const DescriptorCache& descriptors,double now) {
    const auto key=pair(q.target_robot_id,q.source_robot_id);
    // A request can already be in flight when the complete-map lock is sent.
    // Continue validating evidence for an as-yet-unseen pair so a result
    // delivered just before the lock can still verify the resulting snapshot.
    // Already approved pairs are fixed by the frame manager for this session.
    if(ended_||approved_.count(key)||!policies_.count(key)||requests_.count(q.request_id))return false;
    if(!policies_.at(key).observeOfficialRequest(q,own,descriptors,now))return false;
    requests_[q.request_id]=key;return true;
  }
  bool observeResult(const CommergeRegistrationResult& r,double now) {
    const auto key=pair(r.target_robot_id,r.source_robot_id);
    const auto request=requests_.find(r.request_id);
    if(ended_||request==requests_.end()||request->second!=key)return false;
    auto& policy=policies_.at(key);
    const auto previous_acceptances=policy.acceptanceCount();
    if(!policy.observeResult(r,now))return false;
    if(policy.acceptanceCount()>previous_acceptances)approved_[key]=r;
    return true;
  }
  bool acceptedConnected() const {
    std::set<Pair> edges;for(const auto& item:approved_)edges.insert(item.first);
    return connected(edges);
  }
  std::string observeRelation(const CommergeMapMergeState& state,const OwnStates& own) {
    if(ended_||complete_)return "terminal_fleet_evidence";
    std::set<Pair> edges;
    for(const auto& item:approved_)
      if(validateAcceptedRelation(state,item.second,own,minimum_kiss_inliers_).empty())edges.insert(item.first);
    return connected(edges)?"":"all_robot_accepted_same_origin_relations_not_connected";
  }
  // Verify every revision against the original approved spanning edges. A
  // previous complete_ flag alone is not evidence for a later transform.
  std::string verifyMap(const CommergeMapDisplaySnapshot& snapshot,const OwnStates& own,
      const std::string& run_id) const {
    if(ended_)return "terminal_fleet_evidence";
    const std::set<std::string> contributors(snapshot.contributing_robot_ids.begin(),snapshot.contributing_robot_ids.end());
    if(contributors!=robots_ || snapshot.contributing_robot_ids.size()!=robots_.size())
      return "actual_three_robot_cloud_contributions_required";
    if(std::set<std::string>(snapshot.state.aligned_robots.begin(),snapshot.state.aligned_robots.end())!=robots_ ||
       snapshot.state.accepted_alignment_count<robots_.size()-1)
      return "three_robot_relation_required";
    std::set<Pair> edges;
    for(const auto& item:approved_)
      if(validateActualJointMap(snapshot,item.second,own,run_id,minimum_kiss_inliers_).empty())edges.insert(item.first);
    // A connected spanning set suffices. Three direct registrations are not
    // required. All proof must refer to THIS snapshot, not cached pair maps.
    if(!connected(edges))return "same_snapshot_accepted_origin_transform_chain_incomplete";
    return {};
  }
  std::string observeMap(const CommergeMapDisplaySnapshot& snapshot,const OwnStates& own,
      const std::string& run_id) {
    if(complete_)return "terminal_fleet_evidence";
    const auto why=verifyMap(snapshot,own,run_id);
    if(why.empty())complete_=true;
    return why;
  }
  Decision decide(double now,const OwnStates& own) const {
    Decision d;
    if(ended_){d.mode="STOPPED";d.reason="fleet_terminal";return d;}
    if(complete_){d.mode="COMPLETE";d.reason="actual_three_robot_joint_map_requires_posthoc_GT";return d;}
    for(const auto& item:policies_) {
      const auto next=item.second.decide(now,own,{});
      if(next.mode=="WAIT_RESULT")return next;
    }
    if(acceptedConnected()) {d.mode="WAIT_MAP";d.reason="accepted_fleet_connected_wait_actual_three_robot_map";}
    else d.reason="fleet_incomplete_continue_gradient_only_TARE";
    return d;
  }
  bool complete() const {return complete_;}
  void finish(const std::string& why) {ended_=true;for(auto& item:policies_)item.second.finish(why);}
  std::size_t requestCount() const {return requests_.size();}
  std::size_t acceptanceCount() const {return approved_.size();}
  std::size_t rejectionCount() const {
    std::size_t count=0;for(const auto& item:policies_)count+=item.second.rejectionCount();return count;
  }
 private:
  static Pair pair(const std::string& a,const std::string& b) {return a<b?Pair{a,b}:Pair{b,a};}
  bool connected(const std::set<Pair>& edges) const {
    std::set<std::string> reached{*robots_.begin()};
    for(std::size_t i=0;i<robots_.size();++i)for(const auto& edge:edges) {
      if(reached.count(edge.first))reached.insert(edge.second);
      if(reached.count(edge.second))reached.insert(edge.first);
    }
    return reached==robots_;
  }
  std::set<std::string> robots_;
  int minimum_kiss_inliers_{10};
  std::map<Pair,ActiveMergePolicy> policies_;
  std::map<std::uint64_t,Pair> requests_;
  std::map<Pair,CommergeRegistrationResult> approved_;
  bool complete_{false},ended_{false};
};
}  // namespace hexplore_rf_exploration::active_merge
