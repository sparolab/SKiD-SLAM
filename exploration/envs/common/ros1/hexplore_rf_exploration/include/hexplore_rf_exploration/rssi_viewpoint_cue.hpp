#pragma once

// A bounded hand-off of the EXISTING Raw grid diagnostic, not an estimator.
// This cache has its own 10 s lifetime; the estimator's 30 s / 4 m history and
// legacy guidance behavior are deliberately untouched.
#include "hexplore_rf_exploration/rssi_gradient.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace hexplore_rf_exploration {
namespace rssi {

// A continuous cost-weight factor from the already-computed spatial
// excitation diagnostic. This does not estimate or modify the RF gradient;
// it is a heuristic, not a calibrated probability of directional correctness.
inline double spatialExcitationWeight(double ratio, double reference) {
  if (!std::isfinite(ratio) || !std::isfinite(reference) ||
      ratio < 0. || ratio > 1. || reference <= 0.) return 0.;
  return std::sqrt(ratio / (ratio + reference));
}

struct ViewpointCueContext {
  std::string rf_source_mode = "moving_peer", rf_source_id;
  FrameIdentity own_frame, peer_frame;
  bool own_pose_fresh = false, peer_pose_fresh = false;
  bool current_rf_valid = false;
  // Only a causal NO_PATH in the same source session may hold a cue. Failed
  // pose association, malformed RF and source resets are not RF absence.
  bool unavailable_reuse_allowed = false;
  std::string current_rf_status = "NO_MEASUREMENT";
  std::string current_rf_session;
};

class ViewpointCueCache {
 public:
  static constexpr double kValidityS = 10.;
  static constexpr double kLambdaRf = .5;

  void clear() { cached_ = Json::Value(); }

  Json::Value update(const DirectionResult& guarded, const DirectionResult& grid,
                     const ViewpointCueContext& context, double now) {
    Json::Value out(Json::objectValue);
    const bool fixed = context.rf_source_mode == "fixed_anchor";
    out["schema"] = "rssi_viewpoint_cue_v1";
    out["robot_id"] = guarded.rx_id; out["peer_id"] = fixed ? Json::Value() : Json::Value(guarded.tx_id);
    out["rf_source_mode"] = context.rf_source_mode;
    out["rf_source_id"] = guarded.tx_id;
    out["tx_source_type"] = guarded.tx_source_type;
    out["frame_id"] = context.own_frame.frame_id;
    out["origin_epoch"] = Json::UInt64(context.own_frame.origin_epoch);
    out["origin_source_stamp_s"] = context.own_frame.origin_source_stamp_s;
    out["peer_frame_id"] = fixed ? Json::Value() : Json::Value(context.peer_frame.frame_id);
    out["peer_origin_epoch"] = fixed ? Json::Value() : Json::Value(Json::UInt64(context.peer_frame.origin_epoch));
    out["peer_origin_source_stamp_s"] = fixed ? Json::Value() : Json::Value(context.peer_frame.origin_source_stamp_s);
    out["stamp_s"] = now;
    out["source_stamp_s"] = Json::Value(); out["source_age_s"] = Json::Value();
    out["vector_xy"] = Json::Value(); out["usable"] = false;
    out["lambda_rf"] = kLambdaRf; out["effective_lambda"] = 0.;
    out["validity_s"] = kValidityS;
    out["current_rf_valid"] = context.current_rf_valid;
    out["current_rf_status"] = context.current_rf_status;
    out["cached_direction_reused"] = false;
    out["same_RF_recomputed_is_not_new_RF"] = true;
    out["statistical_gates_used"] = false;
    out["semantics"] = "receiver_local_raw_received_power_increase_not_peer_bearing";
    auto unavailable = [&](const std::string& reason) {
      clear(); out["reason"] = reason; return out;
    };
    if (context.rf_source_mode != guarded.tx_source_type ||
        (fixed && (context.rf_source_id.empty() || context.rf_source_id != guarded.tx_id)))
      return unavailable("RF_source_contract_mismatch");
    if (!std::isfinite(now) || now < 0. || !context.own_pose_fresh ||
        !validFrame(context.own_frame, now) ||
        (!fixed && (!context.peer_pose_fresh || !validFrame(context.peer_frame, now))))
      return unavailable("current_own_or_peer_pose_or_origin_unavailable");
    if (!historySafe(guarded, context, now) || !gridSafe(grid))
      return unavailable("current_history_context_or_grid_safety_unavailable");
    if (context.current_rf_session.empty() || context.current_rf_session != guarded.source_session)
      return unavailable("RF_source_session_changed_or_unavailable");
    if (!cached_.isNull() &&
        (cached_["rf_source_mode"].asString() != context.rf_source_mode ||
         cached_["rf_source_id"].asString() != guarded.tx_id ||
         cached_["source_session"].asString() != guarded.source_session ||
         cached_["continuity_context_id"].asString() != guarded.continuity_context_id ||
         cached_["frame_id"].asString() != context.own_frame.frame_id ||
         cached_["origin_epoch"].asUInt64() != context.own_frame.origin_epoch ||
         cached_["origin_source_stamp_s"].asDouble() != context.own_frame.origin_source_stamp_s ||
         (!fixed && (cached_["peer_frame_id"].asString() != context.peer_frame.frame_id ||
         cached_["peer_origin_epoch"].asUInt64() != context.peer_frame.origin_epoch ||
         cached_["peer_origin_source_stamp_s"].asDouble() != context.peer_frame.origin_source_stamp_s)))) clear();

    if (context.current_rf_valid) {
      const auto& raw = grid.diagnostics["raw_gradient_cue"];
      const auto& vector = raw["vector_xy"];
      if (!raw["usable"].asBool() || !vector.isArray() || vector.size() != 2 ||
          !vector[0].isNumeric() || !vector[1].isNumeric() ||
          !raw["source_stamp_s"].isNumeric() || !guarded.source_stamp_s ||
          raw["source_stamp_s"].asDouble() != *guarded.source_stamp_s)
        return unavailable("no_current_usable_existing_Raw_direction");
      const Eigen::Vector2d g(vector[0].asDouble(), vector[1].asDouble());
      if (!g.allFinite() || !std::isfinite(g.norm()) || g.norm() <= 1.e-12)
        return unavailable("nonfinite_or_zero_existing_Raw_vector");
      // Odometry may change the aggregation center/vector. It must NEVER
      // advance source_stamp_s: that timestamp belongs to a real RF sample.
      cached_ = out;
      cached_["source_stamp_s"] = *guarded.source_stamp_s;
      cached_["vector_xy"] = vector;
      cached_["raw_source"] = raw["source"];
      cached_["used_rf_ids"] = raw["used_rf_ids"];
      cached_["source_session"] = guarded.source_session;
      cached_["continuity_context_id"] = guarded.continuity_context_id;
    } else if (!context.unavailable_reuse_allowed) {
      return unavailable("current_RF_invalid_not_safe_absence");
    }
    if (cached_.isNull()) { out["reason"] = "no_previously_computed_usable_direction"; return out; }
    const double source = cached_["source_stamp_s"].asDouble();
    const double age = now - source;
    if (!std::isfinite(source) || !std::isfinite(age) || age < 0. || age > kValidityS)
      return unavailable("last_usable_direction_expired_or_noncausal");
    for (const char* field : {"source_stamp_s", "vector_xy", "raw_source", "used_rf_ids",
                              "source_session", "continuity_context_id"}) out[field] = cached_[field];
    out["source_age_s"] = age;
    out["effective_lambda"] = kLambdaRf * std::max(0., 1. - age / kValidityS);
    out["usable"] = true;
    out["cached_direction_reused"] = !context.current_rf_valid;
    out["reason"] = context.current_rf_valid ? "existing_Raw_direction_with_RF_source_age_decay" :
      "last_usable_direction_held_during_NO_PATH";
    return out;
  }

 private:
  static bool validFrame(const FrameIdentity& f, double t) {
    return !f.frame_id.empty() && f.origin_epoch > 0 && std::isfinite(f.origin_source_stamp_s) &&
      f.origin_source_stamp_s > 0. && f.origin_source_stamp_s <= t;
  }
  static bool sameFrame(const FrameIdentity& a, const FrameIdentity& b) {
    return a.frame_id == b.frame_id && a.origin_epoch == b.origin_epoch &&
      a.origin_source_stamp_s == b.origin_source_stamp_s;
  }
  static bool historySafe(const DirectionResult& r, const ViewpointCueContext& c, double now) {
    const bool fixed = c.rf_source_mode == "fixed_anchor";
    // This is the existing Raw statistical bypass, not a new approval gate.
    // Unknown streaming/identity errors fail closed and destroy the cache.
    static const std::set<std::string> permitted = {
      "too_few_distinct_locations", "insufficient_two_dimensional_position_spread",
      "insufficient_excitation_eigenratio", "insufficient_effective_spatial_evidence",
      "insufficient_residual_degrees_of_freedom", "rank_deficient_position_design",
      "local_linear_fit_inconsistent_with_assumed_noise",
      "gradient_not_significant_at_configured_confidence", "direction_not_concentrated",
      "numerically_unusable_gradient_fit"};
    if ((r.status != "IDENTIFIABLE" && r.status != "INSUFFICIENT") || r.history.size() < 2 ||
        !r.source_stamp_s || !std::isfinite(*r.source_stamp_s) || *r.source_stamp_s > now ||
        r.source_session.empty() || r.continuity_context_id.empty()) return false;
    for (const auto& reason : r.reasons) if (!permitted.count(reason)) return false;
    for (const auto& sample : r.history)
      if (!std::isfinite(sample.rssi_dbm) || !sample.own_xy.allFinite() ||
          sample.tx_source_type != c.rf_source_mode ||
          !std::isfinite(sample.source_stamp_s) || sample.source_stamp_s > now ||
          sample.source_stamp_s < sample.own_frame.origin_source_stamp_s ||
          (!fixed && (!sample.peer_xy.allFinite() || sample.source_stamp_s < sample.peer_frame.origin_source_stamp_s)) ||
          sample.source_session != r.source_session || sample.continuity_context_id != r.continuity_context_id ||
          sample.rx_id != r.rx_id || sample.tx_id != r.tx_id ||
          !sameFrame(sample.own_frame, c.own_frame) || (!fixed && !sameFrame(sample.peer_frame, c.peer_frame))) return false;
    return true;
  }
  static bool gridSafe(const DirectionResult& r) {
    // These are live numerical/locality failures, not statistical rejection.
    for (const auto& reason : r.reasons)
      if (reason == "grid_current_center_invalid_or_outside_local_radius" ||
          reason == "grid_coordinates_out_of_supported_range" ||
          reason == "grid_numerically_unusable_sum") return false;
    return true;
  }
  Json::Value cached_;
};

}  // namespace rssi
}  // namespace hexplore_rf_exploration
