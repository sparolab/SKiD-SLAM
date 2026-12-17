#include "hexplore_rf_exploration/rssi_gradient.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace hexplore_rf_exploration {
namespace rssi {
namespace {
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kEpsilon = 1.e-9;

bool finite(double x) { return std::isfinite(x); }
bool positive(double x) { return finite(x) && x > 0.; }
Json::Value number(double x) { return finite(x) ? Json::Value(x) : Json::Value(); }
Json::Value xy(const Eigen::Vector2d& p) {
  Json::Value out(Json::arrayValue);
  out.append(number(p.x())); out.append(number(p.y())); return out;
}
Json::Value doubles(const std::vector<double>& values) {
  Json::Value out(Json::arrayValue);
  for (double value : values) out.append(number(value));
  return out;
}
Json::Value strings(const std::vector<std::string>& values) {
  Json::Value out(Json::arrayValue);
  for (const auto& value : values) out.append(value);
  return out;
}
Json::Value frameValue(const FrameIdentity& frame) {
  Json::Value out(Json::objectValue);
  out["frame_id"] = frame.frame_id;
  out["origin_epoch"] = Json::UInt64(frame.origin_epoch);
  out["origin_source_stamp_s"] = number(frame.origin_source_stamp_s);
  return out;
}
bool sameFrame(const FrameIdentity& a, const FrameIdentity& b) {
  return a.frame_id == b.frame_id && a.origin_epoch == b.origin_epoch &&
         a.origin_source_stamp_s == b.origin_source_stamp_s;
}
bool validFrame(const FrameIdentity& frame, double source) {
  return !frame.frame_id.empty() && finite(frame.origin_source_stamp_s) &&
         frame.origin_source_stamp_s >= 0. && frame.origin_source_stamp_s <= source + kEpsilon;
}
std::string frameKey(const FrameIdentity& f) {
  Json::StreamWriterBuilder builder; builder["indentation"] = "";
  return Json::writeString(builder, frameValue(f));
}
void validateConfig(const GradientConfig& c) {
  if ((c.rf_source_mode != "moving_peer" && c.rf_source_mode != "fixed_anchor") ||
      (c.rf_source_mode == "fixed_anchor" && (c.rf_source_id.empty() || c.allow_moving_peer_cue)))
    throw std::invalid_argument("invalid RF source contract or fixed anchor with moving-peer cue");
  const double positives[] = {c.peer_position_tolerance_m, c.peer_yaw_tolerance_rad,
      c.minimum_location_step_m, c.minimum_position_std_m, c.minimum_effective_locations,
      c.noise_floor_db, c.correlation_length_m, c.history_window_s, c.local_radius_m,
      c.maximum_source_age_s, c.maximum_pose_skew_s};
  for (double x : positives) if (!positive(x)) throw std::invalid_argument("gradient configuration requires finite positive values");
  if (!finite(c.correlation_fraction) || c.correlation_fraction < 0. || c.correlation_fraction >= 1. ||
      !(c.confidence_level > 0. && c.confidence_level < 1.) ||
      !(c.lack_of_fit_alpha > 0. && c.lack_of_fit_alpha < 1.) ||
      !(c.minimum_excitation_eigenratio > 0. && c.minimum_excitation_eigenratio <= 1.) ||
      !(c.minimum_directional_resultant > 0. && c.minimum_directional_resultant <= 1.) ||
      c.minimum_distinct_locations < 4 || c.minimum_residual_dof < 1 || c.angle_bin_count < 4) {
    throw std::invalid_argument("invalid gradient probability/count configuration");
  }
}
DirectionResult emptyResult(const GradientConfig& c) {
  DirectionResult r;
  r.config = c;
  r.tx_source_type = c.rf_source_mode;
  if (c.rf_source_mode == "fixed_anchor") {
    r.tx_id = c.rf_source_id;
    r.direction_kind = "fixed_anchor_local_received_power_increase_not_anchor_bearing";
  }
  if (c.allow_moving_peer_cue)
    r.direction_kind = "mixed_motion_received_power_trend_not_peer_bearing";
  for (int i = 0; i < c.angle_bin_count; ++i) {
    r.angle_centers_rad.push_back(-kPi + (i + .5) * 2. * kPi / c.angle_bin_count);
    r.angle_probability.push_back(1. / c.angle_bin_count);
  }
  auto& d = r.diagnostics;
  for (const char* key : {"input_count", "valid_count", "malformed_count", "duplicate_rf_count",
                         "used_count", "distinct_location_count", "design_rank", "residual_dof"}) d[key] = 0;
  for (const char* key : {"effective_spatial_locations", "excitation_eigenratio"}) d[key] = 0.;
  for (const char* key : {"position_eigenvalues_m2", "position_std_m", "residual_variance_db2",
      "regression_variance_db2", "whitened_residual_sum_squares", "lack_of_fit_threshold",
      "gradient_wald_statistic", "gradient_significance_threshold", "fitted_directional_resultant",
      "peer_spatial_excursion_bound_m", "peer_yaw_excursion_rad", "recent_trend_xy",
      "recent_trend_angle_rad"}) d[key] = Json::Value();
  d["recent_trend_pair_count"] = 0;
  d["recent_trend_semantics"] = "projected_motion_trend_not_2D_peer_bearing";
  d["recent_trend_used_for_guidance"] = false;
  d["recent_trend_alpha"] = .85;
  d["recent_trend_maximum_pairs"] = 32;
  d["recent_trend_epsilon_m"] = 1.e-6;
  auto& a = d["model_assumptions"];
  a["method"] = "GLS_intercept_plus_own_displacement";
  a["absolute_RSSI_offset_invariant"] = true;
  a["absolute_power_threshold_used"] = false;
  a["absolute_range_or_pathloss_used"] = false;
  a["ground_truth_used"] = false;
  a["noise_floor_db"] = c.noise_floor_db;
  a["noise_floor_calibrated"] = false;
  a["spatial_correlation_length_m"] = c.correlation_length_m;
  a["spatial_correlation_fraction"] = c.correlation_fraction;
  a["covariance_kernel"] = "(1-c) I + c exp(-own_distance / length)";
  a["covariance_parameters_fixed_not_GT_tuned"] = true;
  a["variance_scale"] = "max(noise_floor_squared, whitened_residual_variance)";
  a["gradient_test"] = "finite_residual_dof_joint_F_ellipse";
  a["angular_probability"] = "conditional_Gaussian_gradient_fixed_quadrature_not_calibrated_coverage";
  a["diagnostic_angle_probability"] = "exploratory_conditional_model_only_never_a_decision";
  a["lack_of_fit_test"] = "Laurent_Massart_chi_squared_upper_bound_at_noise_floor";
  a["stationarity_between_RF_samples_requires_caller_odometry_check"] = !c.allow_moving_peer_cue;
  a["peer_coordinates_used_only_for_stationarity"] = true;
  a["reverse_link_synthesized"] = false;
  a["moving_peer_cue_enabled"] = c.allow_moving_peer_cue;
  a["moving_peer_causal_effect_separated"] = false;
  a["mixed_motion_covariance_coverage_calibrated"] = false;
  if (c.allow_moving_peer_cue) {
    a["motion_handling"] = "both_pose_stream_continuity_and_peer_motion_monitored_static_attribution_not_assumed";
    a["diagnostic_angle_probability"] = "conditional_model_diagnostic_may_feed_explicit_bounded_mixed_motion_cue_not_IDENTIFIABLE";
    a["peer_coordinates_used_only_for_stationarity"] = false;
    a["peer_coordinates_use"] = "own_frame_motion_magnitudes_only_no_interframe_vector_subtraction";
  }
  if (c.rf_source_mode == "fixed_anchor") {
    a["stationarity_between_RF_samples_requires_caller_odometry_check"] = false;
    a["peer_coordinates_used_only_for_stationarity"] = false;
    a["peer_coordinates_use"] = "none_fixed_source_has_no_transmitter_pose";
    a["motion_handling"] = "validated_fixed_source_identity_and_receiver_pose_continuity_only";
    a["fixed_source_coordinates_used"] = false;
  }
  auto& cue = d["moving_peer_cue"];
  cue["enabled"] = c.allow_moving_peer_cue;
  cue["usable"] = false; cue["weight"] = 0.; cue["weight_cap"] = .35;
  cue["angle_rad"] = Json::Value(); cue["angle_probability"] = doubles(r.angle_probability);
  cue["calibrated_probability_or_peer_bearing"] = false;
  cue["statistical_status_promoted"] = false;
  cue["independent_additional_evidence"] = false;
  cue["weight_semantics"] = "uncalibrated_cue_attenuation_not_probability_of_correct_direction";
  cue["weight_formula"] = "0.35*concentration*min(1,Wald/threshold)*mean_age_decay*source_age_decay*peer_motion_attenuation*time_position_attenuation*recent_direction_agreement";
  cue["recent_window_s"] = 15.;
  return r;
}
bool validSample(const GradientSample& s, const GradientConfig& c, std::optional<double> now) {
  const bool fixed = c.rf_source_mode == "fixed_anchor";
  if (s.rf_id.empty() || s.tx_id.empty() || s.rx_id.empty() || s.tx_id == s.rx_id ||
      s.tx_source_type != c.rf_source_mode || (fixed && s.tx_id != c.rf_source_id) ||
      s.source_session.empty() || (fixed ? s.continuity_context_id.empty() : s.stationary_segment_id.empty()) ||
      !finite(s.source_stamp_s) || !finite(s.receipt_stamp_s) || !finite(s.rssi_dbm) ||
      s.source_stamp_s < 0. || s.receipt_stamp_s < s.source_stamp_s - kEpsilon ||
      (now && s.receipt_stamp_s > *now + kEpsilon) || !s.own_xy.allFinite() ||
      !validFrame(s.own_frame, s.source_stamp_s) ||
      (!fixed && (!s.peer_xy.allFinite() || !finite(s.peer_yaw_rad) ||
                  !validFrame(s.peer_frame, s.source_stamp_s))) ||
      (fixed && (!s.peer_frame.frame_id.empty() || s.peer_source_stamp_s || !s.stationary_segment_id.empty()))) return false;
  for (const auto& stamp : {s.own_source_stamp_s, fixed ? std::optional<double>{} : s.peer_source_stamp_s}) {
    if (stamp && (!finite(*stamp) || *stamp < 0. || *stamp > s.source_stamp_s + kEpsilon ||
                  s.source_stamp_s - *stamp > c.maximum_pose_skew_s + kEpsilon)) return false;
  }
  return true;
}
bool sameContext(const GradientSample& a, const GradientSample& b, bool moving = false) {
  const bool fixed = a.tx_source_type == "fixed_anchor";
  const bool has_continuity = !a.continuity_context_id.empty() || !b.continuity_context_id.empty();
  const bool segment_matches = (moving || fixed) && has_continuity
      ? !a.continuity_context_id.empty() && a.continuity_context_id == b.continuity_context_id
      : a.stationary_segment_id == b.stationary_segment_id;
  return a.tx_source_type == b.tx_source_type && a.tx_id == b.tx_id && a.rx_id == b.rx_id && a.source_session == b.source_session &&
         segment_matches &&
         sameFrame(a.own_frame, b.own_frame) && (fixed || sameFrame(a.peer_frame, b.peer_frame));
}
bool identicalSample(const GradientSample& a, const GradientSample& b) {
  return sameContext(a, b) && a.rf_id == b.rf_id && a.source_stamp_s == b.source_stamp_s &&
      a.continuity_context_id == b.continuity_context_id &&
      a.receipt_stamp_s == b.receipt_stamp_s && a.rssi_dbm == b.rssi_dbm &&
      a.own_xy == b.own_xy && (a.tx_source_type == "fixed_anchor" ||
      (a.peer_xy == b.peer_xy && a.peer_yaw_rad == b.peer_yaw_rad)) &&
      a.own_source_stamp_s == b.own_source_stamp_s && a.peer_source_stamp_s == b.peer_source_stamp_s;
}
void disable(DirectionResult& r, const std::string& status, const std::string& reason) {
  r.status = status;
  if (std::find(r.reasons.begin(), r.reasons.end(), reason) == r.reasons.end()) r.reasons.push_back(reason);
  r.best_angle_rad.reset(); r.directional_resultant = 0.;
  std::fill(r.angle_probability.begin(), r.angle_probability.end(), 1. / r.angle_probability.size());
  r.cue_weight = 0.;
  auto& cue = r.diagnostics["moving_peer_cue"];
  cue["weight"] = 0.; cue["usable"] = false; cue["angle_rad"] = Json::Value();
  cue["angle_probability"] = doubles(r.angle_probability); cue["blocked_by"] = reason;
}
} // namespace

Json::Value gradientConfigValue(const GradientConfig& c) {
  Json::Value v(Json::objectValue);
#define STORE_CONFIG(name) v[#name] = c.name
  STORE_CONFIG(rf_source_mode); STORE_CONFIG(rf_source_id);
  STORE_CONFIG(allow_moving_peer_cue);
  STORE_CONFIG(peer_position_tolerance_m); STORE_CONFIG(peer_yaw_tolerance_rad);
  STORE_CONFIG(minimum_location_step_m); STORE_CONFIG(minimum_distinct_locations);
  STORE_CONFIG(minimum_position_std_m); STORE_CONFIG(minimum_excitation_eigenratio);
  STORE_CONFIG(minimum_residual_dof); STORE_CONFIG(minimum_effective_locations);
  STORE_CONFIG(noise_floor_db); STORE_CONFIG(correlation_fraction); STORE_CONFIG(correlation_length_m);
  STORE_CONFIG(history_window_s); STORE_CONFIG(local_radius_m); STORE_CONFIG(enforce_source_age_limit);
  STORE_CONFIG(maximum_source_age_s);
  STORE_CONFIG(maximum_pose_skew_s); STORE_CONFIG(confidence_level); STORE_CONFIG(lack_of_fit_alpha);
  STORE_CONFIG(minimum_directional_resultant); STORE_CONFIG(angle_bin_count);
#undef STORE_CONFIG
  return v;
}

namespace {
void movingMotionDiagnostics(DirectionResult& r, double now) {
  if (!r.config.allow_moving_peer_cue || r.history.empty()) return;
  auto& cue = r.diagnostics["moving_peer_cue"];
  const int n = static_cast<int>(r.history.size());
  Eigen::MatrixXd positions(n, 2);
  Eigen::VectorXd times(n), powers(n);
  double own_path = 0., peer_path = 0., mean_age = 0.;
  Eigen::Vector2d peer_min = r.history.front().peer_xy, peer_max = peer_min;
  double yaw = r.history.front().peer_yaw_rad, min_yaw = yaw, max_yaw = yaw;
  for (int i = 0; i < n; ++i) {
    const auto& s = r.history[i]; positions.row(i) = s.own_xy.transpose();
    times(i) = s.source_stamp_s - r.history.back().source_stamp_s;
    powers(i) = s.rssi_dbm - r.history.back().rssi_dbm;
    mean_age += now - s.source_stamp_s;
    peer_min = peer_min.cwiseMin(s.peer_xy); peer_max = peer_max.cwiseMax(s.peer_xy);
    if (i) {
      own_path += (s.own_xy - r.history[i - 1].own_xy).norm();
      peer_path += (s.peer_xy - r.history[i - 1].peer_xy).norm();
      yaw += std::remainder(s.peer_yaw_rad - r.history[i - 1].peer_yaw_rad, 2. * kPi);
      min_yaw = std::min(min_yaw, yaw); max_yaw = std::max(max_yaw, yaw);
    }
  }
  mean_age /= n;
  const Eigen::MatrixXd centered = positions.rowwise() - positions.colwise().mean();
  const Eigen::VectorXd centered_time = times.array() - times.mean();
  const Eigen::VectorXd centered_power = powers.array() - powers.mean();
  Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> geometry(centered);
  const double time_ss = centered_time.squaredNorm();
  double time_r2 = 0.;
  Eigen::MatrixXd residual_positions = centered;
  if (time_ss > 1.e-12) {
    time_r2 = std::clamp(1. - (centered_time - centered * geometry.solve(centered_time)).squaredNorm() / time_ss, 0., 1.);
    residual_positions -= centered_time * (centered_time.transpose() * centered / time_ss);
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> temporal_scatter(residual_positions.transpose() * residual_positions / n);
  cue["own_RF_sample_path_m"] = number(own_path);
  cue["peer_RF_sample_path_m"] = number(peer_path);
  cue["motion_path_semantics"] = "retained_RF_pose_chords_not_full_odometry_travel";
  cue["peer_local_excursion_m"] = number((peer_max - peer_min).norm());
  cue["peer_local_yaw_excursion_rad"] = number(max_yaw - min_yaw);
  cue["peer_motion_present_at_RF_samples"] = (peer_max - peer_min).norm() > r.config.peer_position_tolerance_m || max_yaw - min_yaw > r.config.peer_yaw_tolerance_rad;
  cue["own_position_predicts_time_r_squared"] = number(time_r2);
  cue["time_residual_position_eigenvalues_m2"] = temporal_scatter.info() == Eigen::Success
      ? xy(temporal_scatter.eigenvalues().cwiseMax(0.)) : Json::Value();
  cue["time_residual_position_rank"] = static_cast<int>(Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(residual_positions).rank());
  cue["RSSI_time_slope_db_per_s"] = time_ss > 1.e-12 ? number(centered_time.dot(centered_power) / time_ss) : Json::Value();
  cue["mean_retained_source_age_s"] = number(mean_age);
  cue["latest_source_age_s"] = number(now - r.history.back().source_stamp_s);
  cue["mean_age_attenuation"] = std::exp(-mean_age / r.config.history_window_s);
  cue["source_age_attenuation"] = std::exp(-(now - r.history.back().source_stamp_s) / r.config.maximum_source_age_s);
  cue["peer_motion_attenuation"] = 1. / (1. + peer_path / std::max(own_path, r.config.minimum_location_step_m));
  cue["time_position_attenuation"] = 1. - time_r2;
  cue["time_position_is_new_identifiability_gate"] = false;
  cue["recent_direction_agreement"] = .25;
  cue["recent_direction_state"] = "not_evaluated_or_insufficient_support";
}

bool cueSupportUsable(const DirectionResult& r) {
  if (r.status != "IDENTIFIABLE" && r.status != "INSUFFICIENT") return false;
  // Statistical decisions remain unchanged. Only these explicitly named weak
  // signal failures may yield a small exploratory cue; geometry, fit failure,
  // identity, freshness and unknown/new failure reasons cannot.
  static const std::set<std::string> soft = {
      "gradient_not_significant_at_configured_confidence", "direction_not_concentrated",
      "grid_sum_not_significant_at_configured_confidence", "grid_direction_not_concentrated"};
  for (const auto& reason : r.reasons) if (!soft.count(reason)) return false;
  return r.diagnostics["design_rank"].asInt() == 3 && r.gradient_covariance &&
         r.gradient_covariance->allFinite() && r.diagnostic_angle_rad &&
         r.diagnostic_angle_probability.size() == r.angle_probability.size();
}

DirectionResult inferDirectionImpl(const std::vector<GradientSample>& samples, std::optional<double> now,
                                   const GradientConfig& c, bool compute_cue) {
  validateConfig(c);
  auto r = emptyResult(c);
  auto& d = r.diagnostics;
  auto& reasons = r.reasons;
  if (now && (!finite(*now) || *now < 0.)) {
    reasons.push_back("invalid_now_timestamp"); return r;
  }
  d["input_count"] = Json::UInt64(samples.size());
  std::vector<GradientSample> valid;
  using Identity = std::tuple<std::string, std::string, std::string, std::string>;
  std::map<Identity, GradientSample> seen;
  int malformed = 0, duplicates = 0;
  for (const auto& s : samples) {
    if (!validSample(s, c, now)) { ++malformed; continue; }
    const Identity key{s.source_session, s.tx_id, s.rx_id, s.rf_id};
    const auto old = seen.find(key);
    if (old != seen.end()) {
      if (identicalSample(s, old->second)) ++duplicates;
      else ++malformed;
      continue;
    }
    seen.emplace(key, s); valid.push_back(s);
  }
  d["valid_count"] = Json::UInt64(valid.size());
  d["malformed_count"] = malformed; d["duplicate_rf_count"] = duplicates;
  if (malformed) reasons.push_back("malformed_or_noncausal_samples");
  if (valid.empty()) { reasons.push_back("no_valid_samples"); return r; }
  std::stable_sort(valid.begin(), valid.end(), [](const auto& a, const auto& b) {
    return std::tie(a.source_stamp_s, a.receipt_stamp_s) < std::tie(b.source_stamp_s, b.receipt_stamp_s);
  });
  const auto& latest = valid.back();
  if (!now) {
    double latest_receipt = 0.;
    for (const auto& s : valid) latest_receipt = std::max(latest_receipt, s.receipt_stamp_s);
    now = latest_receipt;
  }
  r.source_stamp_s = latest.source_stamp_s; r.receipt_stamp_s = latest.receipt_stamp_s;
  r.tx_id = latest.tx_id; r.rx_id = latest.rx_id; r.source_session = latest.source_session;
  r.tx_source_type = latest.tx_source_type;
  r.stationary_segment_id = latest.stationary_segment_id;
  r.continuity_context_id = latest.continuity_context_id;
  std::size_t first = valid.size() - 1;
  while (first > 0 && sameContext(valid[first - 1], latest, c.allow_moving_peer_cue)) --first;
  d["segment_sample_count"] = Json::UInt64(valid.size() - first);
  d["excluded_previous_segment_count"] = Json::UInt64(first);
  const bool fixed = c.rf_source_mode == "fixed_anchor";
  d["peer_motion_guard_applied"] = !fixed;
  if (!fixed) {
  Eigen::Vector2d peer_min = valid[first].peer_xy, peer_max = peer_min;
  double previous_yaw = valid[first].peer_yaw_rad, unwrap_yaw = previous_yaw;
  double yaw_min = unwrap_yaw, yaw_max = unwrap_yaw;
  for (std::size_t i = first; i < valid.size(); ++i) {
    peer_min = peer_min.cwiseMin(valid[i].peer_xy); peer_max = peer_max.cwiseMax(valid[i].peer_xy);
    if (i != first) unwrap_yaw += std::remainder(valid[i].peer_yaw_rad - previous_yaw, 2. * kPi);
    previous_yaw = valid[i].peer_yaw_rad;
    yaw_min = std::min(yaw_min, unwrap_yaw); yaw_max = std::max(yaw_max, unwrap_yaw);
  }
  const double peer_excursion = (peer_max - peer_min).norm(), yaw_excursion = yaw_max - yaw_min;
  d["peer_spatial_excursion_bound_m"] = number(peer_excursion);
  d["peer_yaw_excursion_rad"] = number(yaw_excursion);
  if (!c.allow_moving_peer_cue && peer_excursion > c.peer_position_tolerance_m + kEpsilon)
    reasons.push_back("peer_position_excursion_exceeds_tolerance");
  if (!c.allow_moving_peer_cue && yaw_excursion > c.peer_yaw_tolerance_rad + kEpsilon)
    reasons.push_back("peer_yaw_excursion_exceeds_tolerance");
  if (!c.allow_moving_peer_cue && (peer_excursion > c.peer_position_tolerance_m + kEpsilon || yaw_excursion > c.peer_yaw_tolerance_rad + kEpsilon)) {
    r.status = "PEER_MOVING"; return r;
  }
  }
  d["source_age_s"] = *now - latest.source_stamp_s;
  d["source_age_limit_enforced"] = c.enforce_source_age_limit;
  // Age is still reported, not refreshed or counted as new RF evidence. Raw
  // mode may reuse the unchanged last-RF-anchored 30s/4m history, subject to the
  // separate current-pose, origin, continuity and spatial-locality checks.
  if (c.enforce_source_age_limit && *now - latest.source_stamp_s > c.maximum_source_age_s + kEpsilon) {
    r.status = "STALE"; reasons.push_back("RF_source_stale"); return r;
  }
  std::size_t local_count = 0;
  for (std::size_t cursor = valid.size(); cursor > first; --cursor) {
    const auto& sample = valid[cursor - 1];
    if (latest.source_stamp_s - sample.source_stamp_s > c.history_window_s + kEpsilon ||
        (sample.own_xy - latest.own_xy).norm() > c.local_radius_m + kEpsilon) continue;
    ++local_count;
    bool distinct = true;
    for (const auto& kept : r.history) {
      if ((kept.own_xy - sample.own_xy).norm() < c.minimum_location_step_m - kEpsilon) { distinct = false; break; }
    }
    if (distinct) r.history.push_back(sample);
  }
  std::reverse(r.history.begin(), r.history.end());
  const int n = static_cast<int>(r.history.size());
  d["local_window_sample_count"] = Json::UInt64(local_count);
  d["used_count"] = n; d["distinct_location_count"] = n;
  d["spatially_thinned_count"] = Json::UInt64(local_count - r.history.size());
  movingMotionDiagnostics(r, *now);
  Eigen::MatrixXd positions(n, 2), design(n, 3), corr(n, n);
  Eigen::VectorXd powers(n);
  const auto& reference = r.history.back();
  // Seek, Don't Avoid Eqs. 6--8, as a NON-decision diagnostic only:
  // rho=delta_r/(|delta_p|+epsilon), h=rho*delta_p/(|delta_p|+epsilon).
  // Actual, same-segment, spatially thinned pairs; no radiation units/weights,
  // no unobserved samples, no 2-D bearing claim from a straight-line trend.
  Eigen::Vector2d trend = Eigen::Vector2d::Zero();
  double trend_weight = 0.;
  int trend_pairs = 0;
  for (int i = n - 1; i > 0 && trend_pairs < 32; --i) {
    const Eigen::Vector2d delta = r.history[i].own_xy - r.history[i - 1].own_xy;
    const double distance = delta.norm();
    if (distance < c.minimum_location_step_m - kEpsilon) continue;
    const double power_change = r.history[i].rssi_dbm - r.history[i - 1].rssi_dbm;
    const double weight = std::pow(.85, trend_pairs);
    const double denominator = distance + 1.e-6;
    trend += weight * power_change * delta / (denominator * denominator);
    trend_weight += weight; ++trend_pairs;
  }
  d["recent_trend_pair_count"] = trend_pairs;
  d["recent_trend_weight_sum"] = trend_weight;
  if (trend_pairs && trend.allFinite() && finite(trend_weight)) {
    trend /= trend_weight; d["recent_trend_xy"] = xy(trend);
    if (trend.norm() > 1.e-12) d["recent_trend_angle_rad"] = std::atan2(trend.y(), trend.x());
  }
  for (int i = 0; i < n; ++i) {
    const auto& s = r.history[i]; r.used_rf_ids.push_back(s.rf_id);
    positions.row(i) = s.own_xy.transpose();
    design(i, 0) = 1.; design.block<1, 2>(i, 1) = (s.own_xy - reference.own_xy).transpose();
    powers(i) = s.rssi_dbm - reference.rssi_dbm;
    for (int j = 0; j < n; ++j) {
      corr(i, j) = c.correlation_fraction * std::exp(-(s.own_xy - r.history[j].own_xy).norm() / c.correlation_length_m);
      if (i == j) corr(i, j) += 1. - c.correlation_fraction;
    }
  }
  if (!positions.allFinite() || !design.allFinite() || !powers.allFinite() || !corr.allFinite()) {
    reasons.push_back("numerically_unusable_gradient_fit"); return r;
  }
  const Eigen::MatrixXd centered = positions.rowwise() - positions.colwise().mean();
  const Eigen::Matrix2d scatter = centered.transpose() * centered / n;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> spatial(scatter);
  if (spatial.info() != Eigen::Success || !spatial.eigenvalues().allFinite()) {
    reasons.push_back("numerically_unusable_gradient_fit"); return r;
  }
  const Eigen::Vector2d eig = spatial.eigenvalues().cwiseMax(0.);
  const double ratio = eig.y() > 0. ? eig.x() / eig.y() : 0.;
  d["position_eigenvalues_m2"] = xy(eig); d["position_std_m"] = xy(eig.cwiseSqrt());
  d["excitation_eigenratio"] = ratio;
  if (n < c.minimum_distinct_locations) reasons.push_back("too_few_distinct_locations");
  if (std::sqrt(eig.x()) < c.minimum_position_std_m) reasons.push_back("insufficient_two_dimensional_position_spread");
  if (ratio < c.minimum_excitation_eigenratio) reasons.push_back("insufficient_excitation_eigenratio");
  const double effective = double(n) * n / corr.squaredNorm();
  d["effective_spatial_locations"] = effective;
  if (effective < c.minimum_effective_locations) reasons.push_back("insufficient_effective_spatial_evidence");
  Eigen::LLT<Eigen::MatrixXd> chol(corr);
  if (chol.info() != Eigen::Success) { reasons.push_back("numerically_unusable_gradient_fit"); return r; }
  const Eigen::MatrixXd white_design = chol.matrixL().solve(design);
  const Eigen::VectorXd white_power = chol.matrixL().solve(powers);
  Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> decomposition(white_design);
  decomposition.setThreshold(std::numeric_limits<double>::epsilon() * std::max(n, 3));
  const int rank = static_cast<int>(decomposition.rank());
  const Eigen::Vector3d beta = decomposition.solve(white_power);
  const Eigen::Vector2d gradient = beta.tail<2>();
  const Eigen::VectorXd residual = white_power - white_design * beta;
  const double rss = residual.squaredNorm();
  const int dof = n - rank;
  const double residual_variance = dof > 0 ? rss / dof : 0.;
  const double variance = std::max(c.noise_floor_db * c.noise_floor_db, residual_variance);
  if (!gradient.allFinite() || !finite(rss) || !finite(variance)) {
    reasons.push_back("numerically_unusable_gradient_fit"); return r;
  }
  d["design_rank"] = rank; d["residual_dof"] = dof;
  d["whitened_residual_sum_squares"] = rss;
  d["residual_variance_db2"] = dof > 0 ? Json::Value(residual_variance) : Json::Value();
  d["regression_variance_db2"] = variance;
  r.gradient_xy = gradient;
  if (gradient.norm() > 1.e-12) r.diagnostic_angle_rad = std::atan2(gradient.y(), gradient.x());
  if (dof < c.minimum_residual_dof) reasons.push_back("insufficient_residual_degrees_of_freedom");
  if (dof > 0) {
    const double logarithm = std::log(1. / c.lack_of_fit_alpha);
    const double threshold = dof + 2. * std::sqrt(dof * logarithm) + 2. * logarithm;
    d["lack_of_fit_threshold"] = threshold;
    if (rss / (c.noise_floor_db * c.noise_floor_db) > threshold)
      reasons.push_back("local_linear_fit_inconsistent_with_assumed_noise");
  }
  if (rank != 3) { reasons.push_back("rank_deficient_position_design"); return r; }
  const Eigen::Matrix3d information = white_design.transpose() * white_design;
  const Eigen::Matrix3d full_covariance = variance * information.ldlt().solve(Eigen::Matrix3d::Identity());
  Eigen::Matrix2d covariance = full_covariance.bottomRightCorner<2, 2>();
  covariance = ((covariance + covariance.transpose()) / 2.).eval();
  Eigen::LLT<Eigen::Matrix2d> cov_chol(covariance);
  if (!covariance.allFinite() || cov_chol.info() != Eigen::Success) {
    reasons.push_back("numerically_unusable_gradient_fit"); return r;
  }
  r.gradient_covariance = covariance;
  std::vector<double> probability(c.angle_bin_count, 0.);
  double cos_sum = 0., sin_sum = 0.;
  constexpr int radial_count = 64, azimuth_count = 128, draw_count = radial_count * azimuth_count;
  for (int radial = 0; radial < radial_count; ++radial) {
    const double radius = std::sqrt(-2. * std::log1p(-(radial + .5) / radial_count));
    for (int azimuth = 0; azimuth < azimuth_count; ++azimuth) {
      const double phi = 2. * kPi * (azimuth + .5) / azimuth_count;
      const Eigen::Vector2d z(radius * std::cos(phi), radius * std::sin(phi));
      const Eigen::Vector2d draw = gradient + cov_chol.matrixL() * z;
      const double angle = std::atan2(draw.y(), draw.x());
      int index = int(std::floor((angle + kPi) * c.angle_bin_count / (2. * kPi))) % c.angle_bin_count;
      if (index < 0) index += c.angle_bin_count;
      probability[index] += 1. / draw_count;
      cos_sum += std::cos(angle); sin_sum += std::sin(angle);
    }
  }
  const double concentration = std::hypot(cos_sum, sin_sum) / draw_count;
  const double wald = gradient.dot(cov_chol.solve(gradient));
  r.diagnostic_angle_probability = probability;
  d["fitted_directional_resultant"] = concentration; d["gradient_wald_statistic"] = wald;
  if (dof > 0) {
    const double threshold = dof * std::expm1(-2. * std::log1p(-c.confidence_level) / dof);
    d["gradient_significance_threshold"] = threshold;
    if (wald <= threshold) reasons.push_back("gradient_not_significant_at_configured_confidence");
  }
  if (concentration < c.minimum_directional_resultant) reasons.push_back("direction_not_concentrated");
  if (reasons.empty()) {
    r.status = "IDENTIFIABLE"; r.angle_probability = probability;
    r.directional_resultant = concentration; r.best_angle_rad = r.diagnostic_angle_rad;
  }
  if (c.allow_moving_peer_cue && compute_cue) {
    std::vector<GradientSample> recent;
    for (const auto& sample : r.history)
      if (latest.source_stamp_s - sample.source_stamp_s <= 15. + kEpsilon) recent.push_back(sample);
    const auto comparison = inferDirectionImpl(recent, now, c, false);
    auto& cue = d["moving_peer_cue"];
    cue["recent_used_rf_ids"] = strings(comparison.used_rf_ids);
    cue["recent_status"] = comparison.status;
    cue["recent_reasons"] = strings(comparison.reasons);
    cue["recent_gls_angle_rad"] = comparison.diagnostic_angle_rad ? number(*comparison.diagnostic_angle_rad) : Json::Value();
    if (cueSupportUsable(comparison) && r.diagnostic_angle_rad) {
      const double difference = std::abs(std::remainder(*r.diagnostic_angle_rad - *comparison.diagnostic_angle_rad, 2. * kPi));
      cue["recent_direction_difference_rad"] = difference;
      cue["recent_direction_agreement"] = std::max(0., std::cos(difference));
      cue["recent_direction_state"] = "same_estimator_recent_subset_not_independent_evidence";
    }
    updateMovingPeerCue(r);
  }
  return r;
}
} // namespace

DirectionResult inferDirection(const std::vector<GradientSample>& samples, std::optional<double> now,
                               const GradientConfig& config) {
  return inferDirectionImpl(samples, now, config, true);
}

void updateMovingPeerCue(DirectionResult& r) {
  auto& cue = r.diagnostics["moving_peer_cue"];
  r.cue_weight = 0.; cue["weight"] = 0.; cue["usable"] = false;
  cue["angle_rad"] = Json::Value();
  cue["angle_probability"] = doubles(std::vector<double>(r.angle_probability.size(), 1. / r.angle_probability.size()));
  if (!r.config.allow_moving_peer_cue || !cueSupportUsable(r)) {
    cue["blocked_by"] = r.config.allow_moving_peer_cue ? "geometry_fit_identity_freshness_or_other_hard_guard" : "mode_disabled";
    return;
  }
  const bool grid = r.schema == "commerge.rssi_grid_direction.cpp.v1";
  const auto& d = r.diagnostics;
  const char* concentration_key = grid ? "grid_fitted_directional_resultant" : "fitted_directional_resultant";
  const char* wald_key = grid ? "grid_gradient_wald_statistic" : "gradient_wald_statistic";
  const char* threshold_key = grid ? "grid_gradient_significance_threshold" : "gradient_significance_threshold";
  if (!d[concentration_key].isNumeric() || !d[wald_key].isNumeric() ||
      !d[threshold_key].isNumeric() || !(d[threshold_key].asDouble() > 0.)) return;
  double weight = .35 * std::clamp(d[concentration_key].asDouble(), 0., 1.) *
      std::clamp(d[wald_key].asDouble() / d[threshold_key].asDouble(), 0., 1.);
  if (grid && cue["recent_gls_angle_rad"].isNumeric() &&
      cue["recent_direction_state"].asString() == "same_estimator_recent_subset_not_independent_evidence") {
    const double difference = std::abs(std::remainder(*r.diagnostic_angle_rad - cue["recent_gls_angle_rad"].asDouble(), 2. * kPi));
    cue["recent_direction_difference_rad"] = difference;
    cue["recent_direction_agreement"] = std::max(0., std::cos(difference));
    cue["recent_comparison"] = "current_Grid_vs_recent_GLS_no_kernel_change";
  }
  for (const char* factor : {"mean_age_attenuation", "source_age_attenuation", "peer_motion_attenuation",
                             "time_position_attenuation", "recent_direction_agreement"}) {
    if (!cue[factor].isNumeric() || !finite(cue[factor].asDouble())) return;
    weight *= std::clamp(cue[factor].asDouble(), 0., 1.);
  }
  r.cue_weight = std::clamp(weight, 0., .35);
  cue["weight"] = r.cue_weight; cue["usable"] = r.cue_weight > 0.;
  cue["blocked_by"] = r.cue_weight > 0. ? "" : "zero_confidence_attenuation";
  cue["diagnostic_distribution_used"] = !r.identifiable();
  cue["strict_statistical_status"] = r.status;
  if (r.cue_weight > 0.) {
    cue["angle_rad"] = *r.diagnostic_angle_rad;
    cue["angle_probability"] = doubles(r.diagnostic_angle_probability);
  }
}

Json::Value directionResultValue(const DirectionResult& r) {
  Json::Value out(Json::objectValue);
  out["schema"] = r.schema; out["status"] = r.status; out["reasons"] = strings(r.reasons);
  out["direction_kind"] = r.direction_kind;
  out["tx_id"] = r.tx_id; out["rx_id"] = r.rx_id; out["source_session"] = r.source_session;
  out["tx_source_type"] = r.tx_source_type;
  out["rf_source_mode"] = r.config.rf_source_mode;
  out["rf_source_id"] = r.tx_id;
  out["stationary_segment_id"] = r.stationary_segment_id;
  out["continuity_context_id"] = r.continuity_context_id;
  out["source_stamp_s"] = r.source_stamp_s ? number(*r.source_stamp_s) : Json::Value();
  out["receipt_stamp_s"] = r.receipt_stamp_s ? number(*r.receipt_stamp_s) : Json::Value();
  out["gradient_xy"] = r.gradient_xy ? xy(*r.gradient_xy) : Json::Value();
  out["gradient_covariance"] = Json::Value();
  if (r.gradient_covariance) {
    Json::Value covariance(Json::arrayValue);
    covariance.append(xy(r.gradient_covariance->row(0).transpose()));
    covariance.append(xy(r.gradient_covariance->row(1).transpose()));
    out["gradient_covariance"] = covariance;
  }
  out["best_angle_rad"] = r.best_angle_rad ? number(*r.best_angle_rad) : Json::Value();
  out["diagnostic_angle_rad"] = r.diagnostic_angle_rad ? number(*r.diagnostic_angle_rad) : Json::Value();
  out["angle_centers_rad"] = doubles(r.angle_centers_rad);
  out["angle_probability"] = doubles(r.angle_probability);
  out["diagnostic_angle_probability"] = r.diagnostic_angle_probability.empty() ? Json::Value() : doubles(r.diagnostic_angle_probability);
  out["directional_resultant"] = number(r.directional_resultant);
  out["cue_weight"] = number(r.cue_weight);
  out["diagnostics"] = r.diagnostics; out["config"] = gradientConfigValue(r.config);
  out["used_rf_ids"] = strings(r.used_rf_ids);
  out["history"] = Json::Value(Json::arrayValue); out["reference"] = Json::Value();
  if (!r.history.empty()) {
    const auto& ref = r.history.back();
    auto& reference = out["reference"];
    reference["rf_id"] = ref.rf_id; reference["source_stamp_s"] = number(ref.source_stamp_s);
    reference["own_xy"] = xy(ref.own_xy);
    reference["peer_xy"] = ref.tx_source_type == "fixed_anchor" ? Json::Value() : xy(ref.peer_xy);
    reference["own_frame"] = frameValue(ref.own_frame);
    reference["peer_frame"] = ref.tx_source_type == "fixed_anchor" ? Json::Value() : frameValue(ref.peer_frame);
    for (const auto& sample : r.history) {
      Json::Value value(Json::objectValue);
      value["rf_id"] = sample.rf_id; value["tx_id"] = sample.tx_id; value["rx_id"] = sample.rx_id;
      value["tx_source_type"] = sample.tx_source_type;
      value["source_session"] = sample.source_session;
      value["stationary_segment_id"] = sample.stationary_segment_id;
      value["continuity_context_id"] = sample.continuity_context_id;
      value["source_stamp_s"] = number(sample.source_stamp_s); value["receipt_stamp_s"] = number(sample.receipt_stamp_s);
      value["rssi_dbm"] = number(sample.rssi_dbm);
      const bool fixed = sample.tx_source_type == "fixed_anchor";
      value["own_xy"] = xy(sample.own_xy); value["peer_xy"] = fixed ? Json::Value() : xy(sample.peer_xy);
      value["peer_yaw_rad"] = fixed ? Json::Value() : number(sample.peer_yaw_rad);
      value["delta_rssi_db"] = number(sample.rssi_dbm - ref.rssi_dbm);
      value["delta_own_xy"] = xy(sample.own_xy - ref.own_xy);
      value["own_source_stamp_s"] = sample.own_source_stamp_s ? number(*sample.own_source_stamp_s) : Json::Value();
      value["peer_source_stamp_s"] = sample.peer_source_stamp_s ? number(*sample.peer_source_stamp_s) : Json::Value();
      value["own_frame"] = frameValue(sample.own_frame);
      value["peer_frame"] = fixed ? Json::Value() : frameValue(sample.peer_frame);
      out["history"].append(value);
    }
  }
  return out;
}

std::string directionResultJson(const DirectionResult& result) {
  Json::StreamWriterBuilder builder; builder["indentation"] = "";
  builder["precision"] = 17;
  return Json::writeString(builder, directionResultValue(result));
}

struct DirectedRssiHistory::Impl {
  struct TrackedPose { LocalPose pose; std::string segment; bool confirmed = false; std::string continuity; };
  struct Robot {
    std::deque<TrackedPose> poses;
    std::uint64_t segment_counter = 0;
    std::uint64_t continuity_counter = 0;
    std::set<std::string> retired_frames;
    Eigen::Vector2d minimum = Eigen::Vector2d::Zero(), maximum = Eigen::Vector2d::Zero();
    double unwrapped_yaw = 0., minimum_yaw = 0., maximum_yaw = 0., segment_start = 0.;
    std::string reset_reason = "initial_stationarity_unconfirmed";
    bool valid = false;
  };
  struct Link {
    std::deque<GradientSample> samples;
    std::string session, block_reason;
    std::set<std::string> retired_sessions;
  };
  GradientConfig config;
  HistoryConfig history_config;
  std::map<std::string, Robot> robots;
  std::map<std::pair<std::string, std::string>, Link> links; // (receiver, transmitter).
  Impl(GradientConfig c, HistoryConfig h) : config(c), history_config(h) {}
  std::string beginSegment(Robot& robot, const LocalPose& pose, const std::string& reason) {
    ++robot.segment_counter;
    robot.minimum = robot.maximum = pose.xy;
    robot.unwrapped_yaw = robot.minimum_yaw = robot.maximum_yaw = pose.yaw_rad;
    robot.segment_start = pose.source_stamp_s; robot.reset_reason = reason;
    return pose.robot_id + "/stationary_segment/" + std::to_string(robot.segment_counter);
  }
  static std::string jointContinuity(const TrackedPose& own, const TrackedPose& peer) {
    Json::Value value(Json::arrayValue); value.append(own.continuity); value.append(peer.continuity);
    Json::StreamWriterBuilder builder; builder["indentation"] = "";
    return Json::writeString(builder, value);
  }
  const TrackedPose* causalPose(const std::string& robot, double source, double receipt) const {
    const auto found = robots.find(robot);
    if (found == robots.end() || !found->second.valid) return nullptr;
    for (auto it = found->second.poses.rbegin(); it != found->second.poses.rend(); ++it) {
      if (it->pose.source_stamp_s <= source + kEpsilon && it->pose.receipt_stamp_s <= receipt + kEpsilon) {
        if (source - it->pose.source_stamp_s > config.maximum_pose_skew_s + kEpsilon) return nullptr;
        return &*it;
      }
    }
    return nullptr;
  }
};

DirectedRssiHistory::DirectedRssiHistory(GradientConfig config, HistoryConfig history_config)
    : impl_(new Impl(config, history_config)) {
  validateConfig(config);
  if (!positive(history_config.maximum_pose_gap_s) || !positive(history_config.stationary_confirmation_s) ||
      !positive(history_config.maximum_live_pose_age_s) || !positive(history_config.pose_history_s) ||
      history_config.maximum_pose_samples < 2 || history_config.maximum_rf_samples_per_link < 1)
    throw std::invalid_argument("invalid streaming history configuration");
}
DirectedRssiHistory::~DirectedRssiHistory() = default;
DirectedRssiHistory::DirectedRssiHistory(DirectedRssiHistory&&) noexcept = default;
DirectedRssiHistory& DirectedRssiHistory::operator=(DirectedRssiHistory&&) noexcept = default;

void DirectedRssiHistory::invalidateRobot(const std::string& robot_id, const std::string& reason) {
  auto& robot = impl_->robots[robot_id]; robot.valid = false; robot.poses.clear();
  robot.reset_reason = reason;
  for (auto& entry : impl_->links) {
    if (entry.first.first == robot_id || entry.first.second == robot_id) {
      entry.second.samples.clear(); entry.second.block_reason = reason;
    }
  }
}

bool DirectedRssiHistory::addPose(const LocalPose& p, std::string* reason) {
  auto reject = [&](const std::string& why) { if (reason) *reason = why; return false; };
  if (p.robot_id.empty() || !finite(p.source_stamp_s) || !finite(p.receipt_stamp_s) ||
      p.source_stamp_s < 0. || p.receipt_stamp_s < p.source_stamp_s - kEpsilon ||
      !p.xy.allFinite() || !finite(p.yaw_rad) || !validFrame(p.frame, p.source_stamp_s)) {
    if (!p.robot_id.empty()) invalidateRobot(p.robot_id, "invalid_local_pose");
    return reject("invalid_local_pose");
  }
  auto& robot = impl_->robots[p.robot_id];
  if (robot.retired_frames.count(frameKey(p.frame))) return reject("retired_origin_frame");
  if (!robot.poses.empty() && !sameFrame(robot.poses.back().pose.frame, p.frame)) {
    if (p.source_stamp_s < robot.poses.back().pose.source_stamp_s - kEpsilon) return reject("retrograde_origin_frame");
    robot.retired_frames.insert(frameKey(robot.poses.back().pose.frame));
    invalidateRobot(p.robot_id, "origin_frame_changed");
  }
  if (!robot.poses.empty()) {
    const auto& old = robot.poses.back().pose;
    if (p.source_stamp_s < old.source_stamp_s - kEpsilon) return reject("retrograde_pose_source");
    if (p.source_stamp_s == old.source_stamp_s) {
      if (p.xy == old.xy && p.yaw_rad == old.yaw_rad && sameFrame(p.frame, old.frame)) return reject("duplicate_pose");
      invalidateRobot(p.robot_id, "conflicting_pose_source"); return reject("conflicting_pose_source");
    }
  }
  std::string segment;
  bool continuity_break = robot.poses.empty();
  if (robot.poses.empty()) {
    segment = impl_->beginSegment(robot, p, "initial_stationarity_unconfirmed");
  } else {
    const auto& previous = robot.poses.back();
    const double unwrapped = robot.unwrapped_yaw + std::remainder(p.yaw_rad - previous.pose.yaw_rad, 2. * kPi);
    const Eigen::Vector2d minimum = robot.minimum.cwiseMin(p.xy), maximum = robot.maximum.cwiseMax(p.xy);
    const double minimum_yaw = std::min(robot.minimum_yaw, unwrapped), maximum_yaw = std::max(robot.maximum_yaw, unwrapped);
    if (p.source_stamp_s - previous.pose.source_stamp_s > impl_->history_config.maximum_pose_gap_s + kEpsilon) {
      continuity_break = true;
      segment = impl_->beginSegment(robot, p, "peer_pose_gap_unobserved");
    } else if ((maximum - minimum).norm() > impl_->config.peer_position_tolerance_m + kEpsilon ||
               maximum_yaw - minimum_yaw > impl_->config.peer_yaw_tolerance_rad + kEpsilon) {
      segment = impl_->beginSegment(robot, p, "peer_motion_detected_in_odometry");
    } else {
      segment = previous.segment; robot.minimum = minimum; robot.maximum = maximum;
      robot.unwrapped_yaw = unwrapped; robot.minimum_yaw = minimum_yaw; robot.maximum_yaw = maximum_yaw;
    }
  }
  const bool confirmed = p.source_stamp_s - robot.segment_start >= impl_->history_config.stationary_confirmation_s - kEpsilon;
  if (continuity_break) ++robot.continuity_counter;
  const std::string continuity = p.robot_id + "/pose_continuity/" + std::to_string(robot.continuity_counter);
  robot.poses.push_back({p, segment, confirmed, continuity}); robot.valid = true;
  while (robot.poses.size() > impl_->history_config.maximum_pose_samples ||
         (robot.poses.size() > 1 && p.source_stamp_s - robot.poses.front().pose.source_stamp_s > impl_->history_config.pose_history_s))
    robot.poses.pop_front();
  if (reason) *reason = confirmed ? "pose_accepted_stationary_segment_confirmed" : "pose_accepted_stationarity_unconfirmed";
  return true;
}

bool DirectedRssiHistory::addMeasurement(const DirectedMeasurement& m, std::string* reason) {
  auto reject = [&](const std::string& why) { if (reason) *reason = why; return false; };
  const bool fixed = impl_->config.rf_source_mode == "fixed_anchor";
  if (m.tx_source_type != impl_->config.rf_source_mode || (fixed && m.tx_id != impl_->config.rf_source_id)) {
    // A conflicting selected-source type invalidates retained guidance; an
    // unrelated link never enters this source-specific history at all.
    if (fixed && m.tx_id == impl_->config.rf_source_id) {
      auto& blocked = impl_->links[{m.rx_id, m.tx_id}];
      blocked.samples.clear(); blocked.block_reason = "RF_source_contract_mismatch";
    }
    return reject("RF_source_contract_mismatch");
  }
  if (m.rf_id.empty() || m.tx_id.empty() || m.rx_id.empty() || m.tx_id == m.rx_id || m.source_session.empty() ||
      !finite(m.source_stamp_s) || !finite(m.receipt_stamp_s) || !finite(m.rssi_dbm) ||
      m.source_stamp_s < 0. || m.receipt_stamp_s < m.source_stamp_s - kEpsilon) return reject("invalid_directed_RF_measurement");
  auto& link = impl_->links[{m.rx_id, m.tx_id}];
  if (link.retired_sessions.count(m.source_session)) return reject("retired_RF_source_session");
  if (!link.session.empty() && link.session != m.source_session) {
    link.retired_sessions.insert(link.session); link.samples.clear(); link.block_reason = "RF_source_session_changed";
  }
  link.session = m.source_session;
  for (const auto& old : link.samples) {
    if (old.rf_id == m.rf_id) {
      if (old.source_stamp_s == m.source_stamp_s && old.receipt_stamp_s == m.receipt_stamp_s && old.rssi_dbm == m.rssi_dbm)
        return reject("duplicate_directed_RF_measurement");
      link.samples.clear(); link.block_reason = "conflicting_RF_identity";
      return reject(link.block_reason);
    }
  }
  if (!link.samples.empty() && m.source_stamp_s <= link.samples.back().source_stamp_s)
    return reject("nonincreasing_RF_source");
  const auto* own = impl_->causalPose(m.rx_id, m.source_stamp_s, m.receipt_stamp_s);
  const auto* peer = fixed ? nullptr : impl_->causalPose(m.tx_id, m.source_stamp_s, m.receipt_stamp_s);
  if (!own || (!fixed && !peer)) {
    link.block_reason = fixed ? "causal_RF_matched_receiver_pose_unavailable" : "causal_RF_matched_local_poses_unavailable";
    return reject(link.block_reason);
  }
  GradientSample s;
  s.rf_id = m.rf_id; s.tx_id = m.tx_id; s.rx_id = m.rx_id; s.source_session = m.source_session;
  s.tx_source_type = m.tx_source_type;
  s.source_stamp_s = m.source_stamp_s; s.receipt_stamp_s = m.receipt_stamp_s; s.rssi_dbm = m.rssi_dbm;
  s.own_xy = own->pose.xy; s.own_source_stamp_s = own->pose.source_stamp_s; s.own_frame = own->pose.frame;
  if (fixed) {
    // Absence is explicit; these sentinels are never interpreted as poses.
    s.peer_xy.setConstant(std::numeric_limits<double>::quiet_NaN());
    s.peer_yaw_rad = std::numeric_limits<double>::quiet_NaN();
    s.continuity_context_id = own->continuity;
  } else {
    s.peer_xy = peer->pose.xy; s.peer_yaw_rad = peer->pose.yaw_rad;
    s.peer_source_stamp_s = peer->pose.source_stamp_s;
    s.peer_frame = peer->pose.frame; s.stationary_segment_id = peer->segment;
    s.continuity_context_id = Impl::jointContinuity(*own, *peer);
  }
  link.samples.push_back(s); link.block_reason.clear();
  while (link.samples.size() > impl_->history_config.maximum_rf_samples_per_link) link.samples.pop_front();
  if (reason) *reason = "actual_directed_RF_accepted";
  return true;
}

std::vector<GradientSample> DirectedRssiHistory::samples(const std::string& receiver, const std::string& transmitter) const {
  const auto found = impl_->links.find({receiver, transmitter});
  if (found == impl_->links.end()) return {};
  return {found->second.samples.begin(), found->second.samples.end()};
}

DirectionResult DirectedRssiHistory::estimate(const std::string& receiver, const std::string& transmitter, double now) const {
  const bool fixed = impl_->config.rf_source_mode == "fixed_anchor";
  auto result = inferDirection(samples(receiver, transmitter), now, impl_->config);
  result.rx_id = receiver; result.tx_id = transmitter;
  result.diagnostics["streaming_history"]["each_peer_odometry_sample_checked"] = !fixed;
  result.diagnostics["streaming_history"]["transmitter_pose_required"] = !fixed;
  result.diagnostics["streaming_history"]["receiver_pose_continuity_checked"] = true;
  result.diagnostics["streaming_history"]["stationary_confirmation_s"] = impl_->history_config.stationary_confirmation_s;
  result.diagnostics["streaming_history"]["maximum_pose_gap_s"] = impl_->history_config.maximum_pose_gap_s;
  result.diagnostics["streaming_history"]["reverse_link_synthesized"] = false;
  result.diagnostics["streaming_history"]["moving_peer_cue_enabled"] = impl_->config.allow_moving_peer_cue;
  if (!finite(now) || now < 0.) return result;
  if (fixed && transmitter != impl_->config.rf_source_id) {
    disable(result, "INSUFFICIENT", "RF_source_contract_mismatch"); return result;
  }
  const auto link = impl_->links.find({receiver, transmitter});
  if (link == impl_->links.end()) {
    disable(result, "INSUFFICIENT", "no_actual_directed_RF_measurements"); return result;
  }
  if (!link->second.block_reason.empty()) {
    disable(result, "INSUFFICIENT", link->second.block_reason); return result;
  }
  for (const auto& robot_id : {receiver, transmitter}) {
    if (fixed && robot_id == transmitter) continue;
    const auto robot = impl_->robots.find(robot_id);
    if (robot == impl_->robots.end() || !robot->second.valid || robot->second.poses.empty()) {
      disable(result, "INSUFFICIENT", "local_pose_or_origin_unavailable"); return result;
    }
    const auto& pose = robot->second.poses.back().pose;
    if (pose.source_stamp_s > now + kEpsilon || pose.receipt_stamp_s > now + kEpsilon ||
        now - pose.source_stamp_s > impl_->history_config.maximum_live_pose_age_s + kEpsilon) {
      disable(result, "STALE", "current_local_pose_stale_or_noncausal"); return result;
    }
  }
  if (!fixed) {
  const auto& peer = impl_->robots.at(transmitter);
  const auto& latest = peer.poses.back();
  result.diagnostics["streaming_history"]["peer_current_stationarity_confirmed"] = latest.confirmed;
  result.diagnostics["streaming_history"]["peer_current_stationarity_reset_reason"] = peer.reset_reason;
  if (!impl_->config.allow_moving_peer_cue && (!latest.confirmed ||
      (!link->second.samples.empty() && latest.segment != link->second.samples.back().stationary_segment_id))) {
    const bool moving = peer.reset_reason == "peer_motion_detected_in_odometry";
    disable(result, moving ? "PEER_MOVING" : "INSUFFICIENT",
            moving ? "peer_motion_detected_in_odometry" : "peer_stationarity_not_confirmed_for_current_RF_segment");
    return result;
  }
  if (impl_->config.allow_moving_peer_cue && !link->second.samples.empty() &&
      Impl::jointContinuity(impl_->robots.at(receiver).poses.back(), latest) !=
          link->second.samples.back().continuity_context_id) {
    disable(result, "INSUFFICIENT", "current_pose_continuity_differs_from_RF_context"); return result;
  }
  } else if (!link->second.samples.empty() &&
      impl_->robots.at(receiver).poses.back().continuity != link->second.samples.back().continuity_context_id) {
    disable(result, "INSUFFICIENT", "current_pose_continuity_differs_from_RF_context"); return result;
  }
  if (!link->second.samples.empty() &&
      (impl_->robots.at(receiver).poses.back().pose.xy - link->second.samples.back().own_xy).norm() > impl_->config.local_radius_m) {
    disable(result, "INSUFFICIENT", "current_pose_outside_local_estimation_radius");
  }
  return result;
}

} // namespace rssi
} // namespace hexplore_rf_exploration
