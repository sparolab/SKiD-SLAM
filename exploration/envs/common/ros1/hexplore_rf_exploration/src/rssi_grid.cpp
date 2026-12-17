#include "hexplore_rf_exploration/rssi_grid.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace hexplore_rf_exploration {
namespace rssi {
namespace {
constexpr double kPi = 3.141592653589793238462643383279502884;
using Index = std::pair<std::int64_t, std::int64_t>;
struct Cell {
  Eigen::VectorXd coefficient;
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  Eigen::Vector2d gradient = Eigen::Vector2d::Zero();
  double weight_sum = 0., unsupported = 1., relative_power = 0.;
  int count = 0;
  bool gradient_valid = false, selected = false;
};
Json::Value xy(const Eigen::Vector2d& p) {
  Json::Value v(Json::arrayValue); v.append(p.x()); v.append(p.y()); return v;
}
Json::Value matrix(const Eigen::Matrix2d& m) {
  Json::Value v(Json::arrayValue);
  v.append(xy(m.row(0).transpose())); v.append(xy(m.row(1).transpose())); return v;
}
void invalidate(DirectionResult& r, const std::string& reason) {
  if (r.status == "IDENTIFIABLE") r.status = "INSUFFICIENT";
  if (std::find(r.reasons.begin(), r.reasons.end(), reason) == r.reasons.end())
    r.reasons.push_back(reason);
  r.best_angle_rad.reset(); r.directional_resultant = 0.;
  std::fill(r.angle_probability.begin(), r.angle_probability.end(),
            1. / r.angle_probability.size());
}
bool displayable(const DirectionResult& r) {
  if (r.status != "IDENTIFIABLE" && r.status != "INSUFFICIENT") return false;
  // Only statistical insufficiency may retain an explanatory grid. Unknown
  // streaming/identity/pose errors fail closed, including future new guards.
  static const std::set<std::string> statistical = {
      "too_few_distinct_locations", "insufficient_two_dimensional_position_spread",
      "insufficient_excitation_eigenratio", "insufficient_effective_spatial_evidence",
      "insufficient_residual_degrees_of_freedom", "rank_deficient_position_design",
      "local_linear_fit_inconsistent_with_assumed_noise",
      "gradient_not_significant_at_configured_confidence", "direction_not_concentrated"};
  for (const auto& reason : r.reasons) if (!statistical.count(reason)) return false;
  return !r.history.empty();
}
void validate(const GridConfig& c) {
  for (double x : {c.cell_m, c.update_radius_m, c.kernel_sigma_m,
                   c.aggregation_radius_m, c.maximum_gls_disagreement_rad})
    if (!std::isfinite(x) || x <= 0.) throw std::invalid_argument("grid parameters must be finite and positive");
  if (!(c.minimum_support > 0. && c.minimum_support <= 1.) ||
      c.maximum_gls_disagreement_rad > kPi || c.maximum_cells < 5 ||
      c.maximum_cells > 1000000)
    throw std::invalid_argument("invalid grid support, angle or cell budget");
}

// Raw cue deliberately bypasses STATISTICAL identifiability, not live data
// validity. Use an allowlist so future unknown identity/continuity errors fail
// closed. The caller supplies the same guarded history as the normal Grid.
bool rawInputUsable(const DirectionResult& guarded) {
  if ((guarded.status != "IDENTIFIABLE" && guarded.status != "INSUFFICIENT") ||
      guarded.history.size() < 2 || !guarded.source_stamp_s) return false;
  static const std::set<std::string> raw_permitted = {
      "too_few_distinct_locations", "insufficient_two_dimensional_position_spread",
      "insufficient_excitation_eigenratio", "insufficient_effective_spatial_evidence",
      "insufficient_residual_degrees_of_freedom", "rank_deficient_position_design",
      "local_linear_fit_inconsistent_with_assumed_noise",
      "gradient_not_significant_at_configured_confidence", "direction_not_concentrated",
      // A failed GLS covariance/fit does not make an independently finite
      // measured recent-change diagnostic a validated bearing, or invalid RF.
      "numerically_unusable_gradient_fit"};
  for (const auto& reason : guarded.reasons) if (!raw_permitted.count(reason)) return false;
  for (const auto& sample : guarded.history)
    if (!std::isfinite(sample.rssi_dbm) || !sample.own_xy.allFinite()) return false;
  return true;
}

void attachRawCue(DirectionResult& result, const DirectionResult& guarded,
                  const GridConfig& config) {
  if (!config.raw_gradient_guidance) return;
  auto& raw = result.diagnostics["raw_gradient_cue"];
  raw = Json::Value(Json::objectValue);
  raw["enabled"] = true; raw["usable"] = false;
  raw["source"] = "none"; raw["vector_xy"] = Json::Value();
  raw["angle_rad"] = Json::Value(); raw["norm"] = Json::Value();
  raw["reason"] = "actual_RF_context_or_math_minimum_unavailable";
  raw["statistical_status"] = result.status;
  raw["statistical_gates_used"] = false;
  raw["validated_peer_bearing"] = false;
  raw["covariance_or_probability_provided"] = false;
  raw["semantics"] = "raw_local_received_power_increase_development_cue_not_identified_peer_bearing";
  raw["peer_motion_attribution"] = guarded.tx_source_type == "fixed_anchor" ?
      "validated_fixed_anchor_no_transmitter_pose_or_motion_guard" :
      "mixed_motion_not_separated_no_peer_bearing_claim";
  raw["tx_source_type"] = guarded.tx_source_type;
  raw["rf_source_id"] = guarded.tx_id;
  raw["absolute_RSSI_range_model_used"] = false;
  raw["source_stamp_s"] = guarded.source_stamp_s ? Json::Value(*guarded.source_stamp_s) : Json::Value();
  raw["used_rf_ids"] = Json::Value(Json::arrayValue);
  for (const auto& id : guarded.used_rf_ids) raw["used_rf_ids"].append(id);
  raw["actual_history_sample_count"] = Json::UInt64(guarded.history.size());
  raw["recent_trend_pair_count"] = guarded.diagnostics["recent_trend_pair_count"];
  raw["grid_aggregated_cell_count"] = result.diagnostics["grid_aggregated_cell_count"];
  raw["zero_vector_epsilon"] = 1.e-12;
  raw["statistical_gates_bypassed"] = Json::Value(Json::arrayValue);
  for (const auto* name : {"minimum_6_locations", "two_dimensional_spread", "excitation_eigenratio",
       "effective_locations", "residual_dof", "Wald", "directional_resultant", "GLS_disagreement",
       "local_linear_lack_of_fit", "moving_peer_cue_attenuation"}) raw["statistical_gates_bypassed"].append(name);
  result.diagnostics["model_assumptions"]["grid_recent_trend_fallback_enabled"] = true;
  if (!rawInputUsable(guarded)) return;
  for (const auto& reason : result.reasons)
    if (reason == "grid_current_center_invalid_or_outside_local_radius" ||
        reason == "grid_coordinates_out_of_supported_range" || reason == "grid_numerically_unusable_sum") {
      raw["reason"] = reason; return;
    }
  const auto& sum = result.diagnostics["grid_sum_xy"];
  Eigen::Vector2d vector = Eigen::Vector2d::Zero();
  const bool calculated_grid = sum.isArray() && sum.size() == 2 && sum[0].isNumeric() && sum[1].isNumeric();
  if (calculated_grid) {
    vector = {sum[0].asDouble(), sum[1].asDouble()};
    raw["source"] = "grid_sum";
    raw["units"] = "sum_of_cell_gradients_dB_per_m";
  } else {
    const auto& trend = guarded.diagnostics["recent_trend_xy"];
    if (!trend.isArray() || trend.size() != 2 || !trend[0].isNumeric() || !trend[1].isNumeric() ||
        guarded.diagnostics["recent_trend_pair_count"].asInt() < 1) {
      raw["reason"] = "grid_unavailable_and_no_actual_displacement_trend"; return;
    }
    vector = {trend[0].asDouble(), trend[1].asDouble()};
    raw["source"] = "recent_trend";
    raw["units"] = "weighted_mean_projected_RSSI_change_dB_per_m";
    raw["fallback_reason"] = "existing_grid_sum_not_computable";
  }
  if (!vector.allFinite() || !std::isfinite(vector.norm())) {
    raw["source"] = "none"; raw["reason"] = "nonfinite_raw_vector"; return;
  }
  raw["vector_xy"] = xy(vector); raw["norm"] = vector.norm();
  if (vector.norm() <= 1.e-12) {
    // A valid zero Grid sum is the result, NOT permission to choose a trend.
    raw["reason"] = calculated_grid ? "zero_grid_sum_TARE_fallback" : "zero_recent_trend_TARE_fallback";
    return;
  }
  raw["usable"] = true; raw["angle_rad"] = std::atan2(vector.y(), vector.x());
  raw["reason"] = calculated_grid ? "finite_raw_grid_sum_without_statistical_gate" :
      "finite_existing_recent_trend_without_statistical_gate";
}
} // namespace

Json::Value gridConfigValue(const GridConfig& c) {
  Json::Value v(Json::objectValue);
  v["cell_m"] = c.cell_m; v["update_radius_m"] = c.update_radius_m;
  v["kernel_sigma_m"] = c.kernel_sigma_m; v["minimum_support"] = c.minimum_support;
  v["aggregation_radius_m"] = c.aggregation_radius_m;
  v["maximum_gls_disagreement_rad"] = c.maximum_gls_disagreement_rad;
  v["raw_gradient_guidance"] = c.raw_gradient_guidance;
  v["maximum_cells"] = Json::UInt64(c.maximum_cells); return v;
}

DirectionResult inferGridDirection(const std::vector<GradientSample>& samples,
                                  std::optional<double> now, const GridConfig& grid,
                                  const GradientConfig& validity) {
  auto effective_validity = validity;
  if (grid.raw_gradient_guidance) effective_validity.enforce_source_age_limit = false;
  return inferGridDirection(inferDirection(samples, now, effective_validity), grid);
}

static DirectionResult inferGridDirectionImpl(const DirectionResult& guarded, const GridConfig& c,
                                             std::optional<Eigen::Vector2d> current_own_xy) {
  validate(c);
  DirectionResult r = guarded;
  r.schema = "commerge.rssi_grid_direction.cpp.v1";
  r.gradient_xy.reset(); r.gradient_covariance.reset(); r.best_angle_rad.reset();
  r.diagnostic_angle_rad.reset(); r.diagnostic_angle_probability.clear();
  r.directional_resultant = 0.;
  r.cue_weight = 0.;
  auto& cue = r.diagnostics["moving_peer_cue"];
  cue["weight"] = 0.; cue["usable"] = false; cue["angle_rad"] = Json::Value();
  cue["angle_probability"] = Json::Value(Json::arrayValue);
  for (std::size_t i = 0; i < r.angle_probability.size(); ++i)
    cue["angle_probability"].append(1. / r.angle_probability.size());
  std::fill(r.angle_probability.begin(), r.angle_probability.end(),
            1. / r.angle_probability.size());
  auto& d = r.diagnostics;
  d["gls_guard_status"] = guarded.status;
  d["gls_guard_gradient_xy"] = guarded.gradient_xy ? xy(*guarded.gradient_xy) : Json::Value();
  d["gls_guard_gradient_covariance"] = guarded.gradient_covariance ? matrix(*guarded.gradient_covariance) : Json::Value();
  d["grid_config"] = gridConfigValue(c);
  d["grid_cells"] = Json::Value(Json::arrayValue);
  d["grid_sum_xy"] = Json::Value();
  d["grid_unit_direction_xy"] = Json::Value();
  d["grid_valid_gradient_count"] = 0; d["grid_aggregated_cell_count"] = 0;
  d["grid_fitted_directional_resultant"] = Json::Value();
  d["grid_gradient_wald_statistic"] = Json::Value();
  d["grid_gls_disagreement_rad"] = Json::Value();
  d["grid_display_usable"] = false;
  auto& a = d["model_assumptions"];
  a["method"] = "Gaussian_weighted_RSSI_grid_central_differences_local_vector_sum";
  a["grid_paper_equations"] = "Seek_Dont_Avoid_1_2_3_4_9_10";
  a["grid_center_convention"] = "own_origin_plus_(integer_index+0.5)*cell_m";
  a["grid_history"] = "current_GLS_guard_spatially_thinned_same_context_local_history";
  a["grid_support_is_probability_of_correct_direction"] = false;
  a["grid_mean_denominator"] = "exact_positive_weight_sum_preserves_absolute_offset_invariance";
  a["grid_covariance"] = "B*(variance*((1-c)I+c*exp(-distance/length)))*B_transpose";
  a["grid_covariance_semantics"] = "conditional_on_fixed_locations_support_and_window; shared_samples_not_independent_cells";
  a["grid_uncertainty_calibrated"] = false;
  a["grid_gradient_test"] = "finite_dof_F_threshold_engineering_guard_not_exact_grid_sampling_coverage";
  a["grid_bias_or_location_uncertainty_modelled"] = false;
  a["grid_GLS_guard_and_disagreement_gate"] = true;
  a["grid_recent_trend_fallback_enabled"] = false;
  a["grid_vector_units"] = "sum_of_cell_gradients_dB_per_m; direction_uses_normalized_sum";
  if (!displayable(guarded)) {
    invalidate(r, "grid_history_not_current_or_usable"); return r;
  }
  const auto& history = guarded.history;
  const Eigen::Vector2d center = current_own_xy.value_or(history.back().own_xy);
  d["grid_aggregation_center_source"] = current_own_xy ? "current_receiver_local_pose" : "last_admitted_RF_own_pose";
  if (!center.allFinite() || (center - history.back().own_xy).norm() > r.config.local_radius_m) {
    // Never serialize an invalid optional center as numeric coordinates.
    d["grid_aggregation_center_xy"] = Json::Value();
    invalidate(r, "grid_current_center_invalid_or_outside_local_radius"); return r;
  }
  d["grid_aggregation_center_xy"] = xy(center);
  // Both the per-measurement loop and total sparse map are explicitly bounded.
  const double diameter_cells = 2. * c.update_radius_m / c.cell_m + 3.;
  if (!std::isfinite(diameter_cells) || diameter_cells * diameter_cells > 4. * c.maximum_cells) {
    invalidate(r, "grid_cell_budget_exceeded"); return r;
  }
  const int n = static_cast<int>(history.size());
  Eigen::VectorXd powers(n);
  for (int i = 0; i < n; ++i) powers(i) = history[i].rssi_dbm - history.back().rssi_dbm;
  std::map<Index, Cell> cells;
  for (int i = 0; i < n; ++i) {
    const auto& p = history[i].own_xy;
    Eigen::Array2d lo = ((p.array() - c.update_radius_m) / c.cell_m - .5).ceil();
    Eigen::Array2d hi = ((p.array() + c.update_radius_m) / c.cell_m - .5).floor();
    if (!lo.isFinite().all() || !hi.isFinite().all() ||
        lo.abs().maxCoeff() > 2.e9 || hi.abs().maxCoeff() > 2.e9) {
      invalidate(r, "grid_coordinates_out_of_supported_range"); return r;
    }
    for (std::int64_t x = static_cast<std::int64_t>(lo.x()); x <= static_cast<std::int64_t>(hi.x()); ++x)
      for (std::int64_t y = static_cast<std::int64_t>(lo.y()); y <= static_cast<std::int64_t>(hi.y()); ++y) {
        const Eigen::Vector2d q((x + .5) * c.cell_m, (y + .5) * c.cell_m);
        const double distance = (q - p).norm();
        if (distance > c.update_radius_m + 1.e-12) continue;
        const double ratio = distance / c.kernel_sigma_m;
        const double w = std::exp(-.5 * ratio * ratio);
        if (!(w > 0.)) continue;
        auto inserted = cells.emplace(Index{x, y}, Cell{});
        if (cells.size() > c.maximum_cells) {
          invalidate(r, "grid_cell_budget_exceeded"); return r;
        }
        auto& cell = inserted.first->second;
        if (inserted.second) { cell.coefficient = Eigen::VectorXd::Zero(n); cell.center = q; }
        cell.coefficient(i) = w; cell.weight_sum += w;
        cell.unsupported *= 1. - w; ++cell.count;
      }
  }
  for (auto& entry : cells) {
    auto& cell = entry.second; cell.coefficient /= cell.weight_sum;
    cell.relative_power = cell.coefficient.dot(powers);
  }
  Eigen::MatrixXd sum_operator = Eigen::MatrixXd::Zero(2, n);
  int valid_count = 0, selected_count = 0;
  for (auto& entry : cells) {
    const auto& index = entry.first; auto& cell = entry.second;
    if (1. - cell.unsupported < c.minimum_support) continue;
    const Index neighbors[] = {{index.first + 1, index.second}, {index.first - 1, index.second},
                               {index.first, index.second + 1}, {index.first, index.second - 1}};
    const Cell* adjacent[4]; bool supported = true;
    for (int j = 0; j < 4; ++j) {
      auto found = cells.find(neighbors[j]);
      if (found == cells.end() || 1. - found->second.unsupported < c.minimum_support) {
        supported = false; break;
      }
      adjacent[j] = &found->second;
    }
    if (!supported) continue;
    Eigen::MatrixXd op(2, n);
    op.row(0) = (adjacent[0]->coefficient - adjacent[1]->coefficient).transpose() / (2. * c.cell_m);
    op.row(1) = (adjacent[2]->coefficient - adjacent[3]->coefficient).transpose() / (2. * c.cell_m);
    cell.gradient = op * powers; cell.gradient_valid = true; ++valid_count;
    // Include zero-valued gradients too: they contribute exactly zero to Eq10,
    // but must NOT disappear from uncertainty merely because measured r is flat.
    cell.selected = (cell.center - center).norm() <= c.aggregation_radius_m + 1.e-12;
    if (cell.selected) { sum_operator += op; ++selected_count; }
  }
  for (const auto& entry : cells) {
    const auto& cell = entry.second;
    Json::Value v(Json::objectValue), index(Json::arrayValue);
    index.append(Json::Int64(entry.first.first)); index.append(Json::Int64(entry.first.second));
    v["index_xy"] = index; v["center_xy"] = xy(cell.center);
    v["rssi_dbm"] = cell.relative_power + history.back().rssi_dbm;
    v["delta_rssi_from_latest_db"] = cell.relative_power;
    v["support"] = 1. - cell.unsupported;
    v["contributing_sample_count"] = cell.count;
    v["gradient_valid"] = cell.gradient_valid;
    v["gradient_xy"] = cell.gradient_valid ? xy(cell.gradient) : Json::Value();
    v["in_aggregation_window"] = (cell.center - center).norm() <= c.aggregation_radius_m + 1.e-12;
    v["included_in_sum"] = cell.selected; d["grid_cells"].append(v);
  }
  d["grid_display_usable"] = true;
  d["grid_valid_gradient_count"] = valid_count; d["grid_aggregated_cell_count"] = selected_count;
  if (!selected_count) { invalidate(r, "grid_no_supported_central_differences_in_window"); return r; }
  const Eigen::Vector2d gradient = sum_operator * powers;
  if (!gradient.allFinite()) { invalidate(r, "grid_numerically_unusable_sum"); return r; }
  r.gradient_xy = gradient; d["grid_sum_xy"] = xy(gradient);
  if (gradient.norm() > 1.e-12) {
    r.diagnostic_angle_rad = std::atan2(gradient.y(), gradient.x());
    d["grid_unit_direction_xy"] = xy(gradient.normalized());
  }
  // A grid filled by a straight path is not newly observed second-axis evidence.
  // Do not attach finite angular confidence to rank-deficient geometry.
  if (d["design_rank"].asInt() != 3 || !d["regression_variance_db2"].isNumeric()) {
    invalidate(r, "grid_uncertainty_requires_full_rank_measured_positions"); return r;
  }
  Eigen::MatrixXd corr(n, n);
  for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
    corr(i, j) = r.config.correlation_fraction * std::exp(
        -(history[i].own_xy - history[j].own_xy).norm() / r.config.correlation_length_m);
    if (i == j) corr(i, j) += 1. - r.config.correlation_fraction;
  }
  // Adjust subtraction round-off only: each true difference row sums to zero.
  const Eigen::Vector2d coefficient_roundoff = sum_operator.rowwise().sum();
  sum_operator.col(n - 1) -= coefficient_roundoff;
  Eigen::Matrix2d covariance = d["regression_variance_db2"].asDouble() * sum_operator * corr * sum_operator.transpose();
  covariance = ((covariance + covariance.transpose()) / 2.).eval();
  Eigen::LLT<Eigen::Matrix2d> chol(covariance);
  if (!covariance.allFinite() || chol.info() != Eigen::Success) {
    invalidate(r, "grid_numerically_unusable_covariance"); return r;
  }
  r.gradient_covariance = covariance;
  std::vector<double> probability(r.config.angle_bin_count, 0.);
  double cos_sum = 0., sin_sum = 0.;
  constexpr int radial_count = 64, azimuth_count = 128, draw_count = radial_count * azimuth_count;
  for (int radial = 0; radial < radial_count; ++radial) {
    const double radius = std::sqrt(-2. * std::log1p(-(radial + .5) / radial_count));
    for (int azimuth = 0; azimuth < azimuth_count; ++azimuth) {
      const double phi = 2. * kPi * (azimuth + .5) / azimuth_count;
      const Eigen::Vector2d z(radius * std::cos(phi), radius * std::sin(phi));
      const Eigen::Vector2d draw = gradient + chol.matrixL() * z;
      const double angle = std::atan2(draw.y(), draw.x());
      int index = int(std::floor((angle + kPi) * r.config.angle_bin_count / (2. * kPi))) % r.config.angle_bin_count;
      if (index < 0) index += r.config.angle_bin_count;
      probability[index] += 1. / draw_count; cos_sum += std::cos(angle); sin_sum += std::sin(angle);
    }
  }
  const double concentration = std::hypot(cos_sum, sin_sum) / draw_count;
  const double wald = gradient.dot(chol.solve(gradient));
  r.diagnostic_angle_probability = probability;
  d["grid_fitted_directional_resultant"] = concentration;
  d["grid_gradient_wald_statistic"] = wald;
  const int dof = d["residual_dof"].asInt();
  if (dof <= 0) invalidate(r, "grid_insufficient_residual_degrees_of_freedom");
  else {
    const double threshold = dof * std::expm1(-2. * std::log1p(-r.config.confidence_level) / dof);
    d["grid_gradient_significance_threshold"] = threshold;
    if (wald <= threshold) invalidate(r, "grid_sum_not_significant_at_configured_confidence");
  }
  if (concentration < r.config.minimum_directional_resultant) invalidate(r, "grid_direction_not_concentrated");
  if (r.diagnostic_angle_rad && guarded.diagnostic_angle_rad) {
    const double difference = std::abs(std::remainder(*r.diagnostic_angle_rad - *guarded.diagnostic_angle_rad, 2. * kPi));
    d["grid_gls_disagreement_rad"] = difference;
    if (difference > c.maximum_gls_disagreement_rad) invalidate(r, "grid_GLS_direction_disagreement");
  }
  if (guarded.identifiable() && r.reasons.empty()) {
    r.status = "IDENTIFIABLE"; r.best_angle_rad = r.diagnostic_angle_rad;
    r.angle_probability = probability; r.directional_resultant = concentration;
  } else if (r.status == "IDENTIFIABLE") r.status = "INSUFFICIENT";
  updateMovingPeerCue(r);
  return r;
}

DirectionResult inferGridDirection(const DirectionResult& guarded, const GridConfig& c,
                                  std::optional<Eigen::Vector2d> current_own_xy) {
  auto result = inferGridDirectionImpl(guarded, c, current_own_xy);
  // Attach only after the original implementation has returned so raw mode
  // cannot alter its strict status, covariance, probabilities, or reasons.
  attachRawCue(result, guarded, c);
  return result;
}

} // namespace rssi
} // namespace hexplore_rf_exploration
