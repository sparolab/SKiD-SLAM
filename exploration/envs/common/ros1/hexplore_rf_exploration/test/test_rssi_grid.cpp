#include "hexplore_rf_exploration/rssi_grid.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace sr = hexplore_rf_exploration::rssi;
namespace {
std::vector<sr::GradientSample> measurements(const Eigen::Vector2d& gradient = {3., 1.5},
                                           double offset = -70.) {
  std::vector<sr::GradientSample> out;
  for (double x : {-1., 0., 1.}) for (double y : {-1., 0., 1.}) {
    sr::GradientSample s;
    s.rf_id = "rf-" + std::to_string(out.size()); s.tx_id = "B"; s.rx_id = "A";
    s.source_session = "actual-directed-run"; s.stationary_segment_id = "B-hold-1";
    s.source_stamp_s = 10. + out.size(); s.receipt_stamp_s = s.source_stamp_s + .01;
    s.own_source_stamp_s = s.peer_source_stamp_s = s.source_stamp_s - .05;
    s.own_xy = {x, y}; s.peer_xy = {8., -4.}; s.peer_yaw_rad = .2;
    s.rssi_dbm = offset + gradient.dot(s.own_xy);
    s.own_frame = {"A/map", 2, 1.}; s.peer_frame = {"B/map", 7, 2.};
    out.push_back(s);
  }
  return out;
}

TEST(RssiGridMovingPeerCue, CueUsesFinalGridDistributionAndFailureCannotReuseGLSCue) {
  auto data = measurements();
  const auto original = data;
  const int order[] = {0, 8, 2, 6, 4, 1, 7, 3, 5};
  for (int i = 0; i < 9; ++i) {
    data[i] = original[order[i]];
    data[i].source_stamp_s = 10. + i; data[i].receipt_stamp_s = 10.01 + i;
    data[i].own_source_stamp_s = data[i].peer_source_stamp_s = 9.95 + i;
    data[i].peer_xy.x() += .2 * i;
    data[i].stationary_segment_id = "moving-" + std::to_string(i);
    data[i].continuity_context_id = "both-pose-streams-continuous";
  }
  sr::GradientConfig config; config.allow_moving_peer_cue = true;
  const auto guarded = sr::inferDirection(data, 18.01, config);
  ASSERT_GT(guarded.cue_weight, 0.);
  const auto r = sr::inferGridDirection(guarded);
  ASSERT_TRUE(r.gradient_xy); ASSERT_TRUE(r.diagnostic_angle_rad);
  ASSERT_GT(r.cue_weight, 0.); EXPECT_LE(r.cue_weight, .35);
  EXPECT_DOUBLE_EQ(r.diagnostics["moving_peer_cue"]["angle_rad"].asDouble(), *r.diagnostic_angle_rad);
  for (std::size_t i = 0; i < r.diagnostic_angle_probability.size(); ++i)
    EXPECT_DOUBLE_EQ(r.diagnostics["moving_peer_cue"]["angle_probability"][Json::ArrayIndex(i)].asDouble(), r.diagnostic_angle_probability[i]);
  sr::GridConfig bad; bad.maximum_cells = 5;
  const auto unavailable = sr::inferGridDirection(guarded, bad);
  EXPECT_DOUBLE_EQ(unavailable.cue_weight, 0.);
  EXPECT_FALSE(unavailable.diagnostics["moving_peer_cue"]["usable"].asBool());
  EXPECT_TRUE(unavailable.diagnostics["moving_peer_cue"]["angle_rad"].isNull());
  for (const auto& p : unavailable.diagnostics["moving_peer_cue"]["angle_probability"])
    EXPECT_DOUBLE_EQ(p.asDouble(), 1. / 36.);
}
void uniform(const sr::DirectionResult& r) {
  EXPECT_FALSE(r.identifiable()); EXPECT_FALSE(r.best_angle_rad);
  ASSERT_EQ(r.angle_probability.size(), 36u);
  for (double x : r.angle_probability) EXPECT_DOUBLE_EQ(x, 1. / 36.);
  EXPECT_DOUBLE_EQ(r.directional_resultant, 0.);
}
bool has(const sr::DirectionResult& r, const std::string& reason) {
  return std::find(r.reasons.begin(), r.reasons.end(), reason) != r.reasons.end();
}
}

TEST(RssiGrid, StrongTwoDimensionalDirectionComesFromActualGridSum) {
  const auto r = sr::inferGridDirection(measurements(), 18.1);
  ASSERT_TRUE(r.identifiable()) << sr::directionResultJson(r);
  EXPECT_EQ(r.schema, "commerge.rssi_grid_direction.cpp.v1");
  ASSERT_TRUE(r.gradient_xy); ASSERT_TRUE(r.gradient_covariance); ASSERT_TRUE(r.best_angle_rad);
  Eigen::Vector2d sum = Eigen::Vector2d::Zero(); int selected = 0;
  for (const auto& cell : r.diagnostics["grid_cells"]) if (cell["included_in_sum"].asBool()) {
    ASSERT_TRUE(cell["gradient_valid"].asBool());
    sum += Eigen::Vector2d(cell["gradient_xy"][0].asDouble(), cell["gradient_xy"][1].asDouble());
    ++selected;
  }
  ASSERT_GT(selected, 4); EXPECT_NEAR((sum - *r.gradient_xy).norm(), 0., 1.e-10);
  EXPECT_NEAR(*r.best_angle_rad, std::atan2(sum.y(), sum.x()), 1.e-12);
  EXPECT_LT(std::abs(*r.best_angle_rad - std::atan2(1.5, 3.)), .3);
  EXPECT_GT((*r.gradient_xy - Eigen::Vector2d(3., 1.5)).norm(), 1.);
  EXPECT_NEAR(std::accumulate(r.angle_probability.begin(), r.angle_probability.end(), 0.), 1., 1.e-12);
  EXPECT_FALSE(r.diagnostics["model_assumptions"]["grid_uncertainty_calibrated"].asBool());
}

TEST(RssiGrid, ExactWeightedCellMeanSupportAndCentralDifference) {
  const auto samples = measurements();
  const auto r = sr::inferGridDirection(samples, 18.1);
  for (const auto& cell : r.diagnostics["grid_cells"]) {
    const Eigen::Vector2d p(cell["center_xy"][0].asDouble(), cell["center_xy"][1].asDouble());
    double numerator = 0., denominator = 0., product = 1.; int count = 0;
    for (const auto& s : samples) if ((s.own_xy - p).norm() <= 2.5 + 1.e-12) {
      const double w = std::exp(-(s.own_xy - p).squaredNorm() / (2. * .8 * .8));
      numerator += w * s.rssi_dbm; denominator += w; product *= 1. - w; ++count;
    }
    EXPECT_EQ(cell["contributing_sample_count"].asInt(), count);
    EXPECT_NEAR(cell["rssi_dbm"].asDouble(), numerator / denominator, 1.e-11);
    EXPECT_NEAR(cell["support"].asDouble(), 1. - product, 1.e-14);
  }
}

TEST(RssiGrid, AbsoluteOffsetDoesNotChangeDirectionCovarianceOrSupport) {
  const auto reference = sr::inferGridDirection(measurements(), 18.1);
  ASSERT_TRUE(reference.gradient_xy); ASSERT_TRUE(reference.gradient_covariance);
  for (double offset : {-1000., 0., 10000.}) {
    const auto r = sr::inferGridDirection(measurements({3., 1.5}, offset), 18.1);
    EXPECT_EQ(r.status, reference.status); EXPECT_EQ(r.angle_probability, reference.angle_probability);
    ASSERT_TRUE(r.gradient_xy); ASSERT_TRUE(r.gradient_covariance);
    EXPECT_NEAR((*r.gradient_xy - *reference.gradient_xy).norm(), 0., 1.e-12);
    EXPECT_NEAR((*r.gradient_covariance - *reference.gradient_covariance).norm(), 0., 1.e-12);
  }
}

TEST(RssiGrid, StraightLineNeverBecomesTwoDimensionalEvidence) {
  auto samples = measurements();
  for (std::size_t i = 0; i < samples.size(); ++i) {
    samples[i].own_xy = {-.8 + .4 * i, 0.}; samples[i].rssi_dbm = -70. + 3. * samples[i].own_xy.x();
  }
  const auto r = sr::inferGridDirection(samples, 18.1); uniform(r);
  EXPECT_GT(r.diagnostics["grid_cells"].size(), 0u);
  EXPECT_TRUE(has(r, "rank_deficient_position_design"));
  EXPECT_FALSE(r.gradient_covariance); EXPECT_TRUE(r.diagnostic_angle_probability.empty());
  EXPECT_TRUE(r.diagnostics["recent_trend_xy"].isArray());
  EXPECT_FALSE(r.diagnostics["model_assumptions"]["grid_recent_trend_fallback_enabled"].asBool());
}

TEST(RssiGrid, SingleLocationIsDisplayableButNotGuidance) {
  auto samples = measurements(); samples.resize(1);
  const auto r = sr::inferGridDirection(samples, 10.1); uniform(r);
  EXPECT_GT(r.diagnostics["grid_cells"].size(), 0u);
  EXPECT_FALSE(r.diagnostic_angle_rad); EXPECT_FALSE(r.gradient_covariance);
}

TEST(RssiGrid, ConstantWeakAndInconsistentPowerRemainUnknown) {
  uniform(sr::inferGridDirection(measurements({0., 0.}), 18.1));
  uniform(sr::inferGridDirection(measurements({.03, .01}), 18.1));
  auto bad = measurements();
  for (std::size_t i = 0; i < bad.size(); ++i) bad[i].rssi_dbm += (i % 2 ? 15. : -15.);
  const auto r = sr::inferGridDirection(bad, 18.1); uniform(r);
  EXPECT_TRUE(has(r, "local_linear_fit_inconsistent_with_assumed_noise"));
}

TEST(RssiGrid, DuplicateLocationsDoNotInventCellSupport) {
  auto data = measurements(); const auto reference = sr::inferGridDirection(data, 18.1);
  const auto original = data;
  for (int repeat = 0; repeat < 20; ++repeat) data.insert(data.end(), original.begin(), original.end());
  const auto r = sr::inferGridDirection(data, 18.1);
  EXPECT_EQ(r.used_rf_ids, reference.used_rf_ids);
  EXPECT_EQ(r.diagnostics["grid_cells"], reference.diagnostics["grid_cells"]);
  EXPECT_EQ(r.angle_probability, reference.angle_probability);
}

TEST(RssiGrid, MovingRotatingOrStaleTransmitterSuppressesGrid) {
  auto data = measurements(); data.back().peer_xy.x() += .081;
  auto r = sr::inferGridDirection(data, 18.1); uniform(r);
  EXPECT_EQ(r.status, "PEER_MOVING"); EXPECT_TRUE(r.diagnostics["grid_cells"].empty());
  data = measurements(); data.back().peer_yaw_rad += .081;
  r = sr::inferGridDirection(data, 18.1); EXPECT_EQ(r.status, "PEER_MOVING"); uniform(r);
  r = sr::inferGridDirection(measurements(), 24.); EXPECT_EQ(r.status, "STALE"); uniform(r);
  EXPECT_TRUE(r.diagnostics["grid_cells"].empty());
}

TEST(RssiGrid, LatestSegmentSessionOriginAndActualLinkNeverMix) {
  for (int field = 0; field < 5; ++field) {
    auto data = measurements();
    if (field == 0) data.back().stationary_segment_id = "new-hold";
    if (field == 1) data.back().source_session = "new-session";
    if (field == 2) ++data.back().own_frame.origin_epoch;
    if (field == 3) ++data.back().peer_frame.origin_epoch;
    if (field == 4) { data.back().tx_id = "A"; data.back().rx_id = "B"; }
    const auto r = sr::inferGridDirection(data, 18.1); uniform(r);
    ASSERT_EQ(r.history.size(), 1u); ASSERT_EQ(r.used_rf_ids.size(), 1u);
    EXPECT_EQ(r.used_rf_ids.front(), "rf-8");
    for (const auto& cell : r.diagnostics["grid_cells"]) EXPECT_EQ(cell["contributing_sample_count"].asInt(), 1);
  }
}

TEST(RssiGrid, LiveGuardCannotBeOverriddenByOldIdentifiableGrid) {
  for (const auto& reason : {"peer_stationarity_not_confirmed_for_current_RF_segment",
      "current_pose_outside_local_estimation_radius", "causal_RF_matched_local_poses_unavailable",
      "local_pose_or_origin_unavailable", "unknown_future_safety_guard"}) {
    auto guarded = sr::inferDirection(measurements(), 18.1); ASSERT_TRUE(guarded.identifiable());
    guarded.status = "INSUFFICIENT"; guarded.reasons.push_back(reason);
    const auto r = sr::inferGridDirection(guarded); uniform(r);
    EXPECT_TRUE(r.diagnostics["grid_cells"].empty()); EXPECT_FALSE(r.gradient_xy);
    EXPECT_TRUE(has(r, reason));
  }
}

TEST(RssiGrid, GridGlsMismatchFailsClosedWithoutReplacingGridDiagnostic) {
  auto guarded = sr::inferDirection(measurements(), 18.1);
  ASSERT_TRUE(guarded.identifiable()); guarded.diagnostic_angle_rad = -2.;
  const auto r = sr::inferGridDirection(guarded); uniform(r);
  EXPECT_TRUE(has(r, "grid_GLS_direction_disagreement"));
  ASSERT_TRUE(r.diagnostic_angle_rad); EXPECT_GT(*r.diagnostic_angle_rad, 0.);
}

TEST(RssiGrid, LocalCenterAndBoundedGridAreExplicit) {
  const auto guarded = sr::inferDirection(measurements(), 18.1);
  auto r = sr::inferGridDirection(guarded, {}, Eigen::Vector2d(0., 0.));
  EXPECT_EQ(r.diagnostics["grid_aggregation_center_source"].asString(), "current_receiver_local_pose");
  r = sr::inferGridDirection(guarded, {}, Eigen::Vector2d(100., 0.)); uniform(r);
  EXPECT_TRUE(r.diagnostics["grid_cells"].empty());
  r = sr::inferGridDirection(guarded, {}, Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 0.));
  uniform(r); EXPECT_TRUE(r.diagnostics["grid_aggregation_center_xy"].isNull());
  sr::GridConfig small; small.maximum_cells = 10;
  r = sr::inferGridDirection(guarded, small); uniform(r);
  EXPECT_TRUE(has(r, "grid_cell_budget_exceeded"));
  sr::GridConfig invalid; invalid.cell_m = 0.;
  EXPECT_THROW(sr::inferGridDirection(guarded, invalid), std::invalid_argument);
}

TEST(RssiGrid, ImmutableIdentityConflictFailsClosedAndJsonRemainsTyped) {
  auto data = measurements(); auto duplicate = data.back(); duplicate.rssi_dbm += 1.; data.push_back(duplicate);
  const auto bad = sr::inferGridDirection(data, 18.1); uniform(bad);
  EXPECT_TRUE(bad.diagnostics["grid_cells"].empty());
  const auto v = sr::directionResultValue(sr::inferGridDirection(measurements(), 18.1));
  EXPECT_TRUE(v["diagnostics"]["grid_cells"][0]["support"].isNumeric());
  EXPECT_TRUE(v["diagnostics"]["grid_cells"][0]["gradient_valid"].isBool());
  EXPECT_TRUE(v["diagnostics"]["grid_config"]["cell_m"].isNumeric());
}

TEST(RssiRawGrid, DefaultOffAndStrictFieldsUnchangedWhenOptedIn) {
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  for (const Eigen::Vector2d gradient : {Eigen::Vector2d(3., 1.5), Eigen::Vector2d(.03, .01)}) {
    const auto samples = measurements(gradient);
    const auto legacy = sr::inferGridDirection(samples, 18.1);
    const auto result = sr::inferGridDirection(samples, 18.1, raw);
    EXPECT_FALSE(legacy.diagnostics.isMember("raw_gradient_cue"));
    EXPECT_EQ(result.status, legacy.status); EXPECT_EQ(result.reasons, legacy.reasons);
    EXPECT_EQ(result.angle_probability, legacy.angle_probability);
    EXPECT_EQ(result.diagnostic_angle_probability, legacy.diagnostic_angle_probability);
    EXPECT_EQ(result.best_angle_rad, legacy.best_angle_rad);
    ASSERT_TRUE(result.gradient_xy); ASSERT_TRUE(legacy.gradient_xy);
    EXPECT_TRUE(result.gradient_xy->isApprox(*legacy.gradient_xy, 0.));
    ASSERT_TRUE(result.gradient_covariance); ASSERT_TRUE(legacy.gradient_covariance);
    EXPECT_TRUE(result.gradient_covariance->isApprox(*legacy.gradient_covariance, 0.));
    const auto& cue = result.diagnostics["raw_gradient_cue"];
    EXPECT_TRUE(cue["usable"].asBool()); EXPECT_EQ(cue["source"].asString(), "grid_sum");
    EXPECT_FALSE(cue["validated_peer_bearing"].asBool()); EXPECT_FALSE(cue["statistical_gates_used"].asBool());
    EXPECT_EQ(cue["vector_xy"], result.diagnostics["grid_sum_xy"]);
  }
}

TEST(RssiRawGrid, TwoActualCollinearLocationsMayGiveRawVectorNotConfidence) {
  auto samples = measurements(); samples.resize(2);
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  const auto result = sr::inferGridDirection(samples, 11.1, raw);
  uniform(result);
  EXPECT_TRUE(has(result, "too_few_distinct_locations"));
  EXPECT_TRUE(has(result, "rank_deficient_position_design"));
  EXPECT_FALSE(result.gradient_covariance); EXPECT_TRUE(result.diagnostic_angle_probability.empty());
  const auto& cue = result.diagnostics["raw_gradient_cue"];
  EXPECT_TRUE(cue["usable"].asBool()); EXPECT_EQ(cue["source"].asString(), "grid_sum");
  EXPECT_EQ(cue["used_rf_ids"].size(), 2u);
}

TEST(RssiRawGrid, MovingPeerUsesExistingContinuousContextNoStationaryAttribution) {
  auto samples = measurements();
  for (std::size_t i = 0; i < samples.size(); ++i) {
    samples[i].peer_xy.x() += .2*i;
    samples[i].continuity_context_id = "both-live-pose-streams";
    samples[i].stationary_segment_id = "moving-" + std::to_string(i);
  }
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  sr::GradientConfig validity; validity.allow_moving_peer_cue = true;
  const auto result = sr::inferGridDirection(samples, 18.1, raw, validity);
  EXPECT_TRUE(result.diagnostics["raw_gradient_cue"]["usable"].asBool());
  EXPECT_EQ(result.history.size(), 9u);
  EXPECT_FALSE(result.diagnostics["raw_gradient_cue"]["validated_peer_bearing"].asBool());
  EXPECT_TRUE(result.diagnostics["moving_peer_cue"]["peer_motion_present_at_RF_samples"].asBool());
}

TEST(RssiRawGrid, ExistingRecentTrendOnlyWhenGridCannotBeComputed) {
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  raw.update_radius_m = .1; // No complete 0.5m central-difference stencil.
  auto samples = measurements(); samples.resize(2);
  const auto result = sr::inferGridDirection(samples, 11.1, raw);
  uniform(result);
  EXPECT_TRUE(has(result, "grid_no_supported_central_differences_in_window"));
  const auto& cue = result.diagnostics["raw_gradient_cue"];
  EXPECT_TRUE(cue["usable"].asBool()); EXPECT_EQ(cue["source"].asString(), "recent_trend");
  EXPECT_EQ(cue["vector_xy"], result.diagnostics["recent_trend_xy"]);
  EXPECT_EQ(cue["recent_trend_pair_count"].asInt(), 1);
}

TEST(RssiRawGrid, ZeroGridDoesNotSwitchToNonzeroTrend) {
  auto guarded = sr::inferDirection(measurements({0., 0.}), 18.1);
  // Explicit constructed diagnostic decoy: Grid calculation must take priority.
  guarded.diagnostics["recent_trend_xy"][0] = 1.;
  guarded.diagnostics["recent_trend_xy"][1] = 2.;
  guarded.diagnostics["recent_trend_pair_count"] = 8;
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  const auto result = sr::inferGridDirection(guarded, raw);
  const auto& cue = result.diagnostics["raw_gradient_cue"];
  EXPECT_FALSE(cue["usable"].asBool()); EXPECT_EQ(cue["source"].asString(), "grid_sum");
  EXPECT_EQ(cue["reason"].asString(), "zero_grid_sum_TARE_fallback");
  EXPECT_TRUE(cue["angle_rad"].isNull()); uniform(result);
}

TEST(RssiRawGrid, RFGapDoesNotEraseGridOrInventNewMeasurements) {
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  const auto samples = measurements();
  const auto reference = sr::inferGridDirection(samples, 18.1, raw);
  ASSERT_TRUE(reference.diagnostics["raw_gradient_cue"]["usable"].asBool());
  for (const double age : {4.999, 5., 5.001, 30., 120.}) {
    const auto result = sr::inferGridDirection(samples, 18. + age, raw);
    EXPECT_EQ(result.status, reference.status);
    EXPECT_FALSE(has(result, "RF_source_stale"));
    EXPECT_FALSE(result.config.enforce_source_age_limit);
    EXPECT_FALSE(result.diagnostics["source_age_limit_enforced"].asBool());
    EXPECT_NEAR(result.diagnostics["source_age_s"].asDouble(), age, 1.e-12);
    EXPECT_EQ(result.source_stamp_s, reference.source_stamp_s);
    EXPECT_EQ(result.used_rf_ids, reference.used_rf_ids);
    EXPECT_EQ(result.diagnostics["grid_cells"], reference.diagnostics["grid_cells"]);
    EXPECT_EQ(result.diagnostics["grid_sum_xy"], reference.diagnostics["grid_sum_xy"]);
    EXPECT_TRUE(result.diagnostics["raw_gradient_cue"]["usable"].asBool());
    EXPECT_EQ(result.diagnostics["raw_gradient_cue"]["vector_xy"],
              reference.diagnostics["raw_gradient_cue"]["vector_xy"]);
  }
  // This is an explicit Raw policy change, not a relaxation of legacy modes.
  EXPECT_EQ(sr::inferGridDirection(samples, 23.001).status, "STALE");
}

TEST(RssiRawGrid, OneLocationMalformedAndUnknownLiveFailuresRemainBlocked) {
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  auto single = measurements(); single.resize(1);
  EXPECT_FALSE(sr::inferGridDirection(single, 10.1, raw).diagnostics["raw_gradient_cue"]["usable"].asBool());
  auto invalid = measurements(); invalid.back().rssi_dbm = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sr::inferGridDirection(invalid, 18.1, raw).diagnostics["raw_gradient_cue"]["usable"].asBool());
  for (const auto* failure : {"current_local_pose_stale_or_noncausal", "current_pose_continuity_differs_from_RF_context",
        "causal_RF_matched_local_poses_unavailable", "unknown_future_safety_guard"}) {
    auto guarded = sr::inferDirection(measurements(), 18.1);
    guarded.status = "INSUFFICIENT"; guarded.reasons.push_back(failure);
    const auto result = sr::inferGridDirection(guarded, raw);
    EXPECT_FALSE(result.diagnostics["raw_gradient_cue"]["usable"].asBool()) << failure;
    EXPECT_TRUE(result.diagnostics["raw_gradient_cue"]["vector_xy"].isNull());
  }
}

TEST(RssiRawGrid, InvalidAggregationCenterCannotTriggerTrendFallback) {
  const auto guarded = sr::inferDirection(measurements(), 18.1);
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  for (const auto& center : {Eigen::Vector2d(100., 100.), Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 0.)}) {
    const auto result = sr::inferGridDirection(guarded, raw, center);
    EXPECT_FALSE(result.diagnostics["raw_gradient_cue"]["usable"].asBool());
    EXPECT_EQ(result.diagnostics["raw_gradient_cue"]["reason"].asString(), "grid_current_center_invalid_or_outside_local_radius");
  }
}

TEST(RssiRawGrid, GlSDisagreementAndWeakSignalNotUsedAsRawDecisionGate) {
  auto guarded = sr::inferDirection(measurements({.03, .01}), 18.1);
  guarded.diagnostic_angle_rad = -2.;
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  const auto result = sr::inferGridDirection(guarded, raw);
  uniform(result);
  EXPECT_TRUE(has(result, "grid_GLS_direction_disagreement"));
  EXPECT_TRUE(has(result, "grid_sum_not_significant_at_configured_confidence"));
  EXPECT_TRUE(result.diagnostics["raw_gradient_cue"]["usable"].asBool());
}

TEST(RssiRawGrid, AbsoluteOffsetAndSessionSegmentationUnchanged) {
  sr::GridConfig raw; raw.raw_gradient_guidance = true;
  const auto reference = sr::inferGridDirection(measurements(), 18.1, raw);
  const auto shifted = sr::inferGridDirection(measurements({3., 1.5}, 10000.), 18.1, raw);
  EXPECT_EQ(reference.diagnostics["raw_gradient_cue"]["vector_xy"], shifted.diagnostics["raw_gradient_cue"]["vector_xy"]);
  auto samples = measurements(); samples.back().source_session = "new-session";
  const auto segmented = sr::inferGridDirection(samples, 18.1, raw);
  EXPECT_FALSE(segmented.diagnostics["raw_gradient_cue"]["usable"].asBool());
  EXPECT_EQ(segmented.diagnostics["raw_gradient_cue"]["used_rf_ids"].size(), 1u);
}
