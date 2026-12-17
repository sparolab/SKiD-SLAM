#include "hexplore_rf_exploration/rssi_gradient.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

namespace rssi = hexplore_rf_exploration::rssi;
namespace {
constexpr double kPi = 3.14159265358979323846;

std::vector<rssi::GradientSample> grid(Eigen::Vector2d gradient = {3., 1.5}, double offset = -70.) {
  std::vector<rssi::GradientSample> values;
  for (double x : {-1., 0., 1.}) for (double y : {-1., 0., 1.}) {
    rssi::GradientSample s;
    s.rf_id = "rf-" + std::to_string(values.size()); s.tx_id = "B"; s.rx_id = "A";
    s.source_session = "measured-run-1"; s.stationary_segment_id = "B-hold-1";
    s.source_stamp_s = 10. + values.size(); s.receipt_stamp_s = s.source_stamp_s + .01;
    s.own_source_stamp_s = s.peer_source_stamp_s = s.source_stamp_s - .05;
    s.own_xy = {x, y}; s.peer_xy = {8., -4.}; s.peer_yaw_rad = .2;
    s.rssi_dbm = offset + gradient.dot(s.own_xy);
    s.own_frame = {"A/map", 2, 1.}; s.peer_frame = {"B/map", 7, 2.};
    values.push_back(s);
  }
  return values;
}

bool hasReason(const rssi::DirectionResult& r, const std::string& reason) {
  return std::find(r.reasons.begin(), r.reasons.end(), reason) != r.reasons.end();
}

void uniform(const rssi::DirectionResult& r, const std::string& status = "INSUFFICIENT") {
  EXPECT_EQ(r.status, status);
  EXPECT_FALSE(r.best_angle_rad.has_value()); EXPECT_DOUBLE_EQ(r.directional_resultant, 0.);
  ASSERT_EQ(r.angle_probability.size(), 36u);
  for (double p : r.angle_probability) EXPECT_DOUBLE_EQ(p, 1. / 36.);
  Json::CharReaderBuilder reader; std::string errors; Json::Value parsed;
  const auto encoded = rssi::directionResultJson(r);
  std::unique_ptr<Json::CharReader> parser(reader.newCharReader());
  EXPECT_TRUE(parser->parse(encoded.data(), encoded.data() + encoded.size(), &parsed, &errors)) << errors;
}

void addBoth(rssi::DirectedRssiHistory& history, double stamp, const Eigen::Vector2d& a,
             const Eigen::Vector2d& b = Eigen::Vector2d::Zero(), std::uint64_t epoch = 1) {
  rssi::LocalPose own;
  own.robot_id = "A"; own.frame = {"A/map", epoch, 0.};
  own.source_stamp_s = stamp; own.receipt_stamp_s = stamp + .001; own.xy = a;
  EXPECT_TRUE(history.addPose(own));
  auto peer = own; peer.robot_id = "B"; peer.frame.frame_id = "B/map"; peer.xy = b;
  EXPECT_TRUE(history.addPose(peer));
}

rssi::DirectedMeasurement measurement(double stamp, double power, std::string tx = "B", std::string rx = "A") {
  rssi::DirectedMeasurement m;
  m.rf_id = tx + "-" + rx + "-" + std::to_string(stamp); m.tx_id = tx; m.rx_id = rx;
  m.source_session = "actual-run-1"; m.source_stamp_s = stamp;
  m.receipt_stamp_s = stamp + .01; m.rssi_dbm = power;
  return m;
}

void feedGrid(rssi::DirectedRssiHistory& history, bool actual_reverse = false) {
  const auto data = grid();
  Eigen::Vector2d previous = data.front().own_xy;
  for (int tick = 0; tick <= 10; ++tick) addBoth(history, tick * .1, previous);
  for (int i = 0; i < int(data.size()); ++i) {
    const double t = 2. + i;
    for (int tick = 1; tick <= 10; ++tick) {
      const double fraction = tick / 10.;
      addBoth(history, t - 1. + fraction, previous + fraction * (data[i].own_xy - previous));
    }
    ASSERT_TRUE(history.addMeasurement(measurement(t, data[i].rssi_dbm)));
    if (actual_reverse) {
      ASSERT_TRUE(history.addMeasurement(measurement(t, -83. - .25 * i, "A", "B")));
    }
    previous = data[i].own_xy;
  }
}
} // namespace

TEST(RssiGradient, DisabledRFAgeLimitPreservesHistoryAndReportsActualAge) {
  rssi::GradientConfig config; config.enforce_source_age_limit = false;
  const auto data = grid();
  const auto reference = rssi::inferDirection(data, 18.1, config);
  for (const double now : {23., 23.001, 48., 138.}) {
    const auto result = rssi::inferDirection(data, now, config);
    EXPECT_EQ(result.status, reference.status);
    ASSERT_TRUE(result.gradient_xy); ASSERT_TRUE(reference.gradient_xy);
    EXPECT_TRUE(result.gradient_xy->isApprox(*reference.gradient_xy, 0.));
    EXPECT_EQ(result.used_rf_ids, reference.used_rf_ids);
    EXPECT_EQ(result.source_stamp_s, reference.source_stamp_s);
    EXPECT_DOUBLE_EQ(result.diagnostics["source_age_s"].asDouble(), now - 18.);
    EXPECT_FALSE(hasReason(result, "RF_source_stale"));
  }
  // The RF-age policy must not disable live odometry freshness safeguards.
  rssi::DirectedRssiHistory history(config); feedGrid(history);
  const auto stale_pose = history.estimate("A", "B", 16.);
  EXPECT_FALSE(stale_pose.identifiable());
  EXPECT_TRUE(hasReason(stale_pose, "current_local_pose_stale_or_noncausal"));
}

namespace {
rssi::GradientConfig fixedConfig() {
  rssi::GradientConfig config;
  config.rf_source_mode = "fixed_anchor"; config.rf_source_id = "anchor_1";
  return config;
}
void feedFixedGrid(rssi::DirectedRssiHistory& history, const std::string& receiver = "A") {
  const auto data = grid();
  for (std::size_t i = 0; i < data.size(); ++i) {
    const double stamp = 10. + .2 * i;
    rssi::LocalPose own; own.robot_id = receiver; own.frame = {receiver + "/map", 1, 1.};
    own.source_stamp_s = stamp; own.receipt_stamp_s = stamp + .001;
    own.xy = data[i].own_xy; ASSERT_TRUE(history.addPose(own));
    auto m = measurement(stamp, data[i].rssi_dbm, "anchor_1", receiver);
    m.tx_source_type = "fixed_anchor"; ASSERT_TRUE(history.addMeasurement(m));
  }
}
}

TEST(RssiGradient, FixedAnchorUsesOnlyActualReceiverLocalPosesAndNoTransmitterPose) {
  rssi::DirectedRssiHistory history(fixedConfig());
  feedFixedGrid(history);
  const auto result = history.estimate("A", "anchor_1", 11.7);
  ASSERT_TRUE(result.identifiable()) << rssi::directionResultJson(result);
  ASSERT_TRUE(result.gradient_xy); EXPECT_NEAR(result.gradient_xy->x(), 3., 1.e-12);
  EXPECT_NEAR(result.gradient_xy->y(), 1.5, 1.e-12);
  EXPECT_EQ(result.tx_source_type, "fixed_anchor"); EXPECT_EQ(result.tx_id, "anchor_1");
  EXPECT_TRUE(result.stationary_segment_id.empty()); EXPECT_FALSE(result.continuity_context_id.empty());
  EXPECT_FALSE(result.diagnostics["peer_motion_guard_applied"].asBool());
  EXPECT_FALSE(result.diagnostics["streaming_history"]["transmitter_pose_required"].asBool());
  EXPECT_TRUE(result.diagnostics["peer_spatial_excursion_bound_m"].isNull());
  const auto json = rssi::directionResultValue(result);
  EXPECT_EQ(json["rf_source_mode"].asString(), "fixed_anchor");
  EXPECT_TRUE(json["reference"]["peer_frame"].isNull());
  for (const auto& row : json["history"]) {
    EXPECT_TRUE(row["peer_xy"].isNull()); EXPECT_TRUE(row["peer_frame"].isNull());
    EXPECT_TRUE(row["peer_yaw_rad"].isNull()); EXPECT_TRUE(row["peer_source_stamp_s"].isNull());
    EXPECT_EQ(row["tx_id"].asString(), "anchor_1"); EXPECT_EQ(row["rx_id"].asString(), "A");
  }
  EXPECT_TRUE(history.samples("anchor_1", "A").empty());
  EXPECT_TRUE(history.samples("B", "anchor_1").empty());
}

TEST(RssiGradient, FixedAnchorRejectsMixedPeerWrongIdentityAndMissingSourceType) {
  rssi::DirectedRssiHistory history(fixedConfig()); feedFixedGrid(history);
  std::string reason;
  EXPECT_FALSE(history.addMeasurement(measurement(11.7, -22.), &reason));
  EXPECT_EQ(reason, "RF_source_contract_mismatch");
  EXPECT_TRUE(history.samples("A", "B").empty());
  EXPECT_TRUE(history.estimate("A", "anchor_1", 11.7).identifiable());
  auto wrong = measurement(11.7, -22., "anchor_2", "A"); wrong.tx_source_type = "fixed_anchor";
  EXPECT_FALSE(history.addMeasurement(wrong, &reason)); EXPECT_TRUE(history.samples("A", "anchor_2").empty());
  auto missing = measurement(11.7, -22., "anchor_1", "A"); missing.tx_source_type.clear();
  EXPECT_FALSE(history.addMeasurement(missing, &reason));
  EXPECT_TRUE(history.samples("A", "anchor_1").empty());
  EXPECT_TRUE(hasReason(history.estimate("A", "anchor_1", 11.7), "RF_source_contract_mismatch"));
  EXPECT_THROW(rssi::DirectedRssiHistory([] {auto c=fixedConfig(); c.rf_source_id.clear(); return c;}()), std::invalid_argument);
  EXPECT_THROW(rssi::DirectedRssiHistory([] {auto c=fixedConfig(); c.allow_moving_peer_cue=true; return c;}()), std::invalid_argument);
}

TEST(RssiGradient, FixedAnchorReceiverOriginsAndContinuityAreIndependent) {
  rssi::DirectedRssiHistory history(fixedConfig()); feedFixedGrid(history, "A"); feedFixedGrid(history, "B");
  history.invalidateRobot("A", "origin_frame_changed");
  EXPECT_FALSE(history.estimate("A", "anchor_1", 11.7).identifiable());
  EXPECT_TRUE(history.estimate("B", "anchor_1", 11.7).identifiable());
  // Unrelated moving peers (even the other receiver) are never anchor poses.
  rssi::LocalPose own; own.robot_id="B"; own.frame={"B/map", 1, 1.};
  own.source_stamp_s=12.2; own.receipt_stamp_s=12.201;
  EXPECT_TRUE(history.addPose(own));
  EXPECT_TRUE(hasReason(history.estimate("B", "anchor_1", 12.21), "current_pose_continuity_differs_from_RF_context"));
}

TEST(RssiGradient, FixedAnchorOfflineValidationDoesNotInventPeerStationarity) {
  rssi::DirectedRssiHistory history(fixedConfig()); feedFixedGrid(history);
  auto data = history.samples("A", "anchor_1");
  EXPECT_TRUE(rssi::inferDirection(data, 11.7, fixedConfig()).identifiable());
  data.back().tx_source_type="moving_peer";
  EXPECT_FALSE(rssi::inferDirection(data, 11.7, fixedConfig()).identifiable());
  EXPECT_FALSE(rssi::inferDirection(history.samples("A", "anchor_1"), 11.7).identifiable());
}

TEST(RssiGradient, StrongTwoDimensionalGradientAndTypedJSON) {
  const auto r = rssi::inferDirection(grid());
  ASSERT_TRUE(r.identifiable()) << rssi::directionResultJson(r);
  ASSERT_TRUE(r.gradient_xy); EXPECT_NEAR(r.gradient_xy->x(), 3., 1.e-12); EXPECT_NEAR(r.gradient_xy->y(), 1.5, 1.e-12);
  ASSERT_TRUE(r.best_angle_rad); EXPECT_NEAR(*r.best_angle_rad, std::atan2(1.5, 3.), 1.e-12);
  EXPECT_NEAR(std::accumulate(r.angle_probability.begin(), r.angle_probability.end(), 0.), 1., 1.e-12);
  EXPECT_GT(r.directional_resultant, .9); EXPECT_EQ(r.diagnostics["used_count"].asInt(), 9);
  EXPECT_GT(r.diagnostics["gradient_significance_threshold"].asDouble(), 5.99);
  const auto json = rssi::directionResultValue(r);
  EXPECT_TRUE(json["gradient_xy"][0].isDouble()); EXPECT_TRUE(json["history"][0]["own_frame"]["origin_epoch"].isUInt64());
  EXPECT_FALSE(json["diagnostics"]["model_assumptions"]["ground_truth_used"].asBool());
  EXPECT_FALSE(json["diagnostics"]["model_assumptions"]["noise_floor_calibrated"].asBool());
}

TEST(RssiGradient, OffsetInvariantWithoutPowerOrRangeThreshold) {
  const auto baseline = rssi::inferDirection(grid());
  for (double offset : {-1000., 0., 10000.}) {
    const auto r = rssi::inferDirection(grid({3., 1.5}, offset));
    ASSERT_TRUE(r.identifiable()); ASSERT_TRUE(r.gradient_xy); ASSERT_TRUE(r.gradient_covariance);
    EXPECT_LT((*r.gradient_xy - *baseline.gradient_xy).norm(), 1.e-10);
    EXPECT_LT((*r.gradient_covariance - *baseline.gradient_covariance).norm(), 1.e-10);
    EXPECT_EQ(r.angle_probability, baseline.angle_probability);
  }
}

TEST(RssiGradient, CollinearTrendCannotBecomeTwoDimensionalBearing) {
  auto data = grid();
  for (int i = 0; i < int(data.size()); ++i) { data[i].own_xy = {i * .4, 0.}; data[i].rssi_dbm = -70. + 3. * i * .4; }
  const auto r = rssi::inferDirection(data);
  uniform(r); EXPECT_EQ(r.diagnostics["design_rank"].asInt(), 2);
  EXPECT_TRUE(r.diagnostic_angle_rad); EXPECT_NEAR(*r.diagnostic_angle_rad, 0., 1.e-12);
  EXPECT_FALSE(r.gradient_covariance); EXPECT_TRUE(r.diagnostic_angle_probability.empty());
  EXPECT_TRUE(hasReason(r, "rank_deficient_position_design"));
  EXPECT_GT(r.diagnostics["recent_trend_xy"][0].asDouble(), 2.99);
  EXPECT_NEAR(r.diagnostics["recent_trend_xy"][1].asDouble(), 0., 1.e-12);
  EXPECT_EQ(r.diagnostics["recent_trend_pair_count"].asInt(), 8);
  EXPECT_EQ(r.diagnostics["recent_trend_semantics"].asString(), "projected_motion_trend_not_2D_peer_bearing");
  EXPECT_FALSE(r.diagnostics["recent_trend_used_for_guidance"].asBool());
}

TEST(RssiGradient, WeakAndContradictorySignalsStayUnidentified) {
  for (const auto& gradient : {Eigen::Vector2d(.05, .02), Eigen::Vector2d::Zero().eval()}) {
    const auto r = rssi::inferDirection(grid(gradient)); uniform(r);
    EXPECT_TRUE(hasReason(r, "gradient_not_significant_at_configured_confidence"));
    EXPECT_EQ(r.diagnostic_angle_probability.size(), 36u);
  }
  auto contradictory = grid();
  for (int i = 0; i < int(contradictory.size()); ++i) contradictory[i].rssi_dbm += i % 2 ? -8. : 8.;
  const auto r = rssi::inferDirection(contradictory); uniform(r);
  EXPECT_TRUE(hasReason(r, "local_linear_fit_inconsistent_with_assumed_noise"));
}

TEST(RssiGradient, DuplicateMeasurementsAndNearLocationsAddNoEvidence) {
  auto data = grid(), repeated = data;
  for (int i = 0; i < 30; ++i) repeated.insert(repeated.end(), data.begin(), data.end());
  const auto once = rssi::inferDirection(data), many = rssi::inferDirection(repeated);
  EXPECT_EQ(many.angle_probability, once.angle_probability); EXPECT_EQ(many.diagnostics["used_count"].asInt(), 9);
  EXPECT_EQ(many.diagnostics["duplicate_rf_count"].asInt(), 270);
  for (int i = 0; i < int(data.size()); ++i) data[i].own_xy = {i * .01, 0.};
  const auto r = rssi::inferDirection(data); uniform(r); EXPECT_EQ(r.diagnostics["used_count"].asInt(), 1);
}

TEST(RssiGradient, EffectiveSpatialEvidenceUsesFixedCorrelationAssumption) {
  const auto correlated = rssi::inferDirection(grid());
  rssi::GradientConfig independent_config; independent_config.correlation_fraction = 0.;
  const auto independent = rssi::inferDirection(grid(), std::nullopt, independent_config);
  EXPECT_LT(correlated.diagnostics["effective_spatial_locations"].asDouble(), 9.);
  EXPECT_DOUBLE_EQ(independent.diagnostics["effective_spatial_locations"].asDouble(), 9.);
  rssi::GradientConfig demanding; demanding.minimum_effective_locations = 9.;
  const auto r = rssi::inferDirection(grid(), std::nullopt, demanding); uniform(r);
  EXPECT_TRUE(hasReason(r, "insufficient_effective_spatial_evidence"));
}

TEST(RssiGradient, PeerTranslationRotationAndYawWrap) {
  auto data = grid(); data[2].peer_xy.x() += .09;
  uniform(rssi::inferDirection(data), "PEER_MOVING");
  data = grid(); data[2].peer_yaw_rad += .09;
  uniform(rssi::inferDirection(data), "PEER_MOVING");
  data = grid();
  for (int i = 0; i < int(data.size()); ++i) { data[i].peer_yaw_rad = i % 2 ? kPi - .01 : -kPi + .01; data[i].peer_xy = {-800., 1234.}; }
  const auto r = rssi::inferDirection(data); EXPECT_TRUE(r.identifiable());
  EXPECT_NEAR(r.diagnostics["peer_yaw_excursion_rad"].asDouble(), .02, 1.e-12);
}

TEST(RssiGradient, SegmentOriginAndSourceSessionResetPriorEvidence) {
  for (int kind = 0; kind < 3; ++kind) {
    auto data = grid();
    if (kind == 0) data.back().stationary_segment_id = "new-hold";
    if (kind == 1) data.back().own_frame.origin_epoch += 1;
    if (kind == 2) data.back().source_session = "new-run";
    const auto r = rssi::inferDirection(data); uniform(r);
    EXPECT_EQ(r.diagnostics["used_count"].asInt(), 1);
  }
}

TEST(RssiGradient, StaleSourceCannotBeMadeFreshByReceipt) {
  auto data = grid(); for (auto& s : data) s.receipt_stamp_s = 40.;
  uniform(rssi::inferDirection(data, 40.), "STALE");
}

TEST(RssiGradient, MalformedPosesFramesAndConflictingIDsFailClosed) {
  for (int kind = 0; kind < 5; ++kind) {
    auto data = grid(); auto bad = data.front();
    if (kind == 0) bad.rssi_dbm = std::numeric_limits<double>::quiet_NaN();
    if (kind == 1) bad.own_source_stamp_s = bad.source_stamp_s + .1;
    if (kind == 2) bad.peer_source_stamp_s = bad.source_stamp_s - 1.;
    if (kind == 3) bad.own_frame.frame_id.clear();
    if (kind == 4) bad.rssi_dbm = 999.;
    data.push_back(bad); const auto r = rssi::inferDirection(data); uniform(r);
    EXPECT_TRUE(hasReason(r, "malformed_or_noncausal_samples"));
  }
  uniform(rssi::inferDirection({}, 10.));
  uniform(rssi::inferDirection(grid(), std::numeric_limits<double>::quiet_NaN()));
  rssi::GradientConfig invalid; invalid.correlation_fraction = 1.;
  EXPECT_THROW(rssi::inferDirection(grid(), std::nullopt, invalid), std::invalid_argument);
}

TEST(RssiGradientHistory, ActualOneWayLinkDoesNotCreateReverseMeasurements) {
  rssi::DirectedRssiHistory history; feedGrid(history);
  const auto a = history.estimate("A", "B", 10.01);
  ASSERT_TRUE(a.identifiable()) << rssi::directionResultJson(a);
  EXPECT_EQ(a.tx_id, "B"); EXPECT_EQ(a.rx_id, "A");
  EXPECT_EQ(history.samples("A", "B").size(), 9u); EXPECT_TRUE(history.samples("B", "A").empty());
  const auto b = history.estimate("B", "A", 10.01); uniform(b);
  EXPECT_TRUE(hasReason(b, "no_actual_directed_RF_measurements"));
}

TEST(RssiGradientHistory, RealBidirectionalLinksRetainDistinctRSSIAndMovementConditions) {
  rssi::DirectedRssiHistory history; feedGrid(history, true);
  EXPECT_TRUE(history.estimate("A", "B", 10.01).identifiable());
  uniform(history.estimate("B", "A", 10.01), "PEER_MOVING");
  const auto forward = history.samples("A", "B"), reverse = history.samples("B", "A");
  ASSERT_EQ(reverse.size(), 9u);
  EXPECT_DOUBLE_EQ(reverse.back().rssi_dbm, -85.);
  EXPECT_NE(reverse.back().rssi_dbm, forward.back().rssi_dbm);
  EXPECT_EQ(reverse.back().own_frame.frame_id, "B/map");
}

TEST(RssiGradientHistory, BothMovingImmediatelyDisableGuidanceWithoutRFOrCorrection) {
  rssi::DirectedRssiHistory history; feedGrid(history, true);
  addBoth(history, 10.1, {1.2, 1.}, {.2, 0.});
  uniform(history.estimate("A", "B", 10.11), "PEER_MOVING");
  uniform(history.estimate("B", "A", 10.11), "PEER_MOVING");
}

TEST(RssiGradientHistory, BetweenRFDepartureAndReturnIsNotStationary) {
  rssi::DirectedRssiHistory history; feedGrid(history);
  addBoth(history, 10.1, {1., 1.}, {.2, 0.});
  addBoth(history, 10.2, {1., 1.}, {0., 0.});
  ASSERT_TRUE(history.addMeasurement(measurement(10.2, -65.5)));
  const auto r = history.estimate("A", "B", 10.21); uniform(r, "PEER_MOVING");
  EXPECT_TRUE(hasReason(r, "peer_motion_detected_in_odometry"));
  EXPECT_EQ(r.diagnostics["used_count"].asInt(), 1);
}

TEST(RssiGradientHistory, GapsAndOriginInvalidationsCannotReusePriorGuidance) {
  rssi::DirectedRssiHistory history; feedGrid(history, true);
  addBoth(history, 11., {1., 1.});
  const auto gap = history.estimate("A", "B", 11.01); uniform(gap);
  EXPECT_TRUE(hasReason(gap, "peer_stationarity_not_confirmed_for_current_RF_segment"));
  addBoth(history, 11.1, {1., 1.}, {0., 0.}, 2);
  EXPECT_TRUE(history.samples("A", "B").empty()); EXPECT_TRUE(history.samples("B", "A").empty());
  uniform(history.estimate("A", "B", 11.11));
  history.invalidateRobot("A", "explicit_bad_origin");
  uniform(history.estimate("A", "B", 11.11));
}

TEST(RssiGradientHistory, DelayedRFNeedsCausalAvailablePosesAndFreshCurrentPoses) {
  rssi::DirectedRssiHistory history; feedGrid(history);
  uniform(history.estimate("A", "B", 11.), "STALE");
  std::string reason;
  EXPECT_FALSE(history.addMeasurement(measurement(11., -65.5), &reason));
  EXPECT_EQ(reason, "causal_RF_matched_local_poses_unavailable");
  uniform(history.estimate("A", "B", 11.01));
}

TEST(RssiGradientHistory, RFRunResetAndBoundedStorage) {
  rssi::HistoryConfig limits; limits.maximum_rf_samples_per_link = 4;
  rssi::DirectedRssiHistory history({}, limits); feedGrid(history);
  EXPECT_EQ(history.samples("A", "B").size(), 4u);
  addBoth(history, 10.1, {1., 1.});
  auto newer = measurement(10.1, -65.); newer.source_session = "actual-run-2";
  EXPECT_TRUE(history.addMeasurement(newer)); EXPECT_EQ(history.samples("A", "B").size(), 1u);
  auto rollback = measurement(10.2, -65.); std::string reason;
  EXPECT_FALSE(history.addMeasurement(rollback, &reason)); EXPECT_EQ(reason, "retired_RF_source_session");
}

TEST(RssiGradientHistory, RetrogradeAndConflictingPoseInputsFailClosed) {
  rssi::DirectedRssiHistory history; feedGrid(history);
  rssi::LocalPose pose;
  pose.robot_id = "A"; pose.frame = {"A/map", 1, 0.}; pose.source_stamp_s = 9.;
  pose.receipt_stamp_s = 10.1; pose.xy = {1., 1.}; std::string reason;
  EXPECT_FALSE(history.addPose(pose, &reason)); EXPECT_EQ(reason, "retrograde_pose_source");
  pose.source_stamp_s = 10.; pose.xy = {9., 9.};
  EXPECT_FALSE(history.addPose(pose, &reason)); EXPECT_EQ(reason, "conflicting_pose_source");
  EXPECT_TRUE(history.samples("A", "B").empty()); uniform(history.estimate("A", "B", 10.11));
}

namespace {
std::vector<rssi::GradientSample> mixedGrid(Eigen::Vector2d g = {3., 1.5}) {
  auto data = grid(g);
  // Same actual synthetic coordinates, non-raster temporal order: time is not
  // exactly an affine function of X/Y. This is a constructed unit fixture.
  const std::vector<int> order{0, 8, 2, 6, 4, 1, 7, 3, 5};
  auto original = data;
  for (std::size_t i = 0; i < data.size(); ++i) {
    data[i] = original[order[i]];
    data[i].source_stamp_s = 10. + i;
    data[i].receipt_stamp_s = data[i].source_stamp_s + .01;
    data[i].own_source_stamp_s = data[i].peer_source_stamp_s = data[i].source_stamp_s - .05;
    data[i].peer_xy = {8. + .2 * i, -4.};
    data[i].stationary_segment_id = "moving-segment-" + std::to_string(i);
    data[i].continuity_context_id = "actual-continuous-poses-context";
  }
  return data;
}
rssi::GradientConfig movingConfig() { rssi::GradientConfig c; c.allow_moving_peer_cue = true; return c; }
void noMovingCue(const rssi::DirectionResult& r) {
  EXPECT_DOUBLE_EQ(r.cue_weight, 0.);
  const auto& cue = r.diagnostics["moving_peer_cue"];
  EXPECT_DOUBLE_EQ(cue["weight"].asDouble(), 0.); EXPECT_FALSE(cue["usable"].asBool());
  EXPECT_TRUE(cue["angle_rad"].isNull());
  ASSERT_EQ(cue["angle_probability"].size(), 36u);
  for (const auto& p : cue["angle_probability"]) EXPECT_DOUBLE_EQ(p.asDouble(), 1. / 36.);
}
} // namespace

TEST(RssiMovingPeerCue, OptInCollectsAcrossMotionButDoesNotChangeLegacyOrNoise) {
  auto data = mixedGrid();
  const auto legacy = rssi::inferDirection(data);
  uniform(legacy); EXPECT_EQ(legacy.history.size(), 1u); noMovingCue(legacy);
  const auto r = rssi::inferDirection(data, std::nullopt, movingConfig());
  ASSERT_TRUE(r.identifiable()) << rssi::directionResultJson(r);
  ASSERT_EQ(r.history.size(), 9u); ASSERT_TRUE(r.gradient_xy);
  EXPECT_NEAR(r.gradient_xy->x(), 3., 1.e-12); EXPECT_NEAR(r.gradient_xy->y(), 1.5, 1.e-12);
  EXPECT_GT(r.cue_weight, 0.); EXPECT_LE(r.cue_weight, .35);
  EXPECT_EQ(r.direction_kind, "mixed_motion_received_power_trend_not_peer_bearing");
  EXPECT_DOUBLE_EQ(r.config.noise_floor_db, 1.); EXPECT_DOUBLE_EQ(r.config.correlation_fraction, .75);
  EXPECT_DOUBLE_EQ(r.config.confidence_level, .95);
  EXPECT_FALSE(r.diagnostics["moving_peer_cue"]["calibrated_probability_or_peer_bearing"].asBool());
  for (auto& sample : data) sample.rssi_dbm += 200.;
  const auto shifted = rssi::inferDirection(data, std::nullopt, movingConfig());
  EXPECT_NEAR(shifted.cue_weight, r.cue_weight, 1.e-12);
  EXPECT_EQ(shifted.angle_probability, r.angle_probability);
}

TEST(RssiMovingPeerCue, WeakSignalIsOnlyBoundedDiagnosticNeverStatisticalPromotion) {
  const auto r = rssi::inferDirection(mixedGrid({.05, .02}), std::nullopt, movingConfig());
  uniform(r); EXPECT_TRUE(hasReason(r, "gradient_not_significant_at_configured_confidence"));
  EXPECT_GT(r.cue_weight, 0.); EXPECT_LT(r.cue_weight, .01);
  EXPECT_TRUE(r.diagnostics["moving_peer_cue"]["diagnostic_distribution_used"].asBool());
  EXPECT_FALSE(r.diagnostics["moving_peer_cue"]["statistical_status_promoted"].asBool());
}

TEST(RssiMovingPeerCue, CollinearContradictoryStaleAndContextFailureRemainNoCue) {
  for (int kind = 0; kind < 6; ++kind) {
    auto data = mixedGrid();
    if (kind == 0) for (int i = 0; i < int(data.size()); ++i) data[i].own_xy = {.4 * i, 0.};
    if (kind == 1) for (int i = 0; i < int(data.size()); ++i) data[i].rssi_dbm += i % 2 ? -15. : 15.;
    if (kind == 2) data.back().continuity_context_id = "new-pose-gap";
    if (kind == 3) data.back().source_session = "new-session";
    if (kind == 4) data.back().own_frame.origin_epoch++;
    const auto r = rssi::inferDirection(data, kind == 5 ? 40. : 18.01, movingConfig());
    EXPECT_FALSE(r.identifiable()); noMovingCue(r);
  }
}

TEST(RssiMovingPeerCue, ExactTimePositionConfoundingAttenuatesRatherThanInventingDirection) {
  auto data = grid();
  const auto r = rssi::inferDirection(data, std::nullopt, movingConfig());
  EXPECT_TRUE(r.identifiable()); // Existing GLS status is unchanged.
  EXPECT_NEAR(r.diagnostics["moving_peer_cue"]["own_position_predicts_time_r_squared"].asDouble(), 1., 1.e-12);
  EXPECT_LT(r.cue_weight, 1.e-12);
  EXPECT_FALSE(r.diagnostics["moving_peer_cue"]["time_position_is_new_identifiability_gate"].asBool());
}

TEST(RssiMovingPeerCue, MissingContinuityEvidenceDoesNotJoinStationarySegments) {
  auto data = mixedGrid(); for (auto& s : data) s.continuity_context_id.clear();
  const auto r = rssi::inferDirection(data, std::nullopt, movingConfig());
  EXPECT_EQ(r.history.size(), 1u); noMovingCue(r);
  data = mixedGrid();
  for (auto& s : data) s.stationary_segment_id = "same-stationary-label";
  data.back().continuity_context_id.clear();
  const auto partial = rssi::inferDirection(data, std::nullopt, movingConfig());
  EXPECT_EQ(partial.history.size(), 1u); noMovingCue(partial);
}

TEST(RssiMovingPeerCueHistory, MotionRetainsActualLinksButGapsAndFreshnessStillBlock) {
  rssi::DirectedRssiHistory history(movingConfig());
  feedGrid(history, true);
  const auto before = history.samples("A", "B"); ASSERT_EQ(before.size(), 9u);
  addBoth(history, 10.1, {1.2, 1.}, {.2, .1});
  EXPECT_NE(history.estimate("A", "B", 10.11).status, "PEER_MOVING");
  EXPECT_EQ(history.estimate("B", "A", 10.11).history.size(), 1u); // B has no spatial diversity yet.
  ASSERT_TRUE(history.addMeasurement(measurement(10.1, -65.4)));
  const auto after = history.samples("A", "B");
  EXPECT_NE(after.back().stationary_segment_id, before.back().stationary_segment_id);
  EXPECT_EQ(after.back().continuity_context_id, before.back().continuity_context_id);
  addBoth(history, 11., {1.2, 1.}, {.2, .1});
  const auto gap = history.estimate("A", "B", 11.01);
  EXPECT_TRUE(hasReason(gap, "current_pose_continuity_differs_from_RF_context")); noMovingCue(gap);
  ASSERT_TRUE(history.addMeasurement(measurement(11., -65.4)));
  EXPECT_EQ(history.estimate("A", "B", 11.01).history.size(), 1u);
  noMovingCue(history.estimate("A", "B", 12.));
  addBoth(history, 11.1, {1.2, 1.}, {.2, .1}, 2);
  EXPECT_TRUE(history.samples("A", "B").empty());
}

TEST(RssiMovingPeerCueHistory, BothMovingTwoDimensionalLinksAreComputedFromDistinctActualInputs) {
  rssi::DirectedRssiHistory history(movingConfig());
  const auto data = mixedGrid();
  Eigen::Vector2d previous_a = data.front().own_xy;
  Eigen::Vector2d previous_b(-.4 * previous_a.y(), .4 * previous_a.x());
  addBoth(history, 9., previous_a, previous_b);
  for (int i = 0; i < int(data.size()); ++i) {
    const auto a = data[i].own_xy;
    const Eigen::Vector2d b(-.4 * a.y(), .4 * a.x());
    for (int tick = 1; tick <= 10; ++tick) {
      const double f = tick / 10.;
      addBoth(history, 9. + i + f, previous_a + f * (a - previous_a), previous_b + f * (b - previous_b));
    }
    ASSERT_TRUE(history.addMeasurement(measurement(10. + i, -70. + Eigen::Vector2d(3., 1.5).dot(a))));
    ASSERT_TRUE(history.addMeasurement(measurement(10. + i, -85. + Eigen::Vector2d(-6., 3.).dot(b), "A", "B")));
    previous_a = a; previous_b = b;
  }
  const auto a = history.estimate("A", "B", 18.01), b = history.estimate("B", "A", 18.01);
  ASSERT_EQ(a.history.size(), 9u); ASSERT_EQ(b.history.size(), 9u);
  EXPECT_NE(a.status, "PEER_MOVING"); EXPECT_NE(b.status, "PEER_MOVING");
  ASSERT_TRUE(a.gradient_xy); ASSERT_TRUE(b.gradient_xy);
  EXPECT_LT((*a.gradient_xy - Eigen::Vector2d(3., 1.5)).norm(), 1.e-10);
  EXPECT_LT((*b.gradient_xy - Eigen::Vector2d(-6., 3.)).norm(), 1.e-10);
  EXPECT_GT(a.cue_weight, 0.);
  // The smaller B trajectory has insufficient correlation-adjusted support;
  // computing its mixed-motion gradient must not manufacture usable guidance.
  EXPECT_TRUE(hasReason(b, "insufficient_effective_spatial_evidence")); noMovingCue(b);
  EXPECT_NE(a.history.back().rssi_dbm, b.history.back().rssi_dbm);
  noMovingCue(history.estimate("A", "B", 19.));
  auto invalid = measurement(18.1, std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(history.addMeasurement(invalid));
  EXPECT_EQ(history.samples("A", "B").size(), 9u);
}
