#include "hexplore_rf_exploration/rssi_grid.hpp"
#include "hexplore_rf_exploration/rssi_viewpoint_cue.hpp"

#include <gtest/gtest.h>
#include <limits>

namespace sr = hexplore_rf_exploration::rssi;
namespace {
struct Fixture {
  sr::GradientConfig config;
  sr::GridConfig grid_config;
  sr::DirectionResult guarded, grid;
  sr::ViewpointCueContext context;
  Fixture() {
    config.allow_moving_peer_cue = true; config.enforce_source_age_limit = false;
    grid_config.raw_gradient_guidance = true;
    context.own_frame = {"A/map", 2, 1.}; context.peer_frame = {"B/map", 7, 2.};
    context.own_pose_fresh = context.peer_pose_fresh = context.current_rf_valid = true;
    context.current_rf_status = "VALID"; context.current_rf_session = "run";
    std::vector<sr::GradientSample> samples;
    for (double x : {-1., 0., 1.}) for (double y : {-1., 0., 1.}) {
      sr::GradientSample s;
      s.rf_id = "rf-" + std::to_string(samples.size()); s.tx_id = "B"; s.rx_id = "A";
      s.source_session = "run"; s.continuity_context_id = "continuous-A-and-B";
      s.stationary_segment_id = "moving-" + s.rf_id;
      s.source_stamp_s = 10. + samples.size(); s.receipt_stamp_s = s.source_stamp_s + .01;
      s.own_source_stamp_s = s.peer_source_stamp_s = s.source_stamp_s;
      s.own_xy = {x, y}; s.peer_xy = {4. + .1 * samples.size(), 3.};
      s.rssi_dbm = -70. + 3. * x + 1.5 * y;
      s.own_frame = context.own_frame; s.peer_frame = context.peer_frame;
      samples.push_back(s);
    }
    guarded = sr::inferDirection(samples, 18.1, config);
    grid = sr::inferGridDirection(guarded, grid_config);
  }
  void noPath() {
    context.current_rf_valid = false; context.current_rf_status = "NO_PATH";
    context.unavailable_reuse_allowed = true;
  }
};
}

TEST(RssiViewpointCue, SpatialExcitationWeightIsContinuousAndFailClosed) {
  const double reference=.05;
  EXPECT_DOUBLE_EQ(sr::spatialExcitationWeight(0., reference), 0.);
  EXPECT_NEAR(sr::spatialExcitationWeight(reference, reference), std::sqrt(.5), 1.e-12);
  EXPECT_NEAR(sr::spatialExcitationWeight(.007163612105776782, reference), .3540023940302177, 1.e-12);
  EXPECT_GT(sr::spatialExcitationWeight(.1, reference), sr::spatialExcitationWeight(.01, reference));
  EXPECT_LT(sr::spatialExcitationWeight(1., reference), 1.);
  EXPECT_DOUBLE_EQ(sr::spatialExcitationWeight(-.1, reference), 0.);
  EXPECT_DOUBLE_EQ(sr::spatialExcitationWeight(1.1, reference), 0.);
  EXPECT_DOUBLE_EQ(sr::spatialExcitationWeight(.1, 0.), 0.);
  EXPECT_DOUBLE_EQ(sr::spatialExcitationWeight(std::numeric_limits<double>::quiet_NaN(), reference), 0.);
}

TEST(RssiViewpointCue, UsesExactExistingRawVectorAndFixedWeight) {
  Fixture f; sr::ViewpointCueCache cache;
  const auto cue = cache.update(f.guarded, f.grid, f.context, 18.1);
  ASSERT_TRUE(cue["usable"].asBool()) << cue;
  EXPECT_EQ(cue["schema"].asString(), "rssi_viewpoint_cue_v1");
  EXPECT_EQ(cue["vector_xy"], f.grid.diagnostics["raw_gradient_cue"]["vector_xy"]);
  EXPECT_EQ(cue["used_rf_ids"], f.grid.diagnostics["raw_gradient_cue"]["used_rf_ids"]);
  EXPECT_EQ(cue["raw_source"].asString(), "grid_sum");
  EXPECT_DOUBLE_EQ(cue["lambda_rf"].asDouble(), .5);
  EXPECT_NEAR(cue["effective_lambda"].asDouble(), .495, 1.e-12);
  EXPECT_DOUBLE_EQ(cue["source_stamp_s"].asDouble(), 18.);
  EXPECT_FALSE(cue["statistical_gates_used"].asBool());
  EXPECT_DOUBLE_EQ(f.config.history_window_s, 30.);
  EXPECT_DOUBLE_EQ(f.config.local_radius_m, 4.);
}

TEST(RssiViewpointCue, FixedAnchorUsesSameRawGridAndDecayWithoutAnyPeerPose) {
  Fixture f;
  f.config.rf_source_mode="fixed_anchor"; f.config.rf_source_id="anchor_1";
  f.config.allow_moving_peer_cue=false;
  auto samples=f.guarded.history;
  for(auto& s:samples) {
    s.tx_id="anchor_1";s.tx_source_type="fixed_anchor";
    s.stationary_segment_id.clear();s.continuity_context_id="continuous-A-only";
    s.peer_frame={};s.peer_source_stamp_s.reset();
    s.peer_xy.setConstant(std::numeric_limits<double>::quiet_NaN());
    s.peer_yaw_rad=std::numeric_limits<double>::quiet_NaN();
  }
  f.guarded=sr::inferDirection(samples,18.1,f.config);
  f.grid=sr::inferGridDirection(f.guarded,f.grid_config);
  f.context.rf_source_mode="fixed_anchor";f.context.rf_source_id="anchor_1";
  f.context.peer_frame={};f.context.peer_pose_fresh=false;
  sr::ViewpointCueCache cache;
  const auto initial=cache.update(f.guarded,f.grid,f.context,18.1);
  ASSERT_TRUE(initial["usable"].asBool()) << initial;
  EXPECT_EQ(initial["vector_xy"],f.grid.diagnostics["raw_gradient_cue"]["vector_xy"]);
  EXPECT_EQ(initial["rf_source_id"].asString(),"anchor_1");
  EXPECT_EQ(initial["tx_source_type"].asString(),"fixed_anchor");
  EXPECT_TRUE(initial["peer_id"].isNull());EXPECT_TRUE(initial["peer_frame_id"].isNull());
  f.noPath();
  const auto held=cache.update(f.guarded,f.grid,f.context,23.);
  ASSERT_TRUE(held["usable"].asBool());EXPECT_TRUE(held["cached_direction_reused"].asBool());
  EXPECT_EQ(held["source_stamp_s"],initial["source_stamp_s"]);
  EXPECT_EQ(held["used_rf_ids"],initial["used_rf_ids"]);
  EXPECT_DOUBLE_EQ(held["effective_lambda"].asDouble(),.25);
  EXPECT_FALSE(cache.update(f.guarded,f.grid,f.context,28.001)["usable"].asBool());
  f.context.current_rf_valid=true;
  EXPECT_TRUE(cache.update(f.guarded,f.grid,f.context,18.1)["usable"].asBool());
  f.context.rf_source_id="anchor_2";
  EXPECT_FALSE(cache.update(f.guarded,f.grid,f.context,18.1)["usable"].asBool());
  f.context.rf_source_id="anchor_1";f.context.own_pose_fresh=false;
  EXPECT_FALSE(cache.update(f.guarded,f.grid,f.context,18.1)["usable"].asBool());
}

TEST(RssiViewpointCue, NoPathHoldsLastComputedDirectionAndDecaysFromLastValidRf) {
  Fixture f; sr::ViewpointCueCache cache;
  const auto original = cache.update(f.guarded, f.grid, f.context, 18.1);
  ASSERT_TRUE(original["usable"].asBool()); f.noPath();
  // Own-pose updates can recompute a different grid sum, but during NO_PATH
  // the last computed usable direction, not a fabricated new RF, is retained.
  f.grid.diagnostics["raw_gradient_cue"]["vector_xy"][0] = -999.;
  const auto held = cache.update(f.guarded, f.grid, f.context, 23.);
  ASSERT_TRUE(held["usable"].asBool()) << held;
  EXPECT_FALSE(held["current_rf_valid"].asBool());
  EXPECT_EQ(held["current_rf_status"].asString(), "NO_PATH");
  EXPECT_TRUE(held["cached_direction_reused"].asBool());
  EXPECT_EQ(held["vector_xy"], original["vector_xy"]);
  EXPECT_DOUBLE_EQ(held["source_stamp_s"].asDouble(), 18.);
  EXPECT_DOUBLE_EQ(held["source_age_s"].asDouble(), 5.);
  EXPECT_DOUBLE_EQ(held["effective_lambda"].asDouble(), .25);
  EXPECT_EQ(held["used_rf_ids"], original["used_rf_ids"]);
  const auto boundary = cache.update(f.guarded, f.grid, f.context, 28.);
  EXPECT_TRUE(boundary["usable"].asBool());
  EXPECT_DOUBLE_EQ(boundary["effective_lambda"].asDouble(), 0.);
  EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 28.001)["usable"].asBool());
}

TEST(RssiViewpointCue, RepeatedOdometryCannotRefreshRfSourceOrExpiry) {
  Fixture f; sr::ViewpointCueCache cache;
  for (double now : {18.1, 19., 23., 27.9}) {
    const auto cue = cache.update(f.guarded, f.grid, f.context, now);
    ASSERT_TRUE(cue["usable"].asBool());
    EXPECT_DOUBLE_EQ(cue["source_stamp_s"].asDouble(), 18.);
    EXPECT_NEAR(cue["effective_lambda"].asDouble(), .5 * (1. - (now - 18.) / 10.), 1.e-12);
  }
  EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 28.01)["usable"].asBool());
}

TEST(RssiViewpointCue, NoPathWithoutPreviouslyComputedCueNeverInventsDirectionOrRf) {
  Fixture f; sr::ViewpointCueCache cache; f.noPath();
  const auto history = sr::directionResultValue(f.guarded)["history"];
  const auto cue = cache.update(f.guarded, f.grid, f.context, 18.2);
  EXPECT_FALSE(cue["usable"].asBool()); EXPECT_TRUE(cue["vector_xy"].isNull());
  EXPECT_EQ(history, sr::directionResultValue(f.guarded)["history"]);
  sr::DirectionResult none;
  EXPECT_FALSE(cache.update(none, none, f.context, 18.2)["usable"].asBool());
}

TEST(RssiViewpointCue, RawStatisticalRejectionsDoNotBecomeApprovalGates) {
  Fixture f; sr::ViewpointCueCache cache;
  f.guarded.status = "INSUFFICIENT";
  f.guarded.reasons = {"rank_deficient_position_design", "gradient_not_significant_at_configured_confidence",
                       "direction_not_concentrated", "insufficient_residual_degrees_of_freedom"};
  f.grid.status = "INSUFFICIENT";
  EXPECT_TRUE(cache.update(f.guarded, f.grid, f.context, 18.1)["usable"].asBool());
}

TEST(RssiViewpointCue, HistorySafetyFailureClearsCacheAndCannotBeRevivedByNoPath) {
  for (const std::string reason : {"current_pose_continuity_differs_from_RF_context",
       "causal_RF_matched_local_poses_unavailable", "malformed_or_noncausal_samples",
       "current_pose_outside_local_estimation_radius", "future_unknown_safety_guard"}) {
    Fixture f; sr::ViewpointCueCache cache;
    ASSERT_TRUE(cache.update(f.guarded, f.grid, f.context, 18.1)["usable"].asBool()); f.noPath();
    f.guarded.reasons.push_back(reason);
    EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 18.2)["usable"].asBool()) << reason;
    f.guarded.reasons.pop_back();
    EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 18.3)["usable"].asBool()) << reason;
  }
}

TEST(RssiViewpointCue, BothLocalFramesAndOriginsAreIndependentAndRequired) {
  for (int changed : {0, 1, 2, 3}) {
    Fixture f; sr::ViewpointCueCache cache;
    ASSERT_TRUE(cache.update(f.guarded, f.grid, f.context, 18.1)["usable"].asBool()); f.noPath();
    const auto original = f.context;
    if (changed == 0) f.context.own_frame.frame_id = "B/map";
    if (changed == 1) ++f.context.own_frame.origin_epoch;
    if (changed == 2) ++f.context.peer_frame.origin_epoch;
    if (changed == 3) f.context.peer_frame.origin_source_stamp_s += 1.;
    EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 18.2)["usable"].asBool());
    f.context = original;
    EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 18.3)["usable"].asBool());
  }
}

TEST(RssiViewpointCue, StalePosesSessionResetMalformedRfAndInvalidGridCannotUseCache) {
  for (int invalid : {0, 1, 2, 3, 4}) {
    Fixture f; sr::ViewpointCueCache cache;
    ASSERT_TRUE(cache.update(f.guarded, f.grid, f.context, 18.1)["usable"].asBool()); f.noPath();
    if (invalid == 0) f.context.own_pose_fresh = false;
    if (invalid == 1) f.context.peer_pose_fresh = false;
    if (invalid == 2) f.context.current_rf_session = "new-run";
    if (invalid == 3) {f.context.current_rf_status = "MALFORMED"; f.context.unavailable_reuse_allowed = false;}
    if (invalid == 4) f.grid.reasons.push_back("grid_current_center_invalid_or_outside_local_radius");
    EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 18.2)["usable"].asBool());
  }
}

TEST(RssiViewpointCue, ZeroAndNonfiniteRawVectorsFallBack) {
  for (double x : {0., std::numeric_limits<double>::quiet_NaN()}) {
    Fixture f; sr::ViewpointCueCache cache;
    f.grid.diagnostics["raw_gradient_cue"]["vector_xy"][0] = x;
    f.grid.diagnostics["raw_gradient_cue"]["vector_xy"][1] = 0.;
    EXPECT_FALSE(cache.update(f.guarded, f.grid, f.context, 18.1)["usable"].asBool());
  }
}

TEST(RssiViewpointCue, ActualDirectedHistoryKeepsBothMovingPoseStreamsWithoutNewRf) {
  Fixture f; sr::DirectedRssiHistory history(f.config); sr::ViewpointCueCache cache;
  const std::vector<Eigen::Vector2d> positions = {{-1.,-1.}, {-1.,0.}, {-1.,1.},
    {0.,-1.}, {0.,0.}, {0.,1.}, {1.,-1.}, {1.,0.}, {1.,1.}};
  auto addPoses = [&](int step) {
    const double t = 10. + .1 * step;
    sr::LocalPose a; a.robot_id = "A"; a.frame = f.context.own_frame;
    a.source_stamp_s = t; a.receipt_stamp_s = t + .01;
    a.xy = positions[std::min(8, step / 5)];
    sr::LocalPose b = a; b.robot_id = "B"; b.frame = f.context.peer_frame;
    b.xy = {3. + .02 * step, 4.};
    EXPECT_TRUE(history.addPose(a)); EXPECT_TRUE(history.addPose(b));
  };
  for (int step = 0; step <= 40; ++step) {
    addPoses(step);
    if (step % 5 == 0) {
      sr::DirectedMeasurement m; m.rf_id = "actual-" + std::to_string(step);
      m.tx_id = "B"; m.rx_id = "A"; m.source_session = "run";
      m.source_stamp_s = 10. + .1 * step; m.receipt_stamp_s = m.source_stamp_s + .02;
      m.rssi_dbm = -70. + Eigen::Vector2d(3.,1.5).dot(positions[step / 5]);
      ASSERT_TRUE(history.addMeasurement(m));
    }
  }
  auto guarded = history.estimate("A", "B", 14.05);
  auto grid = sr::inferGridDirection(guarded, f.grid_config, positions.back());
  ASSERT_TRUE(cache.update(guarded, grid, f.context, 14.05)["usable"].asBool());
  f.noPath();
  for (int step = 41; step <= 141; ++step) {
    addPoses(step); const double t = 10. + .1 * step + .02;
    guarded = history.estimate("A", "B", t);
    grid = sr::inferGridDirection(guarded, f.grid_config, positions.back());
    const auto cue = cache.update(guarded, grid, f.context, t);
    EXPECT_EQ(cue["usable"].asBool(), t <= 24.) << cue;
    EXPECT_EQ(history.samples("A", "B").size(), 9u);
    EXPECT_TRUE(history.samples("B", "A").empty());
    if (t < 24.) {
      EXPECT_DOUBLE_EQ(cue["source_stamp_s"].asDouble(), 14.);
      EXPECT_NEAR(cue["effective_lambda"].asDouble(), .5 * (1. - (t - 14.) / 10.), 1.e-12);
    }
  }
}
