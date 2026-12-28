#include "local_coverage_planner/rssi_viewpoint_scoring.h"
#include <cstdlib>
#include <iostream>
#include <limits>

int assertion_count = 0;
void Check(bool condition, const char* message)
{
  if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
  ++assertion_count;
}
int main()
{
  using namespace rssi_viewpoint;
  Cue cue;
  cue.usable = true; cue.frame = "robot1/map"; cue.origin_epoch = "17";
  cue.origin_stamp = 50; cue.source_stamp = 100; cue.publish_stamp = 100;
  cue.own_pose_stamp = 100; cue.peer_pose_stamp = 100;
  cue.gx = 3; cue.gy = 4;
  Check(AgeDecay(cue, cue.frame, 100) == 1, "fresh");
  cue.own_pose_stamp = cue.peer_pose_stamp = cue.publish_stamp = 105;
  Check(AgeDecay(cue, cue.frame, 105) == .5, "NO_PATH held cue decays from RF source, not publish");
  cue.publish_stamp = 109;
  cue.own_pose_stamp = cue.peer_pose_stamp = 109;
  Check(std::abs(AgeDecay(cue, cue.frame, 109) - .1) < 1e-10, "publish cannot refresh age");
  Check(AgeDecay(cue, cue.frame, 110) == 0, "expiry at ten seconds");
  Check(AgeDecay(cue, cue.frame, 111) == 0, "expired");
  Check(AgeDecay(cue, "robot2/map", 109) == 0, "robot frames independent");
  Check(AgeDecay(cue, cue.frame, 108) == 0, "future publish rejected");
  Check(AgeDecay(cue, cue.frame, 109.6) == 0, "fresh RF cannot override stale current poses");
  Check(Cosine(3, 4, 6, 8) == 1, "aligned displacement");
  Check(Cosine(3, 4, -6, -8) == -1, "opposed displacement");
  Check(Cosine(3, 4, 0, 0) == 0, "zero displacement");
  Check(Cosine(1e-10, 0, 0.001, 0) == 1, "weak valid Raw vector is not significance-gated");
  Check(Score(80, 1, 1) == 120, "fixed lambda .5");
  Check(Score(80, -1, 1) == 40, "opposed score stays positive");
  Check(Score(80, 1, .5) == 100, "linear effective lambda");
  Check(Score(80, 1, 1, 0) == 80, "lambda zero original coverage");
  Check(Score(80, 1, 0) == 80, "missing RF original coverage");
  Check(Score(20, 1, 1) == 30, "new marginal coverage recalculated");
  cue.gx = std::numeric_limits<double>::quiet_NaN();
  Check(AgeDecay(cue, cue.frame, 109) == 0, "NaN rejected");
  cue.gx = 0; cue.gy = 0;
  Check(AgeDecay(cue, cue.frame, 109) == 0, "zero vector rejected");
  cue.gx = 1e-10;
  Check(AgeDecay(cue, cue.frame, 109) > 0, "producer small nonzero norm accepted");
  cue.own_pose_stamp = 109.1;
  Check(AgeDecay(cue, cue.frame, 109.2) == 0, "pose after publication is noncausal");

  Cue fresh;
  fresh.usable = true; fresh.frame = "robot1/map"; fresh.origin_epoch = "17";
  fresh.origin_stamp = 50; fresh.source_stamp = fresh.publish_stamp = 100;
  fresh.own_pose_stamp = fresh.peer_pose_stamp = 100; fresh.gx = 1;
  auto reason = [&](const Cue& sample, const std::string& frame, double now, const char* expected) {
    Check(std::strcmp(CueRejectionReason(sample, frame, now), expected) == 0, expected);
    Check((AgeDecay(sample, frame, now) > 0) == (std::strcmp(expected, "none") == 0),
          "diagnostic and scoring admission agree");
  };
  reason(fresh, fresh.frame, 100, "none");
  reason(fresh, fresh.frame, 100.5, "none");
  reason(fresh, fresh.frame, std::nextafter(100.5, 101.), "own_pose_stale");
  auto sample = fresh;
  sample.own_pose_stamp = sample.publish_stamp = 100.5;
  reason(sample, sample.frame, std::nextafter(100.5, 101.), "peer_pose_stale");
  sample = fresh;
  sample.publish_stamp = sample.own_pose_stamp = sample.peer_pose_stamp = std::nextafter(110., 100.);
  reason(sample, sample.frame, sample.publish_stamp, "none");
  sample.publish_stamp = sample.own_pose_stamp = sample.peer_pose_stamp = 110;
  reason(sample, sample.frame, 110, "rf_source_expired");
  sample.publish_stamp = sample.own_pose_stamp = sample.peer_pose_stamp = 111;
  reason(sample, sample.frame, 111, "rf_source_expired");
  sample = fresh; sample.usable = false;
  reason(sample, sample.frame, 100, "cue_unavailable");
  reason(fresh, "", 100, "invalid_frame");
  sample = fresh; sample.frame.clear();
  reason(sample, fresh.frame, 100, "invalid_frame");
  reason(fresh, "robot2/map", 100, "frame_mismatch");
  sample = fresh; sample.origin_epoch.clear();
  reason(sample, sample.frame, 100, "invalid_metadata");
  reason(fresh, fresh.frame, std::numeric_limits<double>::quiet_NaN(), "invalid_time");
  reason(fresh, fresh.frame, std::numeric_limits<double>::infinity(), "invalid_time");
  for (double Cue::* stamp : {&Cue::source_stamp, &Cue::publish_stamp, &Cue::origin_stamp,
                             &Cue::own_pose_stamp, &Cue::peer_pose_stamp})
  {
    sample = fresh; sample.*stamp = std::numeric_limits<double>::quiet_NaN();
    reason(sample, sample.frame, 100, "invalid_time");
    sample = fresh; sample.*stamp = std::numeric_limits<double>::infinity();
    reason(sample, sample.frame, 100, "invalid_time");
  }
  for (double Cue::* stamp : {&Cue::source_stamp, &Cue::origin_stamp,
                             &Cue::own_pose_stamp, &Cue::peer_pose_stamp})
  {
    sample = fresh; sample.*stamp = 0;
    reason(sample, sample.frame, 100, "invalid_time");
    sample = fresh; sample.*stamp = -1;
    reason(sample, sample.frame, 100, "invalid_time");
  }
  for (double Cue::* stamp : {&Cue::source_stamp, &Cue::publish_stamp,
                             &Cue::own_pose_stamp, &Cue::peer_pose_stamp})
  {
    sample = fresh; sample.*stamp = 101;
    reason(sample, sample.frame, 100, "future_timestamp");
  }
  sample = fresh; sample.origin_stamp = 101;
  reason(sample, sample.frame, 100, "noncausal_timestamp");
  sample = fresh; sample.publish_stamp = 99;
  reason(sample, sample.frame, 100, "noncausal_timestamp");
  sample = fresh; sample.own_pose_stamp = 100.1;
  reason(sample, sample.frame, 100.2, "noncausal_timestamp");
  sample = fresh; sample.peer_pose_stamp = 100.1;
  reason(sample, sample.frame, 100.2, "noncausal_timestamp");
  sample = fresh; sample.origin_stamp = 99.9; sample.own_pose_stamp = 99.8;
  reason(sample, sample.frame, 100, "noncausal_timestamp");
  for (double Cue::* component : {&Cue::gx, &Cue::gy})
  {
    sample = fresh; sample.*component = std::numeric_limits<double>::quiet_NaN();
    reason(sample, sample.frame, 100, "invalid_vector");
    sample = fresh; sample.*component = std::numeric_limits<double>::infinity();
    reason(sample, sample.frame, 100, "invalid_vector");
  }
  sample = fresh; sample.gx = sample.gy = std::numeric_limits<double>::max();
  reason(sample, sample.frame, 100, "invalid_vector");
  sample = fresh; sample.gx = 0;
  reason(sample, sample.frame, 100, "invalid_vector");
  sample = fresh; sample.gx = 1e-12;
  reason(sample, sample.frame, 100, "invalid_vector");
  sample.gx = std::nextafter(1e-12, 1.);
  reason(sample, sample.frame, 100, "none");
  auto fixed = fresh;
  fixed.source_mode = "fixed_anchor"; fixed.source_id = "anchor_1";
  fixed.peer_pose_stamp = 0; // No transmitter pose is supplied or inferred.
  reason(fixed, fixed.frame, 100, "none");
  fixed.publish_stamp = fixed.own_pose_stamp = 109;
  Check(std::abs(AgeDecay(fixed, fixed.frame, 109) - .1) < 1e-10,
        "fixed anchor uses original RF ten-second lifetime without peer pose");
  reason(fixed, fixed.frame, 109.6, "own_pose_stale");
  fixed.publish_stamp = fixed.own_pose_stamp = 110;
  reason(fixed, fixed.frame, 110, "rf_source_expired");
  fixed = fresh; fixed.source_mode = "fixed_anchor";
  reason(fixed, fixed.frame, 100, "invalid_RF_source");
  fixed.source_mode = "renamed_peer";
  reason(fixed, fixed.frame, 100, "invalid_RF_source");
  std::cout << "PASS: " << assertion_count << " pure C++ RSSI score/age/frame/rejection assertions\n";
}
