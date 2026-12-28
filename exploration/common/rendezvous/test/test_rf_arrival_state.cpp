// rf_arrival::State against a verbatim copy of the logic it replaced
// (LocalCoveragePlanner::RFArrivalHold / RFArrivalMode, which read
// SKID_ARRIVAL_DBM, SKID_TOUCH_DBM and SKID_TOUCH_TIMEOUT_S from the environment).

#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <random>

#include "local_coverage_planner/rf_arrival_state.h"

namespace {

// The replaced code, with the environment replaced by constructor arguments.
struct Reference {
  double on, touch, timeout;
  bool touch_set;
  std::deque<double> arrival_dbm_;
  double arrival_stamp_ = -1;
  bool arrival_hold_ = false;
  int arrival_state_ = 0;
  double arrival_t0_ = 0, arrival_x_ = 0, arrival_y_ = 0, arrival_z_ = 0;

  void Add(double dbm, double now) {
    arrival_dbm_.push_back(dbm); arrival_stamp_ = now;
    while (arrival_dbm_.size() > 5) arrival_dbm_.pop_front();
  }
  bool Hold(double now, bool premerge) {
    const double off = on - 6.0;
    if (!std::isfinite(on) || !premerge) { arrival_hold_ = false; return false; }
    if (arrival_dbm_.size() < 3 || now - arrival_stamp_ > 3.0) return arrival_hold_;
    std::vector<double> v(arrival_dbm_.begin(), arrival_dbm_.end()); std::sort(v.begin(), v.end());
    const double med = v[v.size() / 2];
    if (!arrival_hold_ && med >= on) arrival_hold_ = true;
    else if (arrival_hold_ && med < off) arrival_hold_ = false;
    return arrival_hold_;
  }
  int Mode(double now, bool premerge, double x, double y, double z, double& tx, double& ty, double& tz) {
    if (!touch_set) return Hold(now, premerge) ? 1 : 0;
    const bool arrived = Hold(now, premerge);
    if (!premerge) { arrival_state_ = 0; return 0; }
    double med = -1e9;
    if (arrival_dbm_.size() >= 3) {
      std::vector<double> v(arrival_dbm_.begin(), arrival_dbm_.end()); std::sort(v.begin(), v.end());
      med = v[v.size() / 2];
    }
    if (arrival_state_ == 0 && arrived) {
      arrival_state_ = 1; arrival_t0_ = now; arrival_x_ = x; arrival_y_ = y; arrival_z_ = z;
    }
    if (arrival_state_ == 1) {
      if (med >= touch || now - arrival_t0_ > timeout) arrival_state_ = 2;
      else return 0;
    }
    if (arrival_state_ == 2) {
      if (std::hypot(x - arrival_x_, y - arrival_y_) < 0.8) arrival_state_ = 3;
      else { tx = arrival_x_; ty = arrival_y_; tz = arrival_z_; return 2; }
    }
    return arrival_state_ == 3 ? 1 : 0;
  }
};

void CompareRandom(double hold, double touch, unsigned seed) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  rf_arrival::Config config;
  config.hold_dbm = hold;
  config.touch_dbm = touch;
  config.touch_timeout_s = 25.0;
  rf_arrival::State state(config);
  Reference ref{hold, std::isfinite(touch) ? touch : nan, 25.0, std::isfinite(touch)};
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 4.0);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  double now = 0, x = 0, y = 0, level = -70;
  bool premerge = true;
  for (int step = 0; step < 4000; ++step) {
    now += 0.2 + 2.0 * unit(rng) * (unit(rng) < 0.05);
    level += 0.6 * (unit(rng) - 0.45);
    if (unit(rng) < 0.7) {
      const double dbm = level + noise(rng);
      state.AddSample(dbm, now);
      ref.Add(dbm, now);
    }
    if (unit(rng) < 0.003) premerge = !premerge;
    x += unit(rng) - 0.5; y += unit(rng) - 0.5;
    if (unit(rng) < 0.02) { x = ref.arrival_x_ + 0.1; y = ref.arrival_y_; }
    double rx = 0, ry = 0, rz = 0, sx = 0, sy = 0, sz = 0;
    const int expected = ref.Mode(now, premerge, x, y, 0.5, rx, ry, rz);
    const int actual = static_cast<int>(state.Update(now, premerge, x, y, 0.5, &sx, &sy, &sz));
    ASSERT_EQ(expected, actual) << "step " << step << " seed " << seed;
    if (expected == 2) {
      ASSERT_DOUBLE_EQ(rx, sx); ASSERT_DOUBLE_EQ(ry, sy); ASSERT_DOUBLE_EQ(rz, sz);
    }
    ASSERT_EQ(ref.arrival_hold_, state.Holding());
  }
}

}  // namespace

TEST(RFArrivalState, MatchesReplacedLogicWithTouch) {
  for (unsigned seed = 1; seed <= 20; ++seed) CompareRandom(-40.0, -34.0, seed);
}

TEST(RFArrivalState, MatchesReplacedLogicHoldOnly) {
  for (unsigned seed = 1; seed <= 20; ++seed)
    CompareRandom(-40.0, std::numeric_limits<double>::quiet_NaN(), seed);
}

TEST(RFArrivalState, MatchesReplacedLogicDisabled) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (unsigned seed = 1; seed <= 5; ++seed) CompareRandom(nan, -34.0, seed);
}

TEST(RFArrivalState, TouchThenRetreatThenHold) {
  rf_arrival::Config config;
  config.hold_dbm = -40; config.touch_dbm = -34;
  rf_arrival::State s(config);
  double tx = 0, ty = 0, tz = 0;
  for (int i = 0; i < 3; ++i) s.AddSample(-39, i * 0.1);
  EXPECT_EQ(s.Update(0.3, true, 1, 2, 0, &tx, &ty, &tz), rf_arrival::Mode::kPlan);  // touch phase starts
  ASSERT_EQ(s.Transitions().size(), 2u);  // hold ON, TOUCH start
  for (int i = 0; i < 3; ++i) s.AddSample(-33, 1 + i * 0.1);
  EXPECT_EQ(s.Update(1.3, true, 5, 2, 0, &tx, &ty, &tz), rf_arrival::Mode::kRetreat);
  EXPECT_DOUBLE_EQ(tx, 1); EXPECT_DOUBLE_EQ(ty, 2);
  EXPECT_EQ(s.Update(2.0, true, 1.2, 2, 0, &tx, &ty, &tz), rf_arrival::Mode::kHold);
  EXPECT_EQ(s.Update(2.1, false, 1.2, 2, 0, &tx, &ty, &tz), rf_arrival::Mode::kPlan);  // merged
}
