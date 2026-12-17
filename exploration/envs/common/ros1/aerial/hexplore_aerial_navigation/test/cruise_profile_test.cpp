// cruise_profile.h: the time allocation of the continuous flight mode against the limits of the drone
// (aerial.yaml: 0.6 m/s, 0.5 m/s^2) and against the hop mode's allocation (2 d / v_max per leg).
#include <hexplore_aerial_navigation/cruise_profile.h>
#include <gtest/gtest.h>
#include <cstdio>

using hexplore_aerial::cruise::V3;
namespace cruise = hexplore_aerial::cruise;

namespace {
const double kV = .6, kA = .5;

struct Flight { bool ok = false; double duration = 0, length = 0; cruise::Peaks peaks; double end_error = 0, end_speed = 0; };

Flight Fly(const std::vector<V3>& route, const V3& v0 = V3::Zero(), const V3& a0 = V3::Zero(), double min_duration = 0) {
  Flight f;
  fast_planner::PolynomialTraj traj;
  f.ok = cruise::MakeTrajectory(route, v0, a0, kV, kA, min_duration, traj, f.duration);
  if (!f.ok) return f;
  f.peaks = cruise::MeasurePeaks(traj, .005);
  for (std::size_t i = 1; i < route.size(); ++i) f.length += (route[i] - route[i - 1]).norm();
  f.end_error = (traj.evaluate(f.duration, 0) - route.back()).norm();
  f.end_speed = traj.evaluate(f.duration, 1).norm();
  return f;
}
double HopDuration(double d) { return std::max({.8, 2. * d / kV, std::sqrt(6. * d / kA)}); }
}  // namespace

TEST(CruiseProfile, ProfileDistancesAndTimes) {
  const auto p = cruise::MakeProfile(6., 0., kV, kA);
  ASSERT_TRUE(p.valid);
  EXPECT_NEAR(p.cruise, kV, 1e-12);
  EXPECT_NEAR(p.t_up, 1.8, 1e-9);             // 1.5 v / a
  EXPECT_NEAR(p.d_up, .54, 1e-9);             // 0.75 v^2 / a
  EXPECT_NEAR(p.duration(), 6. / kV + 1.8, 1e-9);
  EXPECT_NEAR(p.distance(p.duration()), 6., 1e-9);
  for (double s : {.1, .54, 1., 3., 5.46, 5.9}) EXPECT_NEAR(p.distance(p.time(s)), s, 1e-6);
  // A route too short for the speed limit: lower peak, still ends at its end.
  const auto q = cruise::MakeProfile(.5, 0., kV, kA);
  ASSERT_TRUE(q.valid);
  EXPECT_LT(q.cruise, kV);
  EXPECT_NEAR(q.d_up + q.d_cruise + q.d_down, .5, 1e-9);
  // Entered at speed: no room to stop inside 0.3 m from 0.6 m/s (0.54 m needed).
  EXPECT_FALSE(cruise::MakeProfile(.3, .6, kV, kA).valid);
  EXPECT_TRUE(cruise::MakeProfile(.6, .6, kV, kA).valid);
}

TEST(CruiseProfile, StraightFlightsStayInsideTheLimitsAndBeatTheHop) {
  for (double d : {.3, .6, 1., 2., 3., 4.5, 6., 12., 20.}) {
    const Flight f = Fly({V3(0, 0, 2), V3(d, 0, 2)});
    ASSERT_TRUE(f.ok) << d;
    EXPECT_LE(f.peaks.speed, kV * 1.001) << d;
    EXPECT_LE(f.peaks.acceleration, kA * 1.001) << d;
    EXPECT_LT(f.end_error, 1e-6) << d;
    EXPECT_LT(f.end_speed, 1e-6) << d;
    std::printf("straight %5.1f m: %6.2f s, mean %.3f m/s (hop allocation %6.2f s, %.3f m/s), peak %.3f m/s %.3f m/s^2\n",
                d, f.duration, d / f.duration, HopDuration(d), d / HopDuration(d), f.peaks.speed, f.peaks.acceleration);
    EXPECT_LE(f.duration, HopDuration(d) * 1.001) << d;
    if (d >= 2.) { EXPECT_LT(f.duration, HopDuration(d) * .8) << d; }
    if (d >= 3.) { EXPECT_GT(d / f.duration, .4) << d; }      // hop: at most 0.3 m/s
    if (d >= 6.) { EXPECT_GT(d / f.duration, .47) << d; }
  }
}

TEST(CruiseProfile, RouteWithHeightBendsAndATurn) {
  // A ground-following route (straight in the plane, bends in height) and a route with a 60 degree turn.
  const std::vector<V3> ground{V3(0, 0, 2), V3(1.4, 0, 2.3), V3(3.1, 0, 2.2), V3(4.6, 0, 1.6), V3(6, 0, 1.6)};
  const std::vector<V3> turn{V3(0, 0, 2), V3(3, 0, 2), V3(4.5, 2.6, 2)};
  for (const auto* route : {&ground, &turn}) {
    const Flight f = Fly(*route);
    ASSERT_TRUE(f.ok);
    EXPECT_LE(f.peaks.speed, kV * 1.001);
    EXPECT_LE(f.peaks.acceleration, kA * 1.001);
    EXPECT_LT(f.end_error, 1e-6);
    std::printf("route of %zu points, %.2f m: %.2f s, mean %.3f m/s, peak %.3f m/s %.3f m/s^2\n", route->size(), f.length,
                f.duration, f.length / f.duration, f.peaks.speed, f.peaks.acceleration);
    EXPECT_GT(f.length / f.duration, .3);
  }
}

TEST(CruiseProfile, EnteredAtSpeed) {
  // A new goal taken in flight: the start state is on the flown trajectory.
  for (double v : {.2, .5, .6}) {
    const Flight f = Fly({V3(0, 0, 2), V3(6, 0, 2)}, V3(v, 0, 0));
    ASSERT_TRUE(f.ok) << v;
    EXPECT_LE(f.peaks.speed, kV * 1.001) << v;
    EXPECT_LE(f.peaks.acceleration, kA * 1.001) << v;
    std::printf("6 m entered at %.1f m/s: %.2f s, mean %.3f m/s\n", v, f.duration, 6. / f.duration);
  }
  // With the acceleration of the flown trajectory at the hand-over, and a goal off the present heading.
  const Flight g = Fly({V3(0, 0, 2), V3(4, 2, 2.4)}, V3(.45, 0, 0), V3(.3, 0, 0));
  ASSERT_TRUE(g.ok);
  EXPECT_LE(g.peaks.speed, kV * 1.001);
  EXPECT_LE(g.peaks.acceleration, kA * 1.001);
  // A new goal at a right angle and one behind, taken at the speed limit: turned inside the limits.
  for (double turn : {30., 90., 150.}) {
    const double r = turn * M_PI / 180.;
    const Flight h = Fly({V3(0, 0, 2), V3(5 * std::cos(r), 5 * std::sin(r), 2)}, V3(.6, 0, 0));
    ASSERT_TRUE(h.ok) << turn;
    EXPECT_LE(h.peaks.speed, kV * 1.001) << turn;
    EXPECT_LE(h.peaks.acceleration, kA * 1.001) << turn;
    EXPECT_LT(h.end_error, 1e-6) << turn;
    std::printf("5 m at %3.0f deg from the heading, entered at 0.6 m/s: %.2f s, mean %.3f m/s\n", turn, h.duration, 5. / h.duration);
  }
  // The turn of a blend: time 1.5 |dv| / a, end at start + (v0 + v1) / 2 * time.
  const auto blend = cruise::MakeBlend({V3(0, 0, 2), V3(0, 5, 2)}, V3(.6, 0, 0), kV, kA);
  ASSERT_TRUE(blend.valid);
  ASSERT_TRUE(blend.used);
  EXPECT_NEAR(blend.speed, .6, 1e-12);
  EXPECT_GT(blend.time, 1.5 * .6 * std::sqrt(2.) / kA * .9);
  EXPECT_GT(blend.end.x(), .3);
  EXPECT_GT(blend.end.y(), .3);
  // No room to stop: refused, the caller keeps the trajectory it flies.
  EXPECT_FALSE(Fly({V3(0, 0, 2), V3(.3, 0, 2)}, V3(.6, 0, 0)).ok);
  // Faster than the limit at the hand-over: refused.
  EXPECT_FALSE(Fly({V3(0, 0, 2), V3(6, 0, 2)}, V3(.7, 0, 0)).ok);
}

TEST(CruiseProfile, YawTimeStretchesTheFlight) {
  const Flight f = Fly({V3(0, 0, 2), V3(1, 0, 2)}, V3::Zero(), V3::Zero(), 9.);
  ASSERT_TRUE(f.ok);
  EXPECT_NEAR(f.duration, 9., 1e-6);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
