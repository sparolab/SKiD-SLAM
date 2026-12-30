// cruise_profile.h: the time allocation of the continuous flight mode against the limits of the drone
// (aerial.yaml: 0.6 m/s, 0.5 m/s^2) and against the hop mode's allocation (2 d / v_max per leg).
#include <skid_aerial_navigation/cruise_profile.h>
#include <gtest/gtest.h>
#include <cstdio>

using skid_aerial::cruise::V3;
namespace cruise = skid_aerial::cruise;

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

// SKID_DRONE_LOCAL_TIMING: a new goal taken in flight at a right angle, two route points close together (the bend).
TEST(CruiseProfile, OneSharpBendDoesNotSlowTheWholeFlight) {
  const V3 s(23.33, 16.04, 2.83), g(27.466, 10.745, 2.372), v(.587 * std::cos(.6), .587 * std::sin(.6), 0);
  std::srand(3);
  auto u = [] { return 2. * std::rand() / RAND_MAX - 1.; };
  int slow_whole = 0, slow_local = 0, refused_whole = 0, refused_local = 0, n = 200;
  double longest_whole = 0, longest_local = 0;
  for (int i = 0; i < n; ++i) {
    std::vector<double> at{.5 * (u() + 1.), .5 * (u() + 1.)};
    std::sort(at.begin(), at.end());
    std::vector<V3> route{s};
    for (double x : at) route.push_back(s + (g - s) * x + V3(.3 * u(), .3 * u(), .15 * u()));
    route.push_back(g);
    double length = 0;
    for (std::size_t k = 1; k < route.size(); ++k) length += (route[k] - route[k - 1]).norm();
    const auto whole = cruise::MakeTrajectories(route, v, V3::Zero(), kV, kA, 0, false);
    auto both = cruise::MakeTrajectories(route, v, V3::Zero(), kV, kA, 0, true);
    ASSERT_LE(whole.size(), 1u);
    refused_whole += whole.empty();
    refused_local += both.empty();
    if (!whole.empty()) {
      slow_whole += whole[0].duration > 2. * (length / kV + 2.4);
      longest_whole = std::max(longest_whole, whole[0].duration);
      ASSERT_FALSE(both.empty());
      EXPECT_LE(both[0].duration, whole[0].duration + 1e-9);        // never a longer flight than before
    }
    if (both.empty()) continue;
    if (both.size() == 2) { EXPECT_LE(both[0].duration, both[1].duration); }
    slow_local += both[0].duration > 2. * (length / kV + 2.4);
    longest_local = std::max(longest_local, both[0].duration);
    const auto peaks = cruise::MeasurePeaks(both[0].traj, .005);
    EXPECT_LE(peaks.speed, kV * 1.002);
    EXPECT_LE(peaks.acceleration, kA * 1.01);
    EXPECT_LT((both[0].traj.evaluate(0, 0) - s).norm(), 1e-6);
    EXPECT_LT((both[0].traj.evaluate(0, 1) - v).norm(), 1e-6);
    EXPECT_LT((both[0].traj.evaluate(both[0].duration, 0) - g).norm(), 1e-6);
    EXPECT_LT(both[0].traj.evaluate(both[0].duration, 1).norm(), 1e-6);
  }
  std::printf("%d routes: whole flight slowed: %d refused, %d twice too long, longest %.1f s; local: %d, %d, %.1f s\n", n,
              refused_whole, slow_whole, longest_whole, refused_local, slow_local, longest_local);
  EXPECT_GT(slow_whole, 0);
  EXPECT_EQ(slow_local, 0);
  EXPECT_LE(refused_local, refused_whole);
}

// The loop of a goal taken in flight as it stood before SKID_DRONE_LOCAL_TIMING (aerial_navigation_node.cpp, retarget), kept here
// as the reference: with the switch off the new one has to ask the same questions in the same order and end the same way.
template <class Heading, class Check>
bool LoopBefore(const std::vector<V3>& pts, const V3& v, const V3& a, const Heading& heading, const Check& check, double minimum,
                fast_planner::PolynomialTraj& traj, double& duration, std::string& reason) {
  bool valid = false;
  for (int attempt = 0; attempt < 4 && !valid; ++attempt) {
    if (!cruise::MakeTrajectory(pts, v, a, kV, kA, minimum, traj, duration)) { reason = "no_cruise_polynomial_inside_limits"; break; }
    if (!heading(duration)) { reason = "heading_limits"; minimum = duration * 1.3; continue; }
    valid = check(traj, duration);
    if (!valid) break;
  }
  return valid;
}

TEST(CruiseProfile, WithoutLocalTimingEveryFlightIsTheOneBefore) {
  std::srand(11);
  auto u = [] { return 2. * std::rand() / RAND_MAX - 1.; };
  int made = 0, flown = 0, retried = 0, refused = 0, impossible = 0;
  for (int i = 0; i < 2000; ++i) {
    std::vector<V3> route{V3(0, 0, 2)};
    const int points = 1 + std::rand() % 5;
    for (int k = 0; k < points; ++k) route.push_back(route.back() + V3(2.5 * u(), 2.5 * u(), .4 * u()));
    const V3 v = (i % 4 ? 1.05 : 0.) * kV * V3(u(), u(), .2 * u()), a = (i % 3 ? .3 : 0.) * kA * V3(u(), u(), 0);
    const double minimum = i % 2 ? 0. : 6. * (1. + u());
    // the flight begun from rest or on the way: what MakeTrajectory gives, and nothing else
    fast_planner::PolynomialTraj before;
    double duration_before = 0;
    const bool possible = cruise::MakeTrajectory(route, v, a, kV, kA, minimum, before, duration_before);
    const auto now = cruise::MakeTrajectories(route, v, a, kV, kA, minimum, false);
    ASSERT_EQ(now.size(), possible ? 1u : 0u);
    auto same = [](fast_planner::PolynomialTraj x, double dx, fast_planner::PolynomialTraj y, double dy) {
      if (dx != dy) return false;
      for (int k = 0; k <= 50; ++k)
        for (int d = 0; d < 3; ++d)
          if ((x.evaluate(dx * k / 50, d) - y.evaluate(dy * k / 50, d)).norm() != 0) return false;
      return true;
    };
    if (possible) { ++made; ASSERT_TRUE(same(before, duration_before, now[0].traj, now[0].duration)) << i; }
    // the loop: a heading that needs some time, and a check that lets some flights pass
    const double needs = 14. * (1. + u()), limit = 60. * (1. + u());
    std::vector<double> asked[2];
    auto heading = [&](int n) { return [&, n](double d) { asked[n].push_back(d); return d >= needs; }; };
    std::string reason[2];
    auto check = [&](int n) { return [&, n](fast_planner::PolynomialTraj&, double d) { asked[n].push_back(-d); if (d < limit) return true; reason[n] = "refused"; return false; }; };
    fast_planner::PolynomialTraj traj[2];
    double duration[2] = {0, 0};
    const bool first = LoopBefore(route, v, a, heading(0), check(0), minimum, traj[0], duration[0], reason[0]);
    const bool second = cruise::PlanInFlight([&](double at_least) { return cruise::MakeTrajectories(route, v, a, kV, kA, at_least, false); },
                                             heading(1), check(1), minimum, traj[1], duration[1], reason[1]);
    ASSERT_EQ(first, second) << i;
    ASSERT_EQ(asked[0], asked[1]) << i;
    ASSERT_EQ(reason[0], reason[1]) << i;
    if (first) { ++flown; ASSERT_TRUE(same(traj[0], duration[0], traj[1], duration[1])) << i; }
    retried += asked[0].size() > 2;
    refused += reason[0] == "refused";
    impossible += !possible;
  }
  std::printf("%d routes possible, %d not; in the loop %d flown, %d of all asked again for the heading, %d refused by the check\n", made, impossible, flown, retried, refused);
  EXPECT_GT(flown, 300); EXPECT_GT(retried, 300); EXPECT_GT(refused, 50); EXPECT_GT(impossible, 20);   // every way through the loop was taken
}

// With it on: the shorter flight first, the other one when the check or the heading refuses the first.
TEST(CruiseProfile, TheSecondPolynomialIsTriedWhenTheFirstIsRefused) {
  std::vector<double> given, checked;
  auto make = [&](double at_least) {
    given.push_back(at_least);
    std::vector<cruise::Timed> two(2);
    two[0].duration = std::max(5., at_least); two[1].duration = std::max(8., at_least);
    return two;
  };
  fast_planner::PolynomialTraj traj; double duration = 0; std::string reason;
  auto from = [&](double limit) { return [&, limit](fast_planner::PolynomialTraj&, double d) { checked.push_back(d); return d >= limit; }; };
  EXPECT_TRUE(cruise::PlanInFlight(make, [](double) { return true; }, from(6.), 0., traj, duration, reason));
  EXPECT_EQ(duration, 8.); EXPECT_EQ(checked, (std::vector<double>{5., 8.})); EXPECT_EQ(given.size(), 1u);
  given.clear();
  EXPECT_TRUE(cruise::PlanInFlight(make, [](double d) { return d > 9.; }, from(0.), 0., traj, duration, reason));
  EXPECT_EQ(given, (std::vector<double>{0., 5. * 1.3, 5. * 1.3 * 1.3, 5. * 1.3 * 1.3 * 1.3})) << "1.3 times the first duration that is too short";
  given.clear(); reason.clear();
  EXPECT_FALSE(cruise::PlanInFlight(make, [](double) { return true; }, from(100.), 0., traj, duration, reason));
  EXPECT_EQ(given.size(), 1u);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
