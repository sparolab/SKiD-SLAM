#pragma once

// Continuous flight (flight_mode: continuous, SKID_DRONE_FLIGHT=continuous): the time allocation of a route for
// FUEL's minimum-jerk polynomial so that the drone cruises at the speed limit between a smooth start and a smooth
// stop, instead of the rest-to-rest allocation of the hop mode (2 d / v_max per leg: the mean speed of a flight
// is then at most half the speed limit whatever its length).
//
// Speed along the route: from the start speed v0 to the cruise speed and to rest at the end, each change of speed
// a smoothstep (3 u^2 - 2 u^3) whose largest acceleration is the acceleration limit: a change by dv takes
// 1.5 |dv| / a_max and its mean speed is the mean of the two speeds. The cruise speed is the speed limit, or lower
// when the route is too short to reach it and still stop. The route is then cut into pieces of one acceleration
// distance (0.75 v_max^2 / a_max, at least `min_spacing`), the route's own bends kept as cut points, and each piece
// gets the time this speed profile needs for it. The polynomial through these points is checked by its peaks: if
// its speed or acceleration is above a limit anywhere, all times are stretched by the factor that brings the peak
// to the limit (no margin chosen by hand), at most `max_iterations` times.
//
// The geometry of the route, the swept-volume check of the finished polynomial and the height band are the
// caller's, unchanged. ROS-free; tested by test/cruise_profile_test.cpp.

#include <poly_traj/polynomial_traj.h>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace skid_aerial {
namespace cruise {

using V3 = Eigen::Vector3d;

// Distance flown after time t of a speed change from va to vb that takes T (smoothstep).
inline double BlendDistance(double va, double vb, double T, double t) {
  if (T <= 0.) return 0.;
  const double u = std::clamp(t / T, 0., 1.);
  return va * u * T + (vb - va) * T * (u * u * u - .5 * u * u * u * u);
}

struct Profile {
  bool valid = false;
  double length = 0, v0 = 0, cruise = 0;
  double t_up = 0, t_cruise = 0, t_down = 0;     // durations of the three phases
  double d_up = 0, d_cruise = 0, d_down = 0;     // their lengths
  double duration() const { return t_up + t_cruise + t_down; }
  double distance(double t) const {
    if (t <= 0.) return 0.;
    if (t < t_up) return BlendDistance(v0, cruise, t_up, t);
    if (t < t_up + t_cruise) return d_up + cruise * (t - t_up);
    if (t < duration()) return d_up + d_cruise + BlendDistance(cruise, 0., t_down, t - t_up - t_cruise);
    return length;
  }
  // Time at which the distance s has been flown (the distance grows strictly while the speed is positive).
  double time(double s) const {
    if (s <= 0.) return 0.;
    if (s >= length) return duration();
    double lo = 0., hi = duration();
    for (int i = 0; i < 60; ++i) {
      const double mid = .5 * (lo + hi);
      (distance(mid) < s ? lo : hi) = mid;
    }
    return .5 * (lo + hi);
  }
};

// The speed profile of a route of `length` entered at speed v0 (along the route, >= 0) and ended at rest.
// Invalid when the route is shorter than the distance the drone needs to stop from v0.
inline Profile MakeProfile(double length, double v0, double v_max, double a_max) {
  Profile p;
  if (!(length > 0.) || !(v_max > 0.) || !(a_max > 0.) || !std::isfinite(length) || !std::isfinite(v0)) return p;
  v0 = std::clamp(v0, 0., v_max);
  const double k = .75 / a_max;                       // distance of a speed change = k |vb^2 - va^2|
  if (k * v0 * v0 > length + 1e-9) return p;           // cannot stop inside the route
  // Largest speed reached: up from v0 and down to rest inside the length.
  const double peak = std::min(v_max, std::sqrt(std::max(0., (length / k + v0 * v0) / 2.)));
  p.length = length; p.v0 = v0; p.cruise = std::max(peak, v0);
  p.t_up = 1.5 * (p.cruise - v0) / a_max;
  p.d_up = .5 * (v0 + p.cruise) * p.t_up;
  p.t_down = 1.5 * p.cruise / a_max;
  p.d_down = .5 * p.cruise * p.t_down;
  p.d_cruise = std::max(0., length - p.d_up - p.d_down);
  p.t_cruise = p.cruise > 1e-9 ? p.d_cruise / p.cruise : 0.;
  p.valid = p.cruise > 1e-6;
  return p;
}

struct Schedule {
  bool valid = false;
  std::vector<V3> points;        // the route, cut finer
  std::vector<double> times;     // points.size() - 1 durations
  Profile profile;
};

// Cut points and times for the polynomial. `min_segment_time` keeps the solver away from degenerate pieces.
inline Schedule MakeSchedule(const std::vector<V3>& route, double v0, double v_max, double a_max,
                             double min_spacing = .30, double min_segment_time = .20) {
  Schedule out;
  if (route.size() < 2) return out;
  std::vector<double> arc{0.};
  for (std::size_t i = 1; i < route.size(); ++i) arc.push_back(arc.back() + (route[i] - route[i - 1]).norm());
  const double length = arc.back();
  out.profile = MakeProfile(length, v0, v_max, a_max);
  if (!out.profile.valid) return out;
  const double spacing = std::max(min_spacing, .75 * v_max * v_max / a_max);
  // Cut distances: the bends of the route and equal pieces between two bends.
  std::vector<double> cuts{0.};
  for (std::size_t i = 1; i < route.size(); ++i) {
    const double leg = arc[i] - arc[i - 1];
    if (leg < 1e-6) continue;
    const int pieces = std::max(1, static_cast<int>(std::floor(leg / spacing + 1e-9)));
    for (int j = 1; j <= pieces; ++j) cuts.push_back(arc[i - 1] + leg * j / pieces);
  }
  auto at = [&](double s) {
    std::size_t i = 1;
    while (i + 1 < arc.size() && arc[i] < s) ++i;
    const double leg = arc[i] - arc[i - 1];
    return leg < 1e-9 ? route[i] : V3(route[i - 1] + (route[i] - route[i - 1]) * ((s - arc[i - 1]) / leg));
  };
  out.points.push_back(route.front());
  double last_time = 0.;
  for (std::size_t i = 1; i < cuts.size(); ++i) {
    const double t = out.profile.time(cuts[i]);
    const bool end = i + 1 == cuts.size();
    if (!end && t - last_time < min_segment_time) continue;          // too short a piece: joined to the next one
    if (end && t - last_time < min_segment_time && out.points.size() > 1) {
      out.points.pop_back(); out.times.pop_back();                    // the last piece takes the short one in
      last_time = 0.;
      for (double d : out.times) last_time += d;
    }
    out.points.push_back(end ? route.back() : at(cuts[i]));
    out.times.push_back(std::max(t - last_time, min_segment_time));
    last_time += out.times.back();
  }
  out.valid = out.points.size() >= 2 && out.times.size() + 1 == out.points.size();
  return out;
}

struct Peaks { double speed = 0, acceleration = 0; };

inline Peaks MeasurePeaks(fast_planner::PolynomialTraj& traj, double step = .02) {
  Peaks p;
  const double duration = traj.getTotalTime();
  for (double t = 0.; t <= duration + step / 2; t += step) {
    const double at = std::min(t, duration);
    p.speed = std::max(p.speed, traj.evaluate(at, 1).norm());
    p.acceleration = std::max(p.acceleration, traj.evaluate(at, 2).norm());
  }
  return p;
}

// A start velocity that is not along the route (a new goal taken in flight): the velocity is turned to the route
// before the route's own speed profile starts. The change of velocity dv = v1 - v0 (v1: the present speed along
// the route) is a smoothstep as well: it takes 1.5 |dv| / a_max, the largest acceleration is the limit, the speed
// stays between the two speeds and the body moves by (v0 + v1) / 2 times that time. This point is where the
// route is joined; route points the turn passes are left out (the caller checks the swept volume of the result).
struct Blend {
  bool valid = false;      // false: no route left after the turn, or no room to stop on it
  bool used = false;       // false: the start velocity is along the route already (or zero)
  double time = 0, speed = 0;
  V3 end = V3::Zero();
  std::vector<V3> route;   // the route from the end of the turn on
};

inline Blend MakeBlend(const std::vector<V3>& route, const V3& v0, double v_max, double a_max,
                       double min_time = .20) {
  Blend b;
  std::size_t first = 1;
  while (first < route.size() && (route[first] - route.front()).norm() < 1e-6) ++first;
  if (first >= route.size()) return b;
  const V3 start = route.front();
  const double speed = std::min(v0.norm(), v_max);
  V3 direction = (route[first] - start).normalized();
  b.route.assign(route.begin() + first, route.end());
  b.route.insert(b.route.begin(), start);
  b.speed = std::max(0., v0.dot(direction));
  b.end = start;
  if (speed < 1e-3 || 1.5 * (direction * speed - v0).norm() / a_max < min_time) { b.valid = true; return b; }
  for (;;) {
    // The direction after the turn is the one from the end of the turn to the next route point: fixed point.
    double time = 0; V3 end = start;
    for (int i = 0; i < 4; ++i) {
      const V3 v1 = direction * speed;
      time = 1.5 * (v1 - v0).norm() / a_max;
      end = start + (v0 + v1) * (.5 * time);
      const V3 to = b.route[1] - end;
      if (to.norm() < 1e-6) break;
      direction = to.normalized();
    }
    // The turn must end before the next route point, with room to stop from its speed on what is left.
    double left = (b.route[1] - end).norm();
    for (std::size_t i = 2; i < b.route.size(); ++i) left += (b.route[i] - b.route[i - 1]).norm();
    const bool before = (b.route[1] - end).dot(b.route[1] - start) > 0.;
    if (before && .75 * speed * speed / a_max <= left) {
      b.used = b.valid = true; b.time = time; b.speed = speed; b.end = end;
      b.route[0] = end;
      return b;
    }
    if (b.route.size() <= 2) return b;          // the goal itself is passed, or too near to stop at
    b.route.erase(b.route.begin() + 1);         // this route point is passed by the turn
    direction = (b.route[1] - start).norm() > 1e-6 ? V3((b.route[1] - start).normalized()) : direction;
  }
}

// The polynomial for a route flown without a stop between its points: start state (v0, a0), rest at the end.
// The polynomial is not the speed profile itself (it is the minimum-jerk curve through the profile's points), so
// its peaks are measured: where one is above its limit, turn and profile are made again for limits lowered by
// that ratio (for a start at rest this is a plain stretch of the times). False when no polynomial inside the
// limits was found (the caller then keeps what it had).
inline bool MakeTrajectory(const std::vector<V3>& route, const V3& v0, const V3& a0, double v_max, double a_max,
                           double min_duration, fast_planner::PolynomialTraj& traj, double& duration,
                           int max_iterations = 6) {
  if (route.size() < 2 || !v0.allFinite() || !a0.allFinite()) return false;
  if (v0.norm() > v_max * 1.001 || a0.norm() > a_max * 1.001) return false;
  double v_plan = v_max, a_plan = a_max;
  for (int iteration = 0; iteration < max_iterations; ++iteration) {
    const Blend blend = MakeBlend(route, v0, v_plan, a_plan);
    if (!blend.valid) return false;
    const Schedule schedule = MakeSchedule(blend.route, blend.speed, v_plan, a_plan);
    if (!schedule.valid) return false;
    const int lead = blend.used ? 1 : 0;
    Eigen::MatrixXd positions(schedule.points.size() + lead, 3);
    Eigen::VectorXd times(schedule.times.size() + lead);
    if (blend.used) { positions.row(0) = route.front(); times[0] = blend.time; }
    for (std::size_t i = 0; i < schedule.points.size(); ++i) positions.row(i + lead) = schedule.points[i];
    for (std::size_t i = 0; i < schedule.times.size(); ++i) times[i + lead] = schedule.times[i];
    if (min_duration > times.sum()) times *= min_duration / times.sum();
    traj.reset();
    fast_planner::PolynomialTraj::waypointsTraj(positions, v0, V3::Zero(), a0, V3::Zero(), times, traj);
    duration = traj.getTotalTime();
    const Peaks peaks = MeasurePeaks(traj);
    if (!std::isfinite(peaks.speed) || !std::isfinite(peaks.acceleration)) return false;
    if (peaks.speed <= v_max && peaks.acceleration <= a_max) return true;
    v_plan *= std::min(1., v_max / peaks.speed) * .998;
    a_plan *= std::min(1., a_max / peaks.acceleration) * .998;
  }
  return false;
}

// SKID_DRONE_LOCAL_TIMING: MakeTrajectory lowers the limits of the whole flight by the ratio of the one worst peak, so a
// short peak where the route bends makes all of it slow (6.8 m in 59.8 s, in a wide swing). Here only the pieces with a
// peak above a limit, and by less the ones next to them, are given more time; the points stay. False when that finds
// no polynomial inside the limits.
inline bool MakeLocalTrajectory(const std::vector<V3>& route, const V3& v0, const V3& a0, double v_max, double a_max,
                                double min_duration, fast_planner::PolynomialTraj& traj, double& duration,
                                int max_iterations = 40) {
  if (route.size() < 2 || !v0.allFinite() || !a0.allFinite()) return false;
  if (v0.norm() > v_max * 1.001 || a0.norm() > a_max * 1.001) return false;
  const Blend blend = MakeBlend(route, v0, v_max, a_max);
  if (!blend.valid) return false;
  const Schedule schedule = MakeSchedule(blend.route, blend.speed, v_max, a_max);
  if (!schedule.valid) return false;
  const int lead = blend.used ? 1 : 0, pieces = static_cast<int>(schedule.times.size()) + lead;
  Eigen::MatrixXd positions(pieces + 1, 3);
  Eigen::VectorXd times(pieces);
  if (blend.used) { positions.row(0) = route.front(); times[0] = blend.time; }
  for (std::size_t i = 0; i < schedule.points.size(); ++i) positions.row(i + lead) = schedule.points[i];
  for (std::size_t i = 0; i < schedule.times.size(); ++i) times[i + lead] = schedule.times[i];
  if (min_duration > times.sum()) times *= min_duration / times.sum();
  const double longest = 3. * times.sum();          // more time does not help: given up
  for (int iteration = 0; iteration < max_iterations; ++iteration) {
    traj.reset();
    fast_planner::PolynomialTraj::waypointsTraj(positions, v0, V3::Zero(), a0, V3::Zero(), times, traj);
    duration = traj.getTotalTime();
    const Peaks peaks = MeasurePeaks(traj);
    if (!std::isfinite(peaks.speed) || !std::isfinite(peaks.acceleration)) return false;
    if (peaks.speed <= v_max && peaks.acceleration <= a_max) return true;
    std::vector<double> factor(pieces, 1.);
    double begin = 0.;
    for (int i = 0; i < pieces; ++i) {
      double excess = 1.;
      const int samples = std::max(2, static_cast<int>(std::ceil(times[i] / .02)));
      for (int j = 0; j <= samples; ++j) {
        const double at = std::min(duration, begin + times[i] * j / samples);
        excess = std::max({excess, traj.evaluate(at, 1).norm() / v_max, std::sqrt(traj.evaluate(at, 2).norm() / a_max)});
      }
      begin += times[i];
      if (excess <= 1.) continue;
      excess = std::min(1.5, excess * 1.005);
      factor[i] = std::max(factor[i], excess);
      if (i > 0) factor[i - 1] = std::max(factor[i - 1], std::sqrt(excess));
      if (i + 1 < pieces) factor[i + 1] = std::max(factor[i + 1], std::sqrt(excess));
    }
    for (int i = 0; i < pieces; ++i) times[i] *= factor[i];
    if (times.sum() > longest) return false;
  }
  return false;
}

struct Timed { fast_planner::PolynomialTraj traj; double duration = 0; };

// The polynomials to try for a route, the shortest flight first: MakeTrajectory's, and with `local` also
// MakeLocalTrajectory's. The caller checks the swept volume, so it takes the next one when the first is refused.
inline std::vector<Timed> MakeTrajectories(const std::vector<V3>& route, const V3& v0, const V3& a0, double v_max,
                                           double a_max, double min_duration, bool local) {
  std::vector<Timed> out;
  Timed whole, piecewise;
  if (MakeTrajectory(route, v0, a0, v_max, a_max, min_duration, whole.traj, whole.duration)) out.push_back(whole);
  if (local && MakeLocalTrajectory(route, v0, a0, v_max, a_max, min_duration, piecewise.traj, piecewise.duration))
    out.insert(!out.empty() && out.front().duration <= piecewise.duration ? out.end() : out.begin(), piecewise);
  return out;
}

// The flight to a goal taken in flight: `make(minimum)` gives the polynomials to try, `heading(duration)` says whether the
// heading keeps its limits over that time, `check(traj, duration)` whether the flight is allowed (it sets `reason`). When the
// heading needs more time and nothing else is allowed, all is made again for 1.3 times the first such duration, at most three
// times. With one polynomial per call this is the loop as it was before SKID_DRONE_LOCAL_TIMING.
template <class Make, class Heading, class Check>
bool PlanInFlight(const Make& make, const Heading& heading, const Check& check, double minimum, fast_planner::PolynomialTraj& traj,
                  double& duration, std::string& reason) {
  for (int attempt = 0; attempt < 4; ++attempt) {
    std::vector<Timed> candidates = make(minimum);
    if (candidates.empty()) { reason = "no_cruise_polynomial_inside_limits"; return false; }
    double longer = 0;
    for (Timed& timed : candidates) {
      traj = timed.traj;
      duration = timed.duration;
      if (!heading(duration)) {
        reason = "heading_limits";
        if (longer == 0) longer = duration * 1.3;
        continue;
      }
      if (check(traj, duration)) return true;
    }
    if (longer == 0) return false;
    minimum = longer;
  }
  return false;
}

}  // namespace cruise
}  // namespace skid_aerial
