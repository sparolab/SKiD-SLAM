#pragma once

// Receiver-local estimate of where the RF source is, from the robot's own (position, RSSI) samples:
// the point p and reference level P0 that fit  RSSI = P0 - 10 n log10 |x - p|  best (least squares; P0 in closed
// form, p by a coarse and a fine grid). n is an assumption (2 = free space), not a calibration: with the
// distance_only RF model of the simulation the fit is exact; a real channel will fit worse, and `spread` says how
// much the estimate can be trusted: the largest distance from the best position to a position whose fit is not
// significantly worse (residual sum of squares within the 95 % region of a two-parameter fit,
// RSS <= RSS_min * (1 + 6 / (N - 3)), independent sample noise assumed), never below the fine grid step.
// ROS-free. Used by rssi_gradient_exploration_node (anchor_estimate_enabled, SKID_RSSI_ANCHOR_ESTIMATE);
// tested by test/test_rssi_anchor_fit.cpp.

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace skid_rendezvous {
namespace anchor_fit {

struct Sample { double x, y, dbm; };

struct Estimate {
  bool valid = false;
  double x = 0, y = 0, p0 = 0, rms = 0, spread = 0;
};

inline double Rms(const std::vector<Sample>& samples, double px, double py, double exponent, double* p0) {
  double sum = 0, sum2 = 0;
  for (const auto& s : samples) {
    const double v = s.dbm + 10. * exponent * std::log10(std::max(1., std::hypot(s.x - px, s.y - py)));
    sum += v; sum2 += v * v;
  }
  const double mean = sum / samples.size();
  if (p0) *p0 = mean;
  return std::sqrt(std::max(0., sum2 / samples.size() - mean * mean));
}

// Searches the square of half-width `half` around (cx, cy).
inline Estimate Fit(const std::vector<Sample>& samples, double cx, double cy, double half = 300., double exponent = 2.,
                    double coarse = 10., double fine = 2., std::size_t minimum_samples = 30) {
  Estimate e;
  if (samples.size() < minimum_samples || !(coarse > 0) || !(fine > 0) || !(half >= coarse)) return e;
  const int n = static_cast<int>(std::floor(2. * half / coarse + 1e-9)) + 1;
  std::vector<double> rms(static_cast<std::size_t>(n) * n);
  auto at = [&](int i, int j) -> double& { return rms[static_cast<std::size_t>(i) * n + j]; };
  double coarse_best = std::numeric_limits<double>::infinity();
  int bi = 0, bj = 0;
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < n; ++j) {
      at(i, j) = Rms(samples, cx - half + i * coarse, cy - half + j * coarse, exponent, nullptr);
      if (at(i, j) < coarse_best) { coarse_best = at(i, j); bi = i; bj = j; }
    }
  auto refine = [&](int i, int j, double* ox, double* oy) {
    const double bx = cx - half + i * coarse, by = cy - half + j * coarse;
    double best = at(i, j);
    *ox = bx; *oy = by;
    for (double x = bx - coarse; x <= bx + coarse + 1e-9; x += fine)
      for (double y = by - coarse; y <= by + coarse + 1e-9; y += fine) {
        const double r = Rms(samples, x, y, exponent, nullptr);
        if (r < best) { best = r; *ox = x; *oy = y; }
      }
    return best;
  };
  refine(bi, bj, &e.x, &e.y);
  e.rms = Rms(samples, e.x, e.y, exponent, &e.p0);
  // The region of positions whose fit is not significantly worse; 0.01 dB is taken as indistinguishable.
  const double f = 1. + 6. / (samples.size() - 3.), floor2 = 1e-4;
  e.spread = fine;
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < n; ++j) {
      const double x = cx - half + i * coarse, y = cy - half + j * coarse, r = at(i, j);
      if (r * r <= e.rms * e.rms * f + floor2) {
        e.spread = std::max(e.spread, std::hypot(x - e.x, y - e.y));
        continue;
      }
      // A second minimum (the mirror image of a straight track) can hide between the grid points: refine it.
      if (std::hypot(x - e.x, y - e.y) <= 2. * coarse || r > 4. * coarse_best + .05) continue;
      bool minimum = true;
      for (int di = -1; di <= 1 && minimum; ++di)
        for (int dj = -1; dj <= 1 && minimum; ++dj) {
          const int a = i + di, b = j + dj;
          if ((di || dj) && a >= 0 && a < n && b >= 0 && b < n && at(a, b) < r) minimum = false;
        }
      if (!minimum) continue;
      double rx, ry;
      const double refined = refine(i, j, &rx, &ry);
      if (refined * refined <= e.rms * e.rms * f + floor2)
        e.spread = std::max(e.spread, std::hypot(rx - e.x, ry - e.y));
    }
  e.valid = std::isfinite(e.rms);
  return e;
}

// Diagonal of the bounding box of the sample positions: how far apart the measurements were taken.
inline double Baseline(const std::vector<Sample>& samples) {
  if (samples.empty()) return 0.;
  double x0 = samples[0].x, x1 = x0, y0 = samples[0].y, y1 = y0;
  for (const auto& s : samples) {
    x0 = std::min(x0, s.x); x1 = std::max(x1, s.x); y0 = std::min(y0, s.y); y1 = std::max(y1, s.y);
  }
  return std::hypot(x1 - x0, y1 - y0);
}

}  // namespace anchor_fit
}  // namespace skid_rendezvous
