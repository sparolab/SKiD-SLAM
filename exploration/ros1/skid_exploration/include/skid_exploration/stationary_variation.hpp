#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

// Start check "variation" of fastlio_cloud_filter (parameter ~stationary_check, default "offset" = the check it always had).
// "offset" takes the mean turn rate for motion, so a robot that stands still is refused when its gyro has a large start bias.
// "variation" judges motion by how much the turn rate varies in the window, allows a constant offset up to an upper limit of its
// own, and looks for a slow constant roll or pitch with the accelerometer: the direction of the mean specific force must not
// drift between the two halves of the window. A constant turn about the vertical below the offset limit looks the same as a
// gyro bias to an IMU: neither check sees it.
//
// The default limits belong to a 200 Hz ICM-40609-D (Livox Mid-360), data sheet TDK DS-000330 v1.2:
//   gyro_std         3 x white noise, 7.854e-5 rad/s/sqrt(Hz) * sqrt(200 Hz) = 1.111e-3 rad/s
//   gyro_offset      zero-rate tolerance 1 deg/s per axis: three axes are longer than 4.594 sigma with chance 1e-4
//   direction_drift  accelerometer noise 9.807e-4 m/s2/sqrt(Hz): two means of 100 samples each differ by more with chance 1e-4;
//                    the halves are 0.5 s apart, so a constant roll or pitch rate above 1.7e-3 rad/s is seen
// Another sensor or rate needs its own values.
namespace skid_exploration {

struct VariationLimits {
  double gyro_std = 3.33e-3;        // rad/s, each axis
  double gyro_offset = 0.0802;      // rad/s, length of the mean
  double direction_drift = 8.6e-4;  // rad, mean specific force of the first half against the second half
  std::size_t minimum_samples = 150;
};

enum class VariationResult { kStill, kTooFewSamples, kTurnRateVaries, kOffsetTooLarge, kDirectionDrifts };

inline const char* VariationResultName(VariationResult r) {
  switch (r) {
    case VariationResult::kStill: return "still";
    case VariationResult::kTooFewSamples: return "too few samples";
    case VariationResult::kTurnRateVaries: return "the turn rate varies";
    case VariationResult::kOffsetTooLarge: return "the mean turn rate is above the offset limit";
    default: return "the direction of the mean acceleration drifts";
  }
}

// Samples: random-access container of elements with ax, ay, az [m/s2] and gx, gy, gz [rad/s], oldest first.
template <typename Samples>
VariationResult CheckVariation(const Samples& samples, const VariationLimits& limits) {
  const std::size_t n = samples.size();
  if (n < std::max<std::size_t>(limits.minimum_samples, 4)) return VariationResult::kTooFewSamples;
  std::array<double, 3> mean{{0., 0., 0.}}, square{{0., 0., 0.}}, first{{0., 0., 0.}}, second{{0., 0., 0.}};
  for (std::size_t i = 0; i < n; ++i) {
    const auto& s = samples[i];
    const double g[3] = {s.gx, s.gy, s.gz};
    const double a[3] = {s.ax, s.ay, s.az};
    for (int k = 0; k < 3; ++k) {
      mean[k] += g[k] / n;
      (i < n / 2 ? first : second)[k] += a[k];
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    const auto& s = samples[i];
    const double g[3] = {s.gx, s.gy, s.gz};
    for (int k = 0; k < 3; ++k) square[k] += (g[k] - mean[k]) * (g[k] - mean[k]);
  }
  for (int k = 0; k < 3; ++k)
    if (!(std::sqrt(square[k] / (n - 1)) <= limits.gyro_std)) return VariationResult::kTurnRateVaries;
  if (!(std::sqrt(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]) <= limits.gyro_offset))
    return VariationResult::kOffsetTooLarge;
  const double cx = first[1] * second[2] - first[2] * second[1];
  const double cy = first[2] * second[0] - first[0] * second[2];
  const double cz = first[0] * second[1] - first[1] * second[0];
  const double dot = first[0] * second[0] + first[1] * second[1] + first[2] * second[2];
  if (!(std::atan2(std::sqrt(cx * cx + cy * cy + cz * cz), dot) <= limits.direction_drift))
    return VariationResult::kDirectionDrifts;
  return VariationResult::kStill;
}

}  // namespace skid_exploration
