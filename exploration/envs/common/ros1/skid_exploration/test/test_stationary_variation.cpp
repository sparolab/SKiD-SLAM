#include <gtest/gtest.h>

#include <deque>
#include <random>

#include "skid_exploration/stationary_variation.hpp"

using skid_exploration::CheckVariation;
using skid_exploration::VariationLimits;
using skid_exploration::VariationResult;

namespace {
struct Sample { double ax, ay, az, gx, gy, gz; };
constexpr double kGyroWhite = 1.111e-3, kAccWhite = 0.01387, kG = 9.80665;

// one second at 200 Hz: gyro offset, a constant turn rate, a vibration of the turn rate (amplitude, 25 Hz)
std::deque<Sample> Window(unsigned seed, const double (&offset)[3], const double (&rate)[3], double vibration = 0., double tilt0 = 0.01) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0., 1.);
  std::deque<Sample> out;
  for (int i = 0; i < 200; ++i) {
    const double t = i * 0.005, roll = tilt0 + rate[0] * t, pitch = rate[1] * t, v = vibration * std::sin(2 * M_PI * 25 * t);
    out.push_back({-kG * std::sin(pitch) + kAccWhite * n(rng), kG * std::sin(roll) * std::cos(pitch) + kAccWhite * n(rng),
                   kG * std::cos(roll) * std::cos(pitch) + kAccWhite * n(rng), offset[0] + rate[0] + v + kGyroWhite * n(rng),
                   offset[1] + rate[1] + kGyroWhite * n(rng), offset[2] + rate[2] + kGyroWhite * n(rng)});
  }
  return out;
}
const double kNone[3] = {0., 0., 0.};
}  // namespace

TEST(StationaryVariation, StandstillWithTheOffsetsRefusedInTheGateIsAccepted) {
  const double a[3] = {0.0047, 0.0449, -0.0327}, b[3] = {-0.0182, -0.0238, -0.0487};     // 0.056 and 0.057 rad/s
  int still = 0;
  for (unsigned s = 0; s < 1000; ++s) {
    still += CheckVariation(Window(s, a, kNone), VariationLimits()) == VariationResult::kStill;
    still += CheckVariation(Window(5000 + s, b, kNone), VariationLimits()) == VariationResult::kStill;
  }
  EXPECT_GE(still, 1995);      // expected about 2000 * (1 - 1e-4)
}

TEST(StationaryVariation, OffsetAboveTheLimitIsRefused) {
  const double o[3] = {0.052, 0.052, 0.052};                                             // 0.090 rad/s
  for (unsigned s = 0; s < 200; ++s)
    EXPECT_EQ(CheckVariation(Window(s, o, kNone), VariationLimits()), VariationResult::kOffsetTooLarge);
}

TEST(StationaryVariation, SlowConstantRollOrPitchIsRefusedByTheAccelerometer) {
  const double o[3] = {0.01, 0.01, 0.01};
  for (const double rate : {0.004, -0.004, 0.02, 0.06}) {                                // 0.23 to 3.4 deg/s
    const double roll[3] = {rate, 0., 0.}, pitch[3] = {0., rate, 0.};
    for (unsigned s = 0; s < 200; ++s) {
      EXPECT_EQ(CheckVariation(Window(s, o, roll), VariationLimits()), VariationResult::kDirectionDrifts) << rate;
      EXPECT_EQ(CheckVariation(Window(s, o, pitch), VariationLimits()), VariationResult::kDirectionDrifts) << rate;
    }
  }
}

TEST(StationaryVariation, FastTurnIsRefused) {
  const double yaw[3] = {0., 0., 0.2};
  EXPECT_EQ(CheckVariation(Window(1, kNone, yaw), VariationLimits()), VariationResult::kOffsetTooLarge);
}

TEST(StationaryVariation, StartingToTurnIsRefused) {
  auto w = Window(2, kNone, kNone);
  for (int i = 150; i < 200; ++i) w[i].gz += 0.05 * (i - 150) / 50.;
  EXPECT_EQ(CheckVariation(w, VariationLimits()), VariationResult::kTurnRateVaries);
}

TEST(StationaryVariation, VibrationIsRefused) {
  for (unsigned s = 0; s < 200; ++s)
    EXPECT_EQ(CheckVariation(Window(s, kNone, kNone, 0.01), VariationLimits()), VariationResult::kTurnRateVaries);
}

// The named gap: an IMU cannot tell this from a bias. The test fails if somebody believes it is closed.
TEST(StationaryVariation, SlowConstantYawIsNotSeen) {
  const double yaw[3] = {0., 0., 0.05};
  EXPECT_EQ(CheckVariation(Window(3, kNone, yaw), VariationLimits()), VariationResult::kStill);
}

TEST(StationaryVariation, TooFewSamplesAndBadNumbersAreRefused) {
  auto w = Window(4, kNone, kNone);
  w.resize(149);
  EXPECT_EQ(CheckVariation(w, VariationLimits()), VariationResult::kTooFewSamples);
  w = Window(4, kNone, kNone);
  w[10].gx = std::nan("");
  EXPECT_NE(CheckVariation(w, VariationLimits()), VariationResult::kStill);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
