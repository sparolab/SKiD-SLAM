// The IMU model from poses (imu_pose_model.h) against motions whose truth is known.
#include <gtest/gtest.h>
#include <functional>
#include <vector>
#include "skid_hardware/imu_pose_model.h"

using skid_hardware::ImuPoseModel;
using Q = ignition::math::Quaterniond;
using V = ignition::math::Vector3d;
using P = ignition::math::Pose3d;

namespace {
const V kGravity(0, 0, -9.8);
struct Record {
  std::vector<ImuPoseModel::Sample> s;
  Q integrated = Q::Identity, first, last;
};
Record run(const std::function<P(double)>& pose, double seconds, double step = 0.001, double rate = 200) {
  Record r;
  ImuPoseModel m;
  ImuPoseModel::Sample q;
  const int n = int(std::lround(seconds / step));
  for (int i = 0; i <= n; ++i) {
    if (!m.Add(i * step, pose(i * step), step, rate, kGravity, q)) continue;
    if (!r.s.empty()) {
      const V a = q.gyro * (q.stamp - r.s.back().stamp);
      const double l = a.Length();
      Q d;
      if (l > 0) d.Axis(a / l, l);
      r.integrated = r.integrated * d;
    } else {
      r.first = q.orientation;
    }
    r.last = q.orientation;
    r.s.push_back(q);
  }
  return r;
}
double deg(const Q& a, const Q& b) { return ImuPoseModel::RotationVector(a.Inverse() * b).Length() * 180 / M_PI; }
}  // namespace

TEST(ImuPoseModel, SlowRotationIsNotLost) {
  // 0.05 rad/s: 0.00025 rad between two samples, where ignition's ToAxis gives no rotation at all
  const Record r = run([](double t) { return P(V::Zero, Q(0, 0, 0.05 * t)); }, 10);
  for (const auto& q : r.s) ASSERT_NEAR(q.gyro.Z(), 0.05, 1e-6);
  EXPECT_LT(deg(r.integrated, r.first.Inverse() * r.last), 1e-6);
}

TEST(ImuPoseModel, IntegralIsTheTrueRotationThroughATurnWithVibration) {
  // a turn on the spot, tilting, with 60 Hz shaking of 0.2 deg: integrated over 20 s
  const auto pose = [](double t) {
    return P(V(0, 0, 0.002 * std::sin(2 * M_PI * 40 * t)),
             Q(0.15 * std::sin(0.7 * t) + 0.0035 * std::sin(2 * M_PI * 60 * t), 0.1 * std::sin(1.1 * t), 0.35 * t));
  };
  const Record r = run(pose, 20);
  EXPECT_LT(deg(r.integrated, r.first.Inverse() * r.last), 1e-3);
}

TEST(ImuPoseModel, StandingStillMeasuresGravityAlone) {
  const Q tilt(0.17, -0.06, 2.0);
  const Record r = run([&](double) { return P(V(3, 4, 5), tilt); }, 1);
  for (const auto& q : r.s) {
    ASSERT_LT(q.gyro.Length(), 1e-9);
    ASSERT_LT((q.force - tilt.RotateVectorReverse(-kGravity)).Length(), 1e-6);
  }
}

TEST(ImuPoseModel, ForceIsTheMeanAccelerationAndAnImpactStaysIn) {
  // falls 0.1 m and stops within one step: the velocity change of the stop is in the samples, whole
  const double h = 0.1, t0 = std::sqrt(2 * h / 9.8), v = 9.8 * t0;
  const Record r = run([&](double t) { return P(V(0, 0, t < t0 ? h - 4.9 * t * t : 0), Q::Identity); }, 0.5);
  double impulse = 0, peak = 0;
  for (const auto& q : r.s) {
    impulse += (q.force.Z() - 9.8) * 0.005;
    peak = std::max(peak, q.force.Z());
    if (q.stamp > 0.02 && q.stamp < t0 - 0.01) ASSERT_NEAR(q.force.Z(), 0, 1e-6);   // free fall
  }
  EXPECT_NEAR(impulse, 0.0, 0.06);      // down and stopped: the whole change of velocity is none (first two steps unseen)
  EXPECT_GT(peak, 0.9 * v / 0.005);
}

TEST(ImuPoseModel, RateStampsAndRepeatedSteps) {
  ImuPoseModel m;
  ImuPoseModel::Sample q;
  std::vector<double> t;
  for (int i = 0; i < 1000; ++i)
    for (int again = 0; again < 2; ++again)   // the callback may see a step twice
      if (m.Add(i * 0.001, P(), 0.001, 200, kGravity, q)) t.push_back(q.stamp);
  ASSERT_GT(t.size(), 195u);
  for (size_t i = 1; i < t.size(); ++i) ASSERT_NEAR(t[i] - t[i - 1], 0.005, 1e-9);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
