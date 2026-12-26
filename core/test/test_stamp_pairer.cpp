// StampPairer: a scan gets the pose of its own stamp, at 10 and 30 Hz, whichever arrives first and with missing poses.
#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <vector>

#include "skid_slam/core/stamp_pairer.hpp"

namespace {

struct Event
{
    double at;
    bool pose;
    int k;
};

// n scans at `hz`; the pose of scan k arrives `delay` s after it (< 0: before), both with up to `jitter` s more, in order;
// every `missing`-th pose never comes
std::vector<Event> events(double hz, int n, double delay, double jitter, int missing = 0)
{
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(0, jitter);
    std::vector<Event> e;
    double scan = -1, pose = -1;
    for (int k = 0; k < n; ++k) {
        scan = std::max(scan + 1e-6, k / hz + u(rng));
        pose = std::max(pose + 1e-6, k / hz + delay + u(rng));
        e.push_back({scan, false, k});
        if (!missing || k % missing != missing - 1)
            e.push_back({pose, true, k});
    }
    std::stable_sort(e.begin(), e.end(), [](const Event& a, const Event& b) { return a.at < b.at; });
    return e;
}

// Scans paired, in order, each with its own pose; checks that nothing else comes out
int paired(skid_slam::StampPairer<int, int>& pairer, const std::vector<Event>& events, double hz)
{
    int n = 0, last = -1;
    for (const auto& e : events)
        for (const auto& [scan, pose] : e.pose ? pairer.addPose(e.k / hz, e.k) : pairer.addScan(e.k / hz, e.k)) {
            EXPECT_EQ(scan, pose);
            EXPECT_GT(scan, last);
            last = scan;
            ++n;
        }
    return n;
}

class StampPairerRates : public ::testing::TestWithParam<double> {};

}  // namespace

TEST_P(StampPairerRates, EveryScanGetsItsOwnPose)
{
    const double hz = GetParam();
    for (const auto& [delay, jitter] : std::vector<std::pair<double, double>>{{-0.002, 0}, {0.005, 0}, {0.06, 0}, {0.005, 0.04}}) {
        skid_slam::StampPairer<int, int> pairer;
        EXPECT_EQ(paired(pairer, events(hz, 1000, delay, jitter), hz), 1000) << "delay " << delay << ", jitter " << jitter;
        EXPECT_EQ(pairer.dropped(), 0u);
    }
}

TEST_P(StampPairerRates, ScansWithoutAPoseAreDropped)
{
    const double hz = GetParam();
    skid_slam::StampPairer<int, int> pairer;
    EXPECT_EQ(paired(pairer, events(hz, 1000, 0.005, 0, 10), hz), 900);
    EXPECT_EQ(pairer.dropped() + pairer.waiting(), 100u);

    skid_slam::StampPairer<int, int> silent(1e-3, 50);   // no pose at all: a bounded queue
    for (int k = 0; k < 1000; ++k)
        EXPECT_TRUE(silent.addScan(k / hz, k).empty());
    EXPECT_EQ(silent.waiting(), 50u);
    EXPECT_EQ(silent.dropped(), 950u);
}

INSTANTIATE_TEST_SUITE_P(LidarRates, StampPairerRates, ::testing::Values(10.0, 30.0));
