// SKID_MEET_BEFORE_JOIN's trigger (close_pair.hpp): when a teammate that is not in the map yet counts as close.
#include <gtest/gtest.h>

#include "skid_slam/merge/close_pair.hpp"

using skid_slam::merge::ClosePair;

namespace {
// samples every 1 s from t0 on; returns the stamps at which an attempt started
std::vector<double> feed(ClosePair& c, double t0, int n, double dbm, bool joined = false)
{
    std::vector<double> out;
    for (int i = 0; i < n; ++i)
        if (c.sample("b", t0 + i, dbm, joined)) out.push_back(t0 + i);
    return out;
}
}  // namespace

TEST(ClosePair, AfterTheHoldAndThenEvery30sUntilJoined)
{
    ClosePair c;
    EXPECT_TRUE(feed(c, 0, 20, -55).empty());
    const auto a = feed(c, 20, 100, -45);  // the median of five passes the limit with the third sample
    ASSERT_EQ(a.size(), 4u);
    EXPECT_DOUBLE_EQ(a[0], 25.0);
    EXPECT_DOUBLE_EQ(a[1], 55.0);
    EXPECT_DOUBLE_EQ(a[3], 115.0);
    EXPECT_EQ(c.attempts("b"), 4u);
    EXPECT_TRUE(feed(c, 120, 100, -45, true).empty());
}

TEST(ClosePair, PartingAndComingBackIsNoShortCut)
{
    ClosePair c;
    ASSERT_EQ(feed(c, 0, 6, -45).size(), 1u);  // at 3 s
    feed(c, 6, 6, -60);
    const auto a = feed(c, 12, 30, -45);
    ASSERT_EQ(a.size(), 1u);
    EXPECT_GE(a[0], 33.0);
}

TEST(ClosePair, NeverForAJoinedTeammateAGapOrASingleSpike)
{
    ClosePair c;
    EXPECT_TRUE(feed(c, 0, 100, -30, true).empty());
    EXPECT_FALSE(c.sample("b", 200, -30, false));
    EXPECT_FALSE(c.sample("b", 210, -30, false));  // samples 10 s apart are no hold
    EXPECT_FALSE(c.sample("b", 220, -30, false));
    ClosePair d;
    for (int i = 0; i < 60; ++i) EXPECT_FALSE(d.sample("b", i, i % 5 == 0 ? -20 : -60, false));
    EXPECT_FALSE(d.sample("b", 60, std::nan(""), false));
}

TEST(ClosePair, NoFurtherAttemptWithoutNewGround)
{
    ClosePair c;
    ASSERT_EQ(feed(c, 0, 6, -45).size(), 1u);
    for (int i = 6; i < 100; ++i) EXPECT_FALSE(c.sample("b", i, -45, false, false));
    EXPECT_TRUE(c.sample("b", 100, -45, false, true));  // at once when it comes: the 30 s are long over
}
