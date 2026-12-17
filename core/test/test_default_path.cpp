// The default configuration (SOLiD + KISS-Matcher/small_gicp + asymmetric matching) must give exactly what
// SKiD-SLAM main (245831a) gave: the transcript of every callback on the synthetic pair is compared with the one
// recorded from that version (data/default_pair_golden.txt).
//
// Re-record (only from SKiD-SLAM main's map_fusion.cpp): SKID_RECORD_GOLDEN=1 ./skid_core_tests
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <future>
#include <fstream>
#include <sstream>

#include "pair_runner.hpp"

namespace {

std::string goldenPath() { return std::string(SKID_TEST_DATA_DIR) + "/default_pair_golden.txt"; }

std::string transcriptOf(const std::string& robot)
{
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(synthetic::baseConfig(robot, synthetic::tempDir("default_" + robot)),
                                synthetic::recordInto(t));
    const int self = skid_slam::robotNumber(robot);
    // As the ROS nodes do by default: a robot receives the keyframes of the robots with a lower number.
    synthetic::run(pair, fusion, self, [self](int other) { return other < self; });
    return t.text.str();
}

std::string fullTranscript()
{
    return "== jackal0\n" + transcriptOf("jackal0") + "== jackal1\n" + transcriptOf("jackal1");
}

}  // namespace

TEST(DefaultPath, SameAsSkidSlamMain)
{
    const std::string now = fullTranscript();
    if (std::getenv("SKID_RECORD_GOLDEN")) {
        std::ofstream(goldenPath()) << now;
        GTEST_SUCCEED() << "recorded " << goldenPath();
        return;
    }
    std::ifstream in(goldenPath());
    ASSERT_TRUE(in.good()) << "missing " << goldenPath();
    std::stringstream golden;
    golden << in.rdbuf();
    EXPECT_EQ(now, golden.str());
}

TEST(DefaultPath, Deterministic)
{
    // two instances with the same robot id and pcm_matrix_dir at the same time (each has its own PCM graph file)
    auto other = std::async(std::launch::async, [] { return transcriptOf("jackal1"); });
    const std::string first = transcriptOf("jackal1");
    EXPECT_EQ(first, other.get());
    // the graph files are removed with their instances
    for (const auto& f : std::filesystem::directory_iterator(synthetic::tempDir("default_jackal1")))
        ADD_FAILURE() << "left behind: " << f.path();
}

TEST(DefaultPath, Robot1AlignsToRobot0)
{
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(synthetic::baseConfig("jackal1", synthetic::tempDir("align1")), synthetic::recordInto(t));
    synthetic::run(pair, fusion, 1, [](int other) { return other == 0; });
    ASSERT_GT(t.verified, 1);
    ASSERT_TRUE(t.has_map);
    // odom -> map of robot 1 is robot 1's odometry frame in robot 0's: T_w_o1
    float x, y, z, roll, pitch, yaw;
    synthetic::toXYZRPY(pair.T_w_o1, x, y, z, roll, pitch, yaw);
    EXPECT_NEAR(t.last_map.x, x, 0.2);
    EXPECT_NEAR(t.last_map.y, y, 0.2);
    EXPECT_NEAR(t.last_map.yaw, yaw, 0.02);
}

TEST(DefaultPath, Robot0NeverMatches)
{
    synthetic::Pair pair;
    synthetic::Transcript t;
    skid_slam::MapFusion fusion(synthetic::baseConfig("jackal0", synthetic::tempDir("never0")), synthetic::recordInto(t));
    // even when it receives robot 1's keyframes
    synthetic::run(pair, fusion, 0, [](int) { return true; });
    EXPECT_EQ(t.verified, 0);
    EXPECT_EQ(t.map_transforms, 0);
}
