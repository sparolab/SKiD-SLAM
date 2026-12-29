// The default configuration (SOLiD + KISS-Matcher/small_gicp + asymmetric matching) must keep its behaviour: the
// transcript of every callback on the synthetic pair is compared with a recorded one (data/default_pair_golden.txt).
//
// First recorded from SKiD-SLAM main (245831a). Recorded again on 2026-12-29 with PCM's direction corrected and the back
// end's constraints made from held loops only (see test_pcm_direction.cpp): the version before compared a loop with the
// inverse of another one, so PCM held 25 of this pair's 50 loops, all of them right; now it holds 50 of 50, and more
// transforms and loop constraints follow from that.
// Recorded in the ROS Noetic image; other PCL and Eigen versions differ in the last digits.
//
// Re-record (only for an intended change of behaviour): SKID_RECORD_GOLDEN=1 ./skid_core_tests
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <sys/wait.h>
#include <unistd.h>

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

// The transcript of robot `robot`, computed in a child process. KISS-Matcher v1.0.2 keeps about 7.5 GB per
// synthetic pair run (also on SKiD-SLAM main), so two runs in one process would hold twice that.
std::string transcriptInChild(const std::string& robot)
{
    int fds[2];
    if (pipe(fds) != 0) return "pipe failed";
    const pid_t pid = fork();
    if (pid < 0) return "fork failed";
    if (pid == 0) {
        close(fds[0]);
        const std::string text = transcriptOf(robot);
        size_t done = 0;
        while (done < text.size()) {
            const ssize_t n = write(fds[1], text.data() + done, text.size() - done);
            if (n <= 0) _exit(2);
            done += static_cast<size_t>(n);
        }
        close(fds[1]);
        _exit(0);
    }
    close(fds[1]);
    std::string text;
    char buf[4096];
    ssize_t n;
    while ((n = read(fds[0], buf, sizeof(buf))) > 0) text.append(buf, static_cast<size_t>(n));
    close(fds[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) return "child failed, status " + std::to_string(status);
    return text;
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
    for (const auto& f : std::filesystem::directory_iterator(synthetic::tempDir("default_jackal1")))
        std::filesystem::remove_all(f.path());  // left by an earlier, killed run
    // each pass in its own process (see transcriptInChild); the check is the same
    const std::string first = transcriptInChild("jackal1");
    const std::string second = transcriptInChild("jackal1");
    EXPECT_FALSE(first.empty());
    EXPECT_EQ(first, second);
    // the PCM graph files are removed with their instances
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
