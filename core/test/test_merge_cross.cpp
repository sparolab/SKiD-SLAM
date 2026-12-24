// Which of the worker's registrations (cross events) RobotMerge gives to the SKiD PCM (backend full). The worker is
// scripted (fixtures/scripted_merge_worker.py); RobotMerge and MapFusion are the real ones.
#include <gtest/gtest.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include "skid_slam/merge/robot_merge.hpp"

using namespace skid_slam::merge;
namespace {
class MergeCross : public ::testing::Test
{
protected:
    std::string dir;
    std::unique_ptr<RobotMerge> robot;
    std::uint64_t next = 0;

    void SetUp() override { start(MergeOptions()); }
    void start(MergeOptions o)
    {
        TearDown();
        char path[] = "/tmp/skid-merge-cross-XXXXXX";
        const auto p = mkdtemp(path);
        ASSERT_NE(p, nullptr);
        dir = p;
        o.out_dir = dir;
        o.full = true;
        o.meet_register = true;
        o.worker.rssi = false;
        o.worker.python = "/usr/bin/python3";
        o.worker.worker = SKID_TEST_SCRIPTED_WORKER;
        RobotMerge::Outbox box;
        box.send = [](const std::string&, const std::string&, std::uint64_t, double, std::shared_ptr<const void>) {};
        box.broadcast = [](const std::string&, std::uint64_t, double, std::shared_ptr<const void>) {};
        robot = std::make_unique<RobotMerge>(o, std::vector<std::string>{"robot1", "robot2", "robot3"}, "robot1", box,
                                             [](std::uint64_t, auto done) { done(nullptr); });
    }
    void TearDown() override
    {
        robot.reset();
        if (!dir.empty()) std::filesystem::remove_all(dir);  // only this fixture's mkdtemp directory
        dir.clear();
    }
    static std::string cross(int id, const std::string& stage, const std::string& source = "region",
                             const std::string& target_robot = "robot1", double x = 0, double yaw_deg = 0)
    {
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity(), X = T;
        T.topLeftCorner<3, 3>() = Eigen::AngleAxisd(yaw_deg * M_PI / 180, Eigen::Vector3d::UnitZ()).matrix();
        T(0, 3) = x;
        X(0, 3) = 10.0 * id;
        Json::Value e;
        e["event"] = "cross";
        e["cross_id"] = id;
        e["target_robot_id"] = target_robot;
        e["source_robot_id"] = target_robot == "robot3" ? "robot2" : "robot3";
        e["target_keyframe_id"] = e["source_keyframe_id"] = id;
        e["T"] = matrixJson(T);
        e["X_target"] = e["X_source"] = matrixJson(X);
        e["guided"] = false;
        e["stage"] = stage;
        e["source"] = source;
        return json(e) + "\n";
    }
    static std::string verdict(int id, bool accepted, const std::string& gate = "graph_chi2")
    {
        Json::Value e;
        e["event"] = "cross_verdict";
        e["cross_id"] = id;
        e["accepted"] = accepted;
        e["gate"] = gate;
        return json(e) + "\n";
    }
    // the worker's answer to the next keyframe
    void answer(const std::string& lines)
    {
        ++next;
        robot->ownKeyframe(double(next), next, Eigen::Matrix4d::Identity(),
                           std::vector<std::uint8_t>(lines.begin(), lines.end()), -40);
    }
    std::vector<Json::Value> events(const std::string& name)
    {
        std::vector<Json::Value> out;
        robot.reset();  // closes the logs
        std::ifstream f(dir + "/fusion_robot1.jsonl");
        std::string line;
        while (std::getline(f, line)) {
            std::istringstream in(line);
            Json::Value v;
            in >> v;
            if (v["event"] == name) out.push_back(v);
        }
        return out;
    }
    static std::vector<int> ids(const Json::Value& a)
    {
        std::vector<int> v;
        for (const auto& x : a) v.push_back(x.asInt());
        return v;
    }
};

TEST_F(MergeCross, RejectedAfterJoinNeverReachesThePcm)
{
    // the rejected ones agree with each other and are the larger clique: PCM would choose them
    for (int i = 0; i < 6; ++i) answer(cross(i, "after_join") + verdict(i, true));
    for (int i = 6; i < 16; ++i) answer(cross(i, "after_join", "region", "robot1", 45) + verdict(i, false));
    answer(cross(16, "after_join") + verdict(16, true));
    const auto log = events("pcm");
    ASSERT_EQ(log.size(), 7u);
    EXPECT_EQ(ids(log.back()["loops"]), (std::vector<int>{0, 1, 2, 3, 4, 5, 16}));
    EXPECT_EQ(events("cross_dropped").size(), 10u);
    const auto estimates = events("estimate");  // robot3's frame: from the accepted crosses (0 m), never 45 m
    ASSERT_FALSE(estimates.empty());
    for (const auto& e : estimates) EXPECT_NEAR(e["T_other_this"][0].asDouble(), 0.0, 0.01);
}

TEST_F(MergeCross, EachDroppedCrossIsLogged)
{
    answer(cross(5, "after_join") + verdict(5, false));
    EXPECT_TRUE(robot->frames().empty());
    const auto dropped = events("cross_dropped");
    ASSERT_EQ(dropped.size(), 1u);
    EXPECT_EQ(dropped[0]["cross_id"].asInt(), 5);
    EXPECT_EQ(dropped[0]["other"].asString(), "robot3");
    EXPECT_EQ(dropped[0]["reason"].asString(), "graph_chi2");
}

TEST_F(MergeCross, BeforeJoinIsUsedAtOnceWhateverTheLaterVerdict)
{
    answer(cross(0, "before_join"));
    answer(cross(1, "before_join") + verdict(0, false, "join_clique") + verdict(1, true, "join_clique"));
    const auto log = events("pcm");
    ASSERT_EQ(log.size(), 2u);
    EXPECT_DOUBLE_EQ(log[0]["replay_time"].asDouble(), 1.0);  // not held until the join
    EXPECT_EQ(ids(log[1]["loops"]), (std::vector<int>{0, 1}));
}

TEST_F(MergeCross, AfterJoinWithoutVerdictIsNotUsed)
{
    answer(cross(0, "after_join"));
    answer(cross(1, "after_join") + verdict(1, true) + cross(2, "after_join"));
    answer(verdict(1, true));  // another cross's verdict does not release cross 2
    const auto dropped = events("cross_dropped");
    ASSERT_EQ(dropped.size(), 2u);  // 0: replaced by the next cross; 2: still waiting at the end
    EXPECT_EQ(dropped[0]["cross_id"].asInt(), 0);
    EXPECT_EQ(dropped[1]["cross_id"].asInt(), 2);
    for (const auto& d : dropped) EXPECT_EQ(d["reason"].asString(), "no_verdict");
}

TEST_F(MergeCross, TeammatesCrossIsNeitherUsedNorLogged)
{
    answer(cross(0, "after_join", "region", "robot3") + verdict(0, false)
           + cross(1, "after_join", "region", "robot3") + verdict(1, true));
    EXPECT_TRUE(robot->frames().empty());
    EXPECT_TRUE(events("cross_dropped").empty());
}

TEST_F(MergeCross, ProximityMeetingCountsOnlyUsedCrosses)
{
    Json::Value report;
    robot->onMeetRegistered([&](const Json::Value& v) { report = v; });
    robot->proximityMeeting("robot3", 4, 0.5);
    Json::Value done;
    done["event"] = "meet_proximity";
    done["meeting"] = 4;
    done["source_robot_id"] = "robot3";
    answer(cross(0, "after_join", "meet_proximity") + verdict(0, false)
           + cross(1, "after_join", "meet_proximity") + verdict(1, true) + json(done) + "\n");
    ASSERT_TRUE(report.isMember("crosses"));
    EXPECT_EQ(report["crosses"].asInt(), 1);
}

// Two registrations at the same keyframe position whose rotations differ: 10 deg = 0.17 rad, far inside the mixed limit
// of 5.0, so only the rotation limit tells them apart.
TEST_F(MergeCross, RotationLimitSplitsAPairTheMixedLimitAccepts)
{
    for (const double limit : {0.0, 3.3}) {
        MergeOptions o;
        o.pcm_max_rotation_deg = limit;
        start(o);
        next = 0;
        answer(cross(0, "before_join"));
        answer(cross(0, "before_join", "region", "robot1", 0, 10));
        const auto log = events("pcm");
        ASSERT_EQ(log.size(), 2u) << "limit " << limit;
        EXPECT_EQ(log[1]["accepted"].size(), limit > 0 ? 1u : 2u) << "limit " << limit;
    }
}

TEST_F(MergeCross, RotationLimitKeepsAPairWithinIt)
{
    EXPECT_DOUBLE_EQ(MergeOptions().pcm_max_rotation_deg, 3.3);
    answer(cross(0, "before_join"));
    answer(cross(0, "before_join", "region", "robot1", 0, 3.2));
    const auto log = events("pcm");
    ASSERT_EQ(log.size(), 2u);
    EXPECT_EQ(log[1]["accepted"].size(), 2u);
}
}  // namespace
