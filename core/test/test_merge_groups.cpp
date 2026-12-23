// Four robots whose merges start as two separate pairs: robot1-robot2 and robot3-robot4 are joined, then the two groups
// meet (a registration between robot2 and robot3). The real RobotMerge and MapFusion of every robot (backend full,
// robot_graph_noise marginal, as the exploration runs); Commerge++ is the scripted worker, so this tests the back end's
// bookkeeping, not registration quality. All registrations here are exact.
//
// These tests document PRESENT BEHAVIOUR; two of them show weaknesses that need at least four robots or a group
// without the fleet's first robot, whose frame anchors the robot-frame graph (map_fusion.cpp gtsamFactorGraph).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <set>
#include <sstream>

#include <Eigen/Geometry>

#include "skid_slam/merge/robot_merge.hpp"

using namespace skid_slam::merge;
namespace {

const std::vector<std::string> kFleet{"robot1", "robot2", "robot3", "robot4"};

Eigen::Matrix4d pose(double x, double y, double yaw)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.topLeftCorner<3, 3>() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T(0, 3) = x;
    T(1, 3) = y;
    return T;
}

class MergeGroups : public ::testing::Test
{
protected:
    std::string dir;
    std::vector<std::unique_ptr<RobotMerge>> robot;
    std::deque<skid_slam::link::Message> queue;
    std::function<bool(int, int)> up = [](int, int) { return true; };
    // each robot's odometry frame in the world: 30-60 m apart and turned
    const std::vector<Eigen::Matrix4d> W{pose(0, 0, 0), pose(40, 10, 0.5), pose(-20, 50, -1.0), pose(30, -40, 2.0)};
    int next = 0;
    double t = 0;
    std::string noise = "marginal";

    static int number(const std::string& r) { return r.back() - '1'; }
    void SetUp() override
    {
        char path[] = "/tmp/skid-merge-groups-XXXXXX";
        const auto p = mkdtemp(path);
        ASSERT_NE(p, nullptr);
        dir = p;
        MergeOptions o;
        o.out_dir = dir;
        o.full = true;
        o.robot_graph_noise = noise;
        o.worker.rssi = false;
        o.worker.python = "/usr/bin/python3";
        o.worker.worker = SKID_TEST_SCRIPTED_WORKER;
        for (const auto& id : kFleet) {
            RobotMerge::Outbox box;
            box.send = [this, id](const std::string& to, const std::string& type, std::uint64_t bytes, double at,
                                  std::shared_ptr<const void> payload) {
                if (!up(number(id), number(to))) return;  // out of range: lost (the link model drops it after 30 s)
                skid_slam::link::Message m;
                m.from = id; m.to = to; m.type = type; m.bytes = bytes; m.sent = at; m.payload = payload;
                queue.push_back(m);
            };
            box.broadcast = [id, send = box.send](const std::string& type, std::uint64_t bytes, double at,
                                                  std::shared_ptr<const void> payload) {
                for (const auto& to : kFleet)
                    if (to != id) send(to, type, bytes, at, payload);
            };
            robot.push_back(std::make_unique<RobotMerge>(o, kFleet, id, box, [](std::uint64_t, auto done) { done(nullptr); }));
        }
    }
    void TearDown() override
    {
        close();
        if (!dir.empty()) std::filesystem::remove_all(dir);  // only this fixture's mkdtemp directory
    }
    // last one first: a worker started later holds the earlier ones' pipes too (fork), so the first cannot end before
    void close() { while (!robot.empty()) robot.pop_back(); }
    // one exact registration of robots a and b (0..): keyframe of a at world place P, b's 1 m beside it. The scripted
    // worker answers a's keyframe with it, in a and in every robot that receives that keyframe.
    // (off: b's place is wrong by that many metres)
    void registration(int a, int b, double x, double y, double off = 0)
    {
        const int id = ++next;
        const Eigen::Matrix4d P = pose(x, y, 0.1 * id), Q = P * pose(1, 0, 0.2);
        Json::Value e;
        e["event"] = "cross";
        e["cross_id"] = id;
        e["target_robot_id"] = kFleet[a];
        e["source_robot_id"] = kFleet[b];
        e["target_keyframe_id"] = e["source_keyframe_id"] = id;
        e["T"] = matrixJson(P.inverse() * Q * pose(off, 0, 0));
        e["X_target"] = matrixJson(W[a].inverse() * P);
        e["X_source"] = matrixJson(W[b].inverse() * Q);
        e["guided"] = false;
        e["stage"] = "before_join";
        const std::string line = json(e);
        t += 1;
        robot[a]->ownKeyframe(t, id, W[a].inverse() * P, std::vector<std::uint8_t>(line.begin(), line.end()), -40);
        drain();
    }
    void drain()
    {
        while (!queue.empty()) {
            const auto m = queue.front();
            queue.pop_front();
            robot[number(m.to)]->receive(m, t);
        }
    }
    void join(int a, int b) { for (int i = 0; i < 3; ++i) registration(a, b, 8.0 * i, 5.0 * a); }
    // error (m) of robot b's frame as robot a holds it; -1: a has no frame for b
    double error(int a, int b) const
    {
        const auto& f = robot[a]->frames();
        const auto it = f.find(kFleet[b]);
        if (it == f.end()) return -1;
        const Eigen::Matrix4d D = (W[a].inverse() * W[b]).inverse() * it->second;
        return D.topRightCorner<3, 1>().norm();
    }
    void say(const char* what) const
    {
        for (int a = 0; a < 4; ++a) {
            std::printf("[groups] %-34s %s holds:", what, kFleet[a].c_str());
            for (int b = 0; b < 4; ++b)
                if (b != a) std::printf(" %s %s", kFleet[b].c_str(), error(a, b) < 0 ? "-" : (std::to_string(error(a, b)) + " m").c_str());
            std::printf("\n");
        }
    }
};

const auto kSameGroup = [](int a, int b) { return a / 2 == b / 2; };

TEST_F(MergeGroups, AllLinkedFromTheStartEveryPairRegistered)
{
    // the plain case: six pairs, everyone hears everyone
    for (int a = 0; a < 4; ++a)
        for (int b = a + 1; b < 4; ++b) join(a, b);
    say("six pairs");
    for (int a = 0; a < 4; ++a)
        for (int b = 0; b < 4; ++b)
            if (a != b) { EXPECT_GE(error(a, b), 0); EXPECT_LT(error(a, b), 0.05) << a + 1 << b + 1; }
}

TEST_F(MergeGroups, APairWithoutTheFirstRobotGetsNoFrames)
{
    // the groups are out of each other's range. robot1-robot2 know each other; robot3-robot4 registered just as well
    // but the robot-frame graph has nothing that ties it to robot1, so it is not optimized and no frame is published
    up = kSameGroup;
    join(0, 1);
    join(2, 3);
    say("two pairs, out of range");
    for (int r : {0, 1}) {
        EXPECT_NEAR(error(r, 1 - r), 0, 0.05);
        EXPECT_EQ(robot[r]->frames().size(), 2u);
    }
    EXPECT_TRUE(robot[2]->frames().empty()) << "joined, but without a frame for its teammate";
    EXPECT_TRUE(robot[3]->frames().empty());
}

TEST_F(MergeGroups, AnUnconnectedPairInLinkGetsFramesThatMeanNothing)
{
    // everyone hears everyone, but only robot1-robot2 and robot3-robot4 are registered. The estimate of the other pair
    // enters the graph without any factor to the own group; its frames are published where the optimizer starts them
    join(0, 1);
    join(2, 3);
    say("two pairs, in link");
    EXPECT_NEAR(error(0, 1), 0, 0.05);
    EXPECT_NEAR(error(1, 0), 0, 0.05);
    EXPECT_NEAR(error(2, 3), 0, 0.05);
    EXPECT_NEAR(error(3, 2), 0, 0.05);
    for (int a : {0, 1})
        for (int b : {2, 3}) {
            EXPECT_GT(error(a, b), 5.0) << "a frame, metres off, for a robot nobody registered with";
            EXPECT_GT(error(b, a), 5.0);
        }
    // a registration between the groups repairs it in every robot
    join(1, 2);
    say("... then the groups register");
    for (int a = 0; a < 4; ++a)
        for (int b = 0; b < 4; ++b)
            if (a != b) { EXPECT_GE(error(a, b), 0); EXPECT_LT(error(a, b), 0.05) << a + 1 << b + 1; }
}

TEST_F(MergeGroups, GroupsThatMeetLaterMissTheOldEstimates)
{
    // joined out of range, then all in range and robot2-robot3 register. An estimate is sent when it is made and not
    // again, so robot1 / robot2 do not know robot3-robot4's, and robot3 / robot4 not robot1-robot2's
    up = kSameGroup;
    join(0, 1);
    join(2, 3);
    up = [](int, int) { return true; };
    join(1, 2);
    say("groups met");
    EXPECT_NEAR(error(0, 1), 0, 0.05);
    EXPECT_NEAR(error(0, 2), 0, 0.05);
    EXPECT_NEAR(error(1, 2), 0, 0.05);
    EXPECT_LT(error(0, 3), 0) << "robot4 is unknown to robot1";
    EXPECT_LT(error(1, 3), 0);
    EXPECT_TRUE(robot[2]->frames().empty()) << "nothing ties robot3's graph to robot1";
    EXPECT_TRUE(robot[3]->frames().empty());
    // one more registration inside each group changes its clique, the estimate is sent again, now everyone has all
    registration(0, 1, 30, 0);
    registration(2, 3, 30, 10);
    say("... and one more in each group");
    for (int a = 0; a < 4; ++a)
        for (int b = 0; b < 4; ++b)
            if (a != b) { EXPECT_GE(error(a, b), 0); EXPECT_LT(error(a, b), 0.05) << a + 1 << b + 1; }
}

// ---- the gathering: every robot hears every other, the pairs join one after another ----------------------------------

TEST_F(MergeGroups, GatheringTwoPairsFirstPublishesAWholeTeamWithWrongFrames)
{
    // robot1 with one teammate, the other two with each other: the three ways to split four robots into two pairs.
    // From the second pair's estimate on every robot publishes FOUR frames (the whole team, as far as the state says)
    // and those of the other pair are wrong, until a registration between the pairs passes the PCM (its second one).
    const int mates[3][3] = {{1, 2, 3}, {2, 1, 3}, {3, 1, 2}};  // robot1's mate, then the other pair
    for (const auto& m : mates)
        for (bool other_first : {false, true}) {
            close();
            std::filesystem::remove_all(dir);
            SetUp();
            queue.clear();
            const int a = m[0], b = m[1], c = m[2];
            const auto wrong = [&](int x, int y) {  // x and y in different pairs
                return (x == 0 || x == a) != (y == 0 || y == a);
            };
            const auto window = [&](bool open, const char* when) {
                for (int x = 0; x < 4; ++x) {
                    EXPECT_EQ(robot[x]->frames().size(), 4u) << when;
                    for (int y = 0; y < 4; ++y) {
                        if (x == y) continue;
                        if (open && wrong(x, y)) EXPECT_GT(error(x, y), 5.0) << when << " robot" << x + 1 << " robot" << y + 1;
                        else EXPECT_LT(error(x, y), 0.05) << when << " robot" << x + 1 << " robot" << y + 1;
                    }
                }
            };
            if (other_first) {
                join(b, c);
                for (int x = 0; x < 4; ++x) EXPECT_TRUE(robot[x]->frames().empty()) << "no tie to robot1 yet: no frames";
                join(0, a);
            } else {
                join(0, a);
                join(b, c);
            }
            std::printf("[groups] pairs 1-%d, %d-%d%s\n", a + 1, b + 1, c + 1, other_first ? " (the second one first)" : "");
            say("both pairs joined");
            window(true, "both pairs joined");
            for (int i = 0; i < 5; ++i) {  // more registrations inside the pairs do not help
                registration(0, a, 40 + 5 * i, 0);
                registration(b, c, 40 + 5 * i, 10);
            }
            window(true, "after more registrations inside the pairs");
            registration(a, b, 0, 20);
            window(true, "one registration between the pairs (the PCM needs two)");
            registration(a, b, 8, 20);
            window(false, "two registrations between the pairs");
        }
}

TEST_F(MergeGroups, GatheringInAChainHasNoWrongWindow)
{
    // a pair that shares a robot with what is already joined to robot1 is right at once
    const auto known = [&](std::set<int> team) {
        for (int x = 0; x < 4; ++x)
            for (int y = 0; y < 4; ++y) {
                if (x == y) continue;
                if (team.count(x) && team.count(y)) { EXPECT_GE(error(x, y), 0); EXPECT_LT(error(x, y), 0.05) << x + 1 << y + 1; }
                else EXPECT_LT(error(x, y), 0) << x + 1 << y + 1 << " unknown, and said so";
            }
    };
    join(0, 1);
    known({0, 1});
    join(1, 2);
    known({0, 1, 2});
    join(2, 3);
    known({0, 1, 2, 3});
}

TEST_F(MergeGroups, WhenThePairsPartTheWrongFramesStay)
{
    // both pairs joined at the gathering, then the robots leave (the wait is over) and the pairs lose each other: what
    // robot1 holds of the other pair stays as wrong as it was, and nothing withdraws it
    join(0, 1);
    join(2, 3);
    const double before = error(0, 2);
    EXPECT_GT(before, 5.0);
    up = kSameGroup;
    for (int i = 0; i < 100; ++i) registration(0, 1, 30 + 4 * i, 0);
    say("100 s after the pairs parted");
    EXPECT_EQ(robot[0]->frames().size(), 4u);
    EXPECT_GT(error(0, 2), 5.0);
}

TEST_F(MergeGroups, TheLoggedEdgesTellTheUnconnectedPairThePublishedFramesDoNot)
{
    // frames() (what the ROS node publishes, one row per robot) has no mark on the other pair's frames. The "frames"
    // line of fusion_<robot>.jsonl lists the graph's edges, from which the robots not connected to its own follow.
    join(0, 1);
    join(2, 3);
    EXPECT_EQ(robot[0]->frames().size(), 4u);
    close();  // closes the logs
    std::ifstream f(dir + "/fusion_robot1.jsonl");
    std::string line;
    Json::Value last;
    while (std::getline(f, line)) {
        std::istringstream in(line);
        Json::Value v;
        in >> v;
        if (v["event"] == "frames") last = v;
    }
    std::set<std::string> with{"robot1"};
    for (int k = 0; k < 4; ++k)
        for (const auto& e : last["edges"])
            if (with.count(e["a"].asString()) || with.count(e["b"].asString())) {
                with.insert(e["a"].asString());
                with.insert(e["b"].asString());
            }
    EXPECT_EQ(last["frames"].size(), 4u);
    EXPECT_EQ(with, (std::set<std::string>{"robot1", "robot2"}));
}

TEST_F(MergeGroups, AnUnconnectedRobotTakesItsOwnStartPoseForAnEstimate)
{
    // PRESENT BEHAVIOUR (map_fusion.cpp, the end of gtsamFactorGraph): a robot whose group is not tied to robot1 still
    // keeps its optimized place as its estimate to robot1.
    //   constant: that place is a measurement of the next optimization: an own edge robot1-robot3 nobody registered.
    //   marginal: not a measurement; but when the first two registrations with robot1 contradict each other (no fit),
    //             it is what the robot sends to the team as its estimate to robot1, without a covariance.
    const auto events = [&](const std::string& event) {
        close();
        std::ifstream f(dir + "/fusion_robot3.jsonl");
        std::vector<Json::Value> out;
        std::string line;
        while (std::getline(f, line)) {
            std::istringstream in(line);
            Json::Value v;
            in >> v;
            if (v["event"] == event) out.push_back(v);
        }
        return out;
    };
    close();
    std::filesystem::remove_all(dir);
    noise = "constant";
    SetUp();
    join(0, 1);
    join(2, 3);
    for (int i = 0; i < 3; ++i) registration(2, 3, 40 + 5 * i, 10);
    const auto frames = events("frames");
    ASSERT_FALSE(frames.empty());
    int invented = 0;
    for (const auto& e : frames.back()["edges"]) invented += e["own"].asBool() && e["a"] == "robot1" && e["b"] == "robot3";
    EXPECT_GT(invented, 0) << "constant: an own edge to robot1 without a registration";

    std::filesystem::remove_all(dir);
    noise = "marginal";
    SetUp();
    join(0, 1);
    join(2, 3);
    registration(0, 2, 0, 30);
    registration(0, 2, 10, 30, 45);
    int sent = 0;
    for (const auto& e : events("estimate")) sent += e["other"] == "robot1" && !e.isMember("sigma");
    EXPECT_GT(sent, 0) << "marginal: an estimate to robot1 that no fit made";
}

}  // namespace
