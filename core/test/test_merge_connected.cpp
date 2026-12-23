// The robot frames RobotMerge publishes hold only robots that registrations tie to this one (RobotMerge::onFrameGraph).
// Four robots that join as two separate pairs: each robot holds its partner only, and all four appear when the pairs
// are registered with each other. What follows from the frames is checked with the real classes that decide it: the
// whole-team hold at the anchor (skid_rendezvous WholeTeamHold) and the start of the auction (skid_coop
// MeetingCoordinator); the ROS nodes between them are not run.
// RobotMerge and MapFusion are the real ones (backend full, both robot_graph_noise models); the worker is scripted
// (fixtures/scripted_merge_worker.py) and every registration is exact. MappingTeam uses MapFusion without RobotMerge, as
// the ROS 1 and ROS 2 mapping nodes do.
#include <gtest/gtest.h>

#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <set>
#include <sstream>

#include <Eigen/Geometry>

#include "skid_coop/meeting_coordinator.hpp"
#include "skid_rendezvous/whole_team_hold.hpp"
#include "skid_slam/merge/robot_merge.hpp"

using namespace skid_slam::merge;
using skid_rendezvous::WholeTeamHold;
namespace {

const std::vector<std::string> kRobots{"robot1", "robot2", "robot3", "robot4"};
int number(const std::string& r) { return r.back() - '1'; }

Eigen::Matrix4d pose(double x, double y, double yaw)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.topLeftCorner<3, 3>() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T(0, 3) = x;
    T(1, 3) = y;
    return T;
}

// what one robot does with its published frames: its hold at the anchor and its natural meetings
struct Follower
{
    WholeTeamHold hold;
    skid_coop::MeetingCoordinator coordinator;
    std::set<int> joined;  // coop_logic.py: a teammate is joined from the first state that holds its frame, for good
    bool started = false;
    double released_at = -1;
    std::vector<std::pair<double, std::size_t>> fusions;  // time, robots in the frames then

    static skid_rendezvous::WholeTeamConfig config()
    {
        skid_rendezvous::WholeTeamConfig c;
        c.hold_dbm = -40;
        c.max_wait_s = 1e6;  // the wait itself does not end here: only the team may release it
        c.spacing_m = 0;
        return c;
    }
    explicit Follower(const std::string& id) : hold(config()), coordinator(id) { coordinator.setMateProximity(30); }
    void state(const std::string& id, std::size_t fleet, const std::map<std::string, Eigen::Matrix4d>& frames,
               std::uint64_t update, double t)
    {
        std::vector<std::string> aligned{id};  // the rows of merge_state.hpp
        for (const auto& [r, T] : frames)
            if (r != id) { aligned.push_back(r); joined.insert(number(r)); }
        const bool team = joined.size() + 1 == fleet;
        if (!joined.empty() && !started) { started = true; hold.Start(t, team); }
        hold.Step(t, -30, team, 0, 0, 0, {});
        if (released_at < 0 && hold.phase() == WholeTeamHold::Phase::kReleased) released_at = t;
        coordinator.mapState(aligned.size() - 1, aligned, std::to_string(update), Eigen::Vector3d::Zero(), t);
        for (const auto& e : coordinator.takeEvents())
            if (e.name == "fusion_complete") fusions.push_back({t, aligned.size()});
    }
};

struct Team
{
    const std::vector<std::string> fleet;
    std::string dir;
    std::vector<std::unique_ptr<RobotMerge>> robot;
    std::vector<Follower> follow;
    std::deque<skid_slam::link::Message> queue;
    std::function<bool(int, int)> up = [](int, int) { return true; };
    const std::vector<Eigen::Matrix4d> W{pose(0, 0, 0), pose(40, 10, 0.5), pose(-20, 50, -1.0), pose(30, -40, 2.0)};
    int next = 0;
    double t = 0;

    explicit Team(int robots = 4, const std::string& noise = "marginal")
        : fleet(kRobots.begin(), kRobots.begin() + robots)
    {
        char path[] = "/tmp/skid-merge-connected-XXXXXX";
        dir = mkdtemp(path);
        MergeOptions o;
        o.out_dir = dir;
        o.full = true;
        o.robot_graph_noise = noise;
        o.worker.rssi = false;
        o.worker.python = "/usr/bin/python3";
        o.worker.worker = SKID_TEST_SCRIPTED_WORKER;
        for (const auto& id : fleet) {
            follow.emplace_back(id);
            RobotMerge::Outbox box;
            box.send = [this, id](const std::string& to, const std::string& type, std::uint64_t bytes, double at,
                                  std::shared_ptr<const void> payload) {
                if (!up(number(id), number(to))) return;
                skid_slam::link::Message m;
                m.from = id; m.to = to; m.type = type; m.bytes = bytes; m.sent = at; m.payload = payload;
                queue.push_back(m);
            };
            box.broadcast = [this, id, send = box.send](const std::string& type, std::uint64_t bytes, double at,
                                                  std::shared_ptr<const void> payload) {
                for (const auto& to : fleet)
                    if (to != id) send(to, type, bytes, at, payload);
            };
            robot.push_back(std::make_unique<RobotMerge>(o, fleet, id, box, [](std::uint64_t, auto done) { done(nullptr); }));
        }
    }
    ~Team()
    {
        close();
        std::filesystem::remove_all(dir);  // only this object's mkdtemp directory
    }
    Team(const Team&) = delete;
    // last one first: a worker started later holds the earlier ones' pipes too (fork), so the first cannot end before
    void close() { while (!robot.empty()) robot.pop_back(); }

    void published(int r) { follow[r].state(fleet[r], fleet.size(), robot[r]->frames(), robot[r]->frameUpdates(), t); }
    // one exact registration of robots a and b near the world point (x, y); the scripted worker answers a's keyframe
    // with it, in a and in every robot that receives that keyframe
    // (off: b's place is wrong by that many metres)
    void registration(int a, int b, double x, double y, double off = 0)
    {
        const int id = ++next;
        const Eigen::Matrix4d P = pose(x, y, 0.1 * id), Q = P * pose(1, 0, 0.2);
        Json::Value e;
        e["event"] = "cross";
        e["cross_id"] = id;
        e["target_robot_id"] = fleet[a];
        e["source_robot_id"] = fleet[b];
        e["target_keyframe_id"] = e["source_keyframe_id"] = id;
        e["T"] = matrixJson(P.inverse() * Q * pose(off, 0, 0));
        e["X_target"] = matrixJson(W[a].inverse() * P);
        e["X_source"] = matrixJson(W[b].inverse() * Q);
        e["guided"] = false;
        e["stage"] = "before_join";
        const std::string line = json(e);
        t += 1;
        robot[a]->ownKeyframe(t, id, W[a].inverse() * P, std::vector<std::uint8_t>(line.begin(), line.end()), -40);
        published(a);
        while (!queue.empty()) {
            const auto m = queue.front();
            queue.pop_front();
            robot[number(m.to)]->receive(m, t);
            published(number(m.to));
        }
    }
    void join(int a, int b) { for (int i = 0; i < 3; ++i) registration(a, b, 8.0 * i, 5.0 * a); }

    // the lines of an event in robot a's fusion log (ends the replay: the robots are closed)
    std::vector<Json::Value> log(int a, const std::string& event)
    {
        close();
        std::ifstream f(dir + "/fusion_" + fleet[a] + ".jsonl");
        std::vector<Json::Value> out;
        std::string line;
        while (std::getline(f, line)) {
            std::istringstream in(line);
            Json::Value v;
            in >> v;
            if (v["event"] == event) out.push_back(v);
        }
        return out;
    }

    // robot a holds exactly the frames of `team` (itself included), each within 5 cm
    void holds(int a, const std::set<int>& team, const std::string& when) const
    {
        std::set<int> have;
        for (const auto& [r, T] : robot[a]->frames()) {
            have.insert(number(r));
            const Eigen::Matrix4d D = (W[a].inverse() * W[number(r)]).inverse() * T;
            EXPECT_LT((D.topRightCorner<3, 1>().norm()), 0.05) << when << ": " << r << " in robot" << a + 1;
        }
        EXPECT_EQ(have, team) << when << ": robot" << a + 1;
    }
};

TEST(MergeConnected, EachOfTwoPairsHoldsItsPartnerOnlyUntilThePairsRegister)
{
    const int splits[3][3] = {{1, 2, 3}, {2, 1, 3}, {3, 1, 2}};  // robot1's partner, then the pair without robot1
    for (const std::string noise : {"marginal", "constant"})
      for (const auto& s : splits)
        for (bool without_first : {false, true}) {  // which pair joins first
            const int a = s[0], b = s[1], c = s[2];
            const std::string name = noise + " 1-" + std::to_string(a + 1) + (without_first ? " second" : " first");
            Team T(4, noise);
            const auto pairs = [&](const std::string& when) {
                T.holds(0, {0, a}, name + ", " + when);
                T.holds(a, {0, a}, name + ", " + when);
                T.holds(b, {b, c}, name + ", " + when);
                T.holds(c, {b, c}, name + ", " + when);
            };
            if (without_first) { T.join(b, c); T.join(0, a); }
            else { T.join(0, a); T.join(b, c); }
            pairs("both pairs joined");
            for (int i = 0; i < 5; ++i) {
                T.registration(0, a, 40 + 5 * i, 0);
                T.registration(b, c, 40 + 5 * i, 10);
            }
            pairs("more registrations inside the pairs");
            T.registration(a, b, 0, 20);
            pairs("one registration between the pairs (PCM needs two)");
            for (const auto& f : T.follow) {
                EXPECT_TRUE(f.started) << name;
                EXPECT_EQ(f.hold.phase(), WholeTeamHold::Phase::kHolding) << name << ": waits for the other pair";
                ASSERT_EQ(f.fusions.size(), 1u) << name << ": its partner's join";
                EXPECT_EQ(f.fusions[0].second, 2u);
            }
            T.registration(a, b, 8, 20);
            const double connected = T.t;
            for (int r = 0; r < 4; ++r) T.holds(r, {0, 1, 2, 3}, name + ", the pairs registered");
            for (int i = 0; i < 5; ++i) T.registration(a, b, 16 + 5 * i, 20);
            for (int r = 0; r < 4; ++r) T.holds(r, {0, 1, 2, 3}, name + ", later");
            for (const auto& f : T.follow) {
                EXPECT_EQ(f.released_at, connected) << name;
                EXPECT_STREQ(f.hold.release_cause(), "team_joined");
                ASSERT_EQ(f.fusions.size(), 2u) << name << ": the whole team's fusion comes once";
                EXPECT_EQ(f.fusions[1], (std::pair<double, std::size_t>{connected, 4u}));
            }
        }
}

TEST(MergeConnected, ARobotThatJoinsAMemberOfTheGroupAppearsAtOnce)
{
    Team T;
    T.join(0, 1);
    for (int r : {0, 1}) T.holds(r, {0, 1}, "1-2");
    T.join(1, 2);
    for (int r : {0, 1, 2}) T.holds(r, {0, 1, 2}, "1-2-3");
    T.join(2, 3);
    for (int r : {0, 1, 2, 3}) T.holds(r, {0, 1, 2, 3}, "1-2-3-4");
}

TEST(MergeConnected, AConnectedRobotStays)
{
    // an estimate is replaced, never withdrawn: out of range or re-estimated, no teammate's frame disappears. Wrong
    // registrations of robot2-robot3 that the PCM leaves out do not take the tie between the pairs away either.
    Team T;
    T.join(0, 1);
    T.join(2, 3);
    T.join(1, 2);
    for (int i = 0; i < 4; ++i) {
        T.up = [i](int a, int b) { return i % 2 == 0 || a / 2 == b / 2; };  // the pairs in and out of range
        T.registration(0, 1, 40 + 5 * i, 0);
        T.registration(2, 3, 40 + 5 * i, 10);
        for (int r = 0; r < 4; ++r) T.holds(r, {0, 1, 2, 3}, "step " + std::to_string(i));
    }
    T.up = [](int, int) { return true; };
    T.registration(1, 2, 60, 20, 45);
    for (int r = 0; r < 4; ++r) T.holds(r, {0, 1, 2, 3}, "a registration 45 m off");
}

TEST(MergeConnected, TheLogHoldsTheSameFramesAndEveryEdge)
{
    Team T;
    T.join(0, 1);
    T.join(2, 3);
    const Json::Value last = T.log(0, "frames").back();
    ASSERT_TRUE(last.isMember("frames"));
    EXPECT_EQ(last["frames"].size(), 2u);
    EXPECT_TRUE(last["frames"].isMember("robot2"));
    bool other_pair = false;
    for (const auto& e : last["edges"]) other_pair = other_pair || (e["a"] == "robot3" && e["b"] == "robot4");
    EXPECT_TRUE(other_pair) << "the other pair's estimate is still logged as an edge";
}

TEST(MergeConnected, AnUnconnectedPairSendsNoEstimateToTheFirstRobot)
{
    // robot3's place in robot1's frame is no estimate while nothing ties the pairs: it is not published, not kept as a
    // measurement (constant), not sent when the first two registrations with robot1 contradict each other (no fit)
    for (const std::string noise : {"constant", "marginal"}) {
        Team T(4, noise);
        T.join(0, 1);
        T.join(2, 3);
        for (int i = 0; i < 3; ++i) T.registration(2, 3, 40 + 5 * i, 10);
        T.registration(0, 2, 0, 30);
        T.registration(0, 2, 10, 30, 45);
        T.holds(2, {2, 3}, noise);
        const auto sent = T.log(2, "estimate");
        EXPECT_FALSE(sent.empty());
        for (const auto& e : sent) EXPECT_EQ(e["other"].asString(), "robot4") << noise;
        EXPECT_TRUE(T.log(2, "map_transform").empty()) << noise;
        for (const auto& e : T.log(2, "frames").back()["edges"])
            EXPECT_FALSE(e["own"].asBool() && e["a"] == "robot1") << noise << ": an edge to robot1 nobody registered";
    }
}

// four MapFusions that share their estimates, as the mapping nodes (ros1 / ros2 mapFusion.cpp) run them
struct MappingTeam
{
    struct Sent { int from; std::string to; skid_slam::Pose6D T; };
    std::vector<std::unique_ptr<skid_slam::MapFusion>> robot;
    std::vector<int> published = {0, 0, 0, 0};                 // odom -> map transforms (trans_map)
    std::vector<skid_slam::Pose6D> last = std::vector<skid_slam::Pose6D>(4);
    std::vector<Sent> sent;
    std::size_t delivered = 0;
    const std::vector<Eigen::Matrix4d> W{pose(0, 0, 0), pose(40, 10, 0.5), pose(-20, 50, -1.0), pose(30, -40, 2.0)};
    std::string dir;

    MappingTeam(const std::string& matching, const std::string& noise)
    {
        char path[] = "/tmp/skid-map-connected-XXXXXX";
        dir = mkdtemp(path);
        for (int r = 0; r < 4; ++r) {
            skid_slam::MapFusionConfig cfg;
            cfg.robot_id = "jackal" + std::to_string(r);
            cfg.pcm_matrix_dir = dir;
            cfg.matching = matching;
            cfg.robot_graph_noise = noise;
            skid_slam::MapFusion::Callbacks cb;
            cb.map_transform = [this, r](const skid_slam::Pose6D& p) { ++published[r]; last[r] = p; };
            cb.robot_transform = [this, r](const std::string& to, const skid_slam::Pose6D& T) { sent.push_back({r, to, T}); };
            robot.push_back(std::make_unique<skid_slam::MapFusion>(cfg, cb));
        }
    }
    ~MappingTeam()
    {
        robot.clear();
        std::filesystem::remove_all(dir);
    }
    MappingTeam(const MappingTeam&) = delete;
    // b estimates its frame in a's (a < b: what asymmetric matching, the nodes' default, does)
    void estimate(int a, int b)
    {
        robot[b]->addPairwiseEstimate("jackal" + std::to_string(a), toPose6D(W[a].inverse() * W[b]));
        for (; delivered < sent.size(); ++delivered) {
            const Sent m = sent[delivered];
            for (int r = 1; r < 4; ++r)  // the first robot's node does not listen to them
                if (r != m.from) robot[r]->addRobotTransform("jackal" + std::to_string(m.from), m.to, m.T);
        }
    }
    void placed(int r, const std::string& when) const
    {
        ASSERT_GT(published[r], 0) << when << ": jackal" << r;
        const Eigen::Matrix4d D = (W[0].inverse() * W[r]).inverse() * toMatrix(last[r]);
        EXPECT_LT((D.topRightCorner<3, 1>().norm()), 0.05) << when << ": jackal" << r;
    }
};

TEST(MapFusionConnected, AnUnconnectedPairPublishesNoMapTransformUntilItIsTied)
{
    for (const std::string matching : {"asymmetric", "symmetric"})
        for (const std::string noise : {"constant", "marginal"}) {
            const std::string when = matching + ", " + noise;
            MappingTeam T(matching, noise);
            T.estimate(0, 1);
            T.estimate(2, 3);
            for (int i = 0; i < 3; ++i) T.estimate(2, 3);
            T.placed(1, when);
            for (int r : {2, 3}) {
                EXPECT_EQ(T.published[r], 0) << when << ": jackal" << r;
                T.robot[r]->publishMapTransform();  // asked again by a loop message: still nothing to say
                EXPECT_EQ(T.published[r], 0) << when << ": jackal" << r;
            }
            for (const auto& m : T.sent) EXPECT_FALSE(m.from >= 2 && m.to == "jackal0") << when;
            T.estimate(1, 2);
            for (int r : {1, 2, 3}) T.placed(r, when + ", tied");
            T.estimate(2, 3);
            for (int r : {1, 2, 3}) T.placed(r, when + ", later");
        }
}

TEST(MergeConnected, ThreeRobotsAPairWithoutTheFirstNeverEstimatesItsPlaceByItself)
{
    // robot2 and robot3 join first. Nothing in their graph touches robot1, whose frame anchors it, so it is not
    // optimized (map_fusion.cpp gtsamFactorGraph, ill_posed): no frames, no own place to keep or to send as an estimate
    // to robot1. The same with robot1 out of link, in link without a registration, and with registrations of robot1
    // that the PCM does not accept (one alone, two that contradict each other). Both noise models.
    for (const std::string noise : {"constant", "marginal"})
        for (const std::string first : {"out of link", "in link", "one registration", "two that contradict"}) {
            const std::string when = noise + ", robot1 " + first;
            Team T(3, noise);
            if (first == "out of link") T.up = [](int a, int b) { return a != 0 && b != 0; };
            if (first == "one registration") T.registration(0, 1, 30, 30);
            if (first == "two that contradict") {
                T.registration(0, 1, 30, 30);
                T.registration(0, 1, 40, 30, 45);
            }
            T.join(1, 2);
            for (int i = 0; i < 5; ++i) T.registration(1, 2, 40 + 5 * i, 10);  // the graph is asked again
            for (int r = 0; r < 3; ++r) EXPECT_TRUE(T.robot[r]->frames().empty()) << when << ": robot" << r + 1;
            for (int r : {1, 2}) {
                const auto fits = T.log(r, "estimate");  // what it sent to the team
                EXPECT_FALSE(fits.empty()) << when;
                for (const auto& e : fits) EXPECT_NE(e["other"].asString(), "robot1") << when << ": robot" << r + 1;
                EXPECT_TRUE(T.log(r, "frames").empty()) << when;
                EXPECT_TRUE(T.log(r, "map_transform").empty()) << when;
            }
        }
}

TEST(MergeConnected, ThreeRobotsAllAppearWhenTheFirstJoinsThePair)
{
    for (const std::string noise : {"constant", "marginal"}) {
        Team T(3, noise);
        T.join(1, 2);
        T.join(0, 1);
        for (int r = 0; r < 3; ++r) T.holds(r, {0, 1, 2}, noise);
    }
}

}  // namespace
