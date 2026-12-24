// SKID_MEET_APPROACH: the two robots of a proximity meeting agree on a point and drive to it (coop/approach.hpp).
#include <gtest/gtest.h>

#include <functional>
#include <random>

#include <Eigen/LU>

#include "skid_coop/meeting_coordinator.hpp"
#include "skid_slam/coop/approach.hpp"
#include "skid_slam/coop/steer.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;
using skid_coop::MeetingCoordinator;
using V2 = Eigen::Vector2d;
using V3 = Eigen::Vector3d;
using Way = std::vector<V2>;

namespace {
const double kInf = std::numeric_limits<double>::infinity();
double length(const Way& w)
{
    double s = 0;
    for (std::size_t i = 1; i < w.size(); ++i) s += (w[i] - w[i - 1]).norm();
    return w.empty() ? kInf : s;
}
bool said(const std::vector<Approach::Event>& ev, const std::string& name, const std::string& part = "")
{
    for (const auto& e : ev)
        if (e.name == name && e.detail.find(part) != std::string::npos) return true;
    return false;
}

// Two robots, each with its own frame (robot2's is turned by 90 deg and moved), a planner that gives the straight way
// unless `wall` says there is none, and a link that loses messages. The registration is asked for at 5 m.
struct Pair
{
    struct R
    {
        std::string name;
        V2 pos;       // world
        double speed;
        bool air;
        Approach a;
        std::vector<Approach::Event> ev;
    };
    R r[2];
    Eigen::Matrix4d W[2];  // world <- own frame
    double loss = 0, t = 0, closest = kInf, asked_at = -1, asked_d = -1;
    std::function<bool(int, const V2&)> reach = [](int, const V2&) { return true; };  // robot, world point
    std::mt19937 g{1};
    bool link = true, asks = true;

    Pair(V2 p0, double v0, bool air0, V2 p1, double v1, bool air1)
        : r{{"robot1", p0, v0, air0, Approach("robot1"), {}}, {"robot2", p1, v1, air1, Approach("robot2"), {}}}
    {
        W[0] = W[1] = Eigen::Matrix4d::Identity();
        W[1].topLeftCorner<2, 2>() << 0, -1, 1, 0;
        W[1](0, 3) = 30;
        W[1](1, 3) = -7;
    }
    V2 own(int i, const V2& w) const { return (W[i].inverse() * Eigen::Vector4d(w.x(), w.y(), 0, 1)).head<2>(); }
    V2 world(int i, const V2& o) const { return (W[i] * Eigen::Vector4d(o.x(), o.y(), 0, 1)).head<2>(); }
    Way plan(int i, const V2& to_own) const
    {
        if (!reach(i, world(i, to_own))) return {};
        const V2 a = own(i, r[i].pos);
        Way w;
        const int n = std::max(1, int((to_own - a).norm() / 0.5));
        for (int k = 0; k <= n; ++k) w.push_back(a + (to_own - a) * k / n);
        return w;
    }
    void open()
    {
        for (int i = 0; i < 2; ++i)
            r[i].a.open(r[1 - i].name, Approach::isHost(r[i].name, r[i].air, r[1 - i].name, r[1 - i].air), 3 + i, t);
    }
    void step()
    {
        const double dt = 0.2;
        t += dt;
        const double d = (r[0].pos - r[1].pos).norm();
        closest = std::min(closest, d);
        if (asks && asked_at < 0 && d <= 5) { asked_at = t; asked_d = d; }
        for (int i = 0; i < 2; ++i) {
            Approach& a = r[i].a;
            const V2 me = own(i, r[i].pos), mate = own(i, r[1 - i].pos);
            if (a.needsCandidates()) {
                Way p{me};
                std::vector<double> w{0};
                Approach::alongWay(plan(i, mate), p, w);
                std::vector<V3> pts;
                for (const auto& q : p) pts.emplace_back(q.x(), q.y(), 0);
                a.candidates(pts, w, r[i].speed, t);
            }
            if (a.needsWays()) {
                std::vector<double> w;
                for (const auto& q : a.points()) w.push_back(length(plan(i, q.head<2>())));
                a.ways(w, r[i].speed, t);
            }
            const Way way = a.going() ? plan(i, a.point()) : Way{};
            a.tick(t, link ? 0.0 : t - t_cut, asked_at >= 0, a.going() ? length(way) : kInf);
            for (const auto& m : a.takeMessages()) {
                if (!link || std::uniform_real_distribution<double>(0, 1)(g) < loss) continue;
                r[1 - i].a.receive(decodeMeet(encodeMeet(m)), W[1 - i].inverse() * W[i], t);
            }
            for (const auto& e : a.takeEvents()) r[i].ev.push_back(e);
            if (a.going() && !way.empty()) {
                const V2 to = world(i, Approach::aim(way, a.point(), 15.0)) - r[i].pos;
                if (to.norm() > 1e-6) r[i].pos += to.normalized() * std::min(to.norm(), r[i].speed * dt);
            }
        }
    }
    double t_cut = 0;
    bool idle() const { return r[0].a.state() == Approach::State::kIdle && r[1].a.state() == Approach::State::kIdle; }
    void run(double until) { while (t < until && !(t > 1 && idle())) step(); }
};
}  // namespace

TEST(CoopApproach, TheSameHostOnBothRobots)
{
    for (bool a : {false, true})
        for (bool b : {false, true})
            EXPECT_NE(Approach::isHost("robot1", a, "robot2", b), Approach::isHost("robot2", b, "robot1", a));
    EXPECT_FALSE(Approach::isHost("robot1", true, "robot3", false)) << "the ground robot of a ground-air pair";
}

TEST(CoopApproach, BothDriveToOnePointAndMeetAtFiveMetres)
{
    for (double loss : {0.0, 0.5}) {
        Pair p({0, 0}, 0.45, false, {29, 3}, 0.25, false);  // Scout, ANYmal
        p.loss = loss;
        p.open();
        while (p.t < 9 && !(p.r[0].a.going() && p.r[1].a.going())) p.step();
        ASSERT_TRUE(p.r[0].a.going() && p.r[1].a.going()) << "loss " << loss;
        const V2 a = p.world(0, p.r[0].a.point()), b = p.world(1, p.r[1].a.point());
        EXPECT_LT((a - b).norm(), 1e-6) << "one point, each in its own frame";
        p.run(120);
        EXPECT_TRUE(p.idle());
        for (auto& r : p.r) EXPECT_TRUE(said(r.ev, "approach_end", "\"why\":\"reached\"")) << r.name << " loss " << loss;
        EXPECT_GT(p.asked_at, 0);
        EXPECT_LT(p.asked_at, 60);
        EXPECT_GE(p.closest, 4.0 - 0.2) << "never closer than the two stand-offs";
    }
}

TEST(CoopApproach, OneRobotAtThePointWaitsAndKeepsItsDistance)
{
    // nobody asks (as with SKID_MEET_MATE_REGISTER_AT=rssi and a weak signal): the two robots stop 4 m apart
    Pair p({0, 0}, 0.45, false, {25, 0}, 0.45, false);
    p.open();
    p.asks = false;
    p.run(120);
    EXPECT_GE(p.closest, 4.0 - 0.2);
    EXPECT_TRUE(said(p.r[0].ev, "approach_end", "time_limit"));
    EXPECT_TRUE(said(p.r[1].ev, "approach_end", "time_limit"));
}

TEST(CoopApproach, ADroneComesToAGroundRobotThatHasNoWayToIt)
{
    Pair p({0, 0}, 0.5, true, {28, 0}, 0.25, false);  // robot1 the drone, over ground robot2 cannot reach
    p.reach = [&](int i, const V2& w) { return i == 0 || (w - V2(28, 0)).norm() < 1; };
    p.open();
    p.run(150);
    EXPECT_TRUE(said(p.r[1].ev, "approach_open", "\"host\":true"));
    EXPECT_TRUE(said(p.r[0].ev, "approach_end", "reached"));
    EXPECT_LT((p.r[1].pos - V2(28, 0)).norm(), 1e-6) << "the ground robot stayed";
}

TEST(CoopApproach, GivesUpWithoutAWayWithoutTheLinkAndWhenTooFar)
{
    {   // the guest reaches none of the points
        Pair p({0, 0}, 0.45, false, {28, 0}, 0.45, false);
        p.reach = [](int i, const V2&) { return i == 0; };
        p.open();
        p.run(60);
        EXPECT_TRUE(said(p.r[1].ev, "approach_end", "no_path"));
        EXPECT_TRUE(said(p.r[0].ev, "approach_end", "refused"));
        EXPECT_LT(p.t, 3.0);
    }
    {   // the way is lost on the way
        Pair p({0, 0}, 0.45, false, {28, 0}, 0.45, false);
        p.open();
        while (p.t < 15) p.step();
        ASSERT_TRUE(p.r[0].a.going());
        p.reach = [](int, const V2&) { return false; };
        p.run(60);
        EXPECT_TRUE(said(p.r[0].ev, "approach_end", "no_path"));
        EXPECT_NEAR(p.t, 25, 1.0);
    }
    {   // the link drops
        Pair p({0, 0}, 0.45, false, {28, 0}, 0.45, false);
        p.open();
        while (p.t < 15) p.step();
        p.link = false;
        p.t_cut = p.t;
        p.run(60);
        EXPECT_TRUE(said(p.r[0].ev, "approach_end", "mate_lost"));
        EXPECT_TRUE(said(p.r[1].ev, "approach_end", "mate_lost"));
        EXPECT_NEAR(p.t, 21, 1.0);
    }
    {   // the later arrival is more than 60 s away: 28 m at 0.1 m/s each
        Pair p({0, 0}, 0.1, false, {28, 0}, 0.1, false);
        p.open();
        p.run(60);
        EXPECT_TRUE(said(p.r[1].ev, "approach_end", "too_far"));
    }
    {   // no answer: the teammate has no open meeting
        Pair p({0, 0}, 0.45, false, {28, 0}, 0.45, false);
        p.r[0].a.open("robot2", true, 1, 0);
        p.run(60);
        EXPECT_TRUE(said(p.r[0].ev, "approach_end", "no_answer"));
        EXPECT_NEAR(p.t, 10, 0.5);
    }
}

TEST(CoopApproach, TheSamePairNotAgainForFiveMinutes)
{
    Pair p({0, 0}, 0.45, false, {28, 0}, 0.45, false);
    p.open();
    p.run(120);
    const double t0 = p.t;
    p.r[0].a.open("robot2", true, 9, t0 + 299);
    EXPECT_EQ(p.r[0].a.state(), Approach::State::kIdle);
    p.r[0].a.open("robot3", true, 10, t0 + 299);
    EXPECT_EQ(p.r[0].a.state(), Approach::State::kHost) << "another teammate is not held back";
    p.r[1].a.open("robot1", false, 9, t0 + 301);
    EXPECT_EQ(p.r[1].a.state(), Approach::State::kGuest);
}

TEST(CoopApproach, SteeringInterruptsTheRegionAndItsClocks)
{
    Params P;
    P.release_on_arrival = P.way_progress = P.giveback_zone = true;
    Steer s(P);
    SteerInput i;
    i.option = i.joined = i.assigned = true;
    i.key = "robot1:1:0";
    i.region = {60, 0};
    i.ahead = {15, 0};
    i.way_m = 60;
    i.speed_mps = 0.5;
    s.step(i);
    for (double t = 1; t <= 100; t += 1) {  // longer than no_progress_s
        i.now = t;
        i.approach = true;
        i.approach_xy = {0, 9};
        const SteerOutput o = s.step(i);
        EXPECT_EQ(o.owner, SteerOutput::Owner::kMeet);
        ASSERT_TRUE(o.target);
        EXPECT_LT((o.target_xy - V2(0, 9)).norm(), 1e-9);
    }
    i.approach = false;
    for (double t = 101; t <= 130; t += 1) {
        i.now = t;
        const SteerOutput o = s.step(i);
        EXPECT_FALSE(o.give_back) << t << " " << o.reason;
        EXPECT_LT((o.target_xy - i.ahead).norm(), 1e-9);
    }
}

TEST(CoopApproach, ADetourDoesNotCountAsParting)
{
    for (bool on : {false, true}) {
        MeetingCoordinator c("robot1");
        c.setMateProximity(30);
        c.setMateRegister(true, 60);
        c.setMateRegisterAt("distance", 5, -40, 120);
        c.mapState(1, {"robot1", "robot2"}, "a", V3(0, 0, 0), 0);
        const auto at = [&](double t, double x) { c.matePosition("robot2", V3(x, 0, 0), t); c.tick(V3(0, 0, 0), t); };
        c.mateOdometry("robot2", V3(0, 0, 0), 0);
        at(1, 50);
        c.mateOdometry("robot2", V3(20, 0, 0), 2);
        at(2, 20);
        ASSERT_TRUE(c.waitsToRegister("robot2"));
        if (on) c.approaching("robot2");
        at(3, 27);  // 7 m farther
        EXPECT_EQ(c.waitsToRegister("robot2"), on);
        at(4, 4.5);
        EXPECT_FALSE(c.waitsToRegister("robot2"));
    }
}
