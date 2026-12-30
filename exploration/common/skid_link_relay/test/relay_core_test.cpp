// Routing and link_log.csv of the relay, without ROS.
#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <sstream>
#include <vector>

#include "skid_link_relay/hold.hpp"
#include "skid_link_relay/relay.hpp"

using namespace skid_link_relay;

TEST(Routes, ThreeRobots)
{
    const auto rs = routes({"r1", "r2", "r3"});
    ASSERT_EQ(rs.size(), 3u * (broadcastNames().size() + directedPrefixes().size() * 2));  // the names: CoopStatusIsNotRelayed
    for (const auto& r : rs) {
        EXPECT_EQ(std::count(r.dsts.begin(), r.dsts.end(), r.src), 0);
        if (r.name.find("_to_") != std::string::npos) {
            ASSERT_EQ(r.dsts.size(), 1u);
            EXPECT_EQ(r.name.substr(r.name.rfind('_') + 1), r.dsts[0]);
        } else {
            EXPECT_EQ(r.dsts.size(), 2u);
        }
    }
    EXPECT_EQ(outboxTopic("r1", "keyframe"), "/r1/skid/out/keyframe");
    EXPECT_EQ(inboxTopic("r2", "r1", "scan_req_to_r2"), "/r2/skid/link/r1/scan_req_to_r2");
    // SKID_INTRA_LOOP keyframe-pose batches and their acks are relayed to the named robot only
    int kf = 0;
    for (const auto& r : rs)
        if (r.name.rfind("kf_pose_", 0) == 0) { ++kf; ASSERT_EQ(r.dsts.size(), 1u); }
    EXPECT_EQ(kf, 3 * 2 * 2);
    int meetings = 0;
    for (const auto& r : rs)
        if (r.name == "meet_state") { ++meetings; EXPECT_EQ(r.dsts.size(), 2u); }
    EXPECT_EQ(meetings, 3);  // phase evidence uses the same simulated link as pose batches
}

// SKID_COOP_ASK_MISSING: three more names per robot pair with the switch, and the same routes in the same order before them
TEST(Routes, AskMissingAddsItsNamesOnly)
{
    const auto off = routes({"r1", "r2", "r3"}), on = routes({"r1", "r2", "r3"}, true);
    EXPECT_EQ(on.size(), off.size() + 3u * (1 + 2 * 2));
    std::vector<Route> rest;
    for (const auto& r : on)
        if (r.name != "coop_parts" && r.name.rfind("coop_ask_to_", 0) != 0 && r.name.rfind("coop_piece_to_", 0) != 0) rest.push_back(r);
        else EXPECT_EQ(r.dsts.size(), r.name == "coop_parts" ? 2u : 1u);
    ASSERT_EQ(rest.size(), off.size());
    for (std::size_t i = 0; i < off.size(); ++i) {
        EXPECT_EQ(rest[i].src, off[i].src);
        EXPECT_EQ(rest[i].name, off[i].name);
        EXPECT_EQ(rest[i].dsts, off[i].dsts);
    }
}

// SKID_RELAY_EXTRA_BROADCAST: without it the routes are the fixed ones, unchanged; with it one more broadcast name per
// robot and the fixed routes in the same order.
TEST(Routes, ExtraBroadcastAddsItsNamesOnly)
{
    for (const bool ask : {false, true}) {
        const auto off = routes({"r1", "r2", "r3"}, ask), none = routes({"r1", "r2", "r3"}, ask, {});
        ASSERT_EQ(none.size(), off.size());
        for (std::size_t i = 0; i < off.size(); ++i) {
            EXPECT_EQ(none[i].src, off[i].src);
            EXPECT_EQ(none[i].name, off[i].name);
            EXPECT_EQ(none[i].dsts, off[i].dsts);
        }
        const auto on = routes({"r1", "r2", "r3"}, ask, {"mgg_graph"});
        EXPECT_EQ(on.size(), off.size() + 3u);
        std::vector<Route> rest;
        for (const auto& r : on)
            if (r.name != "mgg_graph") rest.push_back(r);
            else EXPECT_EQ(r.dsts.size(), 2u);  // every teammate, never the sender
        ASSERT_EQ(rest.size(), off.size());
        for (std::size_t i = 0; i < off.size(); ++i) {
            EXPECT_EQ(rest[i].src, off[i].src);
            EXPECT_EQ(rest[i].name, off[i].name);
            EXPECT_EQ(rest[i].dsts, off[i].dsts);
        }
    }
    EXPECT_EQ(outboxTopic("r1", "mgg_graph"), "/r1/skid/out/mgg_graph");
    EXPECT_EQ(inboxTopic("r2", "r1", "mgg_graph"), "/r2/skid/link/r1/mgg_graph");
    for (const char* bad : {"", "a/b", "a b", "keyframe", "coop_parts", "coop_status", "kf_pose_to_r2", "coop_ask_to_r2"})
        EXPECT_THROW(routes({"r1", "r2"}, false, {bad}), std::invalid_argument) << bad;
    EXPECT_THROW(routes({"r1", "r2"}, false, {"mgg_graph", "mgg_graph"}), std::invalid_argument);
}

// An extra name crosses the same link as the fixed ones: delivered where the link is up, held and dropped where it
// is down, and every copy is a row of link_log.csv with its bytes.
TEST(Routes, ExtraBroadcastObeysTheLink)
{
    std::ostringstream csv;
    skid_slam::link::LinkConfig cfg;
    cfg.mode = "rssi";
    cfg.max_queue_delay_s = 3.0;
    const skid_slam::link::PositionFn pos = [](const std::string& r, double, Eigen::Vector3d& p) {
        p = r == "r1" ? Eigen::Vector3d(0, 0, 0) : r == "r2" ? Eigen::Vector3d(2, 0, 0) : Eigen::Vector3d(1000, 0, 0);
        return true;
    };
    Relay relay(cfg, pos, &csv);
    const auto rs = routes({"r1", "r2", "r3"}, false, {"mgg_graph"});
    const auto it = std::find_if(rs.begin(), rs.end(), [](const Route& r) { return r.src == "r1" && r.name == "mgg_graph"; });
    ASSERT_NE(it, rs.end());
    std::vector<std::string> delivered;
    const Relay::Deliver d = [&](const skid_slam::link::Message& m, double) { delivered.push_back(m.from + ">" + m.to + ":" + m.type); };
    relay.send(*it, 12345, 1.0, nullptr, d);
    relay.advance(10.0, d);
    EXPECT_EQ(delivered, (std::vector<std::string>{"r1>r2:mgg_graph"}));
    const auto log = csv.str();
    EXPECT_NE(log.find("1.000000,r1,r2,mgg_graph,12345,1"), std::string::npos);
    EXPECT_NE(log.find("1.000000,r1,r3,mgg_graph,12345,0"), std::string::npos);
}

// SKID_RELAY_EXTRA_DIRECTED: none = the same routes; a prefix adds, per sender, one route to each teammate and to that
// teammate only; no route names a robot outside the team or the sender itself.
TEST(Routes, ExtraDirectedAddsItsNamesOnly)
{
    const std::vector<std::string> team{"r1", "r2", "r3"};
    for (const bool ask : {false, true}) {
        const auto off = routes(team, ask), none = routes(team, ask, {}, {});
        ASSERT_EQ(none.size(), off.size());
        for (std::size_t i = 0; i < off.size(); ++i) {
            EXPECT_EQ(none[i].src, off[i].src);
            EXPECT_EQ(none[i].name, off[i].name);
            EXPECT_EQ(none[i].dsts, off[i].dsts);
        }
        const auto on = routes(team, ask, {}, {"heha_scan_to_", "heha_wp_to_"});
        EXPECT_EQ(on.size(), off.size() + 3u * 2u * 2u);
        std::vector<Route> rest;
        std::set<std::string> added;
        for (const auto& r : on) {
            if (r.name.rfind("heha_", 0) != 0) {
                rest.push_back(r);
                continue;
            }
            ASSERT_EQ(r.dsts.size(), 1u);
            EXPECT_NE(r.dsts[0], r.src);
            EXPECT_TRUE(r.name == "heha_scan_to_" + r.dsts[0] || r.name == "heha_wp_to_" + r.dsts[0]) << r.name;
            added.insert(r.src + ">" + r.name);
        }
        EXPECT_EQ(added.size(), 12u);
        EXPECT_EQ(added.count("r1>heha_scan_to_r1"), 0u);  // never to the sender
        EXPECT_EQ(added.count("r1>heha_scan_to_r9"), 0u);  // never to a robot outside the team
        ASSERT_EQ(rest.size(), off.size());
        for (std::size_t i = 0; i < off.size(); ++i) {
            EXPECT_EQ(rest[i].src, off[i].src);
            EXPECT_EQ(rest[i].name, off[i].name);
            EXPECT_EQ(rest[i].dsts, off[i].dsts);
        }
    }
    for (const char* bad : {"", "_to_", "heha_scan", "heha_scan_to", "a/b_to_", "a b_to_", "scan_req_to_", "kf_pose_to_",
                            "coop_ask_to_", "coop_piece_to_"})
        EXPECT_THROW(routes({"r1", "r2"}, false, {}, {bad}), std::invalid_argument) << bad;
    EXPECT_THROW(routes({"r1", "r2"}, false, {}, {"heha_wp_to_", "heha_wp_to_"}), std::invalid_argument);
    // a broadcast name that would read as the prefix and a robot
    EXPECT_THROW(routes({"r1", "r2"}, false, {"heha_wp_to_r2"}, {"heha_wp_to_"}), std::invalid_argument);
    EXPECT_NO_THROW(routes({"r1", "r2"}, false, {"mgg_graph"}, {"heha_wp_to_"}));
}

// A directed extra name is under the link rule too: delivered to a near robot, dropped for a far one, both logged.
TEST(Routes, ExtraDirectedObeysTheLink)
{
    std::ostringstream csv;
    skid_slam::link::LinkConfig cfg;
    cfg.mode = "rssi";
    cfg.max_queue_delay_s = 3.0;
    const skid_slam::link::PositionFn pos = [](const std::string& r, double, Eigen::Vector3d& p) {
        p = r == "r1" ? Eigen::Vector3d(0, 0, 0) : r == "r2" ? Eigen::Vector3d(2, 0, 0) : Eigen::Vector3d(1000, 0, 0);
        return true;
    };
    Relay relay(cfg, pos, &csv);
    const auto rs = routes({"r1", "r2", "r3"}, false, {}, {"heha_scan_to_"});
    std::vector<std::string> delivered;
    const Relay::Deliver d = [&](const skid_slam::link::Message& m, double) { delivered.push_back(m.from + ">" + m.to + ":" + m.type); };
    for (const char* name : {"heha_scan_to_r2", "heha_scan_to_r3"}) {
        const auto it = std::find_if(rs.begin(), rs.end(), [&](const Route& r) { return r.src == "r1" && r.name == name; });
        ASSERT_NE(it, rs.end());
        relay.send(*it, 4096, 1.0, nullptr, d);
    }
    relay.advance(10.0, d);
    EXPECT_EQ(delivered, (std::vector<std::string>{"r1>r2:heha_scan_to_r2"}));
    const auto log = csv.str();
    EXPECT_NE(log.find("1.000000,r1,r2,heha_scan_to_r2,4096,1"), std::string::npos);
    EXPECT_NE(log.find("1.000000,r1,r3,heha_scan_to_r3,4096,0"), std::string::npos);
    EXPECT_EQ(log.find("r1,r3,heha_scan_to_r2"), std::string::npos);  // to the robot in the name only
}

TEST(Routes, BadTeams)
{
    EXPECT_THROW(routes({"r1"}), std::invalid_argument);
    EXPECT_THROW(routes({"r1", "r1"}), std::invalid_argument);
    EXPECT_THROW(routes({"r1", ""}), std::invalid_argument);
    EXPECT_THROW(routes({"r1", "a/b"}), std::invalid_argument);
}

TEST(Relay, IdealDeliversAndLogs)
{
    std::ostringstream csv;
    skid_slam::link::LinkConfig cfg;
    cfg.mode = "ideal";
    Relay relay(cfg, nullptr, &csv);
    const auto rs = routes({"r1", "r2", "r3"});
    std::vector<std::string> delivered;
    const Relay::Deliver d = [&](const skid_slam::link::Message& m, double) { delivered.push_back(m.from + ">" + m.to + ":" + m.type); };
    relay.send(rs[0], 42, 1.5, nullptr, d);  // r1 keyframe, broadcast
    const auto it = std::find_if(rs.begin(), rs.end(), [](const Route& r) { return r.src == "r3" && r.name == "scan_resp_to_r1"; });
    ASSERT_NE(it, rs.end());
    relay.send(*it, 7, 2.0, nullptr, d);
    EXPECT_EQ(delivered, (std::vector<std::string>{"r1>r2:keyframe", "r1>r3:keyframe", "r3>r1:scan_resp_to_r1"}));
    EXPECT_EQ(relay.rowsWritten(), 3u);
    EXPECT_EQ(csv.str(), "t,src,dst,name,bytes,delivered\n1.500000,r1,r2,keyframe,42,1\n1.500000,r1,r3,keyframe,42,1\n"
                         "2.000000,r3,r1,scan_resp_to_r1,7,1\n");
}

// The hold sits after the link model (as in the node: LinkModel's deliver callback feeds it). A limited link's delay
// and drops still apply: nothing enters the hold before the model delivers it, and a dropped message never does, even
// after the hold has opened.
TEST(NewTopicHold, LinkModelDelayAndDropStillApply)
{
    std::ostringstream csv;
    skid_slam::link::LinkConfig cfg;
    cfg.mode = "rssi";
    cfg.latency_s = 0.5;
    cfg.max_queue_delay_s = 3.0;
    // r1 and r2 2 m apart (link up), r3 1 km away (link down): sim-time positions
    const skid_slam::link::PositionFn pos = [](const std::string& r, double, Eigen::Vector3d& p) {
        p = r == "r1" ? Eigen::Vector3d(0, 0, 0) : r == "r2" ? Eigen::Vector3d(2, 0, 0) : Eigen::Vector3d(1000, 0, 0);
        return true;
    };
    Relay relay(cfg, pos, &csv);
    const auto rs = routes({"r1", "r2", "r3"});
    std::map<std::string, NewTopicHold<int>> hold;  // per destination, as the node's per-topic holds
    std::map<std::string, std::vector<int>> published;
    bool connected = false;
    double wall = 0.0;
    const Relay::Deliver d = [&](const skid_slam::link::Message& m, double) {
        auto it = hold.try_emplace(m.to, wall, 2.0).first;
        for (int v : it->second.push(*std::static_pointer_cast<const int>(m.payload), wall, connected))
            published[m.to].push_back(v);
    };
    for (int i = 0; i < 5; ++i)  // r1 keyframes at sim 1.0: to r2 (up) and r3 (down)
        relay.send(rs[0], 10, 1.0, std::make_shared<const int>(i), d);
    EXPECT_TRUE(hold.empty());  // latency: nothing delivered yet
    relay.advance(1.4, d);
    EXPECT_TRUE(hold.empty());
    relay.advance(1.5, d);  // delivered to r2 at 1.5, held (no subscriber yet)
    ASSERT_EQ(hold.count("r2"), 1u);
    EXPECT_EQ(hold.at("r2").held(), 5u);
    EXPECT_TRUE(published.empty());
    connected = true;
    wall = 0.1;
    for (int v : hold.at("r2").poll(wall, connected))
        published["r2"].push_back(v);
    EXPECT_EQ(published["r2"], (std::vector<int>{0, 1, 2, 3, 4}));
    relay.advance(10.0, d);  // r3's copies time out in the link queue: dropped, never held, never published
    EXPECT_EQ(hold.count("r3"), 0u);
    EXPECT_EQ(published.count("r3"), 0u);
    const auto log = csv.str();
    EXPECT_NE(log.find("1.000000,r1,r3,keyframe,10,0"), std::string::npos);
    EXPECT_NE(log.find("1.000000,r1,r2,keyframe,10,1"), std::string::npos);
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

// A burst on a just-advertised topic is held until the teammate's subscriber is there, then delivered whole, in order.
TEST(NewTopicHold, BurstBeforeTheSubscriberIsDeliveredWholeInOrder)
{
    NewTopicHold<int> h(10.0, 2.0);
    std::vector<int> out;
    for (int i = 0; i < 60; ++i) {
        const auto now = h.push(i, 10.0 + 0.001 * i, false);
        out.insert(out.end(), now.begin(), now.end());
    }
    EXPECT_TRUE(out.empty());
    EXPECT_EQ(h.held(), 60u);
    EXPECT_TRUE(h.poll(10.1, false).empty());
    const auto now = h.poll(10.1, true);  // the subscriber connected
    out.insert(out.end(), now.begin(), now.end());
    const auto next = h.push(60, 10.2, true);  // later messages go straight through
    out.insert(out.end(), next.begin(), next.end());
    ASSERT_EQ(out.size(), 61u);
    for (int i = 0; i <= 60; ++i)
        EXPECT_EQ(out[i], i);
    EXPECT_EQ(h.held(), 0u);
}

// A message arriving when the subscriber has just connected comes after the held ones.
TEST(NewTopicHold, HeldMessagesGoFirst)
{
    NewTopicHold<int> h(0.0, 2.0);
    EXPECT_TRUE(h.push(1, 0.0, false).empty());
    EXPECT_TRUE(h.push(2, 0.0, false).empty());
    EXPECT_EQ(h.push(3, 0.01, true), (std::vector<int>{1, 2, 3}));
}

// Nobody subscribes: after hold_s the messages go out anyway (latched, the last one kept).
TEST(NewTopicHold, ReleasedAfterTheHold)
{
    NewTopicHold<int> h(0.0, 2.0);
    EXPECT_TRUE(h.push(1, 0.5, false).empty());
    EXPECT_TRUE(h.poll(1.9, false).empty());
    EXPECT_EQ(h.poll(2.0, false), (std::vector<int>{1}));
    EXPECT_TRUE(h.open());
    EXPECT_EQ(h.releasedUnconnected(), 1u);  // the node WARNs once with this count
}

TEST(NewTopicHold, ConnectedReleaseIsNotCountedAsUnconnected)
{
    NewTopicHold<int> h(0.0, 2.0);
    h.push(1, 0.0, false);
    h.push(2, 0.0, false);
    EXPECT_EQ(h.poll(0.1, true).size(), 2u);
    EXPECT_EQ(h.releasedUnconnected(), 0u);
}

// hold_s = 0: everything at once.
TEST(NewTopicHold, ZeroHoldPassesEverythingAtOnce)
{
    NewTopicHold<int> h(0.0, 0.0);
    EXPECT_EQ(h.push(7, 0.0, false), (std::vector<int>{7}));
    EXPECT_EQ(h.held(), 0u);
}

TEST(NewTopicHold, NoteWarnsOnlyWhenSomethingIsLost)
{
    using skid_link_relay::HoldNote;
    using skid_link_relay::holdNote;
    EXPECT_EQ(holdNote(0).level, HoldNote::kNone);
    EXPECT_EQ(holdNote(1).level, HoldNote::kInfo) << "one message, latched: nothing lost";
    EXPECT_EQ(holdNote(1).lost, 0u);
    EXPECT_EQ(holdNote(5).level, HoldNote::kWarn);
    EXPECT_EQ(holdNote(5).lost, 4u);
}

TEST(Routes, CoopStatusIsNotRelayed)
{
    const auto& n = skid_link_relay::broadcastNames();
    EXPECT_EQ(std::find(n.begin(), n.end(), "coop_status"), n.end()) << "no teammate reads it: no dead link traffic";
    EXPECT_NE(std::find(n.begin(), n.end(), "coop_self"), n.end());
    EXPECT_NE(std::find(n.begin(), n.end(), "coop_epoch"), n.end()) << "planned meetings (SKID_MEET)";
}
