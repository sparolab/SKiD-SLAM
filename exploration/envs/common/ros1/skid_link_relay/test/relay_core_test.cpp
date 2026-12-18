// Routing and link_log.csv of the relay, without ROS.
#include <gtest/gtest.h>

#include <algorithm>
#include <sstream>
#include <vector>

#include "skid_link_relay/hold.hpp"
#include "skid_link_relay/relay.hpp"

using namespace skid_link_relay;

TEST(Routes, ThreeRobots)
{
    const auto rs = routes({"r1", "r2", "r3"});
    ASSERT_EQ(rs.size(), 3u * (7 + 2 * 2));
    for (const auto& r : rs) {
        EXPECT_EQ(std::count(r.dsts.begin(), r.dsts.end(), r.src), 0);
        if (r.name.rfind("scan_", 0) == 0) {
            ASSERT_EQ(r.dsts.size(), 1u);
            EXPECT_EQ(r.name.substr(r.name.rfind('_') + 1), r.dsts[0]);
        } else {
            EXPECT_EQ(r.dsts.size(), 2u);
        }
    }
    EXPECT_EQ(outboxTopic("r1", "keyframe"), "/r1/skid/out/keyframe");
    EXPECT_EQ(inboxTopic("r2", "r1", "scan_req_to_r2"), "/r2/skid/link/r1/scan_req_to_r2");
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

// Nobody subscribes: after hold_s the messages go out anyway (as before: latched, the last one kept).
TEST(NewTopicHold, ReleasedAfterTheHold)
{
    NewTopicHold<int> h(0.0, 2.0);
    EXPECT_TRUE(h.push(1, 0.5, false).empty());
    EXPECT_TRUE(h.poll(1.9, false).empty());
    EXPECT_EQ(h.poll(2.0, false), (std::vector<int>{1}));
    EXPECT_TRUE(h.open());
}

// hold_s = 0: everything at once (the behaviour before).
TEST(NewTopicHold, ZeroHoldIsTheBehaviourBefore)
{
    NewTopicHold<int> h(0.0, 0.0);
    EXPECT_EQ(h.push(7, 0.0, false), (std::vector<int>{7}));
    EXPECT_EQ(h.held(), 0u);
}
