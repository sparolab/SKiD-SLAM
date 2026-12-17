// Routing and link_log.csv of the relay, without ROS.
#include <gtest/gtest.h>

#include <algorithm>
#include <sstream>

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
