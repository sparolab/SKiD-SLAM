// Link model, bus and kfdump reader.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include "skid_slam/exchange/bus.hpp"
#include "skid_slam/link/link_model.hpp"
#include "skid_slam/replay/kfdump.hpp"

using skid_slam::link::LinkConfig;
using skid_slam::link::LinkModel;
using skid_slam::link::Message;

namespace {

// robots on the x axis; "far" moves away after t = 10 s (-70 dBm is about 125 m)
bool positions(const std::string& r, double t, Eigen::Vector3d& p)
{
    if (r == "robot1") p = {0, 0, 0};
    else if (r == "robot2") p = {50, 0, 0};
    else if (r == "far") p = {t < 10 ? 150.0 : 1000.0, 0, 0};  // 100 m from robot2 (up), 150 m from robot1 (down)
    else return false;
    return true;
}

Message msg(const std::string& from, const std::string& to, std::uint64_t bytes, double t)
{
    Message m;
    m.from = from;
    m.to = to;
    m.type = "test";
    m.bytes = bytes;
    m.sent = t;
    return m;
}

}  // namespace

TEST(Link, FreeSpaceRssiAsRfSim)
{
    // hexplore_rf_sim: 2.412 GHz, 12 dBm; the level at 1 m logged in dNyG2D's events is -28.095329291245648
    EXPECT_NEAR(skid_slam::link::freeSpaceRssiDbm(1.0, 2.412e9, 12.0), -28.095329291245648, 1e-9);
    EXPECT_NEAR(skid_slam::link::freeSpaceRssiDbm(0.2, 2.412e9, 12.0), -28.095329291245648, 1e-9);  // 1 m floor
    EXPECT_NEAR(skid_slam::link::freeSpaceRssiDbm(10.0, 2.412e9, 12.0), -48.095329291245648, 1e-9);
    // -70 dBm is reached at about 125 m
    EXPECT_GT(skid_slam::link::freeSpaceRssiDbm(124.0, 2.412e9, 12.0), -70.0);
    EXPECT_LT(skid_slam::link::freeSpaceRssiDbm(126.0, 2.412e9, 12.0), -70.0);
}

TEST(Link, UpByThreshold)
{
    LinkModel l(LinkConfig(), positions);
    EXPECT_TRUE(l.up("robot1", "robot2", 0));
    EXPECT_TRUE(l.up("robot2", "far", 0));
    EXPECT_FALSE(l.up("robot1", "far", 20));
    EXPECT_FALSE(l.up("robot1", "unknown", 0));
    EXPECT_FALSE(l.up("robot1", "robot1", 0));

    LinkConfig ideal;
    ideal.mode = "ideal";
    LinkModel li(ideal, nullptr);
    EXPECT_TRUE(li.up("robot1", "far", 20));
    LinkConfig bad;
    bad.mode = "mesh";
    EXPECT_THROW(LinkModel(bad, positions), std::invalid_argument);
}

TEST(Link, ByteBudgetSerialisesMessages)
{
    LinkConfig c;
    c.bytes_per_second = 1000;
    c.latency_s = 0.01;
    LinkModel l(c, positions);
    l.send(msg("robot1", "robot2", 1000, 0.0));
    l.send(msg("robot1", "robot2", 500, 0.2));
    l.send(msg("robot2", "robot1", 1000, 0.0));  // the other direction has its own budget
    std::vector<std::pair<std::uint64_t, double>> got;
    auto deliver = [&](const Message& m, double at) { got.emplace_back(m.bytes, at); };
    l.advance(0.5, deliver);
    EXPECT_TRUE(got.empty());
    l.advance(10.0, deliver);
    ASSERT_EQ(got.size(), 3u);
    EXPECT_NEAR(l.log()[0].delivered, 1.01, 1e-9);
    EXPECT_NEAR(l.log()[1].delivered, 1.51, 1e-9);  // waits for the first, then 0.5 s
    EXPECT_NEAR(l.log()[2].delivered, 1.01, 1e-9);
    EXPECT_NEAR(l.log()[1].delay, 1.31, 1e-9);
    for (const auto& e : l.log()) EXPECT_FALSE(e.dropped);
}

TEST(Link, QueuesWhileDownThenDrops)
{
    // "far" is in range of robot2 until t = 10, never of robot1
    LinkConfig c;
    c.max_queue_delay_s = 5.0;
    LinkModel l(c, positions);
    l.send(msg("robot1", "far", 100, 0.0));  // down: waits, then dropped after 5 s
    l.send(msg("robot2", "far", 100, 1.0));  // up: delivered at once
    l.send(msg("robot2", "far", 100, 12.0)); // down from t = 10: dropped at 17
    int delivered = 0;
    l.advance(30.0, [&](const Message&, double) { ++delivered; });
    EXPECT_EQ(delivered, 1);
    EXPECT_TRUE(l.log()[0].dropped);
    EXPECT_EQ(l.log()[0].reason, "link_down_timeout");
    EXPECT_FALSE(l.log()[1].dropped);
    EXPECT_NEAR(l.log()[1].delivered, 1.0, 1e-9);
    EXPECT_TRUE(l.log()[2].dropped);
    EXPECT_LT(l.log()[0].rssi_dbm_at_send, -70.0);

    LinkConfig small;
    small.max_queue_bytes = 150;
    LinkModel q(small, positions);
    q.send(msg("robot1", "far", 100, 0.0));
    q.send(msg("robot1", "far", 100, 0.0));
    EXPECT_TRUE(q.log()[1].dropped);
    EXPECT_EQ(q.log()[1].reason, "queue_full");
}

TEST(Link, LinkComesUpLater)
{
    // robot2 -> mover: mover approaches from 500 m to 40 m at t = 3
    auto moving = [](const std::string& r, double t, Eigen::Vector3d& p) {
        if (r == "robot2") p = {0, 0, 0};
        else p = {t < 3 ? 500.0 : 40.0, 0, 0};
        return true;
    };
    LinkModel l(LinkConfig(), moving);
    l.send(msg("robot2", "mover", 10, 0.0));
    double at = -1;
    l.advance(10.0, [&](const Message&, double t) { at = t; });
    EXPECT_GE(at, 3.0);
    EXPECT_LT(at, 3.0 + 0.2 + 1e-9);  // checked again every 0.2 s (rf_sim: 5 Hz)
    const std::string csv = l.logCsv();
    EXPECT_EQ(csv.substr(0, csv.find('\n')), "seq,from,to,type,bytes,sent,delivered,delay,dropped,reason,rssi_dbm_at_send");
}

TEST(Bus, EveryInterRobotMessageGoesThroughTheLink)
{
    LinkConfig c;
    c.bytes_per_second = 1e4;
    LinkModel l(c, positions);
    skid_slam::exchange::Bus bus(l);
    std::map<std::string, int> received;
    for (const std::string r : {"robot1", "robot2", "far"})
        bus.join(r, [&received, &bus, r](const Message& m, double at) {
            received[r]++;
            if (m.type == "request")  // answer through the bus as well
                bus.send(r, m.from, "response", 2000, at);
        });
    bus.broadcast("robot1", "keyframe", 600, 0.0);   // robot2 gets it; "far" never (out of range)
    bus.send("robot2", "robot1", "request", 50, 1.0);
    EXPECT_THROW(bus.send("robot1", "nobody", "x", 1, 0.0), std::invalid_argument);
    bus.runUntil(60.0);

    // every delivery is a log entry of the link; nothing else reached a handler
    int logged = 0, dropped = 0;
    for (const auto& e : l.log()) {
        logged += e.delivered >= 0;
        dropped += e.dropped;
    }
    int handled = 0;
    for (const auto& kv : received) handled += kv.second;
    EXPECT_EQ(handled, logged);
    EXPECT_EQ((int)bus.delivered(), logged);
    EXPECT_EQ(received["robot2"], 2);  // the keyframe and the response
    EXPECT_EQ(received["robot1"], 1);  // the request
    EXPECT_EQ(received["far"], 0);
    EXPECT_EQ(dropped, 1);
    ASSERT_EQ(l.log().size(), 4u);  // 2 keyframe copies, request, response
    EXPECT_EQ(l.log()[3].type, "response");
    EXPECT_EQ(l.log()[3].from, "robot1");
    EXPECT_NEAR(l.log()[3].delay, 0.2, 1e-9);  // 2000 B at 10 kB/s
}

TEST(Kfdump, RoundTripAndTruncation)
{
    using skid_slam::replay::KfdumpRecord;
    std::vector<KfdumpRecord> in(2);
    for (int k = 0; k < 2; ++k) {
        KfdumpRecord& r = in[k];
        r.id = 7 + k;
        r.stamp = 12.5 + k;
        r.epoch = 3;
        r.T_local_sensor(0, 3) = 1.5 * k;
        r.inlier.T_ground(2, 3) = -0.8;
        r.inlier.tokens = {11, 22, 33ull << 40};
        r.inlier.keypoints.resize(3, 3);
        r.inlier.keypoints << 1, 2, 3, 4, 5, 6, 7, 8, 9.5;
        r.points = {Eigen::Vector3f(0.1f, 0.2f, 0.3f), Eigen::Vector3f(-1, -2, -3)};
    }
    const auto path = (std::filesystem::temp_directory_path() / "skid_core_test.kfdump").string();
    skid_slam::replay::writeKfdump(path, in);
    // record size: 4 + 8 + 8 + 8 + 2*128 + 4 + 3*8 + 3*24 + 4 + 2*12
    EXPECT_EQ(std::filesystem::file_size(path), 2u * (4 + 8 + 8 + 8 + 256 + 4 + 24 + 72 + 4 + 24));
    auto out = skid_slam::replay::readKfdump(path);
    EXPECT_FALSE(out.truncated);
    ASSERT_EQ(out.records.size(), 2u);
    for (int k = 0; k < 2; ++k) {
        EXPECT_EQ(out.records[k].id, in[k].id);
        EXPECT_EQ(out.records[k].stamp, in[k].stamp);
        EXPECT_EQ(out.records[k].epoch, 3u);
        EXPECT_TRUE(out.records[k].T_local_sensor.isApprox(in[k].T_local_sensor));
        EXPECT_TRUE(out.records[k].inlier.T_ground.isApprox(in[k].inlier.T_ground));
        EXPECT_EQ(out.records[k].inlier.tokens, in[k].inlier.tokens);
        EXPECT_TRUE(out.records[k].inlier.keypoints.isApprox(in[k].inlier.keypoints));
        EXPECT_EQ(out.records[k].points[1], in[k].points[1]);
    }
    // a run stopped during a write: the cut record is reported, the others kept
    std::filesystem::resize_file(path, std::filesystem::file_size(path) - 10);
    out = skid_slam::replay::readKfdump(path);
    EXPECT_TRUE(out.truncated);
    EXPECT_EQ(out.records.size(), 1u);
    // wrong magic
    { std::ofstream(path, std::ios::binary | std::ios::trunc) << "XXXXXXXX"; }
    EXPECT_THROW(skid_slam::replay::readKfdump(path), std::runtime_error);
    std::filesystem::remove(path);
    EXPECT_THROW(skid_slam::replay::readKfdump(path), std::runtime_error);
}
