// The relay's rssi link mode without ROS: antenna positions over time (positions.hpp), the -70 dBm decision of
// LinkModel through the Relay, link_drops.csv and link_state.csv, and a two-robot drive-apart.
#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "skid_link_relay/positions.hpp"
#include "skid_link_relay/relay.hpp"

using namespace skid_link_relay;

namespace {

std::vector<std::vector<std::string>> rows(const std::string& csv)
{
    std::vector<std::vector<std::string>> out;
    std::istringstream in(csv);
    std::string line;
    std::getline(in, line);  // header
    while (std::getline(in, line)) {
        std::vector<std::string> f;
        std::istringstream ls(line);
        std::string x;
        while (std::getline(ls, x, ','))
            f.push_back(x);
        out.push_back(f);
    }
    return out;
}

// free-space range of the rf_sim's distance_only model at the threshold (12 dBm, 2.412 GHz, -70 dBm: 124.6 m)
double rangeM(double threshold_dbm = -70.0)
{
    return 299792458.0 / (4.0 * M_PI * 2.412e9) * std::pow(10.0, (12.0 - threshold_dbm) / 20.0);
}

}  // namespace

TEST(PositionHistory, InterpolatesAndKnowsWhatItDoesNotKnow)
{
    PositionHistory h(10.0, 0.0, 1.0);
    Eigen::Vector3d p;
    EXPECT_FALSE(h.at("r1", 0.0, p)) << "no sample: unknown";
    h.add("r1", 1.0, Eigen::Vector3d(0, 0, 0), Eigen::Quaterniond::Identity());
    h.add("r1", 2.0, Eigen::Vector3d(10, 0, 0), Eigen::Quaterniond::Identity());
    ASSERT_TRUE(h.at("r1", 1.25, p));
    EXPECT_NEAR(p.x(), 2.5, 1e-12);
    ASSERT_TRUE(h.at("r1", 2.9, p)) << "newest sample while at most stale_s old";
    EXPECT_NEAR(p.x(), 10.0, 1e-12);
    EXPECT_FALSE(h.at("r1", 3.1, p)) << "stale";
    EXPECT_FALSE(h.at("r1", 0.5, p)) << "before the oldest sample";
    h.add("r1", 20.0, Eigen::Vector3d(0, 0, 0), Eigen::Quaterniond::Identity());
    EXPECT_FALSE(h.at("r1", 1.5, p)) << "older than keep_s: forgotten";
    h.add("r1", 5.0, Eigen::Vector3d(1, 1, 1), Eigen::Quaterniond::Identity());  // time went back: reset
    EXPECT_EQ(h.samples("r1"), 1u);
}

TEST(PositionHistory, AntennaOffsetTurnsWithTheBase)
{
    PositionHistory h;
    h.setAntennaOffset("r1", Eigen::Vector3d(0, 0, 0.8));  // the rf_sim configs: 0.8 m above the base
    // base rolled 90 deg about x: the mast points along -y
    h.add("r1", 0.0, Eigen::Vector3d(1, 2, 3), Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX())));
    Eigen::Vector3d p;
    ASSERT_TRUE(h.at("r1", 0.0, p));
    EXPECT_NEAR((p - Eigen::Vector3d(1, 2 - 0.8, 3)).norm(), 0.0, 1e-12);
}

TEST(RssiMode, ThresholdIsTheRfSimFreeSpaceLevel)
{
    // the RSSI the relay decides on is skid_rf_sim's distance_only RSSI: 12 dBm + 20 log10(lambda / (4 pi d))
    const double d = rangeM();
    EXPECT_NEAR(d, 124.6, 0.1);
    EXPECT_NEAR(skid_slam::link::freeSpaceRssiDbm(d, 2.412e9, 12.0), -70.0, 1e-9);
    EXPECT_NEAR(skid_slam::link::freeSpaceRssiDbm(0.5, 2.412e9, 12.0), skid_slam::link::freeSpaceRssiDbm(1.0, 2.412e9, 12.0), 1e-12)
        << "below distance_min_m the 1 m value";
}

TEST(RssiMode, IdealHasNoDropOrStateLog)
{
    std::ostringstream csv;
    skid_slam::link::LinkConfig cfg;
    cfg.mode = "ideal";
    Relay relay(cfg, nullptr, &csv);
    EXPECT_EQ(relay.trackLinks(1.0), 0) << "no state log set";
    EXPECT_EQ(relay.dropsWritten(), 0u);
}

// Two robots drive apart and back: r1 stands at the origin, r2 drives along x at 2 m/s to 200 m (t = 100 s) and back
// (t = 200 s). The link is down while r2 is beyond 124.6 m (t in (62.3, 137.7)), longer than max_queue_delay_s (30 s).
// r1 sends one keyframe-sized message per second to r2 (and r2 one to r1).
//   sent before 62.3 s or after 137.7 s: delivered at once;
//   sent in (62.3, 107.7): dropped (link_down_timeout) at sent + 30 s, logged with both RSSIs below -70 dBm;
//   sent in [107.7, 137.7]: held, delivered when the link comes back (within 0.2 s of 137.7 s).
TEST(RssiMode, TwoRobotsDriveApartAndBack)
{
    const double v = 2.0, far = 200.0, R = rangeM();
    const double t_down = R / v, t_up = 100.0 + (far - R) / v;  // 62.3, 137.7
    auto x2 = [&](double t) { return t <= 100.0 ? v * t : std::max(0.0, far - v * (t - 100.0)); };

    PositionHistory pos;
    pos.setAntennaOffset("r1", Eigen::Vector3d(0, 0, 0.8));
    pos.setAntennaOffset("r2", Eigen::Vector3d(0, 0, 0.8));
    std::ostringstream csv, drops, state;
    skid_slam::link::LinkConfig cfg;
    cfg.mode = "rssi";  // threshold -70 dBm, max_queue_delay_s 30 s: LinkConfig defaults
    Relay relay(cfg, [&](const std::string& r, double t, Eigen::Vector3d& p) { return pos.at(r, t, p); }, &csv);
    relay.setDropLog(&drops);
    relay.setStateLog(&state, {"r1", "r2"});
    const auto rs = routes({"r1", "r2"});
    const Route* kf1 = nullptr;
    const Route* kf2 = nullptr;
    for (const auto& r : rs)
        if (r.name == "keyframe")
            (r.src == "r1" ? kf1 : kf2) = &r;
    ASSERT_TRUE(kf1 && kf2);

    std::map<double, double> delivered_at;  // r1 -> r2: sent -> delivered
    const Relay::Deliver d = [&](const skid_slam::link::Message& m, double at) {
        if (m.from == "r1")
            delivered_at[m.sent] = at;
    };
    // the node's loop: positions at 10 Hz (model_states), advance every 0.02 s, link state at 5 Hz, sends at 1 Hz
    for (int k = 0; k <= 250 * 50; ++k) {
        const double t = k / 50.0;  // exact at whole seconds (the map below is keyed by the send time)
        if (k % 5 == 0) {
            pos.add("r1", t, Eigen::Vector3d(0, 0, 0), Eigen::Quaterniond::Identity());
            pos.add("r2", t, Eigen::Vector3d(x2(t), 0, 0), Eigen::Quaterniond::Identity());
        }
        if (k % 50 == 0 && t < 240.0) {
            relay.send(*kf1, 20000, t, nullptr, d);
            relay.send(*kf2, 20000, t, nullptr, d);
        }
        relay.advance(t, d);
        if (k % 10 == 0)
            relay.trackLinks(t);
    }

    // deliveries and drops, r1 -> r2
    int n_drop_expected = 0;
    for (int s = 0; s < 240; ++s) {
        const double t = s;
        const bool down_at_send = t > t_down && t < t_up;
        const bool expires = down_at_send && t + cfg.max_queue_delay_s < t_up;
        const auto it = delivered_at.find(t);
        if (!down_at_send) {
            ASSERT_NE(it, delivered_at.end()) << "sent " << t;
            EXPECT_NEAR(it->second, t, 1e-9) << "up: delivered at once";
        } else if (expires) {
            EXPECT_EQ(it, delivered_at.end()) << "sent " << t << " should be dropped";
            ++n_drop_expected;
        } else {
            ASSERT_NE(it, delivered_at.end()) << "sent " << t << " should be held and delivered";
            EXPECT_GE(it->second, t_up - 1e-6);
            EXPECT_LE(it->second, t_up + 0.2 + 1e-6);
        }
    }
    EXPECT_EQ(n_drop_expected, 45);  // sent 63 .. 107 s

    // link_drops.csv: one row per dropped message, both directions
    const auto dr = rows(drops.str());
    ASSERT_EQ(dr.size(), 2u * n_drop_expected);
    EXPECT_EQ(relay.dropsWritten(), dr.size());
    for (const auto& f : dr) {
        ASSERT_EQ(f.size(), 9u);
        const double sent = std::stod(f[0]), dropped = std::stod(f[1]);
        EXPECT_NEAR(dropped - sent, 30.0, 1e-6);
        EXPECT_EQ(f[2], "/" + f[4] + "/skid/link/" + f[3] + "/keyframe");
        EXPECT_EQ(f[5], "20000");
        EXPECT_LT(std::stod(f[6]), -70.0);
        EXPECT_LT(std::stod(f[7]), -70.0);
        EXPECT_EQ(f[8], "link_down_timeout");
    }

    // link_state.csv: per direction up at the start, down near 62.3 s, up again near 137.7 s
    const auto st = rows(state.str());
    ASSERT_EQ(st.size(), 6u);
    for (const auto& dir : {std::make_pair(std::string("r1"), std::string("r2")), std::make_pair(std::string("r2"), std::string("r1"))}) {
        std::vector<std::pair<double, int>> ch;
        for (const auto& f : st)
            if (f[1] == dir.first && f[2] == dir.second)
                ch.emplace_back(std::stod(f[0]), std::stoi(f[3]));
        ASSERT_EQ(ch.size(), 3u);
        EXPECT_EQ(ch[0], std::make_pair(0.0, 1));
        EXPECT_EQ(ch[1].second, 0);
        EXPECT_NEAR(ch[1].first, t_down, 0.2 + 1e-6);
        EXPECT_EQ(ch[2].second, 1);
        EXPECT_NEAR(ch[2].first, t_up, 0.2 + 1e-6);
    }

    // link_log.csv keeps its format and has one row per message
    const auto lg = rows(csv.str());
    EXPECT_EQ(lg.size(), 2u * 240u);
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
