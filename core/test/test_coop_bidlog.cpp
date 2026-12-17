// Part C bid logging (bidlog.hpp): the line is valid JSON with every own region, and costs little.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>

#include <gtest/gtest.h>

#include "coop_synthetic.hpp"
#include "skid_slam/coop/bidlog.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;

TEST(CoopBidLog, LineParsesAndListsEveryOwnRegion)
{
    synth::World W = synth::grid(12, 1);
    std::vector<std::unique_ptr<Agent>> ag;
    for (int r = 0; r < 3; ++r) ag.push_back(synth::agent(W, r, Params()));
    synth::joinAll(ag, 0.0);
    for (double t = 0; t < 5; t += 0.05) {
        std::vector<AuctionMsg> q;
        for (auto& a : ag)
            if (auto m = a->poll(t)) q.push_back(decodeAuction(encodeAuction(*m)));
        for (const auto& m : q)
            for (auto& a : ag) a->receive(m, t);
        for (auto& a : ag) a->target(t);
    }
    const Agent& a = *ag[0];
    const std::size_t n = a.ownKeys().size();
    ASSERT_GT(n, 0u);
    std::vector<double> way(n, 12.5), gain(n, 800.0);
    way.back() = std::numeric_limits<double>::infinity();  // a region with no way: null
    auto t0 = std::chrono::steady_clock::now();
    std::string line;
    for (int i = 0; i < 100; ++i) line = bidsJson(a, way, gain, [](int r) { return 100.0 * r; });
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / 100;
    EXPECT_LT(us, 2000.0) << "per line";
    std::printf("bids line: %zu bytes, %.1f us, %zu regions\n", line.size(), us, n);
    EXPECT_NE(line.find("\"pinned\":"), std::string::npos);
    EXPECT_NE(line.find("\"way_m\":null"), std::string::npos);
    // parse with python's json (the checker's parser); skipped when python3 is missing
    if (std::system("python3 -c 'pass' > /dev/null 2>&1") != 0) GTEST_SKIP() << "no python3";
    const std::string path = ::testing::TempDir() + "bidlog_line.json";
    std::ofstream(path) << line;
    const std::string cmd = "python3 -c \"import json,sys; d=json.load(open('" + path +
                            "')); assert len(d['regions'])==" + std::to_string(n) +
                            "; assert all(set(r)>={'key','gain_m3','way_m','value','bid','winner','bundle_pos'} for r in d['regions'])\"";
    EXPECT_EQ(std::system(cmd.c_str()), 0) << line;
}
