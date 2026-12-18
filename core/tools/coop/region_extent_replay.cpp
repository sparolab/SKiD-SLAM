// The regions one robot's coop node would plan at time t, from a stored run's logs, with each region's extent (the
// largest distance of its frontier cells from its centre; SKID_COOP_UNREACHABLE_GIVEBACK's radius is extent + margin).
// Approximate: no terrain layers are logged, so every column without one is judged by the coarse rule.
//
//   region_extent_replay <t> <config dir> <own platform> <own coop_known.bin> <own track.txt>
//                        [<mate> <platform> <mate coop_known.bin> <mate track.txt> <16 numbers: own <- mate, row major>]...
// coop_known.bin: coop_view's log (per message: double stamp, uint32 n, n x 4 float32 x y z k), cells with stamp <= t.
// track.txt: "t x y" lines in that robot's own frame (coop_cbba_<robot>.jsonl state lines), rows with t <= t used.
// Output: one line per region: index, centre, frontier cells, extent, gain, way.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "skid_slam/coop/regions.hpp"

using namespace skid_slam::coop;

namespace {
std::vector<KnownCell> readKnown(const std::string& path, double t)
{
    std::vector<KnownCell> out;
    std::ifstream f(path, std::ios::binary);
    while (f) {
        double stamp = 0;
        std::uint32_t n = 0;
        if (!f.read(reinterpret_cast<char*>(&stamp), 8) || !f.read(reinterpret_cast<char*>(&n), 4)) break;
        std::vector<KnownCell> c(n);
        if (!f.read(reinterpret_cast<char*>(c.data()), std::streamsize(n) * 16)) break;
        if (stamp <= t) out.insert(out.end(), c.begin(), c.end());
    }
    return out;
}
Track readTrack(const std::string& path, double t, const Eigen::Matrix4d& T = Eigen::Matrix4d::Identity())
{
    Track tr;
    std::ifstream f(path);
    double s, x, y;
    while (f >> s >> x >> y)
        if (s <= t) tr.p.push_back((T * Eigen::Vector4d(x, y, 0, 1)).head<3>());
    return tr;
}
}  // namespace

int main(int argc, char** argv)
{
    if (argc < 6 || (argc - 6) % 20 != 0) {
        std::cerr << "usage: see the head of region_extent_replay.cpp\n";
        return 2;
    }
    const double t = std::atof(argv[1]);
    const std::string dir = argv[2];
    Params P;
    P.terrain_fit = readRobotConfig(dir + "/anymal_c.yaml").fit;
    const RobotConfig cfg = readRobotConfig(dir + "/" + std::string(argv[3]) + ".yaml");
    const std::vector<KnownCell> own = readKnown(argv[4], t);
    Snapshot s;
    s.own_cells = &own;
    s.own_track = readTrack(argv[5], t);
    if (!s.own_track.p.empty()) s.pos = s.own_track.p.back();
    std::vector<std::vector<KnownCell>> mate_cells;
    mate_cells.reserve(16);
    for (int a = 6; a < argc; a += 20) {
        Mate m;
        m.name = argv[a];
        m.body = readRobotConfig(dir + "/" + std::string(argv[a + 1]) + ".yaml").body;
        for (int i = 0; i < 16; ++i) m.T_own_mate(i / 4, i % 4) = std::atof(argv[a + 4 + i]);
        mate_cells.push_back(readKnown(argv[a + 2], t));
        m.cells = &mate_cells.back();
        m.track = readTrack(argv[a + 3], t, m.T_own_mate);
        s.mates.push_back(m);
    }
    RegionPlanner pl(P, cfg);
    const RoundResult r = pl.plan(s);
    std::printf("t %.2f pos %.2f %.2f own_cells %zu regions %zu\n", t, s.pos.x(), s.pos.y(), own.size(), r.regions.size());
    for (std::size_t i = 0; i < r.regions.size(); ++i) {
        const Region& g = r.regions[i];
        std::printf("region %zu centre %.2f %.2f frontier %zu extent %.2f gain %.0f way %.2f\n", i, g.centre.x(),
                    g.centre.y(), g.frontier.size(), regionExtent(g, pl), g.gain_m3, g.way_m);
    }
    return 0;
}
