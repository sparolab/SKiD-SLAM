// kf2payload IN.kfdump OUT.pay [T0 T1] (for meet_register_feeder.py and offline worker replays): each keyframe (stamp in [T0, T1]) as the InLiER++ v1 payload the robots send
// (skid_slam/replay/inlierpp_uplink.hpp, as skid_replay does), + its scan. Record: u64 id | f64 stamp | 16 f64 pose
// | u32 n | n payload bytes | u32 N | N x 3 f32 points
#include <cstdio>
#include <cstdlib>
#include <inlier_core/config.hpp>
#include "skid_slam/replay/inlierpp_uplink.hpp"
#include "skid_slam/replay/kfdump.hpp"
int main(int argc, char** argv)
{
    if (argc < 3) return 2;
    const double t0 = argc > 3 ? atof(argv[3]) : -1e18, t1 = argc > 4 ? atof(argv[4]) : 1e18;
    const auto f = skid_slam::replay::readKfdump(argv[1]);
    const inlier::InLiERConfig grid;
    FILE* o = fopen(argv[2], "wb");
    size_t n = 0;
    for (const auto& kf : f.records) {
        if (kf.stamp < t0 || kf.stamp > t1) continue;
        inlier::Keypoints kp;
        kp.p = kf.inlier.keypoints;
        kp.T_ground = kf.inlier.T_ground;
        const auto p = skid_slam::replay::uplink::payload(kf.id, kf.T_local_sensor, kp, kf.inlier.tokens, 4, grid);
        const std::uint64_t id = kf.id;
        const std::uint32_t np = p.size(), N = kf.points.size();
        fwrite(&id, 8, 1, o); fwrite(&kf.stamp, 8, 1, o);
        const Eigen::Matrix<double, 4, 4, Eigen::RowMajor> T = kf.T_local_sensor;
        fwrite(T.data(), 8, 16, o);
        fwrite(&np, 4, 1, o); fwrite(p.data(), 1, np, o);
        fwrite(&N, 4, 1, o);
        for (const auto& q : kf.points) fwrite(q.data(), 4, 3, o);
        ++n;
    }
    fclose(o);
    fprintf(stderr, "%s: %zu of %zu keyframes%s\n", argv[1], n, f.records.size(), f.truncated ? " (truncated dump)" : "");
    return 0;
}
