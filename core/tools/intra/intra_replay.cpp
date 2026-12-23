// Offline intra-robot loop closing on one robot's keyframe dump (<run>/keyframes/<robot>.kfdump): every dumped keyframe
// is an IntraDetector keyframe (the adapter's keyframes, sensor pose in the robot's local map), its candidates go to
// solid::backend::LoopCloser (GICP check + iSAM2) as skid_intra_node does online. For the threshold sweep
// (tools/intra/intra_sweep.py), which scores the candidates against GT.
//
// usage: intra_replay <kfdump> <out_dir> [key=value ...]
//   descriptor=inlier|solid (inlier)  recorded=1|0 (1: the dump's InLiER tokens; 0: re-encode the dumped points as the
//   node does)  min_score=0.30  min_shared_bins=4  min_shared_az_cols=3  num_candidates=30  exclude_recent=30
//   max_candidates=1  max_loop_dist=10  icp_max_fitness=0.3  icp_max_dist=2.0  submap_keyframes=5  solid_min_score=0.99
//   odom_consistency=0|1 (0; SKID_INTRA_ODOM_CONSISTENCY)  odom_max_yaw_diff_deg=30  odom_max_trans_diff_m=2.0
//   four_dof=0|1 (0; SKID_INTRA_4DOF)
// out: <out_dir>/candidates.csv  query,match,query_stamp,match_stamp,score,yaw_rad,fitness,accepted,dx,dy,dz
//        (fitness -2: outside the odometry radius; with odom_consistency=1 also the column rejected:
//        odom_yaw_inconsistent | odom_translation_inconsistent | empty)
//      <out_dir>/poses.csv       id,stamp,raw x y z qx qy qz qw,corrected x y z qx qy qz qw
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>

#include <solid/backend/loop_closer.hpp>

#include "skid_slam/intra/intra_detector.hpp"
#include "skid_slam/intra/loop_check.hpp"
#include "skid_slam/replay/kfdump.hpp"

namespace {
void writePose(std::ostream& o, const Eigen::Isometry3d& T)
{
    const Eigen::Quaterniond q(T.rotation());
    const Eigen::Vector3d t = T.translation();
    o << t.x() << ',' << t.y() << ',' << t.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
}
}  // namespace

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::cerr << "usage: intra_replay <kfdump> <out_dir> [key=value ...]\n";
        return 2;
    }
    std::map<std::string, std::string> kv;
    for (int i = 3; i < argc; ++i) {
        const std::string a = argv[i];
        const auto e = a.find('=');
        if (e == std::string::npos) {
            std::cerr << "bad argument " << a << "\n";
            return 2;
        }
        kv[a.substr(0, e)] = a.substr(e + 1);
    }
    const auto get = [&](const std::string& k, const std::string& d) { return kv.count(k) ? kv[k] : d; };
    const auto num = [&](const std::string& k, double d) { return kv.count(k) ? std::stod(kv[k]) : d; };

    skid_slam::intra::Params p;
    p.descriptor = get("descriptor", "inlier");
    p.inlier.min_score = (float)num("min_score", 0.30);
    p.inlier.min_shared_bins = (int)num("min_shared_bins", 4);
    p.inlier.min_shared_az_cols = (int)num("min_shared_az_cols", 3);
    p.inlier.num_candidates = (int)num("num_candidates", 30);
    p.base.exclude_recent = (int)num("exclude_recent", 30);
    p.base.max_candidates = (int)num("max_candidates", 1);
    p.base.min_score = num("solid_min_score", 0.99);
    p.max_loop_dist = num("max_loop_dist", 10.0);
    const bool recorded = get("recorded", "1") == "1";

    solid::backend::LoopClosingParams lc;
    lc.enable = true;
    lc.icp_max_fitness = num("icp_max_fitness", 0.3);
    lc.icp_max_dist = num("icp_max_dist", 2.0);
    lc.submap_keyframes = (int)num("submap_keyframes", 5);

    skid_slam::intra::OdomConsistencyParams oc;
    oc.enable = get("odom_consistency", "0") == "1";
    oc.max_yaw_diff_deg = num("odom_max_yaw_diff_deg", 30.0);
    oc.max_trans_diff_m = num("odom_max_trans_diff_m", 2.0);

    const auto dump = skid_slam::replay::readKfdump(argv[1]);
    std::filesystem::create_directories(argv[2]);
    std::ofstream cand(std::string(argv[2]) + "/candidates.csv"), poses(std::string(argv[2]) + "/poses.csv");
    cand << "query,match,query_stamp,match_stamp,score,yaw_rad,fitness,accepted,dx,dy,dz" << (oc.enable ? ",rejected" : "")
         << "\n" << std::setprecision(10);
    poses << "id,stamp,x,y,z,qx,qy,qz,qw,cx,cy,cz,cqx,cqy,cqz,cqw\n" << std::setprecision(10);

    skid_slam::intra::IntraDetector det(p);
    const bool four_dof = get("four_dof", "0") == "1";
    solid::backend::LoopCloser closer(lc);
    skid_slam::intra::LevelPoseGraph level(lc);  // used instead with four_dof=1
    skid_slam::intra::LoopChecker checker(p, oc, lc, four_dof);
    std::vector<Eigen::Isometry3d> raw;
    std::size_t n_cand = 0, n_acc = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (const auto& r : dump.records) {
        Eigen::Isometry3d T(r.T_local_sensor);
        raw.push_back(T);
        const auto c = det.addKeyframe(r.stamp, T, r.points, recorded ? &r.inlier : nullptr);
        solid::backend::LoopCloser::Cloud scan;
        scan.reserve(r.points.size());
        for (const auto& q : r.points) {
            pcl::PointXYZI x;
            x.x = q.x(), x.y = q.y(), x.z = q.z(), x.intensity = 0;
            scan.push_back(x);
        }
        if (four_dof)
            level.addKeyframe(T);
        else
            closer.add_keyframe(det.size() - 1, T, scan);
        checker.addKeyframe(scan);
        for (const auto& l : c) {
            const skid_slam::intra::CheckedLoop checked = four_dof ? checker.tryLoop(level, l) : checker.tryLoop(closer, l);
            solid::backend::LoopResult res = checked.result;
            if (!checked.within_radius)
                res.fitness = -2;  // not checked (odometry radius)
            ++n_cand;
            n_acc += res.accepted;
            const Eigen::Vector3d d = res.T_match_query.translation();
            cand << l.query_id << ',' << l.match_id << ',' << det.keyframeStamps()[l.query_id] << ','
                 << det.keyframeStamps()[l.match_id] << ',' << l.score << ',' << l.yaw_rad << ',' << res.fitness << ','
                 << (int)res.accepted << ',' << d.x() << ',' << d.y() << ',' << d.z();
            if (oc.enable)
                cand << ',' << checked.rejected;
            cand << '\n';
        }
    }
    const auto& cp = four_dof ? level.poses() : closer.poses();
    for (std::size_t i = 0; i < raw.size(); ++i) {
        poses << i << ',' << det.keyframeStamps()[i] << ',';
        writePose(poses, raw[i]);
        poses << ',';
        writePose(poses, cp[i]);
        poses << '\n';
    }
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%zu keyframes%s, %zu candidates, %zu accepted, %.1f s\n", raw.size(),
                dump.truncated ? " (last record truncated)" : "", n_cand, n_acc, s);
    return 0;
}
