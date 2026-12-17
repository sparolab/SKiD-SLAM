// Runs MapFusion of one robot on the synthetic pair and records everything it emits as text.
#pragma once

#include <cstdio>
#include <filesystem>
#include <sstream>
#include <string>

#include "skid_slam/core/map_fusion.hpp"
#include "synthetic.hpp"

namespace synthetic {

struct Transcript
{
    std::ostringstream text;
    int map_transforms = 0, robot_transforms = 0, local_loops = 0, global_loops = 0, verified = 0, rejected = 0;
    skid_slam::Pose6D last_map{};
    bool has_map = false;
    skid_slam::Pose6D last_robot{};
    std::string last_robot_name;
};

inline std::string fmt(const skid_slam::Pose6D& p)
{
    char buf[256];
    snprintf(buf, sizeof(buf), "%.5f %.5f %.5f %.5f %.5f %.5f %.6g", p.x, p.y, p.z, p.roll, p.pitch, p.yaw, p.intensity);
    return buf;
}

inline skid_slam::Pose6D toPose6D(const Eigen::Isometry3f& T, int index)
{
    skid_slam::Pose6D p;
    toXYZRPY(T, p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
    p.intensity = index;
    return p;
}

// Base config of the tests: library defaults, except a smaller SOLiD knn (the default 30 needs more keyframes than
// the scene has before the database answers) and a private PCM directory.
inline skid_slam::MapFusionConfig baseConfig(const std::string& robot, const std::string& pcm_dir)
{
    skid_slam::MapFusionConfig cfg;
    cfg.robot_id = robot;
    cfg.pcm_matrix_dir = pcm_dir;
    cfg.solid.knn = 10;
    cfg.gicp_num_threads = 1;  // deterministic sums
    return cfg;
}

inline skid_slam::MapFusion::Callbacks recordInto(Transcript& t)
{
    skid_slam::MapFusion::Callbacks cb;
    cb.map_transform = [&t](const skid_slam::Pose6D& p) {
        t.text << "map_transform " << fmt(p) << "\n";
        t.map_transforms++;
        t.last_map = p;
        t.has_map = true;
    };
    cb.robot_transform = [&t](const std::string& r, const skid_slam::Pose6D& p) {
        t.text << "robot_transform " << r << " " << fmt(p) << "\n";
        t.robot_transforms++;
        t.last_robot = p;
        t.last_robot_name = r;
    };
    cb.local_loop = [&t](const skid_slam::LoopConstraint& l) {
        t.text << "local_loop " << l.robot << " " << l.index_from << " " << l.index_to << " " << fmt(l.relative)
               << " " << l.noise << "\n";
        t.local_loops++;
    };
    cb.global_loop = [&t](const skid_slam::LoopConstraint& l) {
        t.text << "global_loop " << l.robot << " " << l.index_from << " " << l.index_to << " " << fmt(l.relative)
               << " " << l.noise << "\n";
        t.global_loops++;
    };
    cb.log = [&t](bool debug, const std::string& s) {
        if (debug)
            return;
        t.text << "log " << s << "\n";
        if (s.find("verified") != std::string::npos) t.verified++;
        if (s.find("rejected") != std::string::npos) t.rejected++;
    };
    return cb;
}

// Feeds `fusion` (robot `self`) its own keyframes and, when `receive(other)`, the other robot's, interleaved in
// time (own keyframe k, then the other's keyframe k).
template <typename Receive>
inline void run(const Pair& pair, skid_slam::MapFusion& fusion, int self, Receive receive)
{
    // keyframes are built by the robot that owns them (its own MapFusion's descriptor settings)
    const std::string names[2] = {"jackal0", "jackal1"};
    for (int k = 0; k < pair.keyframes; ++k) {
        for (int robot : {self, 1 - self}) {
            if (robot != self && !receive(robot))
                continue;
            const auto cloud = scan(pair.world_points, pair.worldPose(robot, k));
            skid_slam::Keyframe kf = fusion.makeKeyframe(*cloud, cloud, toPose6D(pair.odomPose(robot, k), k), k);
            kf.robotname = names[robot];
            fusion.processKeyframe(kf);
        }
    }
}

inline std::string tempDir(const std::string& name)
{
    const auto dir = std::filesystem::temp_directory_path() / ("skid_core_test_" + name);
    std::filesystem::create_directories(dir);
    return dir.string();
}

}  // namespace synthetic
