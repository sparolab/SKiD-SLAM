// Synthetic two-robot scene for the core tests: a static world of ground, walls and boxes, LiDAR-like scans
// (range and vertical FOV cut, sensor frame) along one path driven by two robots whose odometry frames differ by
// a known transform.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace synthetic {

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

// Deterministic across standard libraries (std distributions are not).
struct Lcg
{
    std::uint64_t s;
    explicit Lcg(std::uint64_t seed) : s(seed) {}
    double uniform(double lo, double hi)
    {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return lo + (hi - lo) * double(s >> 11) / double(1ULL << 53);
    }
};

inline void addFace(std::vector<Eigen::Vector3f>& w, const Eigen::Vector3f& o, const Eigen::Vector3f& u,
                    const Eigen::Vector3f& v, float step)
{
    const int nu = std::max(1, int(u.norm() / step)), nv = std::max(1, int(v.norm() / step));
    for (int i = 0; i <= nu; ++i)
        for (int j = 0; j <= nv; ++j)
            w.push_back(o + u * (float(i) / nu) + v * (float(j) / nv));
}

// Box of size (sx, sy, sz), rotated by yaw about its centre (cx, cy), standing on z = -1.
inline void addBox(std::vector<Eigen::Vector3f>& w, float cx, float cy, float sx, float sy, float sz, float yaw,
                   float step)
{
    const Eigen::Matrix3f R = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    const Eigen::Vector3f c(cx, cy, -1.0f);
    const Eigen::Vector3f ex = R * Eigen::Vector3f(sx, 0, 0), ey = R * Eigen::Vector3f(0, sy, 0), ez(0, 0, sz);
    const Eigen::Vector3f o = c - 0.5f * ex - 0.5f * ey;
    addFace(w, o, ex, ez, step);
    addFace(w, o, ey, ez, step);
    addFace(w, o + ex, ey, ez, step);
    addFace(w, o + ey, ex, ez, step);
    addFace(w, o + ez, ex, ey, step);
}

inline std::vector<Eigen::Vector3f> world(std::uint64_t seed = 7)
{
    std::vector<Eigen::Vector3f> w;
    Lcg rng(seed);
    for (float x = -25; x <= 75; x += 0.4f)
        for (float y = -22; y <= 22; y += 0.4f)
            w.emplace_back(x, y, -1.0f);
    // two long walls with irregular height steps
    for (int k = 0; k < 20; ++k) {
        const float x0 = -25 + 5.0f * k;
        addFace(w, {x0, 16, -1}, {5, 0, 0}, {0, 0, float(rng.uniform(2, 6))}, 0.25f);
        addFace(w, {x0, -17, -1}, {5, 0, 0}, {0, 0, float(rng.uniform(2, 6))}, 0.25f);
    }
    for (int k = 0; k < 70; ++k) {
        float cx = rng.uniform(-22, 72), cy = rng.uniform(-14, 14);
        const float sx = rng.uniform(0.4, 3.0), sy = rng.uniform(0.4, 3.0), sz = rng.uniform(0.8, 5.0);
        const float yaw = rng.uniform(0, M_PI);
        if (std::abs(cy - 3 * std::sin(cx / 6.0)) < 3.0f)  // keep the road free
            cy += (cy >= 0 ? 4.0f : -4.0f);
        addBox(w, cx, cy, sx, sy, sz, yaw, 0.25f);
    }
    return w;
}

// Pose of the road at arc parameter x (world frame, sensor 1 m above the ground).
inline Eigen::Isometry3f roadPose(float x, float lateral = 0.0f)
{
    const float y = 3 * std::sin(x / 6.0f), dy = 0.5f * std::cos(x / 6.0f);
    const float yaw = std::atan2(dy, 1.0f);
    Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
    T.linear() = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T.translation() = Eigen::Vector3f(x, y, 0) + T.linear() * Eigen::Vector3f(0, lateral, 0);
    return T;
}

// Scan of `world` from sensor pose T_w_s: points with range in [1, 40] m and elevation within +-22.5 deg, in the
// sensor frame.
inline Cloud::Ptr scan(const std::vector<Eigen::Vector3f>& world, const Eigen::Isometry3f& T_w_s)
{
    Cloud::Ptr out(new Cloud());
    const Eigen::Isometry3f T_s_w = T_w_s.inverse();
    const float tan_fov = std::tan(22.5f * float(M_PI) / 180.0f);
    for (const auto& p : world) {
        const Eigen::Vector3f q = T_s_w * p;
        const float r = q.norm(), rxy = q.head<2>().norm();
        if (r < 1.0f || r > 40.0f || std::abs(q.z()) > tan_fov * rxy)
            continue;
        pcl::PointXYZI pt;
        pt.x = q.x(); pt.y = q.y(); pt.z = q.z(); pt.intensity = 0;
        out->push_back(pt);
    }
    return out;
}

// x, y, z, roll, pitch, yaw of T (pcl::getTransformation convention: R = Rz * Ry * Rx).
inline void toXYZRPY(const Eigen::Isometry3f& T, float& x, float& y, float& z, float& roll, float& pitch, float& yaw)
{
    x = T.translation().x();
    y = T.translation().y();
    z = T.translation().z();
    const Eigen::Matrix3f R = T.linear();
    roll = std::atan2(R(2, 1), R(2, 2));
    pitch = std::asin(-R(2, 0));
    yaw = std::atan2(R(1, 0), R(0, 0));
}

// The two-robot set-up: robot 0's odometry frame is the world; robot 1's is T_w_o1. Robot 1 drives the same road
// 0.75 m later and 0.3 m to the side.
struct Pair
{
    std::vector<Eigen::Vector3f> world_points = world();
    Eigen::Isometry3f T_w_o1 = []() {
        Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
        T.linear() = Eigen::AngleAxisf(0.4f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
        T.translation() = Eigen::Vector3f(3.0f, -2.0f, 0.0f);
        return T;
    }();
    int keyframes = 30;
    float spacing = 1.5f;

    Eigen::Isometry3f worldPose(int robot, int k) const
    {
        return robot == 0 ? roadPose(spacing * k) : roadPose(spacing * k + 0.75f, 0.3f);
    }
    Eigen::Isometry3f odomPose(int robot, int k) const
    {
        return robot == 0 ? worldPose(0, k) : T_w_o1.inverse() * worldPose(1, k);
    }
};

}  // namespace synthetic
