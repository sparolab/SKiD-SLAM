// skid_kiss_register: core's KISS-Matcher -> small_gicp (registration.hpp KissGicpConfig, its defaults) as a process of its
// own, because KISS-Matcher v1.0.2 leaks memory per call: whoever uses it replaces it from time to time.
//
// Without an argument, for the Commerge++ worker (SKID_MATCHER=solid, core/commergepp/commergepp_solid.py):
//   stdin   per pair: the target cloud, then the source cloud, each [uint32 LE n][n x 3 float32 LE]
//   stdout  per pair: [uint8 accepted by the configured checks][16 float64 LE, row-major: target <- source]
// --dense, for a robot's own loops (SKID_INTRA_REGISTRATION=kiss, core/src/intra/kiss_process.cpp): the checks that follow
// between robots are done here too: the share of source points near the target, then GICP both ways from KISS's result
// (commergepp_solid.py one(), commergepp_guided.py dense_check(); the same numbers).
//   stdin   per pair: target, source, each [uint32 n][uint32 n_far][n x 3 float32]: the first n_far points are those at
//           least min_range from their sensor, the only ones the two-way check uses
//   stdout  per pair: [uint8 accepted][float64 x 20: share, error per inlier forward, backward, closure m, T row-major]
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <tuple>
#include <vector>

#include <pcl/kdtree/kdtree_flann.h>
#include <small_gicp/registration/registration_helper.hpp>

#include "skid_slam/core/registration.hpp"

namespace {
using Cloud = pcl::PointCloud<skid_slam::PointType>;

bool readCloud(Cloud& cloud, std::uint32_t* n_far = nullptr)
{
    std::uint32_t n = 0;
    if (fread(&n, 4, 1, stdin) != 1 || (n_far && fread(n_far, 4, 1, stdin) != 1))
        return false;
    std::vector<float> v(3 * std::size_t(n));
    if (n && fread(v.data(), 12, n, stdin) != n)
        return false;
    cloud.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        cloud[i].x = v[3 * i];
        cloud[i].y = v[3 * i + 1];
        cloud[i].z = v[3 * i + 2];
        cloud[i].intensity = 0;
    }
    return true;
}

// commergepp_solid.py voxel(): the first point of every cell
Cloud::Ptr thinned(const Cloud& in, float size)
{
    std::map<std::tuple<int, int, int>, char> seen;
    Cloud::Ptr out(new Cloud);
    for (const auto& p : in)
        if (seen.emplace(std::make_tuple(int(std::floor(p.x / size)), int(std::floor(p.y / size)), int(std::floor(p.z / size))), 0).second)
            out->push_back(p);
    return out;
}

double share(const Cloud& target, const Cloud& source, const Eigen::Matrix4d& T)
{
    const Cloud::Ptr a = thinned(target, 0.4f), b = thinned(source, 0.4f);
    if (a->empty() || b->empty())
        return 0;
    pcl::KdTreeFLANN<skid_slam::PointType> tree;
    tree.setInputCloud(a);
    std::vector<int> i(1);
    std::vector<float> d(1);
    std::size_t near = 0;
    for (const auto& p : *b) {
        const Eigen::Vector3d q = T.topLeftCorner<3, 3>() * Eigen::Vector3d(p.x, p.y, p.z) + T.topRightCorner<3, 1>();
        skid_slam::PointType x;
        x.x = q.x(), x.y = q.y(), x.z = q.z(), x.intensity = 0;
        near += tree.nearestKSearch(x, 1, i, d) > 0 && d[0] <= 0.25f;
    }
    return double(near) / double(b->size());
}

std::vector<Eigen::Vector3d> points(const Cloud& c, std::size_t n)
{
    std::vector<Eigen::Vector3d> v;
    for (std::size_t i = 0; i < std::min(n, c.size()); ++i) v.emplace_back(c[i].x, c[i].y, c[i].z);
    return v;
}
}  // namespace

int main(int argc, char** argv)
{
    const bool dense = argc > 1 && std::strcmp(argv[1], "--dense") == 0;
    skid_slam::KissGicpConfig config;
    config.gicp_num_threads = 1;
    const auto registration = skid_slam::makeKissGicpRegistration(config);
    while (!dense) {
        Cloud::Ptr target(new Cloud), source(new Cloud);
        if (!readCloud(*target) || !readCloud(*source))
            return 0;
        const auto r = registration->align(source, target);
        const std::uint8_t accepted = r.accepted;
        double T[16];
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) T[4 * i + j] = r.correction(i, j);
        fwrite(&accepted, 1, 1, stdout);
        fwrite(T, 8, 16, stdout);
        fflush(stdout);
    }
    while (true) {
        Cloud::Ptr target(new Cloud), source(new Cloud);
        std::uint32_t far_t = 0, far_s = 0;
        if (!readCloud(*target, &far_t) || !readCloud(*source, &far_s))
            return 0;
        std::uint8_t accepted = 0;
        double out[20] = {0, -1, -1, -1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        constexpr std::size_t kMinPoints = 200;
        if (std::min(target->size(), source->size()) >= kMinPoints) {
            // align() moves its arguments
            const auto r = registration->align(Cloud::Ptr(new Cloud(*source)), Cloud::Ptr(new Cloud(*target)));
            const Eigen::Matrix4d T0 = r.correction.cast<double>();
            if (r.accepted && T0.allFinite()) {
                out[0] = share(*target, *source, T0);
                Eigen::Matrix4d T = T0;
                if (out[0] >= 0.08 && std::min(far_t, far_s) >= kMinPoints) {
                    const auto a = points(*target, far_t), b = points(*source, far_s);
                    small_gicp::RegistrationSetting s;
                    s.type = small_gicp::RegistrationSetting::GICP;
                    s.num_threads = 1;
                    s.downsampling_resolution = 0.4;
                    s.max_correspondence_distance = 2.0;
                    Eigen::Isometry3d init = Eigen::Isometry3d::Identity();
                    init.linear() = Eigen::Quaterniond(Eigen::Matrix3d(T0.topLeftCorner<3, 3>())).normalized().toRotationMatrix();
                    init.translation() = T0.topRightCorner<3, 1>();
                    const auto f = small_gicp::align(a, b, init, s), g = small_gicp::align(b, a, init.inverse(), s);
                    const double inf = std::numeric_limits<double>::infinity();
                    out[1] = f.num_inliers ? f.error / f.num_inliers : inf;
                    out[2] = g.num_inliers ? g.error / g.num_inliers : inf;
                    const Eigen::Isometry3d closure = f.T_target_source * g.T_target_source;
                    out[3] = closure.translation().norm();
                    accepted = f.converged && g.converged && f.num_inliers >= 100 && g.num_inliers >= 100 && out[3] <= 0.5
                               && Eigen::AngleAxisd(closure.linear()).angle() <= 0.1 && out[1] <= 0.5 && out[2] <= 0.5;
                    T = f.T_target_source.matrix();
                }
                for (int i = 0; i < 4; ++i)
                    for (int j = 0; j < 4; ++j) out[4 + 4 * i + j] = T(i, j);
            }
        }
        fwrite(&accepted, 1, 1, stdout);
        fwrite(out, 8, 20, stdout);
        fflush(stdout);
    }
}
