// skid_kiss_register: the registration of SKID_MATCHER=solid, a child process of the Commerge++ worker
// (core/commergepp/commergepp_solid.py): core's KISS-Matcher -> small_gicp (registration.hpp KissGicpConfig, its defaults).
//   stdin   per pair: the target cloud, then the source cloud, each [uint32 LE n][n x 3 float32 LE]
//   stdout  per pair: [uint8 accepted by the configured checks][16 float64 LE, row-major: target <- source]
// A process of its own because KISS-Matcher v1.0.2 leaks memory per call: the worker replaces it from time to time.
#include <cstdint>
#include <cstdio>
#include <vector>

#include "skid_slam/core/registration.hpp"

namespace {
bool readCloud(pcl::PointCloud<skid_slam::PointType>& cloud)
{
    std::uint32_t n = 0;
    if (fread(&n, 4, 1, stdin) != 1)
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
}  // namespace

int main()
{
    skid_slam::KissGicpConfig config;
    config.gicp_num_threads = 1;
    const auto registration = skid_slam::makeKissGicpRegistration(config);
    while (true) {
        pcl::PointCloud<skid_slam::PointType>::Ptr target(new pcl::PointCloud<skid_slam::PointType>);
        pcl::PointCloud<skid_slam::PointType>::Ptr source(new pcl::PointCloud<skid_slam::PointType>);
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
}
