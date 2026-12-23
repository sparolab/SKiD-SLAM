#include "skid_slam/core/registration.hpp"

#include <kiss_matcher/KISSMatcher.hpp>
#include <small_gicp/registration/registration_helper.hpp>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <Eigen/Geometry>

#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <stdexcept>

namespace skid_slam {

RegistrationType parseRegistrationType(const std::string& name)
{
    if (name == "kiss_gicp")
        return RegistrationType::KissGicp;
    if (name == "commerge")
        return RegistrationType::Commerge;
    throw std::invalid_argument("registration must be kiss_gicp or commerge, not '" + name + "'");
}

std::string toString(RegistrationType type)
{
    return type == RegistrationType::KissGicp ? "kiss_gicp" : "commerge";
}

namespace {

void voxelize(pcl::PointCloud<PointType>::Ptr cloud, float voxel_size)
{
    pcl::VoxelGrid<PointType> voxel_filter;
    voxel_filter.setInputCloud(cloud);
    voxel_filter.setLeafSize(voxel_size, voxel_size, voxel_size);
    pcl::PointCloud<PointType> filtered;
    voxel_filter.filter(filtered);
    cloud->swap(filtered);
}

// Fraction of source points with a target point within d.
float overlapRatio(pcl::PointCloud<PointType>::Ptr source, pcl::PointCloud<PointType>::Ptr target, float d)
{
    if (source->empty() || target->empty())
        return 0.0f;
    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(target);
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    int close = 0;
    for (const auto& point : source->points)
        if (kdtree.nearestKSearch(point, 1, idx, sq) > 0 && sq[0] <= d * d)
            close++;
    return static_cast<float>(close) / static_cast<float>(source->size());
}

// Mean squared nearest-neighbor distance of source to target (ignores pairs farther than d_max).
float computeFitnessScore(pcl::PointCloud<PointType>::Ptr source, pcl::PointCloud<PointType>::Ptr target, float d_max)
{
    if (source->empty() || target->empty())
        return std::numeric_limits<float>::max();

    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(target);

    float fitness_score = 0.0;
    int valid_points = 0;
    std::vector<int> nearest_indices(1);
    std::vector<float> nearest_distances(1);
    for (const auto& point : source->points) {
        if (kdtree.nearestKSearch(point, 1, nearest_indices, nearest_distances) > 0) {
            if (nearest_distances[0] <= d_max)
                fitness_score += nearest_distances[0] * nearest_distances[0];
            valid_points++;
        }
    }
    if (valid_points == 0)
        return std::numeric_limits<float>::max();
    return fitness_score / static_cast<float>(valid_points);
}

// ---------------------------------------------------------------------------------------------------------------
// KISS-Matcher -> small_gicp and SKiD-SLAM's acceptance checks: the registration MapFusion had before, unchanged.
class KissGicpRegistration : public CloudRegistration
{
public:
    KissGicpRegistration(const KissGicpConfig& cfg, LogFn log) : cfg_(cfg), log_(std::move(log)) {}

    RegistrationType type() const override { return RegistrationType::KissGicp; }

    RegistrationResult align(pcl::PointCloud<PointType>::Ptr source, pcl::PointCloud<PointType>::Ptr target) override
    {
        RegistrationResult out;
        voxelize(source, cfg_.reg_voxel_size);
        voxelize(target, cfg_.reg_voxel_size);

        // ---- global registration: KISS-Matcher
        Eigen::Matrix4f T_global = Eigen::Matrix4f::Identity();
        if (cfg_.use_kiss_matcher) {
            std::vector<Eigen::Vector3f> src_vec, tgt_vec;
            src_vec.reserve(source->size());
            tgt_vec.reserve(target->size());
            for (const auto& pt : source->points) src_vec.emplace_back(pt.x, pt.y, pt.z);
            for (const auto& pt : target->points) tgt_vec.emplace_back(pt.x, pt.y, pt.z);

            kiss_matcher::KISSMatcherConfig config(cfg_.reg_voxel_size,
                                                   /*use_voxel_sampling=*/true,
                                                   cfg_.km_use_quatro,
                                                   cfg_.km_linearity_threshold,
                                                   /*num_max_corr=*/5000,
                                                   cfg_.km_normal_radius_gain,
                                                   cfg_.km_fpfh_radius_gain,
                                                   cfg_.km_robin_noise_bound_gain,
                                                   cfg_.km_solver_noise_bound_gain);
            config.robin_mode_ = cfg_.km_robin_mode;
            config.use_ratio_test_ = cfg_.km_use_ratio_test;
            config.tuple_scale_ = cfg_.km_tuple_scale;

            kiss_matcher::KISSMatcher matcher(config);
            const auto solution = matcher.estimate(src_vec, tgt_vec);
            last_kiss_valid_ = solution.valid;
            last_kiss_inliers_ = static_cast<int>(matcher.getNumFinalInliers());
            if (solution.valid) {
                T_global.block<3, 3>(0, 0) = solution.rotation.cast<float>();
                T_global.topRightCorner(3, 1) = solution.translation.cast<float>();
                pcl::transformPointCloud(*source, *source, T_global);
            }
            if (log_) {
                char buf[64];
                snprintf(buf, sizeof(buf), "KISS-Matcher valid: %d", (int)solution.valid);
                log_(true, buf);
            }
        }

        // ---- local refinement: small_gicp
        std::vector<Eigen::Vector3d> source_points, target_points;
        source_points.reserve(source->size());
        target_points.reserve(target->size());
        for (const auto& pt : source->points) source_points.emplace_back(pt.x, pt.y, pt.z);
        for (const auto& pt : target->points) target_points.emplace_back(pt.x, pt.y, pt.z);

        small_gicp::RegistrationSetting setting;
        setting.type = small_gicp::RegistrationSetting::GICP;
        setting.num_threads = cfg_.gicp_num_threads;
        setting.downsampling_resolution = cfg_.gicp_downsampling_resolution;
        setting.max_correspondence_distance = cfg_.gicp_max_correspondence_distance;

        small_gicp::RegistrationResult result =
            small_gicp::align(target_points, source_points, Eigen::Isometry3d::Identity(), setting);
        Eigen::Matrix4f T_local = result.T_target_source.matrix().cast<float>();
        pcl::transformPointCloud(*source, *source, T_local);

        // source was moved by T_global first, then by T_local
        out.correction = T_local * T_global;

        float score = computeFitnessScore(source, target, cfg_.fitness_max_distance);
        out.overlap = overlapRatio(source, target, (float)cfg_.gicp_max_correspondence_distance);
        out.fitness = result.num_inliers != 0 ? score / static_cast<float>(result.num_inliers) : 1e8;
        // As before, the KISS-Matcher state of the last call where it ran.
        out.kiss_valid = last_kiss_valid_;
        out.kiss_inliers = last_kiss_inliers_;

        out.accepted = !(out.fitness == -1 || out.fitness > cfg_.fitness_threshold || out.overlap < cfg_.min_overlap
                         || (cfg_.require_kiss_valid && cfg_.use_kiss_matcher && !out.kiss_valid)
                         || (cfg_.use_kiss_matcher && out.kiss_inliers < cfg_.min_kiss_inliers));
        if (!out.accepted)
            out.reason = "kiss_gicp_checks";
        return out;
    }

private:
    KissGicpConfig cfg_;
    LogFn log_;
    bool last_kiss_valid_ = true;
    int last_kiss_inliers_ = 0;
};

// ---------------------------------------------------------------------------------------------------------------
// Commerge's register_submaps (sparolab/Commerge main 9a9e354, cpp/src/merge.cpp, reproduced here: the pinned
// Commerge++ branch has no C++): KISS-Matcher at `voxel`, then GICP from its solution; nullopt when KISS-Matcher
// finds no valid solution or fewer than 5 inliers. a = target, b = source, T_a_b = target <- source.
struct SubmapRegistration
{
    Eigen::Matrix4d T_a_b = Eigen::Matrix4d::Identity();
    int inliers = 0;
    double fitness = 0;  // GICP error per inlier (nan when GICP did not converge)
};

std::optional<SubmapRegistration> registerSubmaps(const std::vector<Eigen::Vector3f>& a,
                                                  const std::vector<Eigen::Vector3f>& b, double voxel,
                                                  double max_corr)
{
    kiss_matcher::KISSMatcher matcher(kiss_matcher::KISSMatcherConfig(static_cast<float>(voxel)));
    kiss_matcher::RegistrationSolution sol = matcher.estimate(b, a);
    const int inliers = static_cast<int>(matcher.getNumFinalInliers());
    if (!sol.valid || inliers < 5)
        return std::nullopt;
    Eigen::Isometry3d T0 = Eigen::Isometry3d::Identity();
    T0.linear() = sol.rotation;
    T0.translation() = sol.translation;

    std::vector<Eigen::Vector3d> s3, t3;
    for (const auto& p : b) s3.push_back(p.cast<double>());
    for (const auto& p : a) t3.push_back(p.cast<double>());
    small_gicp::RegistrationSetting setting;
    setting.type = small_gicp::RegistrationSetting::GICP;
    setting.downsampling_resolution = voxel;
    setting.max_correspondence_distance = max_corr;
    setting.num_threads = 4;
    small_gicp::RegistrationResult res = small_gicp::align(t3, s3, T0, setting);
    SubmapRegistration reg;
    reg.T_a_b = (res.converged ? res.T_target_source : T0).matrix();
    reg.inliers = inliers;
    reg.fitness = res.converged ? res.error / std::max<size_t>(res.num_inliers, 1) : std::nan("");
    return reg;
}

// registerSubmaps + two-way small_gicp + the acceptance checks of the exploration framework's official_commerge_server.cpp
// (registration worker, ~618-640).
class CommergeRegistration : public CloudRegistration
{
public:
    explicit CommergeRegistration(const CommergeRegistrationConfig& cfg) : cfg_(cfg) {}

    RegistrationType type() const override { return RegistrationType::Commerge; }

    RegistrationResult align(pcl::PointCloud<PointType>::Ptr source, pcl::PointCloud<PointType>::Ptr target) override
    {
        RegistrationResult out;
        out.kiss_valid = false;
        const auto reject = [&out](const char* reason) {
            out.accepted = false;
            out.reason = reason;
            return out;
        };
        const auto toPoints = [](const pcl::PointCloud<PointType>& c) {
            std::vector<Eigen::Vector3f> m;
            m.reserve(c.size());
            for (const auto& p : c.points)
                if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
                    m.emplace_back(p.x, p.y, p.z);
            return m;
        };
        const auto a = toPoints(*target), b = toPoints(*source);
        if ((int)a.size() < cfg_.min_points || (int)b.size() < cfg_.min_points)
            return reject("insufficient_assembled_points");

        const auto upstream = registerSubmaps(a, b, cfg_.voxel, cfg_.max_correspondence);
        if (!upstream)
            return reject("official_kiss_rejected_no_transform");
        out.kiss_valid = true;
        out.kiss_inliers = upstream->inliers;
        if (upstream->inliers < cfg_.min_kiss_inliers)
            return reject("kiss_coarse_rejected");
        if (!upstream->T_a_b.allFinite() || !std::isfinite(upstream->fitness))
            return reject("upstream_gicp_not_converged");

        // Keep the upstream registration as the initial guess, then the two-way acceptance checks; its coarse-only
        // fallback is never accepted as a loop.
        std::vector<Eigen::Vector3d> av, bv;
        av.reserve(a.size());
        bv.reserve(b.size());
        for (const auto& p : a) av.push_back(p.cast<double>());
        for (const auto& p : b) bv.push_back(p.cast<double>());
        small_gicp::RegistrationSetting settings;
        settings.type = small_gicp::RegistrationSetting::GICP;
        settings.num_threads = cfg_.gicp_num_threads;
        settings.downsampling_resolution = cfg_.voxel;
        settings.max_correspondence_distance = cfg_.max_correspondence;
        const Eigen::Isometry3d initial(upstream->T_a_b);
        const auto forward = small_gicp::align(av, bv, initial, settings);
        const auto reverse = small_gicp::align(bv, av, initial.inverse(), settings);
        out.forward_gicp_inliers = (int)forward.num_inliers;
        out.reverse_gicp_inliers = (int)reverse.num_inliers;
        const double fitness = forward.num_inliers ? forward.error / forward.num_inliers
                                                   : std::numeric_limits<double>::infinity();
        out.reverse_fitness = reverse.num_inliers ? reverse.error / reverse.num_inliers
                                                  : std::numeric_limits<double>::infinity();
        const Eigen::Isometry3d closure = forward.T_target_source * reverse.T_target_source;
        out.inverse_translation_error_m = closure.translation().norm();
        out.inverse_rotation_error_rad = Eigen::AngleAxisd(closure.rotation()).angle();
        const bool consistent = forward.converged && reverse.converged
                                && forward.num_inliers >= (size_t)cfg_.min_gicp_inliers
                                && reverse.num_inliers >= (size_t)cfg_.min_gicp_inliers
                                && out.inverse_translation_error_m <= cfg_.max_inverse_translation_m
                                && out.inverse_rotation_error_rad <= cfg_.max_inverse_rotation_rad;
        const bool fitness_ok = std::isfinite(fitness) && std::isfinite(out.reverse_fitness)
                                && fitness <= cfg_.max_error_per_inlier
                                && out.reverse_fitness <= cfg_.max_error_per_inlier;

        out.correction = forward.T_target_source.matrix().cast<float>();
        // The loop noise of the frame-transform graph: GICP error per inlier (> 0 so the loop is used).
        out.fitness = std::isfinite(fitness) ? std::max((float)fitness, 1e-6f) : -1.0f;
        out.accepted = consistent && fitness_ok;
        if (!out.accepted)
            out.reason = "gicp_consistency_rejected";
        return out;
    }

private:
    CommergeRegistrationConfig cfg_;
};

}  // namespace

std::unique_ptr<CloudRegistration> makeKissGicpRegistration(const KissGicpConfig& cfg, LogFn log)
{
    return std::make_unique<KissGicpRegistration>(cfg, std::move(log));
}

std::unique_ptr<CloudRegistration> makeCommergeRegistration(const CommergeRegistrationConfig& cfg)
{
    return std::make_unique<CommergeRegistration>(cfg);
}

}  // namespace skid_slam
