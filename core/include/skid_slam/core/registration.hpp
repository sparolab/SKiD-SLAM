// Pairwise cloud registration behind MapFusion::registerClouds(source, target, guess).
//
// Both clouds come in the target's odometry frame, the source already moved by the initial guess. A backend
// returns the correction T (target <- moved source) and decides acceptance with its own checks.
//   kiss_gicp (default; the behaviour before): voxelize, KISS-Matcher -> small_gicp, SKiD-SLAM's checks
//              (fitness_threshold, min_overlap, require_kiss_valid, min_kiss_inliers).
//   commerge:  Commerge's register_submaps (KISS-Matcher + GICP; reproduced from Commerge main 9a9e354) + two-way
//              small_gicp and the acceptance checks of the exploration framework's official_commerge_server (KISS inliers, GICP
//              inliers both ways, inverse closure, error per inlier both ways).
#pragma once

#include <functional>
#include <memory>
#include <string>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace skid_slam {

using PointType = pcl::PointXYZI;

enum class RegistrationType
{
    KissGicp,
    Commerge,
};

// "kiss_gicp" | "commerge"
RegistrationType parseRegistrationType(const std::string& name);
std::string toString(RegistrationType type);

struct RegistrationResult
{
    bool accepted = false;
    Eigen::Matrix4f correction = Eigen::Matrix4f::Identity();  // target <- source (as given)
    float fitness = -1;       // loop noise for the frame-transform graph; -1 = failed
    float overlap = 1.0f;     // kiss_gicp with min_overlap > 0: fraction of source points near the target
    bool kiss_valid = true;
    int kiss_inliers = 0;
    std::string reason;       // why it was rejected (empty when accepted)

    // commerge diagnostics
    int forward_gicp_inliers = 0, reverse_gicp_inliers = 0;
    double reverse_fitness = -1;
    double inverse_translation_error_m = 0, inverse_rotation_error_rad = 0;
};

class CloudRegistration
{
public:
    virtual ~CloudRegistration() = default;
    virtual RegistrationType type() const = 0;
    // source and target may be modified (voxelized / moved).
    virtual RegistrationResult align(pcl::PointCloud<PointType>::Ptr source,
                                     pcl::PointCloud<PointType>::Ptr target) = 0;
};

struct KissGicpConfig
{
    float reg_voxel_size = 0.75;
    bool use_kiss_matcher = true;
    float km_normal_radius_gain = 3.5;
    float km_fpfh_radius_gain = 5.0;
    float km_linearity_threshold = 0.99;
    float km_robin_noise_bound_gain = 1.0;
    float km_solver_noise_bound_gain = 1.0;
    std::string km_robin_mode = "max_core";
    bool km_use_ratio_test = true;
    float km_tuple_scale = 0.95;
    bool km_use_quatro = false;
    int gicp_num_threads = 4;
    double gicp_downsampling_resolution = 0.25;
    double gicp_max_correspondence_distance = 1.0;
    float fitness_threshold = 1.2;
    float fitness_max_distance = 100.0;
    float min_overlap = 0.0;
    bool require_kiss_valid = false;
    int min_kiss_inliers = 0;
};

// the exploration framework's official_commerge_server defaults (config/pipeline.yaml).
struct CommergeRegistrationConfig
{
    double voxel = 0.4;                     // registration_voxel
    double max_correspondence = 2.0;        // maximum_correspondence_m
    int min_points = 200;                   // minimum_assembled_points
    int min_kiss_inliers = 10;              // minimum_kiss_inliers
    int min_gicp_inliers = 100;             // minimum_gicp_inliers
    double max_error_per_inlier = 1.5;      // maximum_error_per_inlier
    double max_inverse_translation_m = 0.5; // maximum_inverse_translation_error_m
    double max_inverse_rotation_rad = 0.1;  // maximum_inverse_rotation_error_rad
    int gicp_num_threads = 4;
};

using LogFn = std::function<void(bool debug, const std::string&)>;

std::unique_ptr<CloudRegistration> makeKissGicpRegistration(const KissGicpConfig& cfg, LogFn log = nullptr);
std::unique_ptr<CloudRegistration> makeCommergeRegistration(const CommergeRegistrationConfig& cfg);

}  // namespace skid_slam
