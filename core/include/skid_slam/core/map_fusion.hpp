// SKiD-SLAM inter-robot map fusion core (ROS-independent).
//
// Pipeline per incoming keyframe:
//   1. Descriptor retrieval against keyframes of other robots (retrieval.hpp: SOLiD database, or InLiER tokens).
//   2. Registration (registration.hpp: KISS-Matcher -> small_gicp, or Commerge's with its two-way checks).
//   3. Pairwise consistency maximization (PCM) to reject outlier loops.
//   4. Pose-graph optimization of the inter-robot frame transforms (GTSAM).
//
// Originally based on DiSCo-SLAM (Yewei Huang), modified by Hogyun Kim.
#pragma once

#include <functional>
#include <memory>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <solid/config.hpp>
#include <solid/descriptor.hpp>

#include "skid_slam/core/descriptor.hpp"
#include "skid_slam/core/registration.hpp"
#include "skid_slam/core/retrieval.hpp"

namespace skid_slam {

// 6-DoF pose; `intensity` carries context-dependent metadata (keyframe index, fitness, ...).
struct Pose6D
{
    float x = 0, y = 0, z = 0;
    float intensity = 0;
    float roll = 0, pitch = 0, yaw = 0;
};

// One keyframe shared between robots: descriptor (SOLiD or InLiER) + registration cloud + odometry pose.
struct Keyframe
{
    std::string robotname;
    double time = 0;
    Pose6D pose;  // intensity holds the keyframe index of the owner robot
    pcl::PointCloud<PointType>::Ptr cloud;
    KeyframeDescriptor descriptor;  // kf.descriptor.rsolid / .asolid as before; .type says which payload is set
};

// Relative pose between two keyframes of one robot, derived from inter-robot loops.
// A loop between two robots that map fusion holds as right (PCM's present set).
struct HeldLoop
{
    int own = 0;      // keyframe index of this robot
    int other = 0;    // keyframe index of the other robot
    Pose6D relative;  // the other robot's keyframe in the frame of this robot's keyframe
};

struct LoopConstraint
{
    std::string robot;
    int index_from = 0;
    int index_to = 0;
    Pose6D relative;
    float noise = 0;
};

struct MapFusionConfig
{
    std::string robot_id = "jackal0";
    std::string robot_initial = "jackal0";  // robot whose frame anchors the global map
    std::string pcm_matrix_dir = "/tmp";  // PCM graph file, one per instance: consistency_matrix_<robot>_<pid>_<n>.clq.mtx
    int loop_frame_threshold = 10;
    bool use_latest_transform = false;  // frame-transform graph: only the latest estimate per robot pair
                                        // (false: every estimate so far, equally weighted)
    // robot_graph_noise: "constant" | "marginal" (default "constant"; "constant" = the behaviour before).
    //   constant: every Between of the frame-transform graph has variance 1 on all six components (1 rad weighs as
    //             1 m), and every estimate so far is a Between (use_latest_transform false), so a pair re-fitted 20
    //             times weighs 20 times.
    //   marginal: one Between per robot pair and per source (this robot's own fit; each teammate's shared estimate),
    //             the latest, with its covariance: for an own fit the marginal covariance of the expression-graph
    //             fit (fallback when it cannot be computed: the mean loop variance / n loops); for a received
    //             estimate the covariance its publisher sent (none sent, e.g. a Commerge++ join: variance 1 as in
    //             constant). The robot's own published odom -> map transform is not added back as a measurement,
    //             and the estimate shared with the teammates is the own fit (with covariance), not the graph output.
    std::string robot_graph_noise = "constant";

    // descriptor: "solid" | "inlier" (default "solid"; "solid" = the behaviour before).
    //   inlier: makeKeyframe encodes InLiER tokens + keypoints (the exploration framework's adapter), retrieval by BEAM score.
    //   Needs skid_core built with SKID_WITH_INLIER.
    std::string descriptor = "solid";
    solid::Config solid;  // descriptor + database (knn, min_similarity)
    double inlier_voxel_size = 0.5;            // scan voxel before InLiER encoding (the exploration framework's inlier/voxel_size)
    InlierRetrievalConfig inlier_retrieval;    // BEAM gates + score threshold (defaults = the exploration framework's server)

    // registration: "kiss_gicp" | "commerge" (default "kiss_gicp"; "kiss_gicp" = the behaviour before).
    //   commerge: Commerge's register_submaps + two-way small_gicp + the exploration framework's acceptance checks (commerge below);
    //   the kiss_gicp fields (reg_voxel_size ... min_kiss_inliers) are then not used.
    std::string registration = "kiss_gicp";
    CommergeRegistrationConfig commerge;

    // matching: "asymmetric" | "symmetric" (default "asymmetric"; "asymmetric" = the behaviour before).
    //   asymmetric: a robot matches only pairs with a lower-numbered robot and sends its keyframes only to
    //               higher-numbered peers; robot 0 never matches.
    //   symmetric:  every robot matches its keyframes against every peer's and sends to every peer.
    std::string matching = "asymmetric";

    // retrieval
    int num_candidates = 1;
    float loop_threshold = 0.5;  // max (1 - cosine similarity) of R-SOLiD
    bool use_position_search = false;
    float position_search_radius_this = 5.0;
    float position_search_radius_other = 10.0;

    // registration
    float reg_voxel_size = 0.75;
    int reg_submap_keyframes = 1;  // keyframes (centered, same robot) merged into each registration cloud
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
    float min_overlap = 0.0;          // >0: also require this fraction of source points within
                                      // gicp_max_correspondence_distance of the target after alignment
    bool require_kiss_valid = false;  // reject the loop when KISS-Matcher finds no valid solution
    int min_kiss_inliers = 0;         // reject the loop when KISS-Matcher keeps fewer final inliers

    // pcm
    bool use_pcm = true;  // false: every verified loop is used; nothing protects the back end from wrong ones
    int pcm_start_threshold = 2;
    float pcm_threshold = 5.0;
    // > 0: two loops are consistent only if, besides pcm_threshold, the rotation of their residual is below this
    // (degrees). pcm_threshold mixes rad and m in one norm, so 5.0 bounds the metres but hardly the rotation (1 rad
    // counts as 1 m). 0 = off, the residual norm alone.
    double pcm_max_rotation_deg = 0.0;
};

enum class MatchingPolicy
{
    Asymmetric,
    Symmetric,
};
// "asymmetric" | "symmetric"
MatchingPolicy parseMatchingPolicy(const std::string& name);

// Whether a robot should send its keyframes to `peer` under `policy` (for the ROS layer).
bool sendsKeyframesTo(MatchingPolicy policy, const std::string& robot, const std::string& peer);

// Robots are named <prefix><digit>; the digit is the robot index.
int robotNumber(const std::string& robot);
bool isValidRobotName(const std::string& robot);

class MapFusion
{
public:
    // The robot-frame graph after an optimization (for viewers; built only when Callbacks::frame_graph is set).
    // Robots by number (robotID2Number: the name's last digit); poses in robot 0's frame (its prior).
    struct FrameGraph
    {
        struct Edge
        {
            int a, b;      // factor: frame of b in the frame of a (a < b)
            Pose6D T_a_b;
            bool own;      // this robot's estimate (else received from another robot)
        };
        std::map<int, Pose6D> frames;
        std::vector<Edge> edges;
    };

    struct Callbacks
    {
        std::function<void(const Pose6D&)> map_transform;                         // odom -> global map of this robot
        std::function<void(const std::string&, const Pose6D&)> robot_transform;  // frame transform to another robot
        std::function<void(const LoopConstraint&)> local_loop;                   // constraint for this robot's back-end
        std::function<void(const LoopConstraint&)> global_loop;                  // constraint for another robot's back-end
        std::function<void(bool debug, const std::string&)> log;
        // optional (default unset): all loops with `robot` that are held now, after every update of that robot's transform
        std::function<void(const std::string& robot, const std::vector<HeldLoop>&)> held_loops;
        std::function<void(const FrameGraph&)> frame_graph;                      // optional (default unset: not built)
    };

    MapFusion(const MapFusionConfig& config, Callbacks callbacks);
    ~MapFusion();

    const MapFusionConfig& config() const;
    MatchingPolicy matchingPolicy() const;
    // Whether this robot sends its keyframes to `peer` (asymmetric: only higher-numbered peers).
    bool sendsKeyframesTo(const std::string& peer) const;

    // Builds a keyframe of this robot: descriptor of `scan` (SOLiD or InLiER, per config), `features` as the
    // registration cloud.
    Keyframe makeKeyframe(const pcl::PointCloud<PointType>& scan, pcl::PointCloud<PointType>::Ptr features,
                          const Pose6D& pose, double time) const;

    // Adds a keyframe (own or received) and runs retrieval, registration, PCM and optimization.
    void processKeyframe(const Keyframe& keyframe);

    // An inter-robot loop found outside MapFusion's retrieval/registration (e.g. a Commerge++ registration): this
    // robot's keyframe `own_index` (pose in this robot's frame) seen from robot `other`'s keyframe `other_index`
    // (pose in other's frame) at T_otherkf_ownkf. It enters the loop queue of `other` as a verified loop does, and
    // the same PCM -> frame transform (expression graph) -> frame-transform graph runs (needs matching
    // "symmetric"). noise_variance: the loop's variance in the frame-transform estimate.
    struct InterRobotLoop
    {
        std::string other;
        int own_index = 0, other_index = 0;
        Pose6D own_pose, other_pose, T_otherkf_ownkf;
        float noise_variance = 1.0f;  // PCM, and the frame-transform fit when the sigmas below are 0
        // frame-transform fit: separate standard deviations of the loop's rotation (rad) and translation (m)
        // (default 0 = noise_variance on all six components, the behaviour before)
        double rot_sigma_rad = 0.0, trans_sigma_m = 0.0;
    };
    struct LoopVerdict
    {
        int index = -1;             // the loop's number among the loops with `other`
        bool pcm_ran = false;       // false: fewer loops than pcm_start_threshold so far
        std::vector<int> accepted;  // PCM's consistent set (every loop when use_pcm is false), loop numbers
        bool updated = false;       // the frame transform to `other` was estimated again
    };
    LoopVerdict addInterRobotLoop(const InterRobotLoop& loop);

    // Intra-robot loop closing moved keyframes of `robot` (this robot or a teammate; fusion name): keyframe index ->
    // new pose in that robot's frame. Every inter-robot loop with one of them is recomputed and the frame transform of
    // each robot involved is estimated again (PCM + fit; that pair's earlier estimates are replaced). Returns the
    // robots re-estimated. Keyframes not in any loop are ignored.
    std::vector<std::string> updateKeyframePoses(const std::string& robot, const std::map<int, Pose6D>& poses);

    // Adds this robot's own estimate of its frame in robot `other`'s frame (T_other_this), made outside MapFusion's
    // retrieval/registration (e.g. a Commerge++ join, already verified by its clique): it enters the frame-transform
    // graph as the estimates of verified loops do (no PCM), the odom -> map transform is updated and the estimate is
    // reported through robot_transform for the other robots. Needs matching "symmetric" when `other` has a higher
    // number than this robot (the asymmetric graph orients every estimate from the higher-numbered robot).
    void addPairwiseEstimate(const std::string& other, const Pose6D& T_other_this);

    // Adds a frame transform estimated by another robot (`robot_publish` -> `robot_child`).
    void addRobotTransform(const std::string& robot_publish, const std::string& robot_child, const Pose6D& transform);
    // The same with the estimate's covariance (Pose3 tangent, rotation first; robot_graph_noise marginal uses it).
    using Covariance6 = Eigen::Matrix<double, 6, 6>;
    void addRobotTransform(const std::string& robot_publish, const std::string& robot_child, const Pose6D& transform,
                           const Covariance6& covariance);
    // robot_graph_noise marginal: the covariance of the estimate last reported through robot_transform for robot
    // `other` (false when none: constant, or an estimate without one, e.g. addPairwiseEstimate).
    bool reportedCovariance(const std::string& other, Covariance6& covariance) const;

    // Re-emits the current odom -> global map transform (if known) through `map_transform`.
    void publishMapTransform();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace skid_slam
