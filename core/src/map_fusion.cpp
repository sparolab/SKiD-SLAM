#include "skid_slam/core/map_fusion.hpp"

#include <solid/extractor.hpp>
#include "fast_max-clique_finder/src/findClique.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/ExpressionFactorGraph.h>
#include <gtsam/nonlinear/Marginals.h>
#include <Eigen/Eigenvalues>
#include <gtsam/slam/expressions.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <unistd.h>

#include <algorithm>
#include <set>
#include <atomic>
#include <cstdio>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <stdexcept>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace skid_slam {

namespace {

inline gtsam::Pose3_ transformTo(const gtsam::Pose3_& x, const gtsam::Pose3_& p) {
    return gtsam::Pose3_(x, &gtsam::Pose3::transformPoseTo, p);
}

inline gtsam::Pose3 toPose3(const Pose6D& p) {
    return gtsam::Pose3(gtsam::Rot3::RzRyRx(p.roll, p.pitch, p.yaw), gtsam::Point3(p.x, p.y, p.z));
}

inline Pose6D toPose6D(const gtsam::Pose3& T) {
    Pose6D p;
    p.x = T.translation().x(); p.y = T.translation().y(); p.z = T.translation().z();
    p.roll = T.rotation().roll(); p.pitch = T.rotation().pitch(); p.yaw = T.rotation().yaw();
    p.intensity = 0;
    return p;
}

inline int robotID2Number(const std::string& robot) {
    return robotNumber(robot);
}

}  // namespace

int robotNumber(const std::string& robot)
{
    return robot.back() - '0';
}

bool isValidRobotName(const std::string& robot)
{
    return !robot.empty() && std::isdigit(static_cast<unsigned char>(robot.back()));
}

MatchingPolicy parseMatchingPolicy(const std::string& name)
{
    if (name == "asymmetric")
        return MatchingPolicy::Asymmetric;
    if (name == "symmetric")
        return MatchingPolicy::Symmetric;
    throw std::invalid_argument("matching must be asymmetric or symmetric, not '" + name + "'");
}

bool sendsKeyframesTo(MatchingPolicy policy, const std::string& robot, const std::string& peer)
{
    if (robot == peer)
        return false;
    return policy == MatchingPolicy::Symmetric || robotNumber(robot) < robotNumber(peer);
}

struct MapFusion::Impl
{
    MapFusionConfig cfg;
    MapFusion::Callbacks callbacks;

    // parameters (copied from cfg)
    std::string _robot_id;
    std::string _robot_initial;
    int _loop_frame_thres;
    solid::Config _solid_cfg;
    int _num_match_candidates;
    bool _use_position_search;
    float _position_search_radius_this;
    float _position_search_radius_other;
    bool _use_pcm;
    int _pcm_start_threshold;
    float _pcm_thres;
    double _pcm_max_rotation_rad;  // 0 = off
    std::string _pcm_matrix_dir;
    std::string _pcm_matrix_file;

    // state
    std::string _robot_this;  // robot of the loop currently processed
    int _robot_id_th;
    int _robot_this_th = 0;
    int _num_bin = 0;

    pcl::KdTreeFLANN<PointType>::Ptr _kdtree_pose_to_search{new pcl::KdTreeFLANN<PointType>()};
    pcl::PointCloud<PointType>::Ptr _cloud_pose_to_search_this{new pcl::PointCloud<PointType>()};
    pcl::PointCloud<PointType>::Ptr _cloud_pose_to_search_other{new pcl::PointCloud<PointType>()};

    std::pair<int, int> _initial_loop{-1, 0};
    int _id_bin_last = 0;
    std::set<std::pair<int, int>> _constraints_sent;   // keyframe pairs

    LoopConstraint _loop_info;

    DescriptorType _descriptor_type;
    MatchingPolicy _matching;
    std::unique_ptr<solid::Extractor> _solid_extractor;     // descriptor solid
    std::unique_ptr<RetrievalDatabase> _database;           // SOLiD or InLiER
    std::unique_ptr<CloudRegistration> _registration;       // KISS-Matcher/small_gicp or Commerge

    std::vector<int> _robot_received_list;
    std::vector<std::pair<int, float>> _idx_nearest_list;  // (keyframe id, yaw guess)
    std::unordered_map<int, Keyframe> _bin_with_id;
    RegistrationResult _last_registration;  // of the last registerClouds call
    // robot -> (keyframe index of that robot -> id in _bin_with_id)
    std::unordered_map<std::string, std::map<int, int>> _bin_by_robot;

    // first: source pose; second: source pose in target; third: fitness score
    std::unordered_map<int, std::vector<std::tuple<gtsam::Pose3, gtsam::Pose3, float>>> _pose_queue;
    // addInterRobotLoop with separate sigmas: robot -> loop number -> variances (rotation x3, translation x3)
    std::unordered_map<int, std::map<int, gtsam::Vector6>> _loop_variances;
    // first: target, second: source, third: relative transform
    std::unordered_map<int, std::vector<std::tuple<int, int, gtsam::Pose3>>> _loop_queue;
    // first: robot id, second: accepted loop ids in _loop_queue
    std::unordered_map<int, std::vector<int>> _loop_accept_queue;

    std::unordered_map<std::string, std::vector<Pose6D>> _global_odom_trans;
    std::unordered_map<int, std::vector<Pose6D>> _global_map_trans;
    std::unordered_map<int, Pose6D> _global_map_trans_optimized;
    // robot_graph_noise marginal: covariance of the latest own fit to a robot (erased when a later own estimate has
    // none), of the latest received estimate per key of _global_odom_trans, and of the estimate last reported per robot
    std::unordered_map<int, gtsam::Matrix6> _global_map_cov;
    std::unordered_map<std::string, gtsam::Matrix6> _global_odom_cov;
    std::unordered_map<int, gtsam::Matrix6> _reported_cov;
    bool _marginal_noise = false;

    Pose6D _trans_to_publish;

    ~Impl() { std::remove(_pcm_matrix_file.c_str()); }

    Impl(const MapFusionConfig& config, MapFusion::Callbacks cbs)
        : cfg(config), callbacks(std::move(cbs))
    {
        _robot_id = cfg.robot_id;
        _robot_initial = cfg.robot_initial;
        _loop_frame_thres = cfg.loop_frame_threshold;
        _solid_cfg = cfg.solid;
        _solid_cfg.min_similarity = 1.0 - cfg.loop_threshold;
        _num_match_candidates = cfg.num_candidates;
        _use_position_search = cfg.use_position_search;
        _position_search_radius_this = cfg.position_search_radius_this;
        _position_search_radius_other = cfg.position_search_radius_other;
        _use_pcm = cfg.use_pcm;
        _pcm_start_threshold = cfg.pcm_start_threshold;
        _pcm_thres = cfg.pcm_threshold;
        _pcm_max_rotation_rad = cfg.pcm_max_rotation_deg * M_PI / 180.0;
        _pcm_matrix_dir = cfg.pcm_matrix_dir;
        // one file per MapFusion instance (process id + instance number): two instances with the same robot id,
        // in one process or in several sharing pcm_matrix_dir, must not overwrite each other's graph. Removed in
        // the destructor. (Before: consistency_matrix_<robot>.clq.mtx, shared by all of them.)
        static std::atomic<unsigned> instances{0};
        _pcm_matrix_file = _pcm_matrix_dir + "/consistency_matrix_" + cfg.robot_id + "_" + std::to_string(::getpid())
            + "_" + std::to_string(instances++) + ".clq.mtx";

        _robot_id_th = robotID2Number(_robot_id);
        if (cfg.robot_graph_noise == "marginal")
            _marginal_noise = true;
        else if (cfg.robot_graph_noise != "constant")
            throw std::invalid_argument("robot_graph_noise: \"" + cfg.robot_graph_noise + "\" (constant | marginal)");
        _descriptor_type = parseDescriptorType(cfg.descriptor);
        _matching = parseMatchingPolicy(cfg.matching);
        if (_descriptor_type == DescriptorType::SOLiD) {
            _solid_extractor = std::make_unique<solid::Extractor>(_solid_cfg);
            _database = makeSolidDatabase(_solid_cfg);
        } else {
            _database = makeInlierDatabase(cfg.inlier_retrieval);
        }
        if (parseRegistrationType(cfg.registration) == RegistrationType::KissGicp) {
            KissGicpConfig kg;
            kg.reg_voxel_size = cfg.reg_voxel_size;
            kg.use_kiss_matcher = cfg.use_kiss_matcher;
            kg.km_normal_radius_gain = cfg.km_normal_radius_gain;
            kg.km_fpfh_radius_gain = cfg.km_fpfh_radius_gain;
            kg.km_linearity_threshold = cfg.km_linearity_threshold;
            kg.km_robin_noise_bound_gain = cfg.km_robin_noise_bound_gain;
            kg.km_solver_noise_bound_gain = cfg.km_solver_noise_bound_gain;
            kg.km_robin_mode = cfg.km_robin_mode;
            kg.km_use_ratio_test = cfg.km_use_ratio_test;
            kg.km_tuple_scale = cfg.km_tuple_scale;
            kg.km_use_quatro = cfg.km_use_quatro;
            kg.gicp_num_threads = cfg.gicp_num_threads;
            kg.gicp_downsampling_resolution = cfg.gicp_downsampling_resolution;
            kg.gicp_max_correspondence_distance = cfg.gicp_max_correspondence_distance;
            kg.fitness_threshold = cfg.fitness_threshold;
            kg.fitness_max_distance = cfg.fitness_max_distance;
            kg.min_overlap = cfg.min_overlap;
            kg.require_kiss_valid = cfg.require_kiss_valid;
            kg.min_kiss_inliers = cfg.min_kiss_inliers;
            _registration = makeKissGicpRegistration(kg, [this](bool debug, const std::string& s) {
                logf(debug, "[%s] %s", _robot_id.c_str(), s.c_str());
            });
        } else {
            _registration = makeCommergeRegistration(cfg.commerge);
        }
    }

    bool symmetric() const { return _matching == MatchingPolicy::Symmetric; }

    void logf(bool debug, const char* fmt, ...)
    {
        if (!callbacks.log)
            return;
        char buf[512];
        va_list args;
        va_start(args, fmt);
        vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        callbacks.log(debug, buf);
    }

    void addRobotTransform(const std::string& robot_publish, const std::string& robot_child, Pose6D pose,
                           const gtsam::Matrix6* covariance = nullptr)
    {
        pose.intensity = robotID2Number(robot_child);  // intensity serves as the robot index
        _global_odom_trans[robot_child + robot_publish].push_back(pose);
        if (covariance)
            _global_odom_cov[robot_child + robot_publish] = *covariance;
        else
            _global_odom_cov.erase(robot_child + robot_publish);

        gtsamFactorGraph();
        sendMapOutputMessage();
    }

    void addPairwiseEstimate(const std::string& other, Pose6D pose)
    {
        const int id = robotID2Number(other);
        if (id == _robot_id_th)
            throw std::invalid_argument("addPairwiseEstimate: " + other + " is this robot");
        if (!symmetric() && id > _robot_id_th)
            throw std::invalid_argument("addPairwiseEstimate: an estimate to a higher-numbered robot needs matching symmetric");
        if (std::find(_robot_received_list.begin(), _robot_received_list.end(), id) == _robot_received_list.end())
            _robot_received_list.push_back(id);
        pose.intensity = 0;
        _global_map_trans[id].push_back(pose);
        _global_map_trans_optimized[id] = pose;
        _global_map_cov.erase(id);  // no covariance for this estimate
        _robot_this = other;
        _robot_this_th = id;
        logf(false, "[%s] pairwise estimate to %s: x %.2f y %.2f z %.2f yaw %.2f deg", _robot_id.c_str(), other.c_str(),
             pose.x, pose.y, pose.z, pose.yaw * 180.0 / M_PI);
        gtsamFactorGraph();
        sendMapOutputMessage();
        _reported_cov.erase(id);
        if (callbacks.robot_transform)
            callbacks.robot_transform(other, pose);
    }

    // A keyframe known only by its pose (no cloud, no descriptor): kept for PCM and the loop bookkeeping, not
    // inserted into the retrieval database or the position search.
    int poseOnlyBin(const std::string& robot, int index, const Pose6D& pose)
    {
        auto& by_index = _bin_by_robot[robot];
        const auto it = by_index.find(index);
        if (it != by_index.end())
            return it->second;
        const int id = _num_bin++;
        Keyframe kf;
        kf.robotname = robot;
        kf.pose = pose;
        kf.pose.intensity = (float)index;
        _bin_with_id.emplace(id, kf);
        by_index[index] = id;
        return id;
    }

    MapFusion::LoopVerdict addInterRobotLoop(const MapFusion::InterRobotLoop& loop)
    {
        const int other = robotID2Number(loop.other);
        if (other == _robot_id_th)
            throw std::invalid_argument("addInterRobotLoop: " + loop.other + " is this robot");
        if (!symmetric())
            throw std::invalid_argument("addInterRobotLoop needs matching symmetric");
        if (std::find(_robot_received_list.begin(), _robot_received_list.end(), other) == _robot_received_list.end())
            _robot_received_list.push_back(other);
        const int id_own = poseOnlyBin(_robot_id, loop.own_index, loop.own_pose);
        const int id_other = poseOnlyBin(loop.other, loop.other_index, loop.other_pose);

        // as getInitialGuess stores a verified loop: the own keyframe's pose in other's frame (pose_to)
        const gtsam::Pose3 pose_from = toPose3(loop.own_pose);
        const gtsam::Pose3 pose_target = toPose3(loop.other_pose);
        const gtsam::Pose3 pose_to = pose_target * toPose3(loop.T_otherkf_ownkf);
        _pose_queue[other].emplace_back(pose_from, pose_to, loop.noise_variance);
        if (loop.rot_sigma_rad > 0 && loop.trans_sigma_m > 0) {
            gtsam::Vector6 var;
            const double r2 = loop.rot_sigma_rad * loop.rot_sigma_rad, t2 = loop.trans_sigma_m * loop.trans_sigma_m;
            var << r2, r2, r2, t2, t2, t2;  // Pose3 tangent: rotation first
            _loop_variances[other][(int)_pose_queue[other].size() - 1] = var;
        }
        _loop_queue[other].emplace_back(id_own, id_other, pose_to.between(pose_target));

        MapFusion::LoopVerdict v;
        v.index = (int)_loop_queue[other].size() - 1;
        _robot_this = loop.other;
        _robot_this_th = other;
        logf(false, "[%s] loop %s <-> %s added (keyframes %d / %d, variance %.4f)", _robot_id.c_str(),
             _robot_id.c_str(), loop.other.c_str(), loop.own_index, loop.other_index, loop.noise_variance);
        const auto before = _global_map_trans[other].size();
        v.pcm_ran = !_use_pcm || (int)_pose_queue[other].size() >= _pcm_start_threshold;
        updateRobot();
        v.updated = _global_map_trans[other].size() != before;
        if (_global_map_trans[other].empty())
            _global_map_trans.erase(other);
        const auto acc = _loop_accept_queue.find(other);
        if (acc != _loop_accept_queue.end())
            v.accepted = acc->second;
        return v;
    }

    // Intra-robot loop closing moved keyframes of `robot`: their bins get the new poses, every stored loop that uses
    // one of them gets its PCM pose and frame-transform measurement again, and the frame transform of each robot with
    // such a loop is estimated again (PCM and fit from scratch; the earlier estimates of that pair, made with the old
    // poses, are dropped). Returns the robots re-estimated.
    std::vector<std::string> updateKeyframePoses(const std::string& robot, const std::map<int, Pose6D>& poses)
    {
        std::vector<std::string> out;
        const auto br = _bin_by_robot.find(robot);
        if (br == _bin_by_robot.end())
            return out;
        std::set<int> moved;
        for (const auto& [index, pose] : poses) {
            const auto b = br->second.find(index);
            if (b == br->second.end())
                continue;
            Keyframe& kf = _bin_with_id.at(b->second);
            const float intensity = kf.pose.intensity;
            kf.pose = pose;
            kf.pose.intensity = intensity;
            moved.insert(b->second);
        }
        if (moved.empty())
            return out;
        for (auto& [other, loops] : _loop_queue) {
            auto& pq = _pose_queue[other];
            bool touched = false;
            for (size_t k = 0; k < loops.size() && k < pq.size(); ++k) {
                const auto [id_from, id_target] = ownAndOther(loops[k]);
                const gtsam::Pose3& rel = std::get<2>(loops[k]);
                if (!moved.count(id_from) && !moved.count(id_target))
                    continue;
                const gtsam::Pose3 pose_from = toPose3(_bin_with_id.at(id_from).pose);
                const gtsam::Pose3 pose_target = toPose3(_bin_with_id.at(id_target).pose);
                std::get<0>(pq[k]) = pose_from;
                std::get<1>(pq[k]) = pose_target * rel.inverse();  // rel = pose_to.between(pose_target)
                touched = true;
            }
            if (!touched)
                continue;
            std::string name;
            for (const auto& [n, bins] : _bin_by_robot)
                if (robotID2Number(n) == other)
                    name = n;
            if (name.empty())
                continue;
            _robot_this = name;
            _robot_this_th = other;
            _loop_accept_queue.erase(other);  // PCM again, and refit even when the clique is unchanged
            const auto before = _global_map_trans.find(other);
            std::vector<Pose6D> kept;
            if (before != _global_map_trans.end())
                kept.swap(before->second);
            updateRobot();
            if (_global_map_trans[other].empty()) {  // not estimated (e.g. too few loops): keep what was there
                if (kept.empty())
                    _global_map_trans.erase(other);
                else
                    _global_map_trans[other] = kept;
            }
            logf(false, "[%s] keyframes of %s moved (%zu): loops with %s re-estimated", _robot_id.c_str(),
                 robot.c_str(), moved.size(), name.c_str());
            out.push_back(name);
        }
        return out;
    }

    void run(const Keyframe& kf)
    {
        addKeyframe(kf);
        searchDescriptor(kf);

        if (_idx_nearest_list.empty() && _use_position_search)
            searchPosition(kf);

        // Every robot that got a new verified loop from this keyframe's candidates is updated (not only the
        // robot of the last candidate: a rejected candidate after a verified one must not drop that loop's update).
        for (const auto& robot : getInitialGuesses(kf)) {
            _robot_this = robot;
            _robot_this_th = robotID2Number(robot);
            updateRobot();
        }
    }

    void updateRobot()
    {
        if (_use_pcm) {
            if (!incrementalPCM())
                return;
        } else {
            // accept every geometrically verified loop
            size_t n = std::min(_loop_queue[_robot_this_th].size(), _pose_queue[_robot_this_th].size());
            if (n < 2)
                return;
            std::vector<int> all_idx(n);
            for (size_t k = 0; k < n; ++k) all_idx[k] = (int)k;
            _loop_accept_queue[_robot_this_th] = all_idx;
        }

        gtsamExpressionGraph();
        sendOdomOutputMessage();
        if (callbacks.held_loops)
            callbacks.held_loops(_robot_this, heldLoops());
    }

    std::vector<HeldLoop> heldLoops() const
    {
        std::vector<HeldLoop> out;
        const auto& loops = _loop_queue.at(_robot_this_th);
        for (int k : _loop_accept_queue.at(_robot_this_th)) {
            const auto& [id0, id1, rel] = loops[k];   // rel: the other robot's keyframe seen from this robot's, in both orders of the ids
            const Keyframe &a = _bin_with_id.at(id0), &b = _bin_with_id.at(id1);
            const bool own_first = a.robotname == _robot_id;
            HeldLoop l;
            l.own = (int)(own_first ? a : b).pose.intensity;
            l.other = (int)(own_first ? b : a).pose.intensity;
            l.relative.x = rel.translation().x(); l.relative.y = rel.translation().y(); l.relative.z = rel.translation().z();
            l.relative.roll = rel.rotation().roll(); l.relative.pitch = rel.rotation().pitch(); l.relative.yaw = rel.rotation().yaw();
            out.push_back(l);
        }
        return out;
    }

    // Stores the keyframe and inserts its descriptor into the retrieval database.
    void addKeyframe(const Keyframe& kf)
    {
        _num_bin++;
        int id = _num_bin - 1;
        _bin_with_id.emplace(id, kf);
        _bin_by_robot[kf.robotname][(int)kf.pose.intensity] = id;

        PointType tmp_pose;
        tmp_pose.x = kf.pose.x; tmp_pose.y = kf.pose.y; tmp_pose.z = kf.pose.z;
        tmp_pose.intensity = id;
        if (kf.robotname == _robot_id)
            _cloud_pose_to_search_this->push_back(tmp_pose);
        else
            _cloud_pose_to_search_other->push_back(tmp_pose);

        _database->add(id, kf.descriptor);
    }

    // Whether a keyframe of robot_candidate may be a loop candidate of a keyframe of robot_query on this robot.
    bool isCandidatePair(const std::string& robot_query, const std::string& robot_candidate) const
    {
        // the candidate & query belong to the same robot
        if (robot_query == robot_candidate)
            return false;
        // the pair has nothing to do with this robot
        if (robot_query != _robot_id && robot_candidate != _robot_id)
            return false;
        // asymmetric: only pairs with a lower-numbered robot
        if (!symmetric() && robotID2Number(robot_query) >= _robot_id_th
            && robotID2Number(robot_candidate) >= _robot_id_th)
            return false;
        return true;
    }

    void searchDescriptor(const Keyframe& kf)
    {
        _idx_nearest_list.clear();

        // candidates are sorted by similarity and already gated by the database's threshold
        // (SOLiD: none until the database holds more than knn keyframes)
        const auto eligible = [this, &kf](int id) { return isCandidatePair(kf.robotname, _bin_with_id.at(id).robotname); };
        for (const auto& candidate : _database->query(kf.descriptor, eligible)) {
            int idx_candidate = candidate.id;
            if (!isCandidatePair(kf.robotname, _bin_with_id.at(idx_candidate).robotname))
                continue;

            if (_descriptor_type == DescriptorType::SOLiD)
                logf(true, "[%s] SOLiD distance: %f", _robot_id.c_str(), 1.0 - candidate.score);
            else
                logf(true, "[%s] InLiER BEAM score: %f", _robot_id.c_str(), candidate.score);

            _idx_nearest_list.emplace_back(idx_candidate, candidate.yaw_rad);
            if ((int)_idx_nearest_list.size() >= _num_match_candidates)
                break;
        }
    }

    // Fallback: search loop candidates by position once the frame transform is known.
    void searchPosition(const Keyframe& kf)
    {
        std::vector<int> idx_list;
        std::vector<float> dist_list;
        PointType pt_query;

        if (kf.robotname != _robot_id) {
            int id_this = robotID2Number(kf.robotname);
            if (_global_map_trans_optimized.find(id_this) == _global_map_trans_optimized.end())
                return;
            gtsam::Pose3 T_query = toPose3(_global_map_trans_optimized[id_this]).inverse() * toPose3(kf.pose);
            pt_query.x = T_query.translation().x();
            pt_query.y = T_query.translation().y();
            pt_query.z = T_query.translation().z();

            if (_cloud_pose_to_search_this->empty())
                return;
            _kdtree_pose_to_search->setInputCloud(_cloud_pose_to_search_this);
            _kdtree_pose_to_search->radiusSearch(pt_query, _position_search_radius_this, idx_list, dist_list, 0);
            if (!idx_list.empty()) {
                int tmp_id = _cloud_pose_to_search_this->points[idx_list[0]].intensity;
                _idx_nearest_list.emplace_back(tmp_id, 0);
            }
            return;
        }

        pcl::PointCloud<PointType>::Ptr cloud_other(new pcl::PointCloud<PointType>());
        for (const auto& pt : _cloud_pose_to_search_other->points) {
            int id_that = robotID2Number(_bin_with_id[pt.intensity].robotname);
            if (_global_map_trans_optimized.find(id_that) == _global_map_trans_optimized.end())
                continue;
            gtsam::Point3 p = toPose3(_global_map_trans_optimized[id_that]).inverse() * gtsam::Point3(pt.x, pt.y, pt.z);
            PointType tmp = pt;
            tmp.x = p.x(); tmp.y = p.y(); tmp.z = p.z();
            cloud_other->push_back(tmp);
        }
        if (cloud_other->empty())
            return;

        pt_query.x = kf.pose.x;
        pt_query.y = kf.pose.y;
        pt_query.z = kf.pose.z;
        _kdtree_pose_to_search->setInputCloud(cloud_other);
        _kdtree_pose_to_search->radiusSearch(pt_query, _position_search_radius_other, idx_list, dist_list, 0);
        for (int idx : idx_list) {
            int tmp_id = cloud_other->points[idx].intensity;
            if (tmp_id == _num_bin)
                continue;
            _idx_nearest_list.emplace_back(tmp_id, 0);
            break;
        }
    }

    // Robots (names) with a newly verified loop among this keyframe's candidates.
    std::vector<std::string> getInitialGuesses(const Keyframe& kf)
    {
        std::vector<std::string> updated;
        for (const auto& it : _idx_nearest_list)
            if (getInitialGuess(kf, it.first, it.second)
                && std::find(updated.begin(), updated.end(), _robot_this) == updated.end())
                updated.push_back(_robot_this);
        return updated;
    }

    bool getInitialGuess(Keyframe bin, int idx_nearest, float solid_yaw)
    {
        int id0 = idx_nearest, id1 = _num_bin - 1;

        Keyframe bin_nearest;
        Pose6D source_pose_initial, target_pose;

        int robot_id_this = robotID2Number(bin.robotname);

        // record all robot ids received from other robots
        if (std::find(_robot_received_list.begin(), _robot_received_list.end(), robot_id_this) == _robot_received_list.end()
            && robot_id_this != _robot_id_th)
            _robot_received_list.push_back(robot_id_this);

        // swap so that the source always belongs to this robot (asymmetric: the robot with the larger id; a
        // keyframe of a higher-numbered robot never gets here)
        if (robot_id_this < _robot_id_th || (symmetric() && robot_id_this != _robot_id_th)) {
            bin_nearest = bin;
            bin = _bin_with_id.at(idx_nearest);
            id0 = _num_bin - 1;
            id1 = idx_nearest;
            solid_yaw = -solid_yaw;
        } else {
            bin_nearest = _bin_with_id.at(idx_nearest);
        }

        _robot_this = bin_nearest.robotname;
        _robot_this_th = robotID2Number(_robot_this);

        target_pose = bin_nearest.pose;

        if (_global_map_trans_optimized.find(_robot_this_th) != _global_map_trans_optimized.end()) {
            // initial guess from the current inter-robot frame transform
            const Pose6D& trans_to_that = _global_map_trans_optimized[_robot_this_th];
            Eigen::Affine3f t_source2target = pcl::getTransformation(trans_to_that.x, trans_to_that.y, trans_to_that.z,
                                                                     trans_to_that.roll, trans_to_that.pitch, trans_to_that.yaw);
            Eigen::Affine3f t_source = pcl::getTransformation(bin.pose.x, bin.pose.y, bin.pose.z,
                                                              bin.pose.roll, bin.pose.pitch, bin.pose.yaw);
            pcl::getTranslationAndEulerAngles(t_source2target * t_source,
                                              source_pose_initial.x, source_pose_initial.y, source_pose_initial.z,
                                              source_pose_initial.roll, source_pose_initial.pitch, source_pose_initial.yaw);
        } else if (std::abs(solid_yaw) < 0.3) {
            source_pose_initial = target_pose;
        } else {
            // initial guess from the SOLiD yaw (rotation about a fixed frame)
            Eigen::Affine3f solid_initial = pcl::getTransformation(0, 0, 0, 0, 0, solid_yaw);
            Eigen::Affine3f t_target = pcl::getTransformation(target_pose.x, target_pose.y, target_pose.z,
                                                              target_pose.roll, target_pose.pitch, target_pose.yaw);
            pcl::getTranslationAndEulerAngles(solid_initial * t_target,
                                              source_pose_initial.x, source_pose_initial.y, source_pose_initial.z,
                                              source_pose_initial.roll, source_pose_initial.pitch, source_pose_initial.yaw);
            source_pose_initial.x = target_pose.x;
            source_pose_initial.y = target_pose.y;
            source_pose_initial.z = target_pose.z;
        }

        Pose6D pose_source_lidar = registerClouds(transformPointCloud(submapAround(bin), &source_pose_initial),
                                                         transformPointCloud(submapAround(bin_nearest), &target_pose),
                                                         source_pose_initial);

        const RegistrationResult& reg = _last_registration;
        if (!reg.accepted) {
            logf(false, "[%s] loop %s <-> %s rejected by registration (fitness %.6f, overlap %.2f, kiss %d, inliers %d)",
                      _robot_id.c_str(), bin.robotname.c_str(), bin_nearest.robotname.c_str(), pose_source_lidar.intensity,
                      reg.overlap, (int)reg.kiss_valid, reg.kiss_inliers);
            if (_registration->type() == RegistrationType::Commerge)
                logf(false, "[%s]   commerge: %s (gicp inliers %d / %d, error per inlier %.3f / %.3f, inverse %.3f m %.4f rad)",
                     _robot_id.c_str(), reg.reason.c_str(), reg.forward_gicp_inliers, reg.reverse_gicp_inliers,
                     pose_source_lidar.intensity, reg.reverse_fitness, reg.inverse_translation_error_m,
                     reg.inverse_rotation_error_rad);
            return false;
        }
        logf(false, "[%s] loop %s <-> %s verified (fitness %.6f, overlap %.2f, kiss %d, inliers %d)",
                 _robot_id.c_str(), bin.robotname.c_str(), bin_nearest.robotname.c_str(), pose_source_lidar.intensity,
                 reg.overlap, (int)reg.kiss_valid, reg.kiss_inliers);

        gtsam::Pose3 pose_from   = toPose3(bin.pose);
        gtsam::Pose3 pose_to     = toPose3(pose_source_lidar);
        gtsam::Pose3 pose_target = toPose3(target_pose);

        _pose_queue[_robot_this_th].emplace_back(pose_from, pose_to, pose_source_lidar.intensity);
        _loop_queue[_robot_this_th].emplace_back(id0, id1, pose_to.between(pose_target));

        return true;
    }

    // Registration cloud of a keyframe in its body frame: the keyframe's own cloud, or with
    // reg_submap_keyframes > 1 the clouds of the keyframes centered on it (same robot, by keyframe index).
    pcl::PointCloud<PointType>::Ptr submapAround(const Keyframe& center)
    {
        const int half = cfg.reg_submap_keyframes / 2;
        if (half < 1)
            return center.cloud;
        const auto& index = _bin_by_robot[center.robotname];
        const int k = (int)center.pose.intensity;
        const Eigen::Affine3f center_inv = toAffine(center.pose).inverse();
        pcl::PointCloud<PointType>::Ptr submap(new pcl::PointCloud<PointType>());
        for (auto it = index.lower_bound(k - half); it != index.end() && it->first <= k + half; ++it) {
            const Keyframe& nb = _bin_with_id.at(it->second);
            pcl::PointCloud<PointType> moved;
            pcl::transformPointCloud(*nb.cloud, moved, center_inv * toAffine(nb.pose));
            *submap += moved;
        }
        return submap;
    }

    static Eigen::Affine3f toAffine(const Pose6D& p)
    {
        return pcl::getTransformation(p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
    }

    pcl::PointCloud<PointType>::Ptr transformPointCloud(pcl::PointCloud<PointType>::Ptr cloudIn, Pose6D* transformIn)
    {
        pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());
        Eigen::Affine3f transCur = pcl::getTransformation(transformIn->x, transformIn->y, transformIn->z,
                                                          transformIn->roll, transformIn->pitch, transformIn->yaw);
        pcl::transformPointCloud(*cloudIn, *cloudOut, transCur);
        return cloudOut;
    }

    // Registration of source onto target (both already in the target odom frame) by the configured backend.
    // Returns the corrected source pose; intensity holds the fitness score. _last_registration keeps the details.
    Pose6D registerClouds(pcl::PointCloud<PointType>::Ptr source,
                                 pcl::PointCloud<PointType>::Ptr target,
                                 const Pose6D& pose_source)
    {
        _last_registration = _registration->align(source, target);

        Eigen::Affine3f correction(_last_registration.correction);
        Eigen::Affine3f t_wrong = pcl::getTransformation(pose_source.x, pose_source.y, pose_source.z,
                                                         pose_source.roll, pose_source.pitch, pose_source.yaw);
        Eigen::Affine3f t_correct = correction * t_wrong;

        Pose6D pose_out;
        pcl::getTranslationAndEulerAngles(t_correct, pose_out.x, pose_out.y, pose_out.z,
                                          pose_out.roll, pose_out.pitch, pose_out.yaw);
        pose_out.intensity = _last_registration.fitness;
        return pose_out;
    }

    bool incrementalPCM()
    {
        if ((int)_pose_queue[_robot_this_th].size() < _pcm_start_threshold)
            return false;

        Eigen::MatrixXi consistency_matrix = computePCMMatrix(_loop_queue[_robot_this_th]);
        const std::string& consistency_matrix_file = _pcm_matrix_file;
        // The clique finder reads the graph back from this file. If it cannot be written (e.g. a file left by
        // another user), a stale graph would be read and its vertex ids would index past the loop queues.
        if (!writePCMGraph(consistency_matrix, consistency_matrix_file)) {
            logf(false, "[%s] PCM: cannot write %s; loops with %s not evaluated",
                 _robot_id.c_str(), consistency_matrix_file.c_str(), _robot_this.c_str());
            return false;
        }

        // maximum clique of the consistency graph = largest set of mutually consistent loops
        FMC::CGraphIO gio;
        gio.readGraph(consistency_matrix_file);
        std::vector<int> max_clique_data;
        FMC::maxCliqueHeu(gio, max_clique_data);
        std::sort(max_clique_data.begin(), max_clique_data.end());
        const int n_loops = (int)std::min(_loop_queue[_robot_this_th].size(), _pose_queue[_robot_this_th].size());
        if (!max_clique_data.empty() && (max_clique_data.front() < 0 || max_clique_data.back() >= n_loops)) {
            logf(false, "[%s] PCM: clique vertex %d outside the %d loops with %s (graph file %s); ignored",
                 _robot_id.c_str(), max_clique_data.back(), n_loops, _robot_this.c_str(), consistency_matrix_file.c_str());
            return false;
        }

        logf(false, "[%s] PCM: %zu / %zu loops with %s are consistent",
                 _robot_id.c_str(), max_clique_data.size(), _loop_queue[_robot_this_th].size(), _robot_this.c_str());

        auto accepted = _loop_accept_queue.find(_robot_this_th);
        if (accepted == _loop_accept_queue.end()) {
            _loop_accept_queue.emplace(_robot_this_th, max_clique_data);
            return true;
        }
        if (max_clique_data == accepted->second)
            return false;

        accepted->second = max_clique_data;
        return true;
    }

    // A loop of _loop_queue holds the other robot's keyframe in the frame of this robot's keyframe. addInterRobotLoop
    // stores this robot's keyframe as id_0, getInitialGuess as id_1. Returns {this robot's keyframe, the other's}.
    std::pair<int, int> ownAndOther(const std::tuple<int, int, gtsam::Pose3>& loop) const
    {
        const auto& [id_0, id_1, pose] = loop;
        return _bin_with_id.at(id_0).robotname == _robot_id ? std::make_pair(id_0, id_1) : std::make_pair(id_1, id_0);
    }

    Eigen::MatrixXi computePCMMatrix(const std::vector<std::tuple<int, int, gtsam::Pose3>>& loop_queue_this)
    {
        Eigen::MatrixXi PCMMat;
        PCMMat.setZero(loop_queue_this.size(), loop_queue_this.size());
        int id_0, id_1;
        gtsam::Pose3 z_aj_bk, z_ai_bl;

        for (unsigned int i = 0; i < loop_queue_this.size(); i++) {
            std::tie(id_0, id_1) = ownAndOther(loop_queue_this[i]);
            z_aj_bk = std::get<2>(loop_queue_this[i]);
            gtsam::Pose3 t_aj = toPose3(_bin_with_id.at(id_0).pose);
            gtsam::Pose3 t_bk = toPose3(_bin_with_id.at(id_1).pose);

            for (unsigned int j = i + 1; j < loop_queue_this.size(); j++) {
                std::tie(id_0, id_1) = ownAndOther(loop_queue_this[j]);
                z_ai_bl = std::get<2>(loop_queue_this[j]);
                gtsam::Pose3 t_ai = toPose3(_bin_with_id.at(id_0).pose);
                gtsam::Pose3 t_bl = toPose3(_bin_with_id.at(id_1).pose);
                double rotation = 0;
                float resi = residualPCM(z_aj_bk, z_ai_bl, t_ai.between(t_aj), t_bk.between(t_bl), 1, rotation);
                PCMMat(i, j) = resi < _pcm_thres && (_pcm_max_rotation_rad <= 0 || rotation < _pcm_max_rotation_rad);
            }
        }
        return PCMMat;
    }

    float residualPCM(const gtsam::Pose3& inter_jk, const gtsam::Pose3& inter_il,
                      const gtsam::Pose3& inner_ij, const gtsam::Pose3& inner_kl, float intensity, double& rotation)
    {
        gtsam::Pose3 res_pose = inner_ij * inter_jk * inner_kl * inter_il.inverse();
        gtsam::Vector6 res_vec = gtsam::Pose3::Logmap(res_pose);
        rotation = res_vec.head<3>().norm();  // angle, rad

        Eigen::Matrix<double, 6, 1> v;
        v.setConstant(intensity);
        Eigen::Matrix<double, 6, 6> m_cov = v.asDiagonal();

        return sqrt(res_vec.transpose() * m_cov * res_vec);
    }

    // Writes the consistency graph in MatrixMarket format (read by the max-clique solver).
    bool writePCMGraph(const Eigen::MatrixXi& pcm_matrix, const std::string& file_name)
    {
        int nb_consistent_measurements = 0;
        std::stringstream ss;
        for (int i = 0; i < pcm_matrix.rows(); i++) {
            for (int j = i; j < pcm_matrix.cols(); j++) {
                if (pcm_matrix(i, j) == 1) {
                    ss << i + 1 << " " << j + 1 << std::endl;
                    nb_consistent_measurements++;
                }
            }
        }

        std::ofstream output_file(file_name, std::ios::trunc);
        output_file << "%%MatrixMarket matrix coordinate pattern symmetric" << std::endl;
        output_file << pcm_matrix.rows() << " " << pcm_matrix.cols() << " " << nb_consistent_measurements << std::endl;
        output_file << ss.str();
        output_file.close();
        return !output_file.fail();
    }

    // Estimates the frame transform to _robot_this from all accepted loops.
    void gtsamExpressionGraph()
    {
        const auto& accepted = _loop_accept_queue[_robot_this_th];
        if (accepted.size() < 2)
            return;

        const auto& poses = _pose_queue[_robot_this_th];
        gtsam::Pose3 initial_pose_0 = std::get<0>(poses[accepted.back()]);
        gtsam::Pose3 initial_pose_1 = std::get<1>(poses[accepted.back()]);

        gtsam::Values initial;
        gtsam::ExpressionFactorGraph graph;
        gtsam::Pose3_ trans(0);
        initial.insert(0, initial_pose_1 * initial_pose_0.inverse());

        gtsam::Pose3 p, measurement;
        float noiseScore;
        gtsam::Vector6 variance_sum = gtsam::Vector6::Zero();  // marginal: fallback covariance
        int n_used = 0;
        for (int i : accepted) {
            std::tie(measurement, p, noiseScore) = poses[i];
            if (noiseScore == 0)  // 0 indicates an inter-robot outlier
                continue;
            gtsam::Pose3_ predicted = transformTo(trans, p);
            const auto lv = _loop_variances.find(_robot_this_th);
            const auto v = lv == _loop_variances.end() ? nullptr : &lv->second;
            const auto vi = v ? v->find(i) : std::map<int, gtsam::Vector6>::const_iterator();
            auto measurementNoise = (v && vi != v->end())
                ? gtsam::noiseModel::Diagonal::Variances(vi->second)
                : gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Constant(noiseScore));
            graph.addExpressionFactor(predicted, measurement, measurementNoise);
            variance_sum += (v && vi != v->end()) ? vi->second : gtsam::Vector6::Constant(noiseScore);
            ++n_used;
        }
        gtsam::Values result = gtsam::LevenbergMarquardtOptimizer(graph, initial).optimize();
        gtsam::Pose3 est = result.at<gtsam::Pose3>(0);
        if (_marginal_noise && n_used > 0) {
            // covariance of the fitted frame transform: its marginal, else the mean loop variance / n loops
            gtsam::Matrix6 cov;
            bool marginal = false;
            try {
                cov = gtsam::Marginals(graph, result).marginalCovariance(0);
                marginal = cov.allFinite() && Eigen::SelfAdjointEigenSolver<gtsam::Matrix6>(cov).eigenvalues().minCoeff() > 0;
            } catch (const std::exception&) {
            }
            if (!marginal)
                cov = gtsam::Matrix6((variance_sum / double(n_used) / double(n_used)).asDiagonal());
            _global_map_cov[_robot_this_th] = cov;
            logf(false, "[%s] frame transform to %s: %s covariance, sigma rot %.3f %.3f %.3f deg trans %.3f %.3f %.3f m",
                 _robot_id.c_str(), _robot_this.c_str(), marginal ? "marginal" : "fallback (loop variance / n)",
                 std::sqrt(cov(0, 0)) * 180.0 / M_PI, std::sqrt(cov(1, 1)) * 180.0 / M_PI,
                 std::sqrt(cov(2, 2)) * 180.0 / M_PI, std::sqrt(cov(3, 3)), std::sqrt(cov(4, 4)), std::sqrt(cov(5, 5)));
        }

        Pose6D map_trans_this;
        map_trans_this.x = est.translation().x();
        map_trans_this.y = est.translation().y();
        map_trans_this.z = est.translation().z();
        map_trans_this.roll  = est.rotation().roll();
        map_trans_this.pitch = est.rotation().pitch();
        map_trans_this.yaw   = est.rotation().yaw();

        _global_map_trans[_robot_this_th].push_back(map_trans_this);
        _global_map_trans_optimized[_robot_this_th] = map_trans_this;
        logf(false, "[%s] frame transform to %s from %zu loops: x %.2f y %.2f z %.2f yaw %.2f deg",
             _robot_id.c_str(), _robot_this.c_str(), accepted.size(), map_trans_this.x, map_trans_this.y,
             map_trans_this.z, map_trans_this.yaw * 180.0 / M_PI);

        if (!_global_odom_trans.empty())
            gtsamFactorGraph();

        if (_trans_to_publish.intensity == 0) {
            if (_global_map_trans.find(0) == _global_map_trans.end())
                return;
            _global_map_trans_optimized[0].intensity = 1;
            _trans_to_publish = _global_map_trans_optimized[0];
        }

        if (_global_map_trans.size() == 1 && _global_odom_trans.empty())
            _trans_to_publish = _global_map_trans_optimized[0];
    }

    // Jointly optimizes the frame transforms between all robots (robot 0 is the anchor).
    void gtsamFactorGraph()
    {
        if (_global_map_trans.empty() && _global_odom_trans.empty())
            return;

        gtsam::NonlinearFactorGraph graph;
        gtsam::Values initialEstimate;

        std::vector<int> id_received = _robot_received_list;
        std::vector<std::tuple<int, int, gtsam::Pose3>> trans_list;

        if (!_global_map_trans.empty())
            id_received.push_back(_robot_id_th);

        auto priorNoise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Constant(1e-8));
        auto betweenNoise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Constant(1));
        graph.add(gtsam::PriorFactor<gtsam::Pose3>(0, gtsam::Pose3(), priorNoise));
        initialEstimate.insert(0, gtsam::Pose3());

        bool ill_posed = true;
        std::vector<MapFusion::FrameGraph::Edge> frame_edges;  // only with callbacks.frame_graph
        bool own_constraints = true;
        std::set<int> constrained{0};  // frames that some factor touches
        std::vector<std::pair<int, int>> factors;  // the robots of each pair with a factor
        // measurements: frame of id_b in the frame of id_a. Asymmetric matching always has id_a < id_b; symmetric
        // matching inverts them when id_a > id_b so that each factor is id_0 = min -> id_1 = max.
        auto addConstraints = [&](int id_a, int id_b, const std::vector<Pose6D>& measurements,
                                  const gtsam::Matrix6* covariance) {
            int id_0 = std::min(id_a, id_b);
            int id_1 = std::max(id_a, id_b);
            const bool invert = symmetric() && id_a > id_b;
            auto oriented = [invert](const Pose6D& m) { return invert ? toPose3(m).inverse() : toPose3(m); };
            if (_marginal_noise) {
                // the latest estimate of this source, with its covariance (none: the constant model)
                gtsam::SharedNoiseModel noise = betweenNoise;
                if (covariance) {
                    gtsam::Matrix6 c = *covariance;
                    if (invert) {  // (T exp(xi))^-1 = T^-1 exp(-Ad_T xi)
                        const gtsam::Matrix6 A = toPose3(measurements.back()).AdjointMap();
                        c = A * c * A.transpose();
                    }
                    noise = gtsam::noiseModel::Gaussian::Covariance(0.5 * (c + c.transpose()));
                }
                graph.add(gtsam::BetweenFactor<gtsam::Pose3>(id_0, id_1, oriented(measurements.back()), noise));
            } else if (cfg.use_latest_transform)
                graph.add(gtsam::BetweenFactor<gtsam::Pose3>(id_0, id_1, oriented(measurements.back()), betweenNoise));
            else
                for (const auto& m : measurements)
                    graph.add(gtsam::BetweenFactor<gtsam::Pose3>(id_0, id_1, oriented(m), betweenNoise));

            gtsam::Pose3 measurement_latest = oriented(measurements.back());
            constrained.insert(id_0);
            constrained.insert(id_1);
            factors.emplace_back(id_0, id_1);
            if (callbacks.frame_graph)
                frame_edges.push_back({id_0, id_1, toPose6D(measurement_latest), own_constraints});
            if (id_0 == 0) {
                if (!initialEstimate.exists(id_1))
                    initialEstimate.insert(id_1, measurement_latest);
                ill_posed = false;
            } else {
                trans_list.emplace_back(id_0, id_1, measurement_latest);
            }
            return std::make_pair(id_0, id_1);
        };

        // own estimates: this robot's frame in robot ite.first's frame
        for (const auto& ite : _global_map_trans) {
            const auto c = _global_map_cov.find(ite.first);
            addConstraints(ite.first, _robot_id_th, ite.second, c == _global_map_cov.end() ? nullptr : &c->second);
        }

        own_constraints = false;
        // received: the publisher's frame (key's last digit) in the child's frame (intensity)
        for (const auto& ite : _global_odom_trans) {
            const auto c = _global_odom_cov.find(ite.first);
            const gtsam::Matrix6* cov = c == _global_odom_cov.end() ? nullptr : &c->second;
            auto ids = symmetric()
                ? addConstraints((int)ite.second[0].intensity, robotID2Number(ite.first), ite.second, cov)
                : addConstraints(robotID2Number(ite.first), ite.second[0].intensity, ite.second, cov);
            for (int id : {ids.first, ids.second})
                if (std::find(id_received.begin(), id_received.end(), id) == id_received.end())
                    id_received.push_back(id);
        }

        if (std::find(id_received.begin(), id_received.end(), _robot_id_th) == id_received.end())
            return;
        if (ill_posed)
            return;
        // A robot known only from a loop that PCM has not accepted yet has no factor; a value without a factor
        // makes the optimizer throw, so it is left out until it has one (a graph that ran before is unchanged).
        id_received.erase(std::remove_if(id_received.begin(), id_received.end(),
                                         [&](int id) { return !constrained.count(id); }),
                          id_received.end());

        // propagate initial guesses along the chain of known transforms
        bool terminate_signal = false;
        while (!terminate_signal && !id_received.empty()) {
            terminate_signal = true;
            for (auto id = id_received.begin(); id != id_received.end();) {
                int id_this = *id;
                if (initialEstimate.exists(id_this)) {
                    id = id_received.erase(id);
                    continue;
                }
                ++id;

                auto it = std::find_if(trans_list.begin(), trans_list.end(), [id_this](const auto& e) {
                    return std::get<0>(e) == id_this || std::get<1>(e) == id_this;
                });
                if (it == trans_list.end())
                    continue;

                int id_t = std::get<0>(*it) + std::get<1>(*it) - id_this;
                if (!initialEstimate.exists(id_t))
                    continue;
                gtsam::Pose3 pose_t = initialEstimate.at<gtsam::Pose3>(id_t);
                if (id_this == std::get<1>(*it))
                    initialEstimate.insert(id_this, pose_t * std::get<2>(*it));
                else
                    initialEstimate.insert(id_this, pose_t * std::get<2>(*it).inverse());
                terminate_signal = false;
            }
        }
        for (int id : id_received)
            if (!initialEstimate.exists(id))
                initialEstimate.insert(id, gtsam::Pose3());

        gtsam::Values result = gtsam::LevenbergMarquardtOptimizer(graph, initialEstimate).optimize();
        gtsam::Pose3 est = result.at<gtsam::Pose3>(_robot_id_th);
        if (callbacks.frame_graph) {
            MapFusion::FrameGraph g;
            for (const auto& kv : result)
                g.frames[(int)kv.key] = toPose6D(result.at<gtsam::Pose3>(kv.key));
            g.edges = std::move(frame_edges);
            callbacks.frame_graph(g);
        }

        // Four robots or more: this robot's group may have no factor to robot 0's (two pairs that joined separately).
        // Its place in robot 0's frame is then the optimizer's start, not an estimate: not published, not kept.
        std::set<int> tied{0};
        for (size_t before = 0; before != tied.size();) {
            before = tied.size();
            for (const auto& [a, b] : factors)
                if (tied.count(a) || tied.count(b)) {
                    tied.insert(a);
                    tied.insert(b);
                }
        }
        if (!tied.count(_robot_id_th))
            return;

        _trans_to_publish.x = est.translation().x();
        _trans_to_publish.y = est.translation().y();
        _trans_to_publish.z = est.translation().z();
        _trans_to_publish.roll  = est.rotation().roll();
        _trans_to_publish.pitch = est.rotation().pitch();
        _trans_to_publish.yaw   = est.rotation().yaw();
        if (_trans_to_publish.x != 0 || _trans_to_publish.y != 0 || _trans_to_publish.z != 0)
            _trans_to_publish.intensity = 1;
        logf(false, "[%s] published odom->map: x %.2f y %.2f z %.2f yaw %.2f deg", _robot_id.c_str(),
             _trans_to_publish.x, _trans_to_publish.y, _trans_to_publish.z, _trans_to_publish.yaw * 180.0 / M_PI);

        // (symmetric: not when this robot is robot_initial, which would be a constraint to itself)
        if (_trans_to_publish.intensity == 1
            && !(symmetric() && robotID2Number(_robot_initial) == _robot_id_th)) {
            int robot_id_initial = robotID2Number(_robot_initial);
            if (_global_map_trans_optimized.find(robot_id_initial) == _global_map_trans_optimized.end()) {
                _global_map_trans_optimized.emplace(robot_id_initial, _trans_to_publish);
            } else {
                // marginal: the graph's own output is not a measurement (it would count the graph's factors again)
                if (!_marginal_noise)
                    _global_map_trans[robot_id_initial].push_back(_trans_to_publish);
                _global_map_trans_optimized[robot_id_initial] = _trans_to_publish;
            }
        }
    }

    // Reports the odom -> global map transform of this robot.
    void sendMapOutputMessage()
    {
        if (_trans_to_publish.intensity == 0)
            return;
        if (callbacks.map_transform)
            callbacks.map_transform(_trans_to_publish);
    }

    // Reports the relative frame transform to the robot of the latest loop.
    void sendOdomOutputMessage()
    {
        sendMapOutputMessage();
        // Share the frame transform with the other robots only once it has been estimated (>= 2 accepted
        // loops). Before that the entry would be a default (identity) pose, which the receivers would add to
        // their frame-transform graph as "this robot's frame equals that robot's frame".
        auto est = _global_map_trans_optimized.find(_robot_this_th);
        if (_marginal_noise) {
            // the own fit with its covariance (an independent measurement for the receivers), not the graph output
            const auto fit = _global_map_trans.find(_robot_this_th);
            const auto cov = _global_map_cov.find(_robot_this_th);
            if (fit != _global_map_trans.end() && !fit->second.empty() && cov != _global_map_cov.end()) {
                _reported_cov[_robot_this_th] = cov->second;
                if (callbacks.robot_transform)
                    callbacks.robot_transform(_robot_this, fit->second.back());
                sendGlobalLoopMessage();
                return;
            }
            _reported_cov.erase(_robot_this_th);
        }
        if (callbacks.robot_transform && est != _global_map_trans_optimized.end())
            callbacks.robot_transform(_robot_this, est->second);
        sendGlobalLoopMessage();
    }

    // Converts pairs of inter-robot loops into intra-robot loop constraints for the SLAM back-end, which adds them as plain
    // factors: only loops that PCM holds now are used. A constraint stays in the back end when PCM drops its loop later.
    // With PCM off every verified loop counts as held, and nothing protects the back end.
    void sendGlobalLoopMessage()
    {
        const auto accepted = [this](int robot, int loop) {
            const auto it = _loop_accept_queue.find(robot);
            return it != _loop_accept_queue.end() && std::binary_search(it->second.begin(), it->second.end(), loop);
        };
        // The newest held loop (ascending indices) against a reference among the held ones.
        const auto it = _loop_accept_queue.find(_robot_this_th);
        if (it == _loop_accept_queue.end() || it->second.size() < 2)
            return;
        const int loop_this = it->second.back();
        if (_initial_loop.first == -1 || !accepted(_initial_loop.first, _initial_loop.second)) {
            _initial_loop = {_robot_this_th, it->second.front()};
            _id_bin_last = ownAndOther(_loop_queue[_robot_this_th][_initial_loop.second]).first;
        }

        const int id_bin_this = ownAndOther(_loop_queue[_robot_this_th][loop_this]).first;
        if (!isFarEnough(id_bin_this, _id_bin_last))
            return;

        sendLoopThis(_robot_this_th, _initial_loop.first, loop_this, _initial_loop.second);
        sendLoopThat(_robot_this_th, _initial_loop.first, loop_this, _initial_loop.second);

        _id_bin_last = id_bin_this;
    }

    bool isFarEnough(int id_0, int id_1)
    {
        return std::abs(_bin_with_id[id_0].pose.intensity - _bin_with_id[id_1].pose.intensity) > _loop_frame_thres;
    }

    void sendLoopThis(int robot_id_this, int robot_id_that, int id_loop_this, int id_loop_that)
    {
        const auto& loop_this = _loop_queue[robot_id_this][id_loop_this];
        const auto& loop_that = _loop_queue[robot_id_that][id_loop_that];
        int id_bin_this = ownAndOther(loop_this).first;
        int id_bin_last = ownAndOther(loop_that).first;

        const auto& pose_this = _pose_queue[robot_id_this][id_loop_this];
        const auto& pose_that = _pose_queue[robot_id_that][id_loop_that];

        gtsam::Pose3 pose_to_this, pose_to_that;
        if (robot_id_this == robot_id_that) {
            pose_to_this = std::get<1>(pose_this);
            pose_to_that = std::get<1>(pose_that);
        } else {
            if (_global_map_trans_optimized.find(robot_id_this) == _global_map_trans_optimized.end() ||
                _global_map_trans_optimized.find(robot_id_that) == _global_map_trans_optimized.end())
                return;
            pose_to_this = toPose3(_global_map_trans_optimized[robot_id_this]).inverse() * std::get<1>(pose_this);
            pose_to_that = toPose3(_global_map_trans_optimized[robot_id_that]).inverse() * std::get<1>(pose_that);
        }

        float intensity = (std::get<2>(pose_this) + std::get<2>(pose_that)) / 2.0;
        if (!isNewConstraint(id_bin_last, id_bin_this))
            return;
        updateLoopInfo(id_bin_last, id_bin_this, pose_to_that, pose_to_this, intensity);
        if (callbacks.local_loop) callbacks.local_loop(_loop_info);
    }

    void sendLoopThat(int robot_id_this, int robot_id_that, int id_loop_this, int id_loop_that)
    {
        if (robot_id_this != robot_id_that)
            return;
        const auto& loop_this = _loop_queue[robot_id_this][id_loop_this];
        const auto& loop_that = _loop_queue[robot_id_this][id_loop_that];
        int id_bin_this = ownAndOther(loop_this).second;
        int id_bin_last = ownAndOther(loop_that).second;

        const auto& pose_this = _pose_queue[robot_id_this][id_loop_this];
        const auto& pose_that = _pose_queue[robot_id_this][id_loop_that];
        gtsam::Pose3 pose_to_this = std::get<0>(pose_this) * std::get<2>(loop_this);
        gtsam::Pose3 pose_to_that = std::get<0>(pose_that) * std::get<2>(loop_that);

        float intensity = (std::get<2>(pose_this) + std::get<2>(pose_that)) / 2.0;
        if (!isNewConstraint(id_bin_last, id_bin_this))
            return;
        updateLoopInfo(id_bin_last, id_bin_this, pose_to_that, pose_to_this, intensity);
        if (callbacks.global_loop) callbacks.global_loop(_loop_info);
    }

    // Two different keyframes that no earlier constraint has tied together (several loops can share a keyframe).
    bool isNewConstraint(int id_0, int id_1)
    {
        return id_0 != id_1 && _constraints_sent.insert(std::minmax(id_0, id_1)).second;
    }

    void updateLoopInfo(int id_bin_last, int id_bin_this, const gtsam::Pose3& pose_to_last,
                        const gtsam::Pose3& pose_to_this, float intensity)
    {
        gtsam::Pose3 dpose = pose_to_last.between(pose_to_this);
        _loop_info.robot      = _bin_with_id[id_bin_last].robotname;
        _loop_info.index_from = _bin_with_id[id_bin_last].pose.intensity;
        _loop_info.index_to   = _bin_with_id[id_bin_this].pose.intensity;

        _loop_info.relative.x = dpose.translation().x();
        _loop_info.relative.y = dpose.translation().y();
        _loop_info.relative.z = dpose.translation().z();
        _loop_info.relative.roll  = dpose.rotation().roll();
        _loop_info.relative.pitch = dpose.rotation().pitch();
        _loop_info.relative.yaw   = dpose.rotation().yaw();
        _loop_info.noise = intensity;
    }
};

MapFusion::MapFusion(const MapFusionConfig& config, Callbacks callbacks)
    : impl_(std::make_unique<Impl>(config, std::move(callbacks)))
{
}

MapFusion::~MapFusion() = default;

const MapFusionConfig& MapFusion::config() const
{
    return impl_->cfg;
}

Keyframe MapFusion::makeKeyframe(const pcl::PointCloud<PointType>& scan, pcl::PointCloud<PointType>::Ptr features,
                                 const Pose6D& pose, double time) const
{
    std::vector<Eigen::Vector3f> points;
    points.reserve(scan.size());
    for (const auto& pt : scan.points)
        points.emplace_back(pt.x, pt.y, pt.z);

    Keyframe kf;
    kf.robotname = impl_->_robot_id;
    kf.time = time;
    kf.pose = pose;
    kf.cloud = features;
    if (impl_->_descriptor_type == DescriptorType::SOLiD) {
        kf.descriptor = impl_->_solid_extractor->extract(points);
    } else {
        kf.descriptor.type = DescriptorType::InLiER;
        kf.descriptor.inlier = encodeInlier(points, impl_->cfg.inlier_voxel_size);
    }
    return kf;
}

MatchingPolicy MapFusion::matchingPolicy() const
{
    return impl_->_matching;
}

bool MapFusion::sendsKeyframesTo(const std::string& peer) const
{
    return skid_slam::sendsKeyframesTo(impl_->_matching, impl_->_robot_id, peer);
}

void MapFusion::processKeyframe(const Keyframe& keyframe)
{
    impl_->run(keyframe);
}

MapFusion::LoopVerdict MapFusion::addInterRobotLoop(const InterRobotLoop& loop)
{
    return impl_->addInterRobotLoop(loop);
}

std::vector<std::string> MapFusion::updateKeyframePoses(const std::string& robot, const std::map<int, Pose6D>& poses)
{
    return impl_->updateKeyframePoses(robot, poses);
}

void MapFusion::addPairwiseEstimate(const std::string& other, const Pose6D& T_other_this)
{
    impl_->addPairwiseEstimate(other, T_other_this);
}

void MapFusion::addRobotTransform(const std::string& robot_publish, const std::string& robot_child,
                                  const Pose6D& transform)
{
    impl_->addRobotTransform(robot_publish, robot_child, transform);
}

void MapFusion::addRobotTransform(const std::string& robot_publish, const std::string& robot_child,
                                  const Pose6D& transform, const Covariance6& covariance)
{
    const gtsam::Matrix6 c = covariance;
    impl_->addRobotTransform(robot_publish, robot_child, transform, &c);
}

bool MapFusion::reportedCovariance(const std::string& other, Covariance6& covariance) const
{
    const auto it = impl_->_reported_cov.find(robotID2Number(other));
    if (it == impl_->_reported_cov.end())
        return false;
    covariance = it->second;
    return true;
}

void MapFusion::publishMapTransform()
{
    impl_->sendMapOutputMessage();
}

}  // namespace skid_slam
