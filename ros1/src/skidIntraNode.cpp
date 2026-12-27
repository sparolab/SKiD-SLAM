// skid_intra: one robot's intra-robot loop closing (SKID_INTRA_LOOP), SOLiD-FAST-LIO's back end
// (thirdparty/SOLiD slam/common/ros1/src/solid_node.cpp) with the descriptor as a choice: core/intra's IntraDetector
// (~descriptor inlier | solid) gives the candidates, solid::backend::LoopCloser checks them (GICP from the candidate's
// yaw) and optimizes the keyframe pose graph (iSAM2). Planners keep the raw odometry; this node's output is SLAM output
// and the keyframe-pose corrections skid_merge sends to the teammates.
//
// In the robot's namespace /<robot>:
//   in   commergepp/descriptors_out (skid_msgs/CommergeDescriptor; ~descriptor_topic overrides): the keyframe adapter's keyframes
//        (keyframe pose, stamp, InLiER tokens as the adapter encodes them, ground mode included) are this node's
//        keyframes, so its candidates are those of the ZyEzh4 kfdump check (core/tools/intra);
//        registered_scan (sensor_msgs/PointCloud2, odometry frame): the scans for GICP, the keyframe's scan and the
//        accumulate_scans - 1 before it (the adapter's Livox keyframes are 10 scans); state_estimation: only for
//        ~odometry. The same for every odometry backend (FAST-LIO, KISS-IMU).
//        descriptor solid: the node's own keyframes (keyframe_dist / angle) from registered_scan + state_estimation, each
//        of the last solid_scans scans (Livox: 10, as the adapter's keyframes; one scan is too sparse)
//   out  skid_intra/corrections (nav_msgs/Path, latched): after every accepted loop, one pose per keyframe at its
//        stamp = the correction map <- odom there (loop-closed pose x odometry pose^-1); skid_merge applies it
//        skid_intra/path (nav_msgs/Path, latched): the loop-closed keyframe poses
//        skid_intra/odometry (nav_msgs/Odometry): every scan, correction x odometry
//   log  <log_dir>/intra_<robot>.jsonl: every candidate (score, yaw, radius gate, GICP fitness, accepted); with
//        ~odom_consistency also one candidate_rejected event per candidate it rejects (reason odom_yaw_inconsistent |
//        odom_translation_inconsistent, both yaws, both translations, the differences and the limits); an accepted
//        candidate also has turn_vs_odom_deg [roll, pitch, yaw] and tilt_vs_odom_deg: the loop against the raw odometry
// Parameters (private): descriptor (inlier), keyframe_dist (1.0 m), keyframe_angle_deg (10), keyframe_period_s (0 = those two;
//   > 0, descriptor solid: a keyframe every so many seconds, as the keyframe adapter's), exclude_recent (50),
//   max_candidates (1), min_score (0.30, InLiER BEAM), min_shared_bins (4), min_shared_az_cols (3), num_candidates (30),
//   inlier_voxel (0.5), solid_min_score (0.99), max_loop_dist (10 m), icp_max_fitness (0.3), icp_max_dist (2.0),
//   solid_scans (1), submap_keyframes (5), scan_voxel (0.4), icp_voxel (1.0), odom_sigma_trans/rot_deg (0.1/1), loop_sigma_trans/rot_deg
//   (0.5/3), map_frame (<robot>/intra_map), max_stamp_gap_s (0.05: cloud/odometry pairing), log_dir,
//   odom_consistency (false; SKID_INTRA_ODOM_CONSISTENCY, core/intra/odom_consistency.hpp: a candidate must agree with
//   the relative pose of its two keyframes in the current estimate), odom_max_yaw_diff_deg (30: the descriptor's yaw,
//   before GICP), odom_max_trans_diff_m (2.0: the loop's translation, after GICP),
//   registration (gicp; SKID_INTRA_REGISTRATION): kiss = the one between robots (loop_check.hpp useKiss), run by kiss_register
//   (skid_kiss_register beside this node), replaced when it holds more than kiss_max_mb (400),
//   odom_cauchy (0 = none; SKID_INTRA_ODOM_EDGE=cauchy: 1.0): Cauchy kernel on the odometry edges (level_pose_graph.hpp),
//   own_thread (false; SKID_INTRA_OWN_THREAD): keyframes are registered in a thread of their own; of the keyframes that wait,
//   only the newest one with candidates is registered,
//   four_dof (false; SKID_INTRA_4DOF, core/intra/level_pose_graph.hpp: loops correct x, y, z and yaw; roll and pitch
//   stay the odometry's).
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <skid_msgs/CommergeDescriptor.h>

#include <unistd.h>

#include <cmath>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <solid/backend/loop_closer.hpp>

#include "skid_slam/intra/intra_detector.hpp"
#include "skid_slam/intra/loop_check.hpp"

namespace {

Eigen::Isometry3d fromMsg(const geometry_msgs::Pose& p)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                     .normalized()
                     .toRotationMatrix();
    T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    return T;
}

geometry_msgs::Pose toMsg(const Eigen::Isometry3d& T)
{
    geometry_msgs::Pose p;
    const Eigen::Quaterniond q(T.rotation());
    p.position.x = T.translation().x(), p.position.y = T.translation().y(), p.position.z = T.translation().z();
    p.orientation.w = q.w(), p.orientation.x = q.x(), p.orientation.y = q.y(), p.orientation.z = q.z();
    return p;
}

class SkidIntraNode
{
public:
    SkidIntraNode() : pnh_("~")
    {
        robot_ = pnh_.param<std::string>("robot", "robot1");
        skid_slam::intra::Params p;
        p.descriptor = pnh_.param<std::string>("descriptor", "inlier");
        p.base.keyframe_dist = pnh_.param("keyframe_dist", 1.0);
        p.base.keyframe_angle_deg = pnh_.param("keyframe_angle_deg", 10.0);
        p.base.exclude_recent = pnh_.param("exclude_recent", 50);
        p.base.max_candidates = pnh_.param("max_candidates", 1);
        p.base.min_score = pnh_.param("solid_min_score", 0.99);
        p.inlier.min_score = (float)pnh_.param("min_score", 0.30);
        p.inlier.min_shared_bins = pnh_.param("min_shared_bins", 4);
        p.inlier.min_shared_az_cols = pnh_.param("min_shared_az_cols", 3);
        p.inlier.num_candidates = pnh_.param("num_candidates", 30);
        p.inlier_voxel = pnh_.param("inlier_voxel", 0.5);
        p.max_loop_dist = pnh_.param("max_loop_dist", 10.0);
        detector_ = std::make_unique<skid_slam::intra::IntraDetector>(p);

        solid::backend::LoopClosingParams lc;
        lc.enable = true;
        lc.icp_max_fitness = pnh_.param("icp_max_fitness", 0.3);
        lc.icp_max_dist = pnh_.param("icp_max_dist", 2.0);
        lc.submap_keyframes = pnh_.param("submap_keyframes", 5);
        lc.scan_voxel = pnh_.param("scan_voxel", 0.4);
        lc.icp_voxel = pnh_.param("icp_voxel", 1.0);
        lc.odom_sigma_trans = pnh_.param("odom_sigma_trans", 0.1);
        lc.odom_sigma_rot_deg = pnh_.param("odom_sigma_rot_deg", 1.0);
        lc.loop_sigma_trans = pnh_.param("loop_sigma_trans", 0.5);
        lc.loop_sigma_rot_deg = pnh_.param("loop_sigma_rot_deg", 3.0);
        const std::string registration = pnh_.param<std::string>("registration", "gicp");
        if (registration != "gicp" && registration != "kiss")
            throw std::invalid_argument("skid_intra: registration must be gicp or kiss, not '" + registration + "'");
        kiss_ = registration == "kiss";
        four_dof_ = pnh_.param("four_dof", false);
        const double odom_cauchy = pnh_.param("odom_cauchy", 0.0);
        if (four_dof_ || kiss_ || odom_cauchy > 0)
            level_ = std::make_unique<skid_slam::intra::LevelPoseGraph>(lc, four_dof_, odom_cauchy);
        else
            closer_ = std::make_unique<solid::backend::LoopCloser>(lc);
        skid_slam::intra::OdomConsistencyParams oc;
        oc.enable = pnh_.param("odom_consistency", false);
        oc.max_yaw_diff_deg = pnh_.param("odom_max_yaw_diff_deg", 30.0);
        oc.max_trans_diff_m = pnh_.param("odom_max_trans_diff_m", 2.0);
        checker_ = std::make_unique<skid_slam::intra::LoopChecker>(p, oc, lc, level_ != nullptr);
        if (kiss_) {
            std::string exe = pnh_.param<std::string>("kiss_register", "");
            if (exe.empty())  // built beside this node
                exe = (std::filesystem::read_symlink("/proc/self/exe").parent_path() / "skid_kiss_register").string();
            if (access(exe.c_str(), X_OK) != 0)
                throw std::runtime_error("skid_intra: registration kiss needs skid_kiss_register, not found: " + exe);
            checker_->useKiss(std::make_unique<skid_slam::intra::KissProcess>(exe, pnh_.param("kiss_max_mb", 400.0)));
        }
        ROS_INFO("[skid_intra %s] own loops registered by %s; odometry step %.3f m %.3f deg, Cauchy %.2f (0: none); own thread %s",
                 robot_.c_str(), kiss_ ? "KISS-Matcher and small_gicp" : "GICP", lc.odom_sigma_trans, lc.odom_sigma_rot_deg,
                 odom_cauchy, pnh_.param("own_thread", false) ? "yes" : "no");
        keyframe_period_ = pnh_.param("keyframe_period_s", 0.0);
        keyframe_dist_ = p.base.keyframe_dist, keyframe_angle_deg_ = p.base.keyframe_angle_deg;

        map_frame_ = pnh_.param<std::string>("map_frame", robot_ + "/intra_map");
        max_gap_ = pnh_.param("max_stamp_gap_s", 0.05);
        accumulate_ = std::max(1, pnh_.param(detector_->inlier() ? "accumulate_scans" : "solid_scans", detector_->inlier() ? 10 : 1));
        const std::string log_dir = pnh_.param<std::string>("log_dir", "");
        if (!log_dir.empty()) {
            std::filesystem::create_directories(log_dir);
            log_.open(log_dir + "/intra_" + robot_ + ".jsonl", std::ios::app);
        }
        const std::string ns = "/" + robot_;
        corrections_pub_ = nh_.advertise<nav_msgs::Path>(ns + "/skid_intra/corrections", 1, true);
        path_pub_ = nh_.advertise<nav_msgs::Path>(ns + "/skid_intra/path", 1, true);
        odom_pub_ = nh_.advertise<nav_msgs::Odometry>(ns + "/skid_intra/odometry", 20);
        odom_sub_ = nh_.subscribe(ns + "/state_estimation", 200, &SkidIntraNode::odom, this);
        cloud_sub_ = nh_.subscribe(ns + "/registered_scan", 20, &SkidIntraNode::cloud, this);
        if (detector_->inlier())
            desc_sub_ = nh_.subscribe(pnh_.param<std::string>("descriptor_topic", ns + "/commergepp/descriptors_out"), 100, &SkidIntraNode::descriptor, this);
        ROS_INFO("[skid_intra %s] descriptor %s, min_score %.2f, exclude_recent %d, max_loop_dist %.1f m, "
                 "icp_max_fitness %.2f", robot_.c_str(), p.descriptor.c_str(), p.inlier.min_score, p.base.exclude_recent,
                 p.max_loop_dist, lc.icp_max_fitness);
        ROS_INFO("[skid_intra %s] a keyframe is made of the last %d scan(s)", robot_.c_str(), accumulate_);
        if (oc.enable)
            ROS_INFO("[skid_intra %s] odometry consistency: descriptor yaw within %.1f deg, loop translation within "
                     "%.2f m of the keyframes' relative pose", robot_.c_str(), oc.max_yaw_diff_deg, oc.max_trans_diff_m);
        if (four_dof_)
            ROS_INFO("[skid_intra %s] 4-DoF pose graph: roll and pitch stay the odometry's", robot_.c_str());
        if (pnh_.param("own_thread", false))
            worker_ = std::thread(&SkidIntraNode::work, this);
    }

    ~SkidIntraNode()
    {
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        wake_.notify_one();
        if (worker_.joinable())
            worker_.join();  // after the keyframe under way; the ones still waiting are left
    }

private:
    const std::vector<Eigen::Isometry3d>& poses() const { return level_ ? level_->poses() : closer_->poses(); }

    // A keyframe on its way to the detector and the pose graph. ~own_thread: in a thread of its own, one after the other, none
    // dropped, so that a slow registration holds up neither the scans nor skid_intra/odometry (which goes on with the last
    // correction); else at once, as before. Only the registration of a keyframe's candidates may be left out: when several
    // keyframes came during the last registration, all go into the detector and the graph first, and the newest one that has
    // candidates is registered (event candidate_given_up for the others). So a place whose registration takes longer than a
    // keyframe's time cannot pile them up. detector_, the graph, checker_, odom_poses_, stamps_ and log_ are only used here.
    struct Waiting
    {
        ros::Time stamp;
        ros::WallTime came;
        Eigen::Isometry3d pose;
        std::vector<Eigen::Vector3f> points;
        std::optional<skid_slam::InlierDescriptor> tokens;
    };

    // the candidates of one keyframe
    struct Places
    {
        ros::Time stamp;
        ros::WallTime came;
        std::vector<skid_slam::intra::Candidate> cands;
    };

    void take(Waiting&& k)
    {
        k.came = ros::WallTime::now();
        if (!worker_.joinable()) {
            const Places p = add(k);
            if (!p.cands.empty())
                check(p);
            return;
        }
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            waiting_.push_back(std::move(k));
        }
        wake_.notify_one();
    }

    void work()
    {
        while (true) {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [this] { return stop_ || !waiting_.empty(); });
            if (stop_)
                return;
            std::deque<Waiting> batch;
            batch.swap(waiting_);
            lock.unlock();
            Places newest;
            for (const Waiting& k : batch) {
                Places p = add(k);
                if (p.cands.empty())
                    continue;
                giveUp(newest, p);
                newest = std::move(p);
            }
            if (!newest.cands.empty())
                check(newest);
        }
    }

    void giveUp(const Places& old, const Places& kept)
    {
        const auto path = [this](const skid_slam::intra::Candidate& c) { return path_[c.query_id] - path_[c.match_id]; };
        for (const auto& c : old.cands) {
            ++given_up_;
            if (log_.is_open())
                log_ << std::setprecision(10) << "{\"event\":\"candidate_given_up\",\"robot\":\"" << robot_ << "\",\"stamp\":"
                     << old.stamp.toSec() << ",\"query\":" << c.query_id << ",\"match\":" << c.match_id << ",\"path_m\":" << path(c)
                     << ",\"kept_query\":" << kept.cands[0].query_id << ",\"kept_match\":" << kept.cands[0].match_id
                     << ",\"kept_path_m\":" << path(kept.cands[0]) << ",\"given_up\":" << given_up_ << "}\n";
        }
    }

    Places add(const Waiting& k)
    {
        Places p{k.stamp, k.came, {}};
        if (k.tokens)
            p.cands = detector_->addKeyframe(k.stamp.toSec(), k.pose, k.points, &*k.tokens);
        else if (keyframe_period_ > 0)
            p.cands = detector_->addKeyframe(k.stamp.toSec(), k.pose, k.points);
        else if (!detector_->process(k.stamp.toSec(), k.pose, k.points, p.cands))
            return p;
        keyframe(k.stamp, k.pose);
        return p;
    }

    // IntraDetector::isKeyframe against the last keyframe handed over (the detector may be behind); ~keyframe_period_s: by
    // time, as the keyframe adapter
    bool isKeyframe(const Eigen::Isometry3d& pose, const ros::Time& stamp) const
    {
        if (!last_keyframe_)
            return true;
        if (keyframe_period_ > 0)
            return (stamp - last_keyframe_stamp_).toSec() >= keyframe_period_;
        const Eigen::Isometry3d d = last_keyframe_->inverse() * pose;
        return d.translation().norm() >= keyframe_dist_
               || Eigen::AngleAxisd(d.rotation()).angle() * 180.0 / M_PI >= keyframe_angle_deg_;
    }

    void odom(const nav_msgs::Odometry::ConstPtr& m)
    {
        odoms_.push_back(m);
        while (odoms_.size() > 200) odoms_.pop_front();
        // corrected odometry for every odometry message
        nav_msgs::Odometry o = *m;
        o.header.frame_id = map_frame_;
        Eigen::Isometry3d correction;
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            correction = correction_;
        }
        o.pose.pose = toMsg(correction * fromMsg(m->pose.pose));
        odom_pub_.publish(o);
    }

    // inlier: an adapter keyframe; its scan(s) from the recent registered_scan clouds (odometry frame)
    void descriptor(const skid_msgs::CommergeDescriptor::ConstPtr& d)
    {
        if (d->inlier_tokens.empty()) {
            ROS_WARN_THROTTLE(10, "[skid_intra %s] keyframe %lu has no InLiER tokens: not used for own loops (~descriptor "
                              "inlier needs a keyframe node with descriptor inlier)", robot_.c_str(), (unsigned long)d->keyframe_id);
            return;
        }
        std::size_t at = clouds_.size();
        for (std::size_t i = 0; i < clouds_.size(); ++i)
            if (std::abs((clouds_[i]->header.stamp - d->source_stamp).toSec()) < 1e-3)
                at = i;
        if (at == clouds_.size()) {
            ROS_WARN_THROTTLE(10, "[skid_intra %s] keyframe %lu: its scan is no longer buffered", robot_.c_str(),
                              (unsigned long)d->keyframe_id);
            return;
        }
        const Eigen::Isometry3d pose = fromMsg(d->local_sensor_pose);
        skid_slam::InlierDescriptor desc;
        desc.tokens.assign(d->inlier_tokens.begin(), d->inlier_tokens.end());
        take({d->source_stamp, {}, pose, joined(at, pose), std::move(desc)});
    }

    // the buffered scan ``at`` and the accumulate_ - 1 before it (odometry frame), in the frame of ``pose``
    std::vector<Eigen::Vector3f> joined(std::size_t at, const Eigen::Isometry3d& pose) const
    {
        const Eigen::Isometry3f inv = pose.inverse().cast<float>();
        std::vector<Eigen::Vector3f> pts;
        for (std::size_t i = at + 1 >= (std::size_t)accumulate_ ? at + 1 - accumulate_ : 0; i <= at; ++i) {
            const auto& c = *clouds_[i];
            for (sensor_msgs::PointCloud2ConstIterator<float> x(c, "x"), y(c, "y"), z(c, "z"); x != x.end(); ++x, ++y, ++z) {
                const Eigen::Vector3f q(*x, *y, *z);
                if (q.allFinite())
                    pts.push_back(inv * q);
            }
        }
        return pts;
    }

    void cloud(const sensor_msgs::PointCloud2::ConstPtr& c)
    {
        clouds_.push_back(c);
        while ((int)clouds_.size() > std::max(accumulate_ + 10, 20)) clouds_.pop_front();
        if (detector_->inlier())
            return;  // keyframes come from the adapter
        // the odometry of the scan's stamp (the keyframe adapter pairs them alike)
        nav_msgs::Odometry::ConstPtr best;
        double gap = 1e9;
        for (const auto& o : odoms_) {
            const double g = std::abs((o->header.stamp - c->header.stamp).toSec());
            if (g < gap) gap = g, best = o;
        }
        if (!best || gap > max_gap_)
            return;
        const Eigen::Isometry3d pose = fromMsg(best->pose.pose);
        if (!isKeyframe(pose, c->header.stamp))
            return;
        // registered_scan is in the odometry frame: to the body frame
        std::vector<Eigen::Vector3f> pts = joined(clouds_.size() - 1, pose);
        if (pts.size() < 100)
            return;
        last_keyframe_ = pose;
        last_keyframe_stamp_ = c->header.stamp;
        take({c->header.stamp, {}, pose, std::move(pts), std::nullopt});
    }

    // the keyframe just added to the detector: into the loop closer
    void keyframe(const ros::Time& stamp, const Eigen::Isometry3d& pose)
    {
        const std::size_t id = detector_->size() - 1;
        solid::backend::LoopCloser::Cloud scan;
        scan.reserve(detector_->lastPoints().size());
        for (const auto& q : detector_->lastPoints()) {
            pcl::PointXYZI x;
            x.x = q.x(), x.y = q.y(), x.z = q.z(), x.intensity = 0;
            scan.push_back(x);
        }
        if (level_)
            level_->addKeyframe(pose);
        else
            closer_->add_keyframe(id, pose, scan);
        checker_->addKeyframe(scan);
        path_.push_back(path_.empty() ? 0.0 : path_.back() + (pose.translation() - odom_poses_.back().translation()).norm());
        odom_poses_.push_back(pose);
        stamps_.push_back(stamp);
        setCorrection();
    }

    void setCorrection()
    {
        const Eigen::Isometry3d c = level_ ? level_->correction() : closer_->correction();
        const std::lock_guard<std::mutex> lock(mutex_);
        correction_ = c;
    }

    // register the candidates of a keyframe that is in the graph, the newest one or an earlier one
    void check(const Places& places)
    {
        const ros::WallTime t0 = ros::WallTime::now();
        const ros::Time& stamp = places.stamp;
        std::size_t behind = 0;
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            behind = waiting_.size();
        }
        bool closed = false;
        for (const auto& l : places.cands) {
            // the odometry radius, then LoopCloser::try_loop; with ~odom_consistency its two checks around the GICP
            const skid_slam::intra::CheckedLoop checked = level_ ? checker_->tryLoop(*level_, l)
                                                                       : checker_->tryLoop(*closer_, l);
            const double ms = (ros::WallTime::now() - t0).toSec() * 1e3;
            if (kiss_ && checker_->kiss()->unanswered() > unanswered_) {
                unanswered_ = checker_->kiss()->unanswered();
                ROS_WARN("[skid_intra %s] no answer from skid_kiss_register, %d so far: this place was not checked", robot_.c_str(),
                         unanswered_);
            }
            const bool near = checked.within_radius;
            const solid::backend::LoopResult& r = checked.result;
            closed = closed || r.accepted;
            if (log_.is_open()) {
                const Eigen::Vector3d d = r.T_match_query.translation();
                log_ << std::setprecision(10) << "{\"event\":\"candidate\",\"robot\":\"" << robot_
                     << "\",\"stamp\":" << stamp.toSec() << ",\"query\":" << l.query_id << ",\"match\":"
                     << l.match_id << ",\"match_stamp\":" << stamps_[l.match_id].toSec() << ",\"score\":" << l.score
                     << ",\"yaw_rad\":" << l.yaw_rad << ",\"within_radius\":" << (near ? "true" : "false")
                     << ",\"registration\":\"" << (kiss_ ? "kiss" : "gicp") << "\",\"ms\":" << ms
                     << ",\"since_came_ms\":" << (ros::WallTime::now() - places.came).toSec() * 1e3 << ",\"waiting\":" << behind
                     << ",\"given_up\":" << given_up_
                     << ",\"child_mb\":" << (kiss_ ? checker_->kiss()->largestMb() : 0.0)
                     << ",\"child_replaced\":" << (kiss_ ? checker_->kiss()->replaced() : 0)
                     << ",\"unanswered\":" << (kiss_ ? checker_->kiss()->unanswered() : 0)
                     << ",\"fitness\":" << r.fitness << ",\"accepted\":" << (r.accepted ? "true" : "false")
                     << ",\"T_match_query_t\":[" << d.x() << "," << d.y() << "," << d.z() << "]";
                if (r.accepted) {  // logging only
                    const auto turn = skid_slam::intra::loopTurn(r.T_match_query, odom_poses_[l.query_id],
                                                                 odom_poses_[l.match_id]);
                    log_ << ",\"turn_vs_odom_deg\":[" << turn.roll_deg << "," << turn.pitch_deg << "," << turn.yaw_deg
                         << "],\"tilt_vs_odom_deg\":" << turn.tilt_deg;
                }
                log_ << "}\n";
                if (checked.rejected[0] != '\0') {
                    const auto& oc = checker_->consistency();
                    const Eigen::Vector3d o = skid_slam::intra::odomMatchQuery(poses()[l.query_id],
                                                                              poses()[l.match_id])
                                                  .translation();
                    log_ << "{\"event\":\"candidate_rejected\",\"robot\":\"" << robot_ << "\",\"stamp\":"
                         << stamp.toSec() << ",\"reason\":\"" << checked.rejected << "\",\"query\":" << l.query_id
                         << ",\"match\":" << l.match_id << ",\"yaw_rad\":" << l.yaw_rad << ",\"odom_yaw_rad\":"
                         << checked.yaw.odom_yaw_rad << ",\"yaw_diff_deg\":" << checked.yaw.diff_rad * 180.0 / M_PI
                         << ",\"max_yaw_diff_deg\":" << oc.max_yaw_diff_deg << ",\"T_match_query_t\":";
                    if (checked.has_translation)
                        log_ << "[" << d.x() << "," << d.y() << "," << d.z() << "]";
                    else
                        log_ << "null";  // rejected before GICP
                    log_ << ",\"odom_t\":[" << o.x() << "," << o.y() << "," << o.z() << "],\"trans_diff_m\":";
                    if (checked.has_translation)
                        log_ << checked.translation.diff_m;
                    else
                        log_ << "null";
                    log_ << ",\"max_trans_diff_m\":" << oc.max_trans_diff_m << "}\n";
                    log_.flush();
                }
            }
            if (r.accepted)
                ROS_INFO("[skid_intra %s] loop %zu -> %zu score %.2f fitness %.3f", robot_.c_str(), l.query_id,
                         l.match_id, l.score, r.fitness);
        }
        if (closed) {
            setCorrection();
            publish(stamps_.back());
            if (log_.is_open()) {
                const Eigen::Vector3d t = correction_.translation();
                log_ << std::setprecision(10) << "{\"event\":\"loop_closed\",\"robot\":\"" << robot_ << "\",\"stamp\":"
                     << stamps_.back().toSec() << ",\"keyframes\":" << detector_->size() << ",\"loops\":"
                     << (level_ ? level_->acceptedLoops() : closer_->accepted_loops()).size()
                     << ",\"correction_t\":[" << t.x() << "," << t.y() << ","
                     << t.z() << "],\"ms\":" << (ros::WallTime::now() - t0).toSec() * 1e3 << "}\n";
                log_.flush();
            }
        }
    }

    void publish(const ros::Time& stamp)
    {
        nav_msgs::Path corr, path;
        corr.header.stamp = path.header.stamp = stamp;
        corr.header.frame_id = path.header.frame_id = map_frame_;
        const auto& P = poses();
        for (std::size_t i = 0; i < P.size() && i < odom_poses_.size(); ++i) {
            geometry_msgs::PoseStamped s;
            s.header.stamp = stamps_[i];
            s.header.frame_id = map_frame_;
            s.pose = toMsg(P[i] * odom_poses_[i].inverse());
            corr.poses.push_back(s);
            s.pose = toMsg(P[i]);
            path.poses.push_back(s);
        }
        corrections_pub_.publish(corr);
        path_pub_.publish(path);
    }

    ros::NodeHandle nh_, pnh_;
    std::string robot_, map_frame_;
    double max_gap_ = 0.05;
    bool kiss_ = false, four_dof_ = false;
    double keyframe_dist_ = 1.0, keyframe_angle_deg_ = 10.0, keyframe_period_ = 0;
    ros::Time last_keyframe_stamp_;
    std::optional<Eigen::Isometry3d> last_keyframe_;  // descriptor solid
    std::thread worker_;
    std::mutex mutex_;  // waiting_, stop_, correction_
    std::condition_variable wake_;
    std::deque<Waiting> waiting_;
    bool stop_ = false;
    int unanswered_ = 0;     // registrations without an answer that were reported
    std::size_t given_up_ = 0;  // candidates never registered because a newer keyframe had some
    std::vector<double> path_;  // length of the odometry up to each keyframe, m
    std::unique_ptr<skid_slam::intra::IntraDetector> detector_;
    std::unique_ptr<solid::backend::LoopCloser> closer_;             // the pose graph, unless ~four_dof or ~registration kiss:
    std::unique_ptr<skid_slam::intra::LevelPoseGraph> level_;
    std::unique_ptr<skid_slam::intra::LoopChecker> checker_;
    std::deque<nav_msgs::Odometry::ConstPtr> odoms_;
    std::deque<sensor_msgs::PointCloud2::ConstPtr> clouds_;
    int accumulate_ = 10;
    std::vector<Eigen::Isometry3d> odom_poses_;
    std::vector<ros::Time> stamps_;
    Eigen::Isometry3d correction_ = Eigen::Isometry3d::Identity();
    ros::Publisher corrections_pub_, path_pub_, odom_pub_;
    ros::Subscriber odom_sub_, cloud_sub_, desc_sub_;
    std::ofstream log_;
};

}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "skid_intra");
    SkidIntraNode node;
    ros::spin();
    return 0;
}
