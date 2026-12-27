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
//        descriptor solid: the node's own keyframes (keyframe_dist / angle) from registered_scan + state_estimation
//   out  skid_intra/corrections (nav_msgs/Path, latched): after every accepted loop, one pose per keyframe at its
//        stamp = the correction map <- odom there (loop-closed pose x odometry pose^-1); skid_merge applies it
//        skid_intra/path (nav_msgs/Path, latched): the loop-closed keyframe poses
//        skid_intra/odometry (nav_msgs/Odometry): every scan, correction x odometry
//   log  <log_dir>/intra_<robot>.jsonl: every candidate (score, yaw, radius gate, GICP fitness, accepted); with
//        ~odom_consistency also one candidate_rejected event per candidate it rejects (reason odom_yaw_inconsistent |
//        odom_translation_inconsistent, both yaws, both translations, the differences and the limits); an accepted
//        candidate also has turn_vs_odom_deg [roll, pitch, yaw] and tilt_vs_odom_deg: the loop against the raw odometry
// Parameters (private): descriptor (inlier), keyframe_dist (1.0 m), keyframe_angle_deg (10), exclude_recent (50),
//   max_candidates (1), min_score (0.30, InLiER BEAM), min_shared_bins (4), min_shared_az_cols (3), num_candidates (30),
//   inlier_voxel (0.5), solid_min_score (0.99), max_loop_dist (10 m), icp_max_fitness (0.3), icp_max_dist (2.0),
//   submap_keyframes (5), scan_voxel (0.4), icp_voxel (1.0), odom_sigma_trans/rot_deg (0.1/1), loop_sigma_trans/rot_deg
//   (0.5/3), map_frame (<robot>/intra_map), max_stamp_gap_s (0.05: cloud/odometry pairing), log_dir,
//   odom_consistency (false; SKID_INTRA_ODOM_CONSISTENCY, core/intra/odom_consistency.hpp: a candidate must agree with
//   the relative pose of its two keyframes in the current estimate), odom_max_yaw_diff_deg (30: the descriptor's yaw,
//   before GICP), odom_max_trans_diff_m (2.0: the loop's translation, after GICP),
//   four_dof (false; SKID_INTRA_4DOF, core/intra/level_pose_graph.hpp: loops correct x, y, z and yaw; roll and pitch
//   stay the odometry's).
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <skid_msgs/CommergeDescriptor.h>

#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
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
        if (pnh_.param("four_dof", false))
            level_ = std::make_unique<skid_slam::intra::LevelPoseGraph>(lc);
        else
            closer_ = std::make_unique<solid::backend::LoopCloser>(lc);
        skid_slam::intra::OdomConsistencyParams oc;
        oc.enable = pnh_.param("odom_consistency", false);
        oc.max_yaw_diff_deg = pnh_.param("odom_max_yaw_diff_deg", 30.0);
        oc.max_trans_diff_m = pnh_.param("odom_max_trans_diff_m", 2.0);
        checker_ = std::make_unique<skid_slam::intra::LoopChecker>(p, oc, lc, level_ != nullptr);

        map_frame_ = pnh_.param<std::string>("map_frame", robot_ + "/intra_map");
        max_gap_ = pnh_.param("max_stamp_gap_s", 0.05);
        accumulate_ = std::max(1, pnh_.param("accumulate_scans", 10));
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
        if (oc.enable)
            ROS_INFO("[skid_intra %s] odometry consistency: descriptor yaw within %.1f deg, loop translation within "
                     "%.2f m of the keyframes' relative pose", robot_.c_str(), oc.max_yaw_diff_deg, oc.max_trans_diff_m);
        if (level_)
            ROS_INFO("[skid_intra %s] 4-DoF pose graph: roll and pitch stay the odometry's", robot_.c_str());
    }

private:
    const std::vector<Eigen::Isometry3d>& poses() const { return level_ ? level_->poses() : closer_->poses(); }

    void odom(const nav_msgs::Odometry::ConstPtr& m)
    {
        odoms_.push_back(m);
        while (odoms_.size() > 200) odoms_.pop_front();
        // corrected odometry for every odometry message
        nav_msgs::Odometry o = *m;
        o.header.frame_id = map_frame_;
        o.pose.pose = toMsg(correction_ * fromMsg(m->pose.pose));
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
        skid_slam::InlierDescriptor desc;
        desc.tokens.assign(d->inlier_tokens.begin(), d->inlier_tokens.end());
        const auto cands = detector_->addKeyframe(d->source_stamp.toSec(), pose, pts, &desc);
        keyframe(d->source_stamp, pose, cands);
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
        if (!detector_->isKeyframe(pose))
            return;
        // registered_scan is in the odometry frame: to the body frame
        const Eigen::Isometry3f inv = pose.inverse().cast<float>();
        std::vector<Eigen::Vector3f> pts;
        pts.reserve(c->width * c->height);
        for (sensor_msgs::PointCloud2ConstIterator<float> x(*c, "x"), y(*c, "y"), z(*c, "z"); x != x.end(); ++x, ++y, ++z) {
            const Eigen::Vector3f q(*x, *y, *z);
            if (q.allFinite())
                pts.push_back(inv * q);
        }
        if (pts.size() < 100)
            return;
        std::vector<skid_slam::intra::Candidate> cands;
        if (!detector_->process(c->header.stamp.toSec(), pose, pts, cands))
            return;
        keyframe(c->header.stamp, pose, cands);
    }

    // the keyframe just added to the detector: into the loop closer, then its candidates
    void keyframe(const ros::Time& stamp, const Eigen::Isometry3d& pose,
                  const std::vector<skid_slam::intra::Candidate>& cands)
    {
        const ros::WallTime t0 = ros::WallTime::now();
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
        odom_poses_.push_back(pose);
        stamps_.push_back(stamp);
        bool closed = false;
        for (const auto& l : cands) {
            // the odometry radius, then LoopCloser::try_loop; with ~odom_consistency its two checks around the GICP
            const skid_slam::intra::CheckedLoop checked = level_ ? checker_->tryLoop(*level_, l)
                                                                       : checker_->tryLoop(*closer_, l);
            const bool near = checked.within_radius;
            const solid::backend::LoopResult& r = checked.result;
            closed = closed || r.accepted;
            if (log_.is_open()) {
                const Eigen::Vector3d d = r.T_match_query.translation();
                log_ << std::setprecision(10) << "{\"event\":\"candidate\",\"robot\":\"" << robot_
                     << "\",\"stamp\":" << stamp.toSec() << ",\"query\":" << l.query_id << ",\"match\":"
                     << l.match_id << ",\"match_stamp\":" << stamps_[l.match_id].toSec() << ",\"score\":" << l.score
                     << ",\"yaw_rad\":" << l.yaw_rad << ",\"within_radius\":" << (near ? "true" : "false")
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
        correction_ = level_ ? level_->correction() : closer_->correction();
        if (closed) {
            publish(stamp);
            if (log_.is_open()) {
                const Eigen::Vector3d t = correction_.translation();
                log_ << std::setprecision(10) << "{\"event\":\"loop_closed\",\"robot\":\"" << robot_ << "\",\"stamp\":"
                     << stamp.toSec() << ",\"keyframes\":" << detector_->size() << ",\"loops\":"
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
    std::unique_ptr<skid_slam::intra::IntraDetector> detector_;
    std::unique_ptr<solid::backend::LoopCloser> closer_;             // the pose graph, unless ~four_dof:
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
