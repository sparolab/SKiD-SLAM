// skid_merge: one robot's distributed merge as a ROS 1 node. A thin wrapper: all merge, link-facing and back-end
// logic is core/'s skid_slam::merge::RobotMerge (the class the offline replay drives); this file only maps topics.
//
// Robot-local, in the robot's namespace /<robot> (robot1, robot2, ...):
//   in   commergepp/uplink (std_msgs/UInt8MultiArray)        keyframes as InLiER++ PROTOCOL v1 payloads (keyframe node)
//   in   commergepp/descriptors_out (skid_msgs/CommergeDescriptor)  their stamp, local sensor pose and map frame
//   out  skid/scan_req (skid_msgs/CommergeScanRequest)       own dense scans the worker asks for (keyframe node)
//   in   skid/scan_resp (skid_msgs/CommergeScanResponse)
//   in   /sionna_observation/links (skid_rf_sim/SionnaLinkObservation; ~rf_config + "/links"), sim side: this
//        robot's own radio measurement of the fixed anchor ~anchor_id (rx = this robot, VALID, a distance-only
//        backend), the last one before each keyframe goes with it to the worker's RSSI gate (~rssi, default on),
//        instantaneous simulated_rx_power_dbm as the central server used it; level at 1 m from the rf_sim params
//   in   rf_arrival_sample, rf_arrival_sample_level (std_msgs/String, rf_arrival_sample_v1), only with ~arrival_level
//        (SKID_MEET_DIRECT=on or SKID_MATE_ARRIVAL_LEVEL=on): the level this robot's own arrival rule reads -- rf_arrival_sample_level once one has
//        come (a flying robot: rssi_aerial_arrival_level.py, the topic its judge is remapped to), else
//        rf_arrival_sample (as measured) -- goes with each keyframe as KeyframeMsg::arrival_dbm (meeting trigger, mates' arrival message)
//   out  skid/map_merge/state (skid_msgs/CommergeMapMergeState, latched)  anchor = this robot,
//        transforms_common_from_local[i] = T(<robot>/map <- aligned_robots[i]/map)
//   out  skid/mate_anchor_level (std_msgs/String, JSON mate_anchor_level_v1)  per teammate keyframe received:
//        its robot, stamp and own anchor level (the waiting robot's arrival message, rssi_planner_inlet): the level its
//        arrival rule read when the keyframe carries one (merge::mateArrivalLevel), else the measured one
// Cross-robot (bytes of core/merge/wire.hpp in std_msgs/UInt8MultiArray; the link relay forwards them unparsed):
//   out  skid/out/{keyframe, transform}  (broadcast), skid/out/scan_req_to_<b>, skid/out/scan_resp_to_<b>
//   in   skid/link/<mate>/{keyframe, transform, scan_req_to_<robot>, scan_resp_to_<robot>}
// SKID_INTRA_LOOP (~intra, default off):
//   in   skid_intra/corrections (nav_msgs/Path, skid_intra node): map <- odom per intra keyframe -> ownIntraCorrection
//   in   coop/meet_state (std_msgs/String {"phase","epoch"}, coop_node): with ~intra_at_meetings (default on) pose
//        batches require both robots in gather in the same epoch; stale/out-of-meeting batches are rejected
//   out  skid/out/{kf_pose_to_<b>, kf_pose_ack_to_<b>}; in skid/link/<mate>/{kf_pose_to_<robot>, kf_pose_ack_to_<robot>}
//   out  skid/out/meet_state; in skid/link/<mate>/meet_state: 1 Hz phase evidence through the link, not a direct
//        subscription to another robot's coop topic. All participating merge nodes and the relay must be rebuilt.
// SKID_MEET_MATE_REGISTER (~meet_register, default off; no topic below exists when off):
//   in   coop/meet_register (std_msgs/String {"mate","meeting"}, coop_node): its proximity meeting with a teammate
//        -> RobotMerge::proximityMeeting (one meet_direct registration episode of the worker with that teammate)
//   out  skid/meet_registered (std_msgs/String, JSON): the one report per request (registrations, passed_fit,
//        passed_dense, added, crosses, pcm_updated, transform_change_m / _deg, seconds)
// SKID_MEET_BEFORE_JOIN (~meet_before_join, default off): /sionna_observation/links also gives this robot's own level of
//   each teammate's radio (rx = this robot, tx = the teammate) -> RobotMerge::mateLevel (core close_pair.hpp)
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <skid_msgs/CommergeDescriptor.h>
#include "skid_slam/merge_state.hpp"
#include "skid_slam/own_scan_request.hpp"
#include <skid_msgs/CommergeMapMergeState.h>
#include <skid_msgs/CommergeScanRequest.h>
#include <skid_msgs/CommergeScanResponse.h>
#include <skid_rf_sim/SionnaLinkObservation.h>
#include <nav_msgs/Path.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt8MultiArray.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include <Eigen/Geometry>

#include "skid_slam/link/link_model.hpp"
#include "skid_slam/merge/robot_merge.hpp"
#include "skid_slam/merge/wire.hpp"

namespace {

using Bytes = std::vector<std::uint8_t>;
namespace merge = skid_slam::merge;

std::vector<std::string> split(const std::string& s, char c)
{
    std::vector<std::string> out;
    std::stringstream in(s);
    std::string item;
    while (std::getline(in, item, c))
        if (!item.empty()) out.push_back(item);
    return out;
}

Eigen::Matrix4d poseMatrix(const geometry_msgs::Pose& p)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.topLeftCorner<3, 3>() =
        Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z).normalized().toRotationMatrix();
    T(0, 3) = p.position.x; T(1, 3) = p.position.y; T(2, 3) = p.position.z;
    return T;
}

std::vector<Eigen::Vector3f> cloudPoints(const sensor_msgs::PointCloud2& c)
{
    std::vector<Eigen::Vector3f> out;
    out.reserve(c.width * c.height);
    sensor_msgs::PointCloud2ConstIterator<float> x(c, "x"), y(c, "y"), z(c, "z");
    for (; x != x.end(); ++x, ++y, ++z) out.emplace_back(*x, *y, *z);
    return out;
}

// SKID_MATCHER=solid: a scan with one point (the first) per voxel. What the registration and the dense check were tested
// on (the keyframe dumps have the same 0.5 m), and 5 to 12 times fewer bytes on the link than the cached scan.
std::vector<Eigen::Vector3f> thinned(const std::vector<Eigen::Vector3f>& points, float voxel)
{
    std::unordered_set<std::uint64_t> seen;
    std::vector<Eigen::Vector3f> out;
    for (const auto& p : points) {
        const Eigen::Vector3i c = (p / voxel).array().floor().cast<int>();
        const auto part = [](int v) { return std::uint64_t(std::uint32_t(v + (1 << 20)) & 0x1FFFFF); };
        if (seen.insert(part(c.x()) << 42 | part(c.y()) << 21 | part(c.z())).second)
            out.push_back(p);
    }
    return out;
}

std_msgs::UInt8MultiArray bytesMsg(Bytes b)
{
    std_msgs::UInt8MultiArray m;
    m.data = std::move(b);
    return m;
}

class SkidMergeNode
{
public:
    SkidMergeNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh)
    {
        robot_ = pnh.param<std::string>("robot", "robot1");
        fleet_ = split(pnh.param<std::string>("fleet", "robot1,robot2,robot3"), ',');
        std::string backend = pnh.param<std::string>("backend", "on");  // on (default) | full | off
        if (backend != "on" && backend != "full" && backend != "off")
            throw std::invalid_argument("~backend must be on, full or off");
        merge::MergeOptions o;
        o.backend = backend != "off";
        o.full = backend == "full";
        o.out_dir = pnh.param<std::string>("out_dir", "/tmp/skid_merge_" + robot_);
        std::filesystem::create_directories(o.out_dir);
        o.worker.python = pnh.param<std::string>("python", o.worker.python);
        o.worker.worker = pnh.param<std::string>("worker", "");
        o.worker.config = pnh.param<std::string>("config", "");
        if (o.worker.worker.empty() || o.worker.config.empty())
            throw std::invalid_argument("~worker (commergepp_worker.py) and ~config (its yaml) are required");
        o.worker.matcher = pnh.param<std::string>("matcher", o.worker.matcher);  // SKID_MATCHER: inlier (default) | solid
        o.worker.kiss_register = pnh.param<std::string>("kiss_register", "");
        if (o.worker.matcher != "inlier" && o.worker.matcher != "solid")
            throw std::invalid_argument("~matcher must be inlier or solid");
        solid_ = o.worker.matcher == "solid";
        if (solid_ && o.worker.kiss_register.empty())  // built beside this node
            o.worker.kiss_register = (std::filesystem::read_symlink("/proc/self/exe").parent_path() / "skid_kiss_register").string();
        o.worker.join_close = join_close_ = pnh.param<bool>("join_close", false);  // SKID_JOIN_CLOSE
        o.worker.guided = pnh.param<bool>("guided", true);
        o.worker.hold = pnh.param<std::string>("hold", o.worker.hold);
        o.worker.guided_max_error = pnh.param<double>("guided_max_error", o.worker.guided_max_error);
        o.worker.guided_reach_m = pnh.param<double>("guided_reach_m", o.worker.guided_reach_m);
        rf_config_ = pnh.param<std::string>("rf_config", "/sionna_observation");
        rssi_models_ = pnh.param<std::vector<std::string>>("rssi_models", {"distance_only"});
        o.worker.rssi = pnh.param<bool>("rssi", true);  // the worker's RSSI gate (default on, as in M2)
        o.worker.rssi_sigma_db = pnh.param<double>("rssi_sigma_db", o.worker.rssi_sigma_db);
        o.worker.rssi_reach_m = pnh.param<double>("rssi_reach_m", o.worker.rssi_reach_m);
        o.worker.rssi_margin_m = pnh.param<double>("rssi_margin_m", o.worker.rssi_margin_m);
        o.worker.rssi_floor_dbm = pnh.param<double>("rssi_floor_dbm", o.worker.rssi_floor_dbm);
        o.anchor_id = pnh.param<std::string>("anchor_id", o.anchor_id);
        anchor_id_ = o.anchor_id;
        // level at 1 m: free space at the rf_sim's frequency and the anchor's power (as the central server)
        double frequency = 2.412e9, power = 12.0;
        nh_.getParam(rf_config_ + "/frequency_hz", frequency);
        nh_.getParam(rf_config_ + "/radios/" + o.anchor_id + "/tx_power_dbm", power);
        o.level_1m = skid_slam::link::freeSpaceRssiDbm(1.0, frequency, power);
        o.scan_timeout_s = pnh.param<double>("scan_timeout_s", o.scan_timeout_s);
        // SKID_SCAN_TIMEOUT_FIX (skid_merge.launch): the requester outwaits the owner's own scan_timeout_s
        o.scan_answer_margin_s = pnh.param<double>("scan_answer_margin_s", o.scan_answer_margin_s);
        if (!(o.scan_answer_margin_s >= 0))
            throw std::invalid_argument("~scan_answer_margin_s must be >= 0");
        o.graph_log = pnh.param<bool>("graph_log", false);
        o.loop_rot_sigma_rad = pnh.param<double>("loop_rot_sigma_rad", o.loop_rot_sigma_rad);
        o.loop_trans_sigma_m = pnh.param<double>("loop_trans_sigma_m", o.loop_trans_sigma_m);
        o.pcm_max_rotation_deg = pnh.param<double>("pcm_max_rotation_deg", o.pcm_max_rotation_deg);  // 0 = off
        if (!(o.pcm_max_rotation_deg >= 0))
            throw std::invalid_argument("~pcm_max_rotation_deg must be >= 0");
        o.robot_graph_noise = pnh.param<std::string>("robot_graph_noise", o.robot_graph_noise);  // constant | marginal
        own_scan_timeout_s_ = o.scan_timeout_s;
        rssi_ = o.worker.rssi;
        arrival_level_ = pnh.param<bool>("arrival_level", false);
        o.intra = pnh.param<bool>("intra", false);
        o.intra_at_meetings = pnh.param<bool>("intra_at_meetings", true);
        o.intra_natural = pnh.param<bool>("intra_natural", false);  // SKID_INTRA_NATURAL
        o.meet_register = pnh.param<bool>("meet_register", false);  // SKID_MEET_MATE_REGISTER
        o.meet_before_join = before_join_ = pnh.param<bool>("meet_before_join", false);  // SKID_MEET_BEFORE_JOIN
        o.close_pair.level_dbm = pnh.param<double>("meet_before_join_dbm", o.close_pair.level_dbm);
        o.close_pair.hold_s = pnh.param<double>("meet_before_join_hold_s", o.close_pair.hold_s);
        o.close_pair.retry_s = pnh.param<double>("meet_before_join_retry_s", o.close_pair.retry_s);

        const std::string ns = "/" + robot_;
        for (const auto& mate : fleet_) {
            if (mate == robot_)
                continue;
            out_[  "scan_req_to_" + mate] = nh_.advertise<std_msgs::UInt8MultiArray>(ns + "/skid/out/scan_req_to_" + mate, 50);
            out_["scan_resp_to_" + mate] = nh_.advertise<std_msgs::UInt8MultiArray>(ns + "/skid/out/scan_resp_to_" + mate, 50);
            if (o.intra) {
                out_["kf_pose_to_" + mate] = nh_.advertise<std_msgs::UInt8MultiArray>(ns + "/skid/out/kf_pose_to_" + mate, 10);
                out_["kf_pose_ack_to_" + mate] =
                    nh_.advertise<std_msgs::UInt8MultiArray>(ns + "/skid/out/kf_pose_ack_to_" + mate, 10);
            }
        }
        out_["keyframe"] = nh_.advertise<std_msgs::UInt8MultiArray>(ns + "/skid/out/keyframe", 200);
        out_["transform"] = nh_.advertise<std_msgs::UInt8MultiArray>(ns + "/skid/out/transform", 50);
        if (o.intra && o.intra_at_meetings)
            out_["meet_state"] = nh_.advertise<std_msgs::UInt8MultiArray>(ns + "/skid/out/meet_state", 10);
        scan_req_ = nh_.advertise<skid_msgs::CommergeScanRequest>(ns + "/skid/scan_req", 50);
        state_ = nh_.advertise<skid_msgs::CommergeMapMergeState>(ns + "/skid/map_merge/state", 1, true);
        // every teammate keyframe the link delivers carries that teammate's own anchor level: its arrival message
        // for the waiting robot (rssi_planner_inlet, whole-team rendezvous)
        mate_level_ = nh_.advertise<std_msgs::String>(ns + "/skid/mate_anchor_level", 50);

        merge::RobotMerge::Outbox outbox;
        outbox.send = [this](const std::string& to, const std::string& type, std::uint64_t, double,
                             std::shared_ptr<const void> payload) { send(to, type, payload); };
        outbox.broadcast = [this](const std::string& type, std::uint64_t, double, std::shared_ptr<const void> payload) {
            send("", type, payload);
        };
        auto own_scan = [this](std::uint64_t k, std::function<void(const std::vector<Eigen::Vector3f>*)> done) {
            askOwnScan(k, std::move(done));
        };
        merge_ = std::make_unique<merge::RobotMerge>(o, fleet_, robot_, outbox, own_scan);
        if (o.meet_register) {
            meet_registered_ = nh_.advertise<std_msgs::String>(ns + "/skid/meet_registered", 10);
            merge_->onMeetRegistered([this](const Json::Value& v) {
                std_msgs::String out;
                out.data = merge::json(v);
                meet_registered_.publish(out);
            });
            subs_.push_back(nh_.subscribe<std_msgs::String>(ns + "/coop/meet_register", 10,
                [this](const std_msgs::String::ConstPtr& m) {
                    Json::Value v;
                    Json::CharReaderBuilder b;
                    std::string error;
                    std::istringstream in(m->data);
                    if (!Json::parseFromStream(b, in, &v, &error) || !v["mate"].isString() || !v["meeting"].isUInt()) {
                        ROS_WARN("[skid_merge %s] meet_register not understood: %s", robot_.c_str(), m->data.c_str());
                        return;
                    }
                    run([&] { merge_->proximityMeeting(v["mate"].asString(), v["meeting"].asUInt(), now()); });
                }));
            ROS_INFO("[skid_merge %s] SKID_MEET_MATE_REGISTER on (a registration episode per proximity meeting)",
                     robot_.c_str());
        }
        ROS_INFO("[skid_merge %s] fleet %s, backend %s, output %s", robot_.c_str(),
                 pnh.param<std::string>("fleet", "robot1,robot2,robot3").c_str(), backend.c_str(), o.out_dir.c_str());

        if (!solid_)  // solid: the descriptor message has all a keyframe needs (R-SOLiD, pose); no InLiER payload
            subs_.push_back(nh_.subscribe(ns + "/commergepp/uplink", 400, &SkidMergeNode::uplink, this));
        subs_.push_back(nh_.subscribe(ns + "/commergepp/descriptors_out", 400, &SkidMergeNode::descriptor, this));
        subs_.push_back(nh_.subscribe(ns + "/skid/scan_resp", 50, &SkidMergeNode::scanResponse, this));
        if (o.worker.rssi || o.meet_before_join)
            subs_.push_back(nh_.subscribe(rf_config_ + "/links", 600, &SkidMergeNode::link, this));
        if (arrival_level_) {
            subs_.push_back(nh_.subscribe<std_msgs::String>(ns + "/rf_arrival_sample", 512,
                [this](const std_msgs::String::ConstPtr& m) { arrivalSample(m->data, false); }));
            subs_.push_back(nh_.subscribe<std_msgs::String>(ns + "/rf_arrival_sample_level", 512,
                [this](const std_msgs::String::ConstPtr& m) { arrivalSample(m->data, true); }));
        }
        for (const auto& mate : fleet_) {
            if (mate == robot_)
                continue;
            std::vector<std::string> names{"keyframe", "transform", "scan_req_to_" + robot_, "scan_resp_to_" + robot_};
            if (o.intra) {
                names.push_back("kf_pose_to_" + robot_);
                names.push_back("kf_pose_ack_to_" + robot_);
                if (o.intra_at_meetings) names.push_back("meet_state");
            }
            for (const std::string& name : names) {
                const std::string type = name == "keyframe" ? "keyframe" : name == "transform" ? "transform"
                                       : name == "meet_state" ? "meet_state"
                                       : name.rfind("scan_req", 0) == 0 ? "scan_request"
                                       : name.rfind("scan_resp", 0) == 0 ? "scan_response"
                                       : name.rfind("kf_pose_ack", 0) == 0 ? "kf_pose_ack" : "kf_pose";
                subs_.push_back(nh_.subscribe<std_msgs::UInt8MultiArray>(
                    ns + "/skid/link/" + mate + "/" + name, 200,
                    [this, mate, type](const std_msgs::UInt8MultiArray::ConstPtr& m) { inbox(mate, type, m->data); }));
            }
        }
        if (o.intra) {
            subs_.push_back(nh_.subscribe<nav_msgs::Path>(ns + "/skid_intra/corrections", 5,
                [this](const nav_msgs::Path::ConstPtr& m) {
                    std::vector<std::pair<double, Eigen::Matrix4d>> c;
                    c.reserve(m->poses.size());
                    for (const auto& p : m->poses) c.emplace_back(p.header.stamp.toSec(), poseMatrix(p.pose));
                    run([&] { merge_->ownIntraCorrection(now(), c); });
                }));
            subs_.push_back(nh_.subscribe<std_msgs::String>(ns + "/coop/meet_state", 5,
                [this](const std_msgs::String::ConstPtr& m) {
                    Json::Value v;
                    Json::CharReaderBuilder b;
                    std::string error;
                    std::istringstream in(m->data);
                    if (!Json::parseFromStream(b, in, &v, &error) || !v["phase"].isString() || !v["epoch"].isUInt64()) {
                        ROS_WARN("[skid_merge %s] meet_state not understood: %s", robot_.c_str(), m->data.c_str());
                        return;
                    }
                    if (v["phase"].asString() == "natural") {  // the coop node's fusion_complete (SKID_INTRA_NATURAL)
                        run([&] { merge_->naturalMeeting(now()); });
                        return;
                    }
                    run([&] { merge_->meetState(v["phase"].asString() == "gather", v["epoch"].asUInt64(), now()); });
                }));
            ROS_INFO("[skid_merge %s] SKID_INTRA_LOOP on (pose batches %s)", robot_.c_str(),
                     o.intra_at_meetings ? "at meetings" : "whenever the link is up");
        }
        timer_ = nh_.createTimer(ros::Duration(1.0), [this](const ros::TimerEvent&) { tick(); });
        publishState();
    }

    ~SkidMergeNode()
    {
        if (merge_)
            merge_->finish(now());
    }

private:
    static double now() { return ros::Time::now().toSec(); }

    // ---- own keyframes: the payload and its descriptor are joined by keyframe id (either may come first)
    void uplink(const std_msgs::UInt8MultiArray::ConstPtr& m)
    {
        std::uint64_t id;
        try {
            id = merge::wire::payloadKeyframeId(m->data);
        } catch (const std::exception&) {
            ROS_WARN_THROTTLE(5, "[skid_merge %s] uplink payload without a keyframe id", robot_.c_str());
            return;
        }
        payloads_[id] = m->data;
        take(id);
    }
    void descriptor(const skid_msgs::CommergeDescriptor::ConstPtr& d)
    {
        if (d->robot_id != robot_)
            return;
        descriptors_[d->keyframe_id] = d;
        // this robot's origin as its keyframe node states it: the own row of the state carries it, as the
        // per-robot controller checks (epoch, origin stamp, map frame, pose reference "local_origin")
        if (!own_origin_ || own_origin_->origin_epoch != d->origin_epoch
            || own_origin_->origin_source_stamp != d->origin_source_stamp
            || own_origin_->local_map_frame != d->local_map_frame
            || own_origin_->pose_reference_mode != d->pose_reference_mode) {
            const bool first = !own_origin_;
            own_origin_ = d;
            if (!first)
                publishState();  // the own row changed
        }
        if (solid_)
            payloads_[d->keyframe_id] = merge::wire::posePayload(d->keyframe_id, poseMatrix(d->local_sensor_pose));
        take(d->keyframe_id);
    }
    void take(std::uint64_t id)
    {
        const auto p = payloads_.find(id);
        const auto d = descriptors_.find(id);
        if (p == payloads_.end() || d == descriptors_.end())
            return;
        if (!d->second->local_map_frame.empty())
            merge_->local_map_frames[robot_] = d->second->local_map_frame;
        if (rssi_ && !have_level_)
            ROS_WARN_THROTTLE(10, "[skid_merge %s] no anchor level yet: keyframe sent with %.1f dBm", robot_.c_str(),
                              level_dbm_);
        run([&] {
            merge_->ownKeyframe(d->second->source_stamp.toSec(), id, poseMatrix(d->second->local_sensor_pose), p->second,
                                level_dbm_, arrival_dbm_,
                                solid_ ? std::vector<float>(d->second->solid_range.begin(), d->second->solid_range.end())
                                       : std::vector<float>());
        });
        payloads_.erase(p);
        // the descriptor is kept: a teammate's guided registration may ask for this keyframe's scan later
        while (payloads_.size() > 256) payloads_.erase(payloads_.begin());
    }
    void link(const skid_rf_sim::SionnaLinkObservation::ConstPtr& m)
    {
        if ((before_join_ || join_close_) && m->rx_id == robot_ && m->tx_id != anchor_id_ && m->status == "VALID"
            && std::find(fleet_.begin(), fleet_.end(), m->tx_id) != fleet_.end()) {  // a teammate's radio, as measured
            const double stamp = m->source_stamp.toSec(), dbm = m->simulated_rx_power_dbm;
            const std::string mate = m->tx_id;
            run([&] { merge_->mateLevel(mate, stamp, dbm, now()); });
            return;
        }
        if (m->rx_id != robot_ || m->tx_id != anchor_id_ || m->tx_source_type != "fixed_anchor" || m->status != "VALID")
            return;
        if (std::find(rssi_models_.begin(), rssi_models_.end(), m->backend) == rssi_models_.end()) {
            ROS_WARN_ONCE("[skid_merge %s] anchor levels of backend %s are not a function of distance: not used",
                          robot_.c_str(), m->backend.c_str());
            return;
        }
        level_dbm_ = m->simulated_rx_power_dbm;
        have_level_ = true;
    }

    // SKID_MEET_DIRECT: the level the arrival rule reads (rf_arrival_sample_v1 rssi_dbm of the configured anchor);
    // once a height-corrected sample has come, the as-measured ones are no longer taken
    void arrivalSample(const std::string& data, bool corrected)
    {
        if (!corrected && arrival_corrected_)
            return;
        Json::Value v;
        Json::CharReaderBuilder b;
        std::string error;
        std::istringstream in(data);
        if (!Json::parseFromStream(b, in, &v, &error) || !v["rssi_dbm"].isNumeric())
            return;
        if (v["rf_source_id"].isString() && v["rf_source_id"].asString() != anchor_id_)
            return;
        const double dbm = v["rssi_dbm"].asDouble();
        if (!std::isfinite(dbm))
            return;
        arrival_dbm_ = dbm;
        arrival_corrected_ = arrival_corrected_ || corrected;
    }

    // ---- own dense scans, from the keyframe node's scan cache
    void askOwnScan(std::uint64_t k, std::function<void(const std::vector<Eigen::Vector3f>*)> done)
    {
        const auto d = descriptors_.find(k);
        if (d == descriptors_.end()) {
            done(nullptr);
            return;
        }
        // every identity field the keyframe node matches, the origin source stamp included (without it every own
        // scan came back unavailable and no guided check had points)
        const auto q = skid_slam::ros1::ownScanRequest(*d->second, next_request_++, robot_, ros::Time::now());
        own_scans_[q.request_id] = {now(), std::move(done)};
        scan_req_.publish(q);
    }
    void scanResponse(const skid_msgs::CommergeScanResponse::ConstPtr& m)
    {
        const auto it = own_scans_.find(m->request_id);
        if (it == own_scans_.end() || m->robot_id != robot_)
            return;
        auto done = std::move(it->second.second);
        own_scans_.erase(it);
        if (!m->available) {
            run([&] { done(nullptr); });
            return;
        }
        const auto pts = solid_ ? thinned(cloudPoints(m->cloud), 0.5) : cloudPoints(m->cloud);
        run([&] { done(&pts); });
    }

    // ---- the link
    void send(const std::string& to, const std::string& type, const std::shared_ptr<const void>& payload)
    {
        Bytes b;
        std::string name;
        if (type == "keyframe") {
            b = merge::wire::encode(*std::static_pointer_cast<const merge::KeyframeMsg>(payload));
            name = "keyframe";
        } else if (type == "transform") {
            b = merge::wire::encode(*std::static_pointer_cast<const merge::TransformMsg>(payload));
            name = "transform";
        } else if (type == "scan_request") {
            b = merge::wire::encode(*std::static_pointer_cast<const merge::ScanRequestMsg>(payload));
            name = "scan_req_to_" + to;
        } else if (type == "scan_response") {
            b = merge::wire::encode(*std::static_pointer_cast<const merge::ScanResponseMsg>(payload));
            name = "scan_resp_to_" + to;
        } else if (type == "kf_pose") {
            b = merge::wire::encode(*std::static_pointer_cast<const merge::KfPoseBatchMsg>(payload));
            name = "kf_pose_to_" + to;
        } else if (type == "kf_pose_ack") {
            b = merge::wire::encode(*std::static_pointer_cast<const merge::KfPoseAckMsg>(payload));
            name = "kf_pose_ack_to_" + to;
        } else if (type == "meet_state") {
            b = merge::wire::encode(*std::static_pointer_cast<const merge::MeetStateMsg>(payload));
            name = "meet_state";
        } else {
            ROS_ERROR("[skid_merge %s] no outbox topic for %s", robot_.c_str(), type.c_str());
            return;
        }
        const auto pub = out_.find(name);
        if (pub == out_.end()) {
            ROS_ERROR("[skid_merge %s] no outbox topic %s", robot_.c_str(), name.c_str());
            return;
        }
        pub->second.publish(bytesMsg(std::move(b)));
    }
    void inbox(const std::string& from, const std::string& type, const Bytes& data)
    {
        skid_slam::link::Message m;
        m.from = from;
        m.to = robot_;
        m.type = type;
        m.bytes = data.size();
        try {
            if (type == "keyframe") {
                const auto k = merge::wire::decodeKeyframe(data);
                m.payload = k;
                std_msgs::String level;
                std::ostringstream text;
                text.precision(12);
                text << "{\"schema\":\"mate_anchor_level_v1\",\"robot\":\"" << from << "\",\"stamp_s\":" << k->stamp
                     << ",\"level_dbm\":" << merge::mateArrivalLevel(*k) << "}";
                level.data = text.str();
                mate_level_.publish(level);
            }
            else if (type == "transform") m.payload = merge::wire::decodeTransform(data);
            else if (type == "scan_request") m.payload = merge::wire::decodeScanRequest(data);
            else if (type == "kf_pose") m.payload = merge::wire::decodeKfPoseBatch(data);
            else if (type == "kf_pose_ack") m.payload = merge::wire::decodeKfPoseAck(data);
            else if (type == "meet_state") m.payload = merge::wire::decodeMeetState(data);
            else m.payload = merge::wire::decodeScanResponse(data);
        } catch (const std::exception& e) {
            ROS_WARN("[skid_merge %s] %s from %s dropped: %s", robot_.c_str(), type.c_str(), from.c_str(), e.what());
            return;
        }
        const double t = now();
        m.sent = t;
        run([&] { merge_->receive(m, t); });
    }

    // ---- once a second: scans that did not come back, the state
    void tick()
    {
        const double t = now();
        for (auto it = own_scans_.begin(); it != own_scans_.end();) {
            if (t - it->second.first > own_scan_timeout_s_) {
                // logging only: the keyframe node gave no answer at all (neither the scan nor "unavailable")
                ROS_WARN_STREAM("[skid_merge " << robot_ << "] own scan request " << it->first
                                << " not answered by the keyframe node within " << own_scan_timeout_s_
                                << " s (counted unavailable; total " << ++own_scan_timeouts_ << ")");
                auto done = std::move(it->second.second);
                it = own_scans_.erase(it);
                run([&] { done(nullptr); });
            } else ++it;
        }
        run([&] { merge_->timeouts(t); });
    }

    // every call into the merge, then the state if the robot-frame graph changed
    template <typename F>
    void run(F&& f)
    {
        try {
            f();
        } catch (const std::exception& e) {
            ROS_FATAL("[skid_merge %s] %s", robot_.c_str(), e.what());
            ros::shutdown();
            return;
        }
        if (merge_->frameUpdates() != state_updates_)
            publishState();
    }

    void publishState()
    {
        state_updates_ = merge_->frameUpdates();
        const auto s = skid_slam::ros1::mergeState(robot_, fleet_.size(), merge_->frames(), merge_->local_map_frames,
                                                   own_origin_.get(), ros::Time::now());
        state_.publish(s);
    }

    ros::NodeHandle& nh_;
    std::string robot_, rf_config_, anchor_id_;
    std::vector<std::string> rssi_models_;
    bool before_join_ = false;  // SKID_MEET_BEFORE_JOIN
    bool rssi_ = true, have_level_ = false, arrival_level_ = false, arrival_corrected_ = false;
    std::optional<double> arrival_dbm_;  // SKID_MEET_DIRECT (~arrival_level); none before the first sample
    std::vector<std::string> fleet_;
    std::unique_ptr<merge::RobotMerge> merge_;
    std::map<std::string, ros::Publisher> out_;
    ros::Publisher scan_req_, state_, mate_level_, meet_registered_;
    std::vector<ros::Subscriber> subs_;
    ros::Timer timer_;
    std::map<std::uint64_t, Bytes> payloads_;
    bool solid_ = false;  // SKID_MATCHER=solid
    bool join_close_ = false;  // SKID_JOIN_CLOSE
    std::map<std::uint64_t, skid_msgs::CommergeDescriptor::ConstPtr> descriptors_;
    skid_msgs::CommergeDescriptor::ConstPtr own_origin_;  // the latest own descriptor (origin of the own row)
    std::map<std::uint64_t, std::pair<double, std::function<void(const std::vector<Eigen::Vector3f>*)>>> own_scans_;
    std::uint64_t next_request_ = 1, state_updates_ = ~0ull;
    double level_dbm_ = 0, own_scan_timeout_s_ = 15.0;
    std::uint64_t own_scan_timeouts_ = 0;
};

}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "skid_merge");
    ros::NodeHandle nh, pnh("~");
    try {
        SkidMergeNode node(nh, pnh);
        ros::spin();
    } catch (const std::exception& e) {
        ROS_FATAL("[skid_merge] %s", e.what());
        return 1;
    }
    return 0;
}
