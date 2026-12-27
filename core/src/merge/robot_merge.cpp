#include "skid_slam/merge/robot_merge.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

namespace skid_slam {
namespace merge {

Json::Value matrixJson(const Eigen::Matrix4d& M)
{
    Json::Value out(Json::arrayValue);
    for (int i = 0; i < 4; ++i) {
        Json::Value row(Json::arrayValue);
        for (int j = 0; j < 4; ++j) row.append(M(i, j));
        out.append(row);
    }
    return out;
}

Pose6D toPose6D(const Eigen::Matrix4d& T)
{
    Pose6D p;
    const Eigen::Matrix3d R = T.topLeftCorner<3, 3>();
    p.x = T(0, 3); p.y = T(1, 3); p.z = T(2, 3);
    p.roll = std::atan2(R(2, 1), R(2, 2));
    p.pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
    p.yaw = std::atan2(R(1, 0), R(0, 0));
    return p;
}

Eigen::Matrix4d toMatrix(const Pose6D& p)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.topLeftCorner<3, 3>() = (Eigen::AngleAxisd(p.yaw, Eigen::Vector3d::UnitZ())
                               * Eigen::AngleAxisd(p.pitch, Eigen::Vector3d::UnitY())
                               * Eigen::AngleAxisd(p.roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    T(0, 3) = p.x; T(1, 3) = p.y; T(2, 3) = p.z;
    return T;
}

Json::Value poseJson(const Pose6D& p)
{
    Json::Value v(Json::arrayValue);
    for (double x : {p.x, p.y, p.z, p.roll, p.pitch, p.yaw}) v.append(x);
    return v;
}

namespace {
Eigen::Matrix4d matrixOf(const Json::Value& e, const char* key)
{
    Eigen::Matrix4d X;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) X(i, j) = e[key][i][j].asDouble();
    return X;
}
}  // namespace

RobotMerge::RobotMerge(const MergeOptions& o, const std::vector<std::string>& fleet, const std::string& id,
                       Outbox outbox, OwnScan own_scan)
    : o_(o), fleet_(fleet), id_(id), outbox_(std::move(outbox)), own_scan_(std::move(own_scan)), close_pair_(o.close_pair)
{
    const auto self = std::find(fleet_.begin(), fleet_.end(), id_);
    if (self == fleet_.end())
        throw std::invalid_argument("robot " + id_ + " is not in the fleet");
    for (size_t i = 0; i < fleet_.size(); ++i) {
        const std::string f = "r" + std::to_string(i);  // robot number i: fleet[0] anchors the frames
        robot_of_fusion_[f] = fleet_[i];
        fusion_of_robot_[fleet_[i]] = f;
    }
    fusion_name_ = fusion_of_robot_.at(id_);

    std::vector<std::string> order{id_};
    for (const auto& r : fleet_)
        if (r != id_) order.push_back(r);
    WorkerOptions w = o_.worker;
    if (o_.full)
        w.crosses = true;
    worker_ = std::make_unique<CommergeppWorker>(w, order, o_.out_dir + "/events_" + id_ + ".jsonl");
    fusion_log_.open(o_.out_dir + "/fusion_" + id_ + ".jsonl");
    if (o_.graph_log)
        graph_log_.open(o_.out_dir + "/graph_" + id_ + ".jsonl");

    MapFusionConfig cfg;
    cfg.robot_id = fusion_name_;
    cfg.robot_initial = "r0";
    cfg.matching = "symmetric";
    cfg.pcm_matrix_dir = o_.out_dir;
    cfg.robot_graph_noise = o_.robot_graph_noise;
    cfg.pcm_max_rotation_deg = o_.pcm_max_rotation_deg;
    MapFusion::Callbacks cb;
    cb.map_transform = [this](const Pose6D& p) {
        Json::Value v;
        v["event"] = "map_transform";
        v["replay_time"] = now_;
        v["T_map_odom"] = poseJson(p);
        fusion_log_ << json(v) << "\n";
    };
    cb.robot_transform = [this](const std::string& other, const Pose6D& p) {
        Json::Value v;
        v["event"] = "estimate";
        v["replay_time"] = now_;
        v["other"] = robot_of_fusion_.at(other);
        v["T_other_this"] = poseJson(p);
        own_estimates_.insert(robot_of_fusion_.at(other));
        auto m = std::make_shared<TransformMsg>(TransformMsg{fusion_name_, other, p});
        MapFusion::Covariance6 cov;
        if (fusion_ && fusion_->reportedCovariance(other, cov)) {
            m->covariance = cov;
            for (int i = 0; i < 6; ++i) v["sigma"].append(std::sqrt(cov(i, i)));  // rotation (rad), translation (m)
        }
        fusion_log_ << json(v) << "\n";
        if (o_.backend)
            outbox_.broadcast("transform", kTransformBytes + (m->covariance ? kTransformCovarianceBytes : 0), now_, m);
    };
    cb.log = [this](bool debug, const std::string& text) {
        if (debug) return;
        Json::Value v;
        v["event"] = "log";
        v["replay_time"] = now_;
        v["text"] = text;
        fusion_log_ << json(v) << "\n";
    };
    // the robot-frame graph after each optimization: a "frames" line in fusion_<robot>.jsonl (always; a few per
    // run), with graph_log also in graph_<robot>.jsonl plus node_update records
    cb.frame_graph = [this](const MapFusion::FrameGraph& g) { onFrameGraph(g); };
    fusion_ = std::make_unique<MapFusion>(cfg, cb);
}

RobotMerge::~RobotMerge()
{
    dropHeldCross("no_verdict", now_);
}

void RobotMerge::onFrameGraph(const MapFusion::FrameGraph& g)
{
    // robot frames in this robot's frame (MapFusion's are in robot 0's), edges as factors
    const int own = fusion_name_.back() - '0';
    if (!g.frames.count(own))
        return;
    // Only robots that a chain of edges ties to this one. The graph may also hold a group of others joined among
    // themselves (four robots or more); nothing measures where that group is, its frames are the optimizer's start.
    std::set<int> tied{own};
    for (size_t before = 0; before != tied.size();) {
        before = tied.size();
        for (const auto& e : g.edges)
            if (tied.count(e.a) || tied.count(e.b)) {
                tied.insert(e.a);
                tied.insert(e.b);
            }
    }
    const Eigen::Matrix4d inv_own = toMatrix(g.frames.at(own)).inverse();
    Json::Value v;
    v["type"] = "frames";
    v["replay_time"] = now_;
    for (const auto& [n, p] : g.frames)
        if (tied.count(n))
            v["frames"][robot_of_fusion_.at("r" + std::to_string(n))] = poseJson(toPose6D(inv_own * toMatrix(p)));
    v["edges"] = Json::Value(Json::arrayValue);
    for (const auto& e : g.edges) {
        Json::Value x;
        x["type"] = "robot_frame";
        x["a"] = robot_of_fusion_.at("r" + std::to_string(e.a));
        x["b"] = robot_of_fusion_.at("r" + std::to_string(e.b));
        x["T_a_b"] = poseJson(e.T_a_b);
        x["own"] = e.own;
        x["status"] = "accepted";
        v["edges"].append(x);
    }
    v["event"] = "frames";
    fusion_log_ << json(v) << "\n";
    std::map<std::string, Eigen::Matrix4d> frame;
    for (const auto& [n, p] : g.frames)
        if (tied.count(n))
            frame[robot_of_fusion_.at("r" + std::to_string(n))] = inv_own * toMatrix(p);
    frames_ = frame;
    ++frame_updates_;
    if (!o_.graph_log)
        return;
    v.removeMember("event");
    graph_log_ << json(v) << "\n";
    // node_update: the held keyframes whose pose in this robot's frame (owner's frame placed by this optimization x
    // pose_local) moved > 1 cm since last written (pose_local itself is fixed)
    for (const auto& [key, last] : node_map_) {
        const auto f = frame.find(key.first);
        if (f == frame.end())
            continue;
        const Eigen::Matrix4d& L = local_pose_.at(key);
        const Eigen::Matrix4d P = f->second * L;
        if (last.has_value() && (P.topRightCorner<3, 1>() - last->topRightCorner<3, 1>()).norm() <= 0.01)
            continue;
        node_map_[key] = P;
        Json::Value u;
        u["type"] = "node_update";
        u["replay_time"] = now_;
        u["id"] = Json::UInt64(key.second);
        u["owner"] = key.first;
        u["pose_local"] = matrixJson(L);
        u["pose_map"] = matrixJson(P);
        graph_log_ << json(u) << "\n";
    }
}

// graph log: a keyframe the robot holds (own or a teammate's), in its owner's local frame; the frames records place
// every owner's frame in this robot's frame after each optimization
void RobotMerge::graphNode(const std::string& owner, std::uint64_t k, double t)
{
    if (!o_.graph_log)
        return;
    const auto it = local_pose_.find({owner, k});
    if (it == local_pose_.end())
        return;
    Json::Value v;
    v["type"] = "node";
    v["replay_time"] = t;
    v["id"] = Json::UInt64(k);
    v["owner"] = owner;
    v["own"] = owner == id_;
    v["pose_local"] = matrixJson(it->second);
    graph_log_ << json(v) << "\n";
    const auto last = last_node_.find(owner);
    if (last != last_node_.end()) {
        Json::Value e;
        e["type"] = "edge";
        e["kind"] = "odometry";
        e["status"] = "accepted";
        e["replay_time"] = t;
        e["from"] = Json::Value(Json::arrayValue);
        e["from"].append(owner); e["from"].append(Json::UInt64(last->second));
        e["to"] = Json::Value(Json::arrayValue);
        e["to"].append(owner); e["to"].append(Json::UInt64(k));
        graph_log_ << json(e) << "\n";
    }
    last_node_[owner] = k;
    node_map_[{owner, k}] = std::nullopt;
}

// inter-robot loops from the worker's events: a pair's hypotheses (in the PCM clique: pending until the join, then
// accepted; out of it: pcm_rejected), RSSI rejections, registrations that did not fit
void RobotMerge::graphLoops(const Json::Value& e, double t)
{
    if (!o_.graph_log)
        return;
    const std::string ev = e["event"].asString();
    auto edge = [&](const Json::Value& h, const std::string& status, const std::string& kind) {
        Json::Value x;
        x["type"] = "edge";
        x["kind"] = kind;
        x["status"] = status;
        x["replay_time"] = t;
        x["from"] = Json::Value(Json::arrayValue);
        x["from"].append(h["target_robot_id"]); x["from"].append(h["target_keyframe_id"]);
        x["to"] = Json::Value(Json::arrayValue);
        x["to"].append(h["source_robot_id"]); x["to"].append(h["source_keyframe_id"]);
        x["T_target_source"] = h["T"];
        x["fit"] = h["fit"];
        graph_log_ << json(x) << "\n";
    };
    if (ev == "pair" || ev == "join") {
        std::set<int> clique;
        if (ev == "pair")
            for (const auto& c : e["clique"]) clique.insert(c.asInt());
        int i = 0;
        for (const auto& h : e["hypotheses"]) {
            const bool in = ev == "join" || clique.count(i);
            edge(h, ev == "join" ? "accepted" : in ? "pending" : "pcm_rejected", "inter_robot_loop");
            ++i;
        }
    } else if (ev == "rssi_rejected") {
        edge(e, "rssi_rejected", "inter_robot_loop");
    } else if (ev == "region") {
        for (const auto& h : e["registrations"])
            if (!h["hypothesis"].asBool())
                edge(h, h.get("rssi_rejected", false).asBool() ? "rssi_rejected" : "fit_rejected", "inter_robot_loop");
    }
}

// full: one of this robot's crosses into the SKiD PCM
void RobotMerge::addCross(const Json::Value& e, double t)
{
    const std::string target = e["target_robot_id"].asString(), source = e["source_robot_id"].asString();
    const bool own_target = target == id_, own_source = source == id_;
    if (own_target == own_source || !fusion_of_robot_.count(target) || !fusion_of_robot_.count(source))
        return;  // a cross between two teammates: Commerge++'s, not this robot's loop
    const Eigen::Matrix4d T = matrixOf(e, "T");  // target kf <- source kf
    MapFusion::InterRobotLoop l;
    l.other = fusion_of_robot_.at(own_target ? source : target);
    l.own_index = (own_target ? e["target_keyframe_id"] : e["source_keyframe_id"]).asInt();
    l.other_index = (own_target ? e["source_keyframe_id"] : e["target_keyframe_id"]).asInt();
    l.own_pose = toPose6D(own_target ? matrixOf(e, "X_target") : matrixOf(e, "X_source"));
    l.other_pose = toPose6D(own_target ? matrixOf(e, "X_source") : matrixOf(e, "X_target"));
    if (o_.intra) {  // SKID_INTRA_LOOP: the keyframes' current (loop-corrected) poses, not the worker's raw ones
        const auto own_now = local_pose_.find({id_, (std::uint64_t)l.own_index});
        const auto other_now = local_pose_.find({own_target ? source : target, (std::uint64_t)l.other_index});
        if (own_now != local_pose_.end()) l.own_pose = toPose6D(own_now->second);
        if (other_now != local_pose_.end()) l.other_pose = toPose6D(other_now->second);
    }
    l.T_otherkf_ownkf = toPose6D(own_target ? Eigen::Matrix4d(T.inverse()) : T);
    l.noise_variance = 0.01f;  // every cross alike (Commerge++ weighs them alike above its fit floor)
    l.rot_sigma_rad = o_.loop_rot_sigma_rad;
    l.trans_sigma_m = o_.loop_trans_sigma_m;
    now_ = t;
    const auto v = fusion_->addInterRobotLoop(l);
    const std::string other = own_target ? source : target;
    if (e.get("source", "").asString() == "meet_proximity") {  // meet_register: this meeting's hypotheses
        const auto open = proximity_.find(other);
        if (open != proximity_.end()) {
            ++open->second.crosses;
            open->second.pcm_updated = open->second.pcm_updated || v.updated;
        }
    }
    auto& ids = loop_cross_[other];
    ids.push_back(e["cross_id"].asInt());
    Json::Value x;
    x["type"] = "pcm";
    x["replay_time"] = t;
    x["other"] = other;
    x["cross_id"] = e["cross_id"];
    x["commerge_stage"] = e["stage"];
    x["guided"] = e["guided"];
    x["pcm_ran"] = v.pcm_ran;
    x["updated"] = v.updated;
    x["loops"] = Json::Value(Json::arrayValue);
    for (int id : ids) x["loops"].append(id);
    x["accepted"] = Json::Value(Json::arrayValue);
    for (int i : v.accepted)
        if (i >= 0 && i < (int)ids.size()) x["accepted"].append(ids[i]);
    if (o_.graph_log)
        graph_log_ << json(x) << "\n";
    x.removeMember("type");
    x["event"] = "pcm";
    fusion_log_ << json(x) << "\n";
}

// full: the cross waiting for its verdict is not used; an own one is logged
void RobotMerge::dropHeldCross(const std::string& reason, double t)
{
    if (!held_cross_)
        return;
    const Json::Value e = *held_cross_;
    held_cross_.reset();
    const std::string target = e["target_robot_id"].asString(), source = e["source_robot_id"].asString();
    if ((target == id_) == (source == id_))
        return;  // never this robot's loop
    Json::Value x;
    x["event"] = "cross_dropped";
    x["replay_time"] = t;
    x["other"] = target == id_ ? source : target;
    x["cross_id"] = e["cross_id"];
    x["commerge_stage"] = e["stage"];
    x["source"] = e["source"];
    x["reason"] = reason;
    fusion_log_ << json(x) << "\n";
}

// the worker's events: joins / crosses go to MapFusion, scans it wants are served (own) or asked over the link
void RobotMerge::sync(double t)
{
    for (const auto& e : worker_->sync(t)) {
        const std::string ev = e["event"].asString();
        graphLoops(e, t);
        if (const auto both = guidedPoints(e)) {
            auto& g = health_["guided"][e["target_robot_id"].asString() + "-" + e["source_robot_id"].asString()];
            g["checks"] = g.get("checks", 0).asUInt64() + 1;
            g["with_points"] = g.get("with_points", 0).asUInt64() + (*both ? 1 : 0);
            healthChanged();
        }
        if (ev == "join") {
            // T = T_target_source of the joined pair (the worker's pose graph after the join)
            const std::string target = e["target_robot_id"].asString(), source = e["source_robot_id"].asString();
            if (!fusion_of_robot_.count(target) || !fusion_of_robot_.count(source) || target == source)
                continue;
            const Eigen::Matrix4d T = matrixOf(e, "T");
            now_ = t;
            if (o_.full)
                continue;  // full: the frame transform comes from SKiD's PCM over the crosses
            if (source == id_)
                fusion_->addPairwiseEstimate(fusion_of_robot_.at(target), toPose6D(T));
            else if (target == id_)
                fusion_->addPairwiseEstimate(fusion_of_robot_.at(source), toPose6D(T.inverse()));
            else  // two teammates joined in this robot's worker: kept here, not shared (only own estimates are)
                fusion_->addRobotTransform(fusion_of_robot_.at(source), fusion_of_robot_.at(target), toPose6D(T));
        } else if (ev == "cross" && o_.full) {
            // A pair joined on both sides: Commerge++ gates the cross against its graph at once and says so in the
            // cross_verdict that follows. The cross waits for it; a rejected one never enters the PCM.
            if (e["stage"].asString() == "after_join") {
                dropHeldCross("no_verdict", t);  // the verdict of the one before never came
                held_cross_ = e;
            } else {
                addCross(e, t);  // before the join there is no verdict yet (it comes with the join): used at once
            }
        } else if (ev == "cross_verdict" && o_.full) {
            if (held_cross_ && (*held_cross_)["cross_id"] == e["cross_id"]) {
                if (e["accepted"].asBool()) {
                    const Json::Value cross = *held_cross_;
                    held_cross_.reset();
                    addCross(cross, t);
                } else {
                    dropHeldCross(e["gate"].asString(), t);
                }
            }
            if (o_.graph_log) {
                Json::Value x;
                x["type"] = "commerge_verdict";
                x["replay_time"] = t;
                x["cross_id"] = e["cross_id"];
                x["accepted"] = e["accepted"];
                x["gate"] = e["gate"];
                graph_log_ << json(x) << "\n";
            }
        } else if (ev == "meet_proximity") {  // meet_register: the worker's episode closed (or was not tried)
            meetRegistered(e["source_robot_id"].asString(), e, t);
        } else if (ev == "scans_wanted") {
            std::vector<std::pair<std::string, std::uint64_t>> own;
            for (const auto& q : e["scans"]) {
                const std::string owner = q[0].asString();
                const std::uint64_t k = q[1].asUInt64();
                health_["owners"][owner]["asked"] = health_["owners"][owner].get("asked", 0).asUInt64() + 1;
                if (owner == id_) own.emplace_back(owner, k);
                else if (!fusion_of_robot_.count(owner)) { worker_->scan(owner, k, nullptr); scanAnswered(owner, nullptr); }
                else if (!asked_.count({owner, k})) {
                    asked_[{owner, k}] = t;
                    outbox_.send(owner, "scan_request", kScanRequestBytes, t,
                                 std::make_shared<ScanRequestMsg>(ScanRequestMsg{k}));
                }
            }
            // own scans: handed over at once (replay; one sync after all) or later (each followed by a sync)
            collecting_own_scans_ = true;
            for (const auto& [owner, k] : own) {
                own_scan_(k, [this, owner = owner, k = k](const std::vector<Eigen::Vector3f>* pts) {
                    scanAnswered(owner, pts);
                    worker_->scan(owner, k, pts);
                    if (!collecting_own_scans_)
                        sync(now_);
                });
            }
            collecting_own_scans_ = false;
            if (!own.empty())
                sync(t);
        }
    }
}

void RobotMerge::ownKeyframe(double t, std::uint64_t id, const Eigen::Matrix4d& T_local_sensor,
                             const std::vector<std::uint8_t>& payload, double level_dbm,
                             std::optional<double> arrival_dbm, const std::vector<float>& solid)
{
    now_ = t;
    Eigen::Matrix4d T_sent = T_local_sensor;
    if (o_.intra) {  // SKID_INTRA_LOOP: the pose as the intra loop closing corrects it now (raw kept for later ones)
        own_raw_[id] = {t, T_local_sensor};
        T_sent = correctionAt(t) * T_local_sensor;
    }
    local_pose_[{id_, id}] = T_sent;
    newest_[id_] = T_local_sensor.topRightCorner<3, 1>();
    if (o_.worker.rssi)
        worker_->level(id_, t, level_dbm, o_.level_1m, o_.anchor_id);
    if (arrival_dbm)
        worker_->arrival(id_, t, *arrival_dbm);
    if (!solid.empty())
        worker_->solid(id_, id, solid);
    worker_->keyframe(id_, t, payload);
    graphNode(id_, id, t);
    sync(t);
    auto m = std::make_shared<KeyframeMsg>(KeyframeMsg{id_, id, t, payload, level_dbm, T_sent, "", arrival_dbm, solid});
    const auto own_frame = local_map_frames.find(id_);
    if (own_frame != local_map_frames.end())
        m->local_map_frame = own_frame->second;
    outbox_.broadcast("keyframe", keyframeBytes(*m, o_.anchor_id), t, m);
}

void RobotMerge::receive(const link::Message& m, double at)
{
    now_ = at;
    if (m.type == "keyframe") {
        const auto& k = *std::static_pointer_cast<const KeyframeMsg>(m.payload);
        local_pose_[{k.robot, k.id}] = k.T_local_sensor;
        newest_[k.robot] = k.T_local_sensor.topRightCorner<3, 1>();
        const auto held = intra_held_.find({k.robot, k.id});
        if (held != intra_held_.end()) {  // a pose batch (always newer than the keyframe) came first
            local_pose_[{k.robot, k.id}] = held->second;
            intra_held_.erase(held);
        }
        if (!k.local_map_frame.empty())
            local_map_frames[k.robot] = k.local_map_frame;
        if (o_.worker.rssi)
            worker_->level(k.robot, k.stamp, k.level_dbm, o_.level_1m, o_.anchor_id);
        if (k.arrival_dbm)
            worker_->arrival(k.robot, k.stamp, *k.arrival_dbm);
        if (!k.solid.empty())
            worker_->solid(k.robot, k.id, k.solid);
        worker_->keyframe(k.robot, k.stamp, k.payload);
        graphNode(k.robot, k.id, at);
        sync(at);
        linkUp(m.from, at);
    } else if (m.type == "meet_state") {
        if (!o_.intra || !o_.intra_at_meetings || m.from == id_ || !fusion_of_robot_.count(m.from)) return;
        rememberPeerMeet(m.from, *std::static_pointer_cast<const MeetStateMsg>(m.payload), at);
        linkUp(m.from, at);
    } else if (m.type == "kf_pose") {
        const auto& b = *std::static_pointer_cast<const KfPoseBatchMsg>(m.payload);
        const char* rejected = nullptr;
        if (!o_.intra || m.from == id_ || !fusion_of_robot_.count(m.from) || b.robot != m.from)
            rejected = "disabled_or_wrong_owner";
        else if (o_.intra_at_meetings) {
            if (b.meeting) rememberPeerMeet(m.from, *b.meeting, at);
            const auto peer = peer_meet_.find(m.from);
            if (o_.intra_natural) {  // both in a natural-meeting episode, a pair episode not used for a batch yet
                const auto last = nat_applied_.find(m.from);
                if (b.seq > intra_applied_seq_[b.robot] &&  // (a re-sent copy is acked below, not gated again)
                    !intraNaturalAllowed(naturalOpen(at), nat_n_, b.meeting ? &*b.meeting : nullptr, at,
                                         last == nat_applied_.end() ? nullptr : &last->second))
                    rejected = "not_both_in_natural_meeting";
                else if (b.meeting && b.seq > intra_applied_seq_[b.robot])
                    nat_applied_[m.from] = NaturalPair{nat_n_, b.meeting->epoch};
            } else
            if (!intraMeetingPeerAllowed(gather_, meet_epoch_, gather_since_, b.meeting ? &*b.meeting : nullptr, at)
                || !intraMeetingPeerAllowed(gather_, meet_epoch_, gather_since_,
                                           peer == peer_meet_.end() ? nullptr : &peer->second, at))
                rejected = "not_both_gathered_in_epoch";
        }
        if (rejected) {
            Json::Value v;
            v["event"] = "intra_batch_rejected";
            v["mate"] = m.from;
            v["seq"] = Json::UInt64(b.seq);
            v["reason"] = rejected;
            if (b.meeting) {
                v["batch_epoch"] = Json::UInt64(b.meeting->epoch);
                v["sender_gather"] = b.meeting->gather;
                v["sender_stamp"] = b.meeting->stamp;
            }
            intraEvent(v, at);
            return;  // no ACK: the sender must retain these poses
        }
        auto& last = intra_applied_seq_[b.robot];
        Json::Value v;
        v["event"] = "intra_batch_applied";
        v["mate"] = b.robot;
        v["seq"] = Json::UInt64(b.seq);
        v["n"] = Json::UInt64(b.poses.size());
        v["bytes"] = Json::UInt64(kfPoseBatchBytes(b));
        if (b.meeting) {
            v["batch_epoch"] = Json::UInt64(b.meeting->epoch);
            v["sender_gather"] = b.meeting->gather;
            v["sender_stamp"] = b.meeting->stamp;
        }
        if (b.seq <= last) {  // a re-sent copy (our ack was lost): acked again, not applied
            outbox_.send(m.from, "kf_pose_ack", kKfPoseAckBytes, at, std::make_shared<KfPoseAckMsg>(KfPoseAckMsg{b.seq}));
            v["duplicate"] = true;
            intraEvent(v, at);
            return;
        }
        std::map<std::uint64_t, Eigen::Matrix4d> poses;
        std::uint64_t held = 0;
        for (const auto& [id, T] : b.poses) {
            if (local_pose_.count({b.robot, id}))
                poses[id] = T;
            else
                intra_held_[{b.robot, id}] = T, ++held;
        }
        v["held_for_later"] = Json::UInt64(held);
        applyPoses(b.robot, poses, at);
        last = b.seq;
        intraEvent(v, at);
        outbox_.send(m.from, "kf_pose_ack", kKfPoseAckBytes, at, std::make_shared<KfPoseAckMsg>(KfPoseAckMsg{b.seq}));
        linkUp(m.from, at);
    } else if (m.type == "kf_pose_ack") {
        const auto& a = *std::static_pointer_cast<const KfPoseAckMsg>(m.payload);
        const auto f = intra_inflight_.find(m.from);
        if (f != intra_inflight_.end() && f->second.seq == a.seq) {
            Json::Value v;
            v["event"] = "intra_batch_acked";
            v["mate"] = m.from;
            v["seq"] = Json::UInt64(a.seq);
            v["n"] = Json::UInt64(f->second.poses.size());
            v["delay_s"] = at - f->second.sent;
            intra_inflight_.erase(f);
            intraEvent(v, at);
        }
        linkUp(m.from, at);
    } else if (m.type == "scan_request") {
        const auto& q = *std::static_pointer_cast<const ScanRequestMsg>(m.payload);
        const std::string to = m.from;
        const std::uint64_t k = q.keyframe;
        own_scan_(k, [this, to, k, at](const std::vector<Eigen::Vector3f>* pts) {
            // answered at once (replay: at) or later (ROS: the time it was answered)
            const double t = std::max(at, now_);
            outbox_.send(to, "scan_response", scanResponseBytes(pts), t,
                         std::make_shared<ScanResponseMsg>(ScanResponseMsg{k, pts, nullptr}));
        });
    } else if (m.type == "scan_response") {
        const auto& q = *std::static_pointer_cast<const ScanResponseMsg>(m.payload);
        if (!asked_.erase({m.from, q.keyframe}))
            return;  // already answered as missing (timeout)
        scanAnswered(m.from, q.points);
        worker_->scan(m.from, q.keyframe, q.points);
        sync(at);
    } else if (m.type == "transform") {
        const auto& q = *std::static_pointer_cast<const TransformMsg>(m.payload);
        estimate_senders_.insert(m.from);
        Json::Value v;
        v["event"] = "received_estimate";
        v["replay_time"] = at;
        v["from"] = robot_of_fusion_.at(q.publisher);
        v["other"] = robot_of_fusion_.at(q.child);
        v["T_other_publisher"] = poseJson(q.T_child_publisher);
        if (q.covariance)
            for (int i = 0; i < 6; ++i) v["sigma"].append(std::sqrt((*q.covariance)(i, i)));
        fusion_log_ << json(v) << "\n";
        if (q.covariance)
            fusion_->addRobotTransform(q.publisher, q.child, q.T_child_publisher, *q.covariance);
        else
            fusion_->addRobotTransform(q.publisher, q.child, q.T_child_publisher);
        linkUp(m.from, at);
    }
}

// ------------------------------------------------------------------------------------------------ SKID_INTRA_LOOP
Eigen::Matrix4d RobotMerge::correctionAt(double stamp) const
{
    if (corrections_.empty())
        return Eigen::Matrix4d::Identity();
    // the correction of the last intra keyframe at or before the stamp (the first one before all of them)
    auto it = std::upper_bound(corrections_.begin(), corrections_.end(), stamp,
                               [](double s, const std::pair<double, Eigen::Matrix4d>& c) { return s < c.first; });
    if (it != corrections_.begin())
        --it;
    return it->second;
}

void RobotMerge::ownIntraCorrection(double t, const std::vector<std::pair<double, Eigen::Matrix4d>>& corrections)
{
    if (!o_.intra)
        return;
    now_ = t;
    corrections_ = corrections;
    std::map<std::uint64_t, Eigen::Matrix4d> moved;
    for (const auto& [id, raw] : own_raw_) {
        const Eigen::Matrix4d P = correctionAt(raw.first) * raw.second;
        const auto cur = local_pose_.find({id_, id});
        if (cur != local_pose_.end()) {
            const Eigen::Matrix4d d = cur->second.inverse() * P;
            const double turn = Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3, 3>())).angle();
            if (d.topRightCorner<3, 1>().norm() < o_.intra_min_move_m && turn < o_.intra_min_turn_rad)
                continue;
        }
        moved[id] = P;
    }
    Json::Value v;
    v["event"] = "intra_correction";
    v["intra_keyframes"] = Json::UInt64(corrections.size());
    v["moved"] = Json::UInt64(moved.size());
    if (!corrections.empty())
        v["T_map_odom_latest"] = matrixJson(corrections.back().second);
    intraEvent(v, t);
    if (moved.empty())
        return;
    applyPoses(id_, moved, t);
    for (const auto& mate : fleet_)
        if (mate != id_)
            for (const auto& [id, P] : moved) intra_pending_[mate][id] = P;  // the latest pose per keyframe
}

void RobotMerge::applyPoses(const std::string& owner, const std::map<std::uint64_t, Eigen::Matrix4d>& poses, double t)
{
    if (poses.empty())
        return;
    std::map<int, Pose6D> p6;
    for (const auto& [id, T] : poses) {
        local_pose_[{owner, id}] = T;
        p6[(int)id] = toPose6D(T);
    }
    now_ = t;
    const auto redone = fusion_->updateKeyframePoses(fusion_of_robot_.at(owner), p6);
    Json::Value v;
    v["event"] = "intra_poses_applied";
    v["owner"] = owner;
    v["n"] = Json::UInt64(poses.size());
    v["reestimated"] = Json::Value(Json::arrayValue);
    for (const auto& r : redone) v["reestimated"].append(robot_of_fusion_.at(r));
    fusion_log_ << json([&] { Json::Value x = v; x["replay_time"] = t; return x; }()) << "\n";
}

// A message from `mate` arrived, so the link to it is up: send it the pending poses (one batch in flight; a batch not
// acked within intra_ack_timeout_s goes back into the pending poses, under the newer ones).
void RobotMerge::linkUp(const std::string& mate, double t)
{
    if (!o_.intra || mate == id_ || !fusion_of_robot_.count(mate))
        return;
    if (o_.intra_at_meetings) {
        const auto peer = peer_meet_.find(mate);
        if (o_.intra_natural) {
            const auto last = nat_sent_.find(mate);
            if (!intraNaturalAllowed(naturalOpen(t), nat_n_, peer == peer_meet_.end() ? nullptr : &peer->second, t,
                                     last == nat_sent_.end() ? nullptr : &last->second)) return;
        } else
        if (!intraMeetingPeerAllowed(gather_, meet_epoch_, gather_since_,
                                    peer == peer_meet_.end() ? nullptr : &peer->second, t)) return;
    }
    auto f = intra_inflight_.find(mate);
    if (f != intra_inflight_.end()) {
        if (o_.intra_at_meetings || t - f->second.sent < o_.intra_ack_timeout_s)
            return;  // meetings: one batch per teammate in flight; an unacked one waits for the next meeting
        auto& pending = intra_pending_[mate];
        for (const auto& [id, P] : f->second.poses) pending.emplace(id, P);  // newer pending poses stay
        Json::Value v;
        v["event"] = "intra_batch_timeout";
        v["mate"] = mate;
        v["seq"] = Json::UInt64(f->second.seq);
        intraEvent(v, t);
        intra_inflight_.erase(f);
    }
    auto& pending = intra_pending_[mate];
    if (pending.empty())
        return;
    if (o_.intra_at_meetings && !o_.intra_natural) {  // one batch per teammate per meeting
        const auto e = intra_sent_epoch_.find(mate);
        if (!intraMeetingBatchAllowed(gather_, meet_epoch_, e == intra_sent_epoch_.end() ? nullptr : &e->second, true))
            return;
    }
    const auto last = intra_last_sent_.find(mate);
    if (last != intra_last_sent_.end() && t - last->second < o_.intra_batch_period_s)
        return;
    auto b = std::make_shared<KfPoseBatchMsg>();
    b->robot = id_;
    b->seq = ++intra_seq_;
    if (o_.intra_at_meetings) {
        b->meeting = ownMeetMessage(t);
        intra_sent_epoch_[mate] = meet_epoch_;  // only consume the quota after the period check
        if (o_.intra_natural) nat_sent_[mate] = NaturalPair{nat_n_, peer_meet_.at(mate).epoch};
    }
    for (const auto& [id, P] : pending) b->poses.emplace_back(id, P);
    InFlight fl;
    fl.seq = b->seq;
    fl.sent = t;
    fl.poses.swap(pending);  // the table for this teammate is cleared
    intra_inflight_[mate] = std::move(fl);  // also retain meeting batches until actually acknowledged
    intra_last_sent_[mate] = t;
    const auto bytes = kfPoseBatchBytes(*b);
    Json::Value v;
    v["event"] = "intra_batch_sent";
    v["mate"] = mate;
    v["seq"] = Json::UInt64(b->seq);
    v["n"] = Json::UInt64(b->poses.size());
    v["bytes"] = Json::UInt64(bytes);
    if (o_.intra_at_meetings) {
        const auto& peer = peer_meet_.at(mate);
        v["peer_epoch"] = Json::UInt64(peer.epoch);
        v["peer_gather"] = peer.gather;
        v["peer_stamp"] = peer.stamp;
        v["peer_age_s"] = t - peer.stamp;
    }
    intraEvent(v, t);
    outbox_.send(mate, "kf_pose", bytes, t, b);
}

void RobotMerge::meetState(bool gather, std::uint64_t epoch, double t)
{
    if (o_.intra_natural) return;  // the scheduled gather does not gate (naturalMeeting does)
    if (!o_.intra || (gather == gather_ && epoch == meet_epoch_))
        return;
    const bool ended = gather_ && (!gather || epoch != meet_epoch_);
    if (ended && o_.intra_at_meetings) {  // the meeting is over: unacked batches wait for the next one
        for (auto f = intra_inflight_.begin(); f != intra_inflight_.end();) {
            auto& pending = intra_pending_[f->first];
            for (const auto& [id, P] : f->second.poses) pending.emplace(id, P);  // newer pending poses stay
            Json::Value v;
            v["event"] = "intra_batch_unacked";
            v["mate"] = f->first;
            v["seq"] = Json::UInt64(f->second.seq);
            v["n"] = Json::UInt64(f->second.poses.size());
            intraEvent(v, t);
            f = intra_inflight_.erase(f);
        }
    }
    if (gather && (!gather_ || epoch != meet_epoch_)) gather_since_ = t;
    gather_ = gather;
    meet_epoch_ = epoch;
    Json::Value v;
    v["event"] = "intra_meet_state";
    v["gather"] = gather;
    intraEvent(v, t);
    if (o_.intra_at_meetings) publishMeetState(t);
}

MeetStateMsg RobotMerge::ownMeetMessage(double t)
{
    if (o_.intra_natural) return MeetStateMsg{nat_n_, ++meet_seq_, t, naturalOpen(t)};
    return MeetStateMsg{meet_epoch_, ++meet_seq_, t, gather_};
}

void RobotMerge::naturalMeeting(double t)
{
    if (!o_.intra || !o_.intra_at_meetings || !o_.intra_natural) return;
    ++nat_n_;
    nat_until_ = t + o_.intra_natural_window_s;
    nat_closed_ = false;
    Json::Value v;
    v["event"] = "intra_natural_meeting";
    v["n"] = Json::UInt64(nat_n_);
    v["until"] = nat_until_;
    intraEvent(v, t);
    publishMeetState(t);
}

void RobotMerge::proximityMeeting(const std::string& mate, std::uint32_t n, double t)
{
    Json::Value v;
    v["event"] = "meet_proximity";
    v["meeting"] = n;
    v["target_robot_id"] = id_;
    v["source_robot_id"] = mate;
    v["stamp"] = t;
    v["result"] = "not_attempted";
    ProximityMeeting m;
    m.n = n;
    m.t0 = t;
    m.frame_updates0 = frame_updates_;
    const auto f = frames_.find(mate);
    if (f != frames_.end()) {
        m.had_frame = true;
        m.T0 = f->second;
    }
    proximity_[mate] = m;
    const bool on = n >= kBeforeJoin ? o_.meet_before_join : o_.meet_register;
    if (!on || mate == id_ || !fusion_of_robot_.count(mate)) {
        v["reason"] = !on ? "off" : "unknown_teammate";
        worker_->note(v, t);
        meetRegistered(mate, v, t);
        return;
    }
    now_ = t;
    worker_->proximity(mate, t, n);
    sync(t);  // registrations (and the report, when none passed the fit); the dense check's scans are asked for
}

// one report per request: the worker's closing event + what the back end made of the episode
void RobotMerge::meetRegistered(const std::string& mate, Json::Value v, double t)
{
    const auto open = proximity_.find(mate);
    if (open == proximity_.end() || open->second.n != v.get("meeting", 0).asUInt()) return;  // an older request's
    const ProximityMeeting m = open->second;
    proximity_.erase(open);
    v["crosses"] = Json::UInt64(m.crosses);        // hypotheses handed to the back end's PCM (full)
    v["pcm_updated"] = m.pcm_updated;              // the frame transform to the teammate was estimated again
    v["frame_updates"] = Json::UInt64(frame_updates_ - m.frame_updates0);
    v["seconds"] = t - m.t0;
    const auto f = frames_.find(mate);
    if (m.had_frame && f != frames_.end()) {
        const Eigen::Matrix4d D = m.T0.inverse() * f->second;
        v["transform_change_m"] = D.topRightCorner<3, 1>().norm();
        v["transform_change_deg"] =
            std::acos(std::max(-1.0, std::min(1.0, (D.topLeftCorner<3, 3>().trace() - 1.0) / 2.0))) * 180.0 / M_PI;
    }
    v["frame_known"] = f != frames_.end();
    Json::Value note = v;
    note["event"] = "meet_registered";
    worker_->note(note, t);
    if (meet_registered_ && m.n < kBeforeJoin) meet_registered_(v);  // the coop node knows its own meetings only
}

bool RobotMerge::pairDone(const std::string& mate) const
{
    if (own_estimates_.count(mate)) return true;
    if (!frames_.count(mate)) return false;
    if (!own_estimates_.empty()) return true;
    for (const auto& s : estimate_senders_)
        if (s != mate) return true;
    return false;
}

void RobotMerge::mateLevel(const std::string& mate, double stamp, double dbm, double t)
{
    if (mate == id_ || !fusion_of_robot_.count(mate)) return;
    if (o_.worker.join_close)
        worker_->mateLevel(mate, stamp, dbm, o_.level_1m);
    if (!o_.meet_before_join) return;
    const auto own = newest_.find(id_), its = newest_.find(mate);
    if (own == newest_.end() || its == newest_.end()) return;  // none of its keyframes has come over the link yet
    // Two robots that have not moved give the same registration again: no new evidence, and the PCM, which asks for two
    // agreeing registrations, must not get one of them twice.
    const auto last = tried_at_.find(mate);
    const bool new_ground = last == tried_at_.end() || (own->second - last->second.first).norm() >= o_.close_pair.new_ground_m
                            || (its->second - last->second.second).norm() >= o_.close_pair.new_ground_m;
    if (!close_pair_.sample(mate, stamp, dbm, pairDone(mate), new_ground)) return;
    tried_at_[mate] = {own->second, its->second};
    const std::uint32_t n = kBeforeJoin + ++before_join_n_;
    Json::Value v;
    v["event"] = "close_pair";
    v["stamp"] = stamp;
    v["target_robot_id"] = id_;
    v["source_robot_id"] = mate;
    v["meeting"] = n;
    v["attempt"] = Json::UInt64(close_pair_.attempts(mate));
    v["median_dbm"] = close_pair_.medianDbm(mate);
    worker_->note(v, t);
    proximityMeeting(mate, n, t);
}

void RobotMerge::publishMeetState(double t)
{
    meet_last_sent_ = t;
    outbox_.broadcast("meet_state", kMeetStateBytes, t, std::make_shared<MeetStateMsg>(ownMeetMessage(t)));
}

void RobotMerge::rememberPeerMeet(const std::string& mate, const MeetStateMsg& state, double t)
{
    if (!std::isfinite(state.stamp) || state.stamp > t || t - state.stamp > kMeetStateMaxAgeS) return;
    const auto old = peer_meet_.find(mate);
    if (old == peer_meet_.end() || state.seq > old->second.seq) peer_meet_[mate] = state;
}

void RobotMerge::intraEvent(Json::Value v, double t)
{
    v["robot"] = id_;
    v["meet_epoch"] = Json::UInt64(meet_epoch_);
    v["gather"] = gather_;
    v["stamp"] = t;
    worker_->note(v, t);
}

void RobotMerge::scanAnswered(const std::string& owner, const std::vector<Eigen::Vector3f>* pts, bool timeout)
{
    auto& o = health_["owners"][owner];
    const bool with = pts && !pts->empty();
    const char* key = with ? "with_points" : timeout ? "timeouts" : "unavailable";
    o[key] = o.get(key, 0).asUInt64() + 1;
    if (with) o["points"] = o.get("points", 0).asUInt64() + pts->size();
    healthChanged();
}

std::optional<bool> RobotMerge::guidedPoints(const Json::Value& e)
{
    const std::string ev = e["event"].asString();
    const Json::Value* pts = nullptr;
    if (ev == "guided_registration") pts = &e["points"];
    else if (ev == "guided" && e["result"].asString() == "prior_rejected") pts = &e["prior_check"]["points"];
    if (!pts) return std::nullopt;
    return pts->isArray() && pts->size() == 2 && (*pts)[0].asUInt64() > 0 && (*pts)[1].asUInt64() > 0;
}

bool RobotMerge::scanHealthAlarm() const
{
    std::uint64_t asked = 0, with = 0, checks = 0, guided_with = 0;
    for (const auto& o : health_["owners"]) {
        asked += o.get("asked", 0).asUInt64();
        with += o.get("with_points", 0).asUInt64();
    }
    for (const auto& g : health_["guided"]) {
        checks += g.get("checks", 0).asUInt64();
        guided_with += g.get("with_points", 0).asUInt64();
    }
    return (asked >= 3 && with == 0) || (checks >= 1 && guided_with == 0);
}

void RobotMerge::healthChanged()
{
    ++health_updates_;
    health_["robot"] = id_;
    health_["alarm"] = scanHealthAlarm();
    std::ofstream f(o_.out_dir + "/scan_health_" + id_ + ".json");
    f << json(health_) << "\n";
}

void RobotMerge::timeouts(double t)
{
    if (o_.intra && o_.intra_at_meetings && (!meet_last_sent_ || t - *meet_last_sent_ >= 1.0))
        publishMeetState(t);  // discovery must work even while all robots are stationary
    if (o_.intra_natural && !nat_closed_ && t > nat_until_) {  // the episode is over: unacked batches wait
        nat_closed_ = true;
        for (auto f = intra_inflight_.begin(); f != intra_inflight_.end();) {
            auto& pending = intra_pending_[f->first];
            for (const auto& [id, P] : f->second.poses) pending.emplace(id, P);  // newer pending poses stay
            Json::Value v;
            v["event"] = "intra_batch_unacked";
            v["mate"] = f->first;
            v["seq"] = Json::UInt64(f->second.seq);
            v["n"] = Json::UInt64(f->second.poses.size());
            intraEvent(v, t);
            f = intra_inflight_.erase(f);
        }
        Json::Value v;
        v["event"] = "intra_natural_closed";
        v["n"] = Json::UInt64(nat_n_);
        intraEvent(v, t);
    }
    bool any = false;
    for (auto it = asked_.begin(); it != asked_.end();) {
        if (t - it->second > requesterScanTimeout(o_)) {
            scanAnswered(it->first.first, nullptr, true);
            worker_->scan(it->first.first, it->first.second, nullptr);
            it = asked_.erase(it);
            any = true;
        } else ++it;
    }
    if (any) sync(t);
}

void RobotMerge::finish(double t)
{
    worker_->finish();
    sync(t);
}

}  // namespace merge
}  // namespace skid_slam
