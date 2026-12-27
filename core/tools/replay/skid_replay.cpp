// skid_replay: distributed merge replayed from one exploration run's keyframe dumps (M2, offline, ROS-free).
//
// Per robot: one skid_slam::merge::RobotMerge (core/src/merge: its Commerge++ worker with that robot first, and the
// SKiD back end above it; see robot_merge.hpp). The ROS node skidMergeNode drives the same class.
// Everything between robots goes through exchange::Bus / link::LinkModel; nothing else connects two robots.
// --backend off: no estimates are shared (each robot's frames come from its own worker's joins only).
//
// Inputs (a run folder of run_scene.sh):
//   <run>/keyframes/<robot>.kfdump      keyframes: id, stamp, local sensor pose, InLiER tokens + keypoints, scan
//   <run>/gt_lio_diag.jsonl             GT and odometry poses (x y z roll pitch yaw, deg): each robot's local map in
//                                       the world from the first record with both (as the exploration framework's summarize.py)
// Positions (link RSSI, anchor levels) = world pose of the keyframe sensor (local pose in the GT-placed local map),
// linear between keyframes, + the antenna height (rf_sim: 0.8 m above the base).
//
// --arrival-level on (SKID_MEET_DIRECT): each keyframe also carries the level the robot's own arrival rule read --
// with <run>/<robot>_rf_arrival_level.jsonl (a flying robot, rssi_aerial_arrival_level.py) the replayed level at the
// height difference recorded there, put at the reference antenna height by the same formula; else as replayed.
// Outputs in --out: events_<robot>.jsonl (the worker's events + replay_time), fusion_<robot>.jsonl (MapFusion's
// estimates and published frames), link_log.csv, origins.json, replay.json (settings); with --graph-log on also
// graph_<robot>.jsonl: nodes (keyframes held, local pose of the owner), edges (odometry, inter-robot loops with
// status, robot-frame estimates) and after each robot-frame optimization every owner frame in this robot's frame.
#include <json/json.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <inlier_core/config.hpp>
#include <solid/extractor.hpp>

#include "skid_slam/core/map_fusion.hpp"
#include "skid_slam/exchange/bus.hpp"
#include "skid_slam/link/link_model.hpp"
#include "skid_slam/replay/inlierpp_uplink.hpp"
#include "skid_slam/merge/robot_merge.hpp"
#include "skid_slam/merge/wire.hpp"
#include "skid_slam/replay/kfdump.hpp"

namespace fs = std::filesystem;
using skid_slam::Pose6D;
using skid_slam::replay::KfdumpRecord;
using skid_slam::merge::json;

namespace {

// ------------------------------------------------------------------------------------------------ settings
struct Settings
{
    std::string run, out, python = "/opt/skidpp_commergepp/bin/python", worker, config;
    std::vector<std::string> robots{"robot1", "robot2", "robot3"};
    skid_slam::link::LinkConfig link;
    bool guided = true, rssi = true;
    std::string hold = "10:0.5";
    // dNyG2D's "ready" record (pipeline.launch values)
    double guided_max_error = 0.5, guided_reach_m = 10.0;
    double rssi_sigma_db = 0.1, rssi_reach_m = 10.0, rssi_margin_m = 1.0, rssi_floor_dbm = -90.0;
    int residual_bits = 4;
    std::string anchor_id = "anchor_1";
    Eigen::Vector3d anchor{4.0, -12.0, 2.8706375};  // campus_fixed_anchor_three.yaml
    double anchor_tx_dbm = 12.0;
    double antenna_height = 0.8;
    double scan_timeout_s = 15.0;  // the exploration framework's guided_scan_timeout_s
    double scan_answer_margin_s = 0.0;  // SKID_SCAN_TIMEOUT_FIX (robot_merge.hpp); 0 = the behaviour before
    double tail_s = 60.0;          // replayed after the last keyframe
    bool full = false;             // --backend full: SKiD PCM over every Commerge++ registration (cross events) ->
                                   // frame transform -> frame-transform graph; joins are logged, not used
    bool backend = true;           // SKiD back end: per-robot MapFusion, estimates shared over the link (default on;
                                   // off = each robot keeps only its own worker's joins, no transform messages)
    bool graph_log = false;        // graph_<robot>.jsonl for the viewer (default off; off = no graph file, results alike)
    // full: standard deviations of a loop's rotation and translation in the frame-transform fit (default 0.01 rad and
    // 0.3 m; 0 = the behaviour before: variance 0.01 on all six components, so 1 rad weighed as 1 m)
    double loop_rot_sigma_rad = 0.01, loop_trans_sigma_m = 0.3;
    std::string robot_graph_noise = "constant";  // robot-frame graph Betweens: constant (default) | marginal
    skid_slam::merge::ClosePairOptions close_pair;  // SKID_MEET_BEFORE_JOIN: levels between the robots as replayed (link model)
    bool meet_before_join = false;
    double pcm_max_rotation_deg = -1;  // < 0: the back end's default
    // robot-robot levels with shadowing: Gaussian in dB, correlated over the path both robots drive (exp(-s / level_shadow_m)),
    // and a constant offset per ordered pair
    double level_shadow_db = 0, level_shadow_m = 4.5, level_offset_db = 0;
    int level_seed = 1;
    double level_noise_db = 0;     // meet_before_join: standard deviation added to the robot-robot levels (seed 1)
    bool join_close = false;  // SKID_JOIN_CLOSE (commergepp_near.py), with the levels between the robots as replayed
    std::string matcher = "inlier", kiss_register;  // SKID_MATCHER (commergepp_solid.py); solid: descriptors from the dump's scans
    bool arrival_level = false;    // SKID_MEET_DIRECT: keyframes carry the arrival rule's level (default off)
};

std::vector<std::string> split(const std::string& s, char c)
{
    std::vector<std::string> out;
    std::stringstream in(s);
    std::string item;
    while (std::getline(in, item, c))
        if (!item.empty()) out.push_back(item);
    return out;
}

void usage()
{
    std::cerr << "usage: skid_replay --run RUN_DIR --out OUT_DIR --worker commergepp_worker.py --config commergepp_inlier.yaml\n"
                 "  [--python PY] [--robots robot1,robot2,robot3] [--link ideal|rssi] [--threshold-dbm -70]\n"
                 "  [--bytes-per-second 0] [--latency-s 0] [--guided on|off] [--rssi on|off] [--hold 10:0.5|off]\n"
                 "  [--anchor x,y,z] [--antenna-height 0.8] [--scan-timeout-s 15] [--scan-answer-margin-s 0] [--tail-s 60]\n"
                 "  [--graph-log off|on] [--backend on|off|full] [--loop-rot-sigma-rad 0.01] [--loop-trans-sigma-m 0.3]\n"
                 "  [--robot-graph-noise constant|marginal] [--arrival-level off|on]\n"
                 "  [--meet-before-join off|on] [--close-dbm -48] [--close-hold-s 3] [--close-retry-s 30]\n"
                 "  [--level-noise-db 0] [--pcm-max-rotation-deg 3.3]\n"
                 "  [--level-shadow-db 0] [--level-shadow-m 4.5] [--level-offset-db 0] [--level-seed 1]\n"
                 "  [--matcher inlier|solid] [--kiss-register skid_kiss_register] [--join-close off|on]\n";
}

Settings parse(int argc, char** argv)
{
    Settings s;
    s.link.mode = "ideal";
    for (int i = 1; i < argc; ++i) {
        const std::string k = argv[i];
        if (i + 1 >= argc) { usage(); throw std::invalid_argument("missing value of " + k); }
        const std::string v = argv[++i];
        if (k == "--run") s.run = v;
        else if (k == "--out") s.out = v;
        else if (k == "--python") s.python = v;
        else if (k == "--worker") s.worker = v;
        else if (k == "--config") s.config = v;
        else if (k == "--robots") s.robots = split(v, ',');
        else if (k == "--link") s.link.mode = v;
        else if (k == "--threshold-dbm") s.link.threshold_dbm = std::stod(v);
        else if (k == "--bytes-per-second") s.link.bytes_per_second = std::stod(v);
        else if (k == "--latency-s") s.link.latency_s = std::stod(v);
        else if (k == "--guided") s.guided = v == "on";
        else if (k == "--rssi") s.rssi = v == "on";
        else if (k == "--hold") s.hold = v;
        else if (k == "--anchor") { auto p = split(v, ','); s.anchor = {std::stod(p.at(0)), std::stod(p.at(1)), std::stod(p.at(2))}; }
        else if (k == "--antenna-height") s.antenna_height = std::stod(v);
        else if (k == "--scan-timeout-s") s.scan_timeout_s = std::stod(v);
        else if (k == "--scan-answer-margin-s") s.scan_answer_margin_s = std::stod(v);
        else if (k == "--tail-s") s.tail_s = std::stod(v);
        else if (k == "--graph-log") s.graph_log = v == "on";
        else if (k == "--loop-rot-sigma-rad") s.loop_rot_sigma_rad = std::stod(v);
        else if (k == "--loop-trans-sigma-m") s.loop_trans_sigma_m = std::stod(v);
        else if (k == "--robot-graph-noise") s.robot_graph_noise = v;
        else if (k == "--join-close") s.join_close = v == "on";
        else if (k == "--matcher") s.matcher = v;
        else if (k == "--kiss-register") s.kiss_register = v;
        else if (k == "--arrival-level") s.arrival_level = v == "on";
        else if (k == "--meet-before-join") s.meet_before_join = v == "on";
        else if (k == "--close-dbm") s.close_pair.level_dbm = std::stod(v);
        else if (k == "--close-hold-s") s.close_pair.hold_s = std::stod(v);
        else if (k == "--close-retry-s") s.close_pair.retry_s = std::stod(v);
        else if (k == "--level-shadow-db") s.level_shadow_db = std::stod(v);
        else if (k == "--level-shadow-m") s.level_shadow_m = std::stod(v);
        else if (k == "--level-offset-db") s.level_offset_db = std::stod(v);
        else if (k == "--level-seed") s.level_seed = std::stoi(v);
        else if (k == "--level-noise-db") s.level_noise_db = std::stod(v);
        else if (k == "--pcm-max-rotation-deg") s.pcm_max_rotation_deg = std::stod(v);
        else if (k == "--backend") { s.backend = v == "on" || v == "full"; s.full = v == "full"; }
        else { usage(); throw std::invalid_argument("unknown option " + k); }
    }
    if (s.run.empty() || s.out.empty() || s.worker.empty() || s.config.empty()) {
        usage();
        throw std::invalid_argument("--run, --out, --worker and --config are required");
    }
    if (s.robots.size() < 2 || s.robots.size() > 10)
        throw std::invalid_argument("2 to 10 robots");
    return s;
}

// ------------------------------------------------------------------------------------------------ GT placement
// A robot's local map in the world: SE(2) of GT * inverse odometry at the first record with both, z offset alike.
// Placement for the replay itself (link RSSI, anchor levels) only, NOT for evaluation: GT is the model base and the
// odometry the LiDAR reference, so this leaves out the LiDAR mount (ANYmal 0.25 m ahead). Merge errors are evaluated
// in the LiDAR frame from the raw records kept here (origins.json gt_t0 / odom_t0) by eval_frames.py / merge_eval.py.
struct Origin
{
    double x = 0, y = 0, yaw = 0, dz = 0, t = 0;
    double gt[6] = {0, 0, 0, 0, 0, 0}, odom[6] = {0, 0, 0, 0, 0, 0};  // the records used (x y z, roll pitch yaw deg)
    bool known = false;
    Eigen::Vector3d apply(const Eigen::Vector3d& p) const
    {
        const double c = std::cos(yaw), s = std::sin(yaw);
        return {x + c * p.x() - s * p.y(), y + s * p.x() + c * p.y(), p.z() + dz};
    }
};

std::map<std::string, Origin> readOrigins(const std::string& path, const std::vector<std::string>& robots)
{
    std::ifstream in(path);
    if (!in)
        throw std::runtime_error("cannot open " + path);
    std::map<std::string, Origin> out;
    Json::CharReaderBuilder b;
    std::string line;
    while (std::getline(in, line) && out.size() < robots.size()) {
        Json::Value r;
        std::string err;
        std::istringstream is(line);
        if (!Json::parseFromStream(b, is, &r, &err))
            continue;  // a cut last line
        for (const auto& robot : robots) {
            if (out.count(robot) || !r["gt"].isMember(robot) || !r["lio"].isMember(robot))
                continue;
            const auto& g = r["gt"][robot];
            const auto& l = r["lio"][robot];
            const double gy = g[5].asDouble() * M_PI / 180.0, ly = l[5].asDouble() * M_PI / 180.0;
            Origin o;
            o.yaw = gy - ly;
            const double c = std::cos(o.yaw), s = std::sin(o.yaw);
            o.x = g[0].asDouble() - (c * l[0].asDouble() - s * l[1].asDouble());
            o.y = g[1].asDouble() - (s * l[0].asDouble() + c * l[1].asDouble());
            o.dz = g[2].asDouble() - l[2].asDouble();
            o.t = r["t"].asDouble();
            for (int i = 0; i < 6; ++i) {
                o.gt[i] = g[i].asDouble();
                o.odom[i] = l[i].asDouble();
            }
            o.known = true;
            out[robot] = o;
        }
    }
    for (const auto& robot : robots)
        if (!out.count(robot))
            throw std::runtime_error("no GT + odometry record of " + robot + " in " + path);
    return out;
}

// ------------------------------------------------------------------------------------------------ arrival level
// rssi_aerial_arrival_level.py's record of one robot: the reference height difference and minimum distance it used,
// and per sample (stamp) the antenna height difference to the anchor's antenna it corrected with (none: passed on
// as measured). The arrival rule's level at t: the replayed level corrected as that node did with the last record.
struct ArrivalRecord
{
    double dh_ref = 0, d_min = 1;
    std::vector<std::pair<double, std::optional<double>>> dh;  // (stamp, height difference or none), by stamp

    bool read(const std::string& path)
    {
        std::ifstream in(path);
        if (!in)
            return false;
        Json::CharReaderBuilder b;
        std::string line;
        while (std::getline(in, line)) {
            Json::Value r;
            std::string err;
            std::istringstream is(line);
            if (!Json::parseFromStream(b, is, &r, &err))
                continue;
            if (r["event"] == "started") {
                dh_ref = r["reference_height_difference_m"].asDouble();
                d_min = r["distance_min_m"].asDouble();
            } else if (r["event"] == "sample" && r["stamp_s"].isNumeric()) {
                std::optional<double> h;
                if (r["height_difference_m"].isNumeric())
                    h = r["height_difference_m"].asDouble();
                dh.emplace_back(r["stamp_s"].asDouble(), h);
            }
        }
        std::stable_sort(dh.begin(), dh.end(), [](const auto& a, const auto& c) { return a.first < c.first; });
        return true;
    }
    double level(double t, double level, double p0) const
    {
        auto it = std::upper_bound(dh.begin(), dh.end(), t, [](double v, const auto& e) { return v < e.first; });
        if (it == dh.begin() || !std::prev(it)->second)
            return level;
        return equivalentLevel(level, p0, *std::prev(it)->second, dh_ref, d_min);
    }
    // rssi_aerial_arrival_level.py equivalent_level: the level at dh_ref at the same horizontal distance
    static double equivalentLevel(double level, double p0, double dh, double dh_ref, double d_min)
    {
        const double d = std::pow(10.0, (p0 - level) / 20.0);
        const double r2 = std::max(0.0, d * d - dh * dh);
        return p0 - 10.0 * std::log10(std::max(r2 + dh_ref * dh_ref, d_min * d_min));
    }
};

// ------------------------------------------------------------------------------------------------ one robot
struct Robot
{
    std::string id;
    std::vector<KfdumpRecord> keyframes;
    std::map<std::uint64_t, size_t> by_id;
    std::vector<std::vector<std::uint8_t>> payloads;
    std::vector<std::vector<float>> solid;  // --matcher solid: R-SOLiD per keyframe (empty: inlier)
    std::unique_ptr<skid_slam::merge::RobotMerge> merge;
};

}  // namespace

int main(int argc, char** argv)
{
    signal(SIGPIPE, SIG_IGN);
    try {
        const Settings s = parse(argc, argv);
        fs::create_directories(s.out);
        const auto origins = readOrigins(s.run + "/gt_lio_diag.jsonl", s.robots);
        const inlier::InLiERConfig grid;
        const double level_1m = skid_slam::link::freeSpaceRssiDbm(1.0, s.link.frequency_hz, s.anchor_tx_dbm);

        std::map<std::string, Robot> robots;
        for (size_t i = 0; i < s.robots.size(); ++i) {
            Robot& r = robots[s.robots[i]];
            r.id = s.robots[i];
            const auto dump = skid_slam::replay::readKfdump(s.run + "/keyframes/" + r.id + ".kfdump");
            if (dump.truncated)
                std::cerr << r.id << ": last keyframe record cut, ignored\n";
            r.keyframes = dump.records;
            if (r.keyframes.empty())
                throw std::runtime_error(r.id + ": no keyframes");
            for (size_t k = 0; k < r.keyframes.size(); ++k) {
                const auto& kf = r.keyframes[k];
                r.by_id[kf.id] = k;
                r.solid.emplace_back();
                if (s.matcher == "solid") {
                    const auto d = solid::Extractor(solid::Config()).extract(kf.points);
                    r.solid.back().assign(d.rsolid.data(), d.rsolid.data() + d.rsolid.size());
                    r.payloads.push_back(skid_slam::merge::wire::posePayload(kf.id, kf.T_local_sensor));
                    continue;
                }
                inlier::Keypoints kp;
                kp.p = kf.inlier.keypoints;
                kp.T_ground = kf.inlier.T_ground;
                r.payloads.push_back(skid_slam::replay::uplink::payload(kf.id, kf.T_local_sensor, kp, kf.inlier.tokens,
                                                                        s.residual_bits, grid));
            }
        }

        // antenna position of a robot at t: keyframe sensor poses placed by GT, linear in between
        auto position = [&](const std::string& robot, double t, Eigen::Vector3d& p) {
            const auto it = robots.find(robot);
            if (it == robots.end())
                return false;
            const auto& kfs = it->second.keyframes;
            const auto& o = origins.at(robot);
            auto at = [&](size_t k) { return o.apply(kfs[k].T_local_sensor.topRightCorner<3, 1>()); };
            size_t hi = std::lower_bound(kfs.begin(), kfs.end(), t,
                                         [](const KfdumpRecord& r, double v) { return r.stamp < v; }) - kfs.begin();
            if (hi == 0) p = at(0);
            else if (hi >= kfs.size()) p = at(kfs.size() - 1);
            else {
                const double a = (t - kfs[hi - 1].stamp) / std::max(1e-9, kfs[hi].stamp - kfs[hi - 1].stamp);
                p = (1 - a) * at(hi - 1) + a * at(hi);
            }
            p.z() += s.antenna_height;
            return true;
        };
        auto anchorLevel = [&](const std::string& robot, double t) {
            Eigen::Vector3d p;
            position(robot, t, p);
            return skid_slam::link::freeSpaceRssiDbm((p - s.anchor).norm(), s.link.frequency_hz, s.anchor_tx_dbm);
        };

        std::map<std::string, ArrivalRecord> arrival_records;
        if (s.arrival_level)
            for (const auto& id : s.robots) {
                ArrivalRecord a;
                if (a.read(s.run + "/" + id + "_rf_arrival_level.jsonl")) {
                    std::cerr << id << ": arrival level from " << id << "_rf_arrival_level.jsonl (" << a.dh.size()
                              << " samples)\n";
                    arrival_records[id] = std::move(a);
                }
            }

        skid_slam::link::LinkModel link(s.link, position);
        skid_slam::exchange::Bus bus(link);

        // per robot: core/merge's RobotMerge (Commerge++ worker, own robot first, + SKiD back end); the bus is its
        // outbox, its own scans come straight from the dump
        skid_slam::merge::MergeOptions mo;
        mo.worker.python = s.python;
        mo.worker.worker = s.worker;
        mo.worker.config = s.config;
        mo.worker.join_close = s.join_close;
        mo.worker.matcher = s.matcher;
        mo.worker.kiss_register = s.kiss_register;
        mo.worker.guided = s.guided;
        mo.worker.rssi = s.rssi;
        mo.worker.hold = s.hold;
        mo.worker.guided_max_error = s.guided_max_error;
        mo.worker.guided_reach_m = s.guided_reach_m;
        mo.worker.rssi_sigma_db = s.rssi_sigma_db;
        mo.worker.rssi_reach_m = s.rssi_reach_m;
        mo.worker.rssi_margin_m = s.rssi_margin_m;
        mo.worker.rssi_floor_dbm = s.rssi_floor_dbm;
        mo.out_dir = s.out;
        mo.anchor_id = s.anchor_id;
        mo.level_1m = level_1m;
        mo.scan_timeout_s = s.scan_timeout_s;
        mo.scan_answer_margin_s = s.scan_answer_margin_s;
        mo.backend = s.backend;
        mo.full = s.full;
        mo.graph_log = s.graph_log;
        mo.loop_rot_sigma_rad = s.loop_rot_sigma_rad;
        mo.loop_trans_sigma_m = s.loop_trans_sigma_m;
        mo.robot_graph_noise = s.robot_graph_noise;
        mo.meet_before_join = s.meet_before_join;
        mo.close_pair = s.close_pair;
        if (s.pcm_max_rotation_deg >= 0) mo.pcm_max_rotation_deg = s.pcm_max_rotation_deg;
        for (const auto& id : s.robots) {
            Robot* rp = &robots[id];
            skid_slam::merge::RobotMerge::Outbox outbox;
            outbox.send = [&bus, id](const std::string& to, const std::string& type, std::uint64_t bytes, double t,
                                     std::shared_ptr<const void> payload) { bus.send(id, to, type, bytes, t, payload); };
            outbox.broadcast = [&bus, id](const std::string& type, std::uint64_t bytes, double t,
                                          std::shared_ptr<const void> payload) { bus.broadcast(id, type, bytes, t, payload); };
            auto own_scan = [rp](std::uint64_t k, std::function<void(const std::vector<Eigen::Vector3f>*)> done) {
                const auto it = rp->by_id.find(k);
                done(it == rp->by_id.end() ? nullptr : &rp->keyframes[it->second].points);
            };
            rp->merge = std::make_unique<skid_slam::merge::RobotMerge>(mo, s.robots, id, outbox, own_scan);
            bus.join(id, [rp](const skid_slam::link::Message& m, double at) { rp->merge->receive(m, at); });
        }

        auto timeouts = [&](double t) {
            for (auto& [id, r] : robots) r.merge->timeouts(t);
        };

        // all keyframes in stamp order
        struct Event { double t; std::string robot; size_t k; };
        std::vector<Event> events;
        for (const auto& [id, r] : robots)
            for (size_t k = 0; k < r.keyframes.size(); ++k) events.push_back({r.keyframes[k].stamp, id, k});
        std::stable_sort(events.begin(), events.end(), [&](const Event& a, const Event& b) {
            return a.t < b.t || (a.t == b.t && std::find(s.robots.begin(), s.robots.end(), a.robot)
                                                   < std::find(s.robots.begin(), s.robots.end(), b.robot));
        });
        size_t done = 0;
        std::mt19937 random(s.level_seed);
        struct Shadow { Eigen::Vector3d a, b; double db, offset; };
        std::map<std::pair<std::string, std::string>, Shadow> shadows;
        auto shadow = [&](const std::string& rx, const std::string& tx, const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
            if (s.level_shadow_db <= 0 && s.level_offset_db <= 0) return 0.0;
            std::normal_distribution<double> n(0.0, 1.0);
            const auto it = shadows.find({rx, tx});
            if (it == shadows.end()) {
                const Shadow w{a, b, s.level_shadow_db * n(random), s.level_offset_db * n(random)};
                shadows[{rx, tx}] = w;
                return w.db + w.offset;
            }
            Shadow& w = it->second;
            const double r = std::exp(-((a - w.a).norm() + (b - w.b).norm()) / s.level_shadow_m);
            w.db = r * w.db + std::sqrt(std::max(0.0, 1 - r * r)) * s.level_shadow_db * n(random);
            w.a = a;
            w.b = b;
            return w.db + w.offset;
        };
        std::normal_distribution<double> noise(0.0, s.level_noise_db > 0 ? s.level_noise_db : 1.0);
        // -70 dBm link: every pair's level and state once a second (link_state.csv)
        std::ostringstream link_state;
        double next_sample = 0;
        auto sampleLink = [&](double t) {
            if (s.link.mode != "rssi")
                return;
            for (; next_sample <= t; next_sample += 1.0)
                for (size_t i = 0; i < s.robots.size(); ++i)
                    for (size_t j = i + 1; j < s.robots.size(); ++j)
                        link_state << next_sample << ',' << s.robots[i] << ',' << s.robots[j] << ','
                                   << link.rssiDbm(s.robots[i], s.robots[j], next_sample) << ','
                                   << (link.up(s.robots[i], s.robots[j], next_sample) ? 1 : 0) << '\n';
        };
        for (const auto& ev : events) {
            sampleLink(ev.t);
            bus.runUntil(ev.t);
            timeouts(ev.t);
            Robot& r = robots[ev.robot];
            const auto& kf = r.keyframes[ev.k];
            const double level = anchorLevel(r.id, ev.t);
            std::optional<double> arrival;
            if (s.arrival_level) {
                const auto a = arrival_records.find(r.id);
                arrival = a == arrival_records.end() ? level : a->second.level(ev.t, level, level_1m);
            }
            r.merge->ownKeyframe(ev.t, kf.id, kf.T_local_sensor, r.payloads[ev.k], level, arrival, r.solid[ev.k]);
            if (s.meet_before_join || s.join_close)
                for (const auto& mate : s.robots) {
                    Eigen::Vector3d a, b;
                    if (mate == r.id || !position(r.id, ev.t, a) || !position(mate, ev.t, b)) continue;
                    r.merge->mateLevel(mate, ev.t, skid_slam::link::freeSpaceRssiDbm((a - b).norm(), s.link.frequency_hz,
                                                                                    s.anchor_tx_dbm)
                                                       + (s.level_noise_db > 0 ? noise(random) : 0.0)
                                                       + shadow(r.id, mate, a, b), ev.t);
                }
            if (++done % 100 == 0)
                std::cerr << "replayed " << done << " / " << events.size() << " keyframes, t = " << ev.t << "\n";
        }
        const double end = events.back().t + s.tail_s;
        for (double t = events.back().t; t < end;) {
            t = std::min(end, t + 1.0);
            bus.runUntil(t);
            timeouts(t);
        }
        for (const auto& id : s.robots)
            robots[id].merge->finish(end);

        std::ofstream(s.out + "/link_log.csv") << link.logCsv();
        if (s.link.mode == "rssi")
            std::ofstream(s.out + "/link_state.csv") << "t,a,b,rssi_dbm,up\n" << link_state.str();
        Json::Value o;
        for (const auto& [id, org] : origins) {
            o[id]["x"] = org.x; o[id]["y"] = org.y; o[id]["yaw_rad"] = org.yaw; o[id]["dz"] = org.dz; o[id]["t"] = org.t;
            for (int i = 0; i < 6; ++i) {  // for evaluation in the LiDAR frame (eval_frames.py)
                o[id]["gt_t0"].append(org.gt[i]);
                o[id]["odom_t0"].append(org.odom[i]);
            }
            o[id]["fusion_name"] = robots[id].merge->fusionName();
            o[id]["keyframes"] = Json::UInt64(robots[id].keyframes.size());
        }
        std::ofstream(s.out + "/origins.json") << json(o) << "\n";
        Json::Value cfg;
        cfg["run"] = s.run;
        cfg["link"]["mode"] = s.link.mode;
        cfg["link"]["threshold_dbm"] = s.link.threshold_dbm;
        cfg["link"]["bytes_per_second"] = s.link.bytes_per_second;
        cfg["link"]["latency_s"] = s.link.latency_s;
        cfg["guided"] = s.guided;
        cfg["rssi"] = s.rssi;
        cfg["hold"] = s.hold;
        cfg["graph_log"] = s.graph_log;
        if (s.full) {
            cfg["loop_rot_sigma_rad"] = s.loop_rot_sigma_rad;
            cfg["loop_trans_sigma_m"] = s.loop_trans_sigma_m;
        }
        if (s.robot_graph_noise != "constant")  // (constant: replay.json as before)
            cfg["robot_graph_noise"] = s.robot_graph_noise;
        if (s.arrival_level)  // (off: replay.json as before)
            cfg["arrival_level"] = true;
        if (s.full)
            cfg["backend"] = "full";
        else
            cfg["backend"] = s.backend;
        cfg["anchor"] = Json::Value(Json::arrayValue);
        for (int i = 0; i < 3; ++i) cfg["anchor"].append(s.anchor(i));
        cfg["antenna_height"] = s.antenna_height;
        cfg["residual_bits"] = s.residual_bits;
        cfg["config"] = s.config;
        std::ofstream(s.out + "/replay.json") << json(cfg) << "\n";
        robots.clear();  // closes the workers
        std::cerr << "done: " << events.size() << " keyframes, " << link.log().size() << " messages\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "skid_replay: " << e.what() << "\n";
        return 1;
    }
}
