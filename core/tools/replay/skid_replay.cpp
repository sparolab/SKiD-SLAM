// skid_replay: distributed merge replayed from one Hexplore run's keyframe dumps (M2, offline, ROS-free).
//
// Per robot:
//   - one Commerge++ worker (core/commergepp/commergepp_worker.py, its own process) with that robot first, so its
//     map is the robot's own frame. It gets only the robot's own keyframes and anchor levels, and what reached the
//     robot over the link: teammates' keyframes (InLiER++ PROTOCOL v1 payload + the anchor level the teammate
//     measured) and, for guided registration, the teammates' scans it asked for.
//   - one MapFusion (matching symmetric) above it: a join of the robot's worker that involves the robot (pairwise T) is its estimate of the teammate's
//     frame (addPairwiseEstimate); estimates are shared over the link (addRobotTransform) and the robot-frame graph
//     combines them; map_transform is the frame the robot publishes (robot 0 = the fleet's first robot anchors).
// Everything between robots goes through exchange::Bus / link::LinkModel; nothing else connects two robots.
// --backend off: no estimates are shared (each robot's frames come from its own worker's joins only).
//
// Inputs (a run folder of Hexplore's run_scene.sh):
//   <run>/keyframes/<robot>.kfdump      keyframes: id, stamp, local sensor pose, InLiER tokens + keypoints, scan
//   <run>/gt_lio_diag.jsonl             GT and odometry poses (x y z roll pitch yaw, deg): each robot's local map in
//                                       the world from the first record with both (as Hexplore's summarize.py)
// Positions (link RSSI, anchor levels) = world pose of the keyframe sensor (local pose in the GT-placed local map),
// linear between keyframes, + the antenna height (rf_sim: 0.8 m above the base).
//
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
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <inlier_core/config.hpp>

#include "skid_slam/core/map_fusion.hpp"
#include "skid_slam/exchange/bus.hpp"
#include "skid_slam/link/link_model.hpp"
#include "skid_slam/replay/inlierpp_uplink.hpp"
#include "skid_slam/replay/kfdump.hpp"

namespace fs = std::filesystem;
using skid_slam::Pose6D;
using skid_slam::replay::KfdumpRecord;

namespace {

// ------------------------------------------------------------------------------------------------ settings
struct Settings
{
    std::string run, out, python = "/opt/sspp_commergepp/bin/python", worker, config;
    std::vector<std::string> robots{"robot1", "robot2", "robot3"};
    skid_slam::link::LinkConfig link;
    bool guided = true, rssi = true;
    std::string hold = "10:0.5";
    // dNyG2D's "ready" record (Hexplore pipeline.launch values)
    double guided_max_error = 0.5, guided_reach_m = 10.0;
    double rssi_sigma_db = 0.1, rssi_reach_m = 10.0, rssi_margin_m = 1.0, rssi_floor_dbm = -90.0;
    int residual_bits = 4;
    std::string anchor_id = "anchor_1";
    Eigen::Vector3d anchor{4.0, -12.0, 2.8706375};  // campus_fixed_anchor_three.yaml
    double anchor_tx_dbm = 12.0;
    double antenna_height = 0.8;
    double scan_timeout_s = 15.0;  // Hexplore's guided_scan_timeout_s
    double tail_s = 60.0;          // replayed after the last keyframe
    bool full = false;             // --backend full: SKiD PCM over every Commerge++ registration (cross events) ->
                                   // frame transform -> frame-transform graph; joins are logged, not used
    bool backend = true;           // SKiD back end: per-robot MapFusion, estimates shared over the link (default on;
                                   // off = each robot keeps only its own worker's joins, no transform messages)
    bool graph_log = false;        // graph_<robot>.jsonl for the viewer (default off; off = no graph file, results alike)
    // full: standard deviations of a loop's rotation and translation in the frame-transform fit (default 0.01 rad and
    // 0.3 m; 0 = the behaviour before: variance 0.01 on all six components, so 1 rad weighed as 1 m)
    double loop_rot_sigma_rad = 0.01, loop_trans_sigma_m = 0.3;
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
                 "  [--anchor x,y,z] [--antenna-height 0.8] [--scan-timeout-s 15] [--tail-s 60]\n"
                 "  [--graph-log off|on] [--backend on|off|full] [--loop-rot-sigma-rad 0.01] [--loop-trans-sigma-m 0.3]\n";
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
        else if (k == "--tail-s") s.tail_s = std::stod(v);
        else if (k == "--graph-log") s.graph_log = v == "on";
        else if (k == "--loop-rot-sigma-rad") s.loop_rot_sigma_rad = std::stod(v);
        else if (k == "--loop-trans-sigma-m") s.loop_trans_sigma_m = std::stod(v);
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

std::string json(const Json::Value& v)
{
    Json::StreamWriterBuilder w;
    w["indentation"] = "";
    return Json::writeString(w, v);
}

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

// ------------------------------------------------------------------------------------------------ GT placement
// A robot's local map in the world: SE(2) of GT * inverse odometry at the first record with both, z offset alike.
struct Origin
{
    double x = 0, y = 0, yaw = 0, dz = 0, t = 0;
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
            o.known = true;
            out[robot] = o;
        }
    }
    for (const auto& robot : robots)
        if (!out.count(robot))
            throw std::runtime_error("no GT + odometry record of " + robot + " in " + path);
    return out;
}

// ------------------------------------------------------------------------------------------------ worker process
class Worker
{
public:
    Worker(const Settings& s, const std::vector<std::string>& order, const std::string& events_path)
        : order_(order), events_(events_path)
    {
        int in[2], out[2];
        if (pipe(in) || pipe(out))
            throw std::runtime_error("pipe");
        pid_ = fork();
        if (pid_ < 0)
            throw std::runtime_error("fork");
        if (pid_ == 0) {
            dup2(in[0], 0);
            dup2(out[1], 1);
            close(in[0]); close(in[1]); close(out[0]); close(out[1]);
            setenv("PYTHONDONTWRITEBYTECODE", "1", 1);
            unsetenv("PYTHONPATH");
            unsetenv("PYTHONHOME");
            setenv("HEX_COMMERGEPP_HOLD_REGIONS", s.hold.c_str(), 1);
            setenv("HEX_COMMERGEPP_GUIDED", s.guided ? "on" : "off", 1);
            setenv("HEX_COMMERGEPP_GUIDED_MAX_ERROR", std::to_string(s.guided_max_error).c_str(), 1);
            setenv("HEX_COMMERGEPP_GUIDED_REACH_M", std::to_string(s.guided_reach_m).c_str(), 1);
            setenv("HEX_COMMERGEPP_RSSI", s.rssi ? "on" : "off", 1);
            setenv("HEX_COMMERGEPP_RSSI_SIGMA_DB", std::to_string(s.rssi_sigma_db).c_str(), 1);
            setenv("HEX_COMMERGEPP_RSSI_REACH_M", std::to_string(s.rssi_reach_m).c_str(), 1);
            setenv("HEX_COMMERGEPP_RSSI_MARGIN_M", std::to_string(s.rssi_margin_m).c_str(), 1);
            setenv("HEX_COMMERGEPP_RSSI_FLOOR_DBM", std::to_string(s.rssi_floor_dbm).c_str(), 1);
            if (s.full)
                setenv("SSPP_COMMERGEPP_CROSSES", "on", 1);
            std::vector<std::string> args{s.python, s.worker, s.config};
            args.insert(args.end(), order.begin(), order.end());
            std::vector<char*> argv;
            for (auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
            argv.push_back(nullptr);
            execv(s.python.c_str(), argv.data());
            perror("execv");
            _exit(127);
        }
        close(in[0]);
        close(out[1]);
        to_ = fdopen(in[1], "wb");
        from_ = fdopen(out[0], "r");
        if (!events_)
            throw std::runtime_error("cannot write " + events_path);
    }

    ~Worker()
    {
        if (to_) fclose(to_);
        if (from_) fclose(from_);
        if (pid_ > 0) {
            int status = 0;
            waitpid(pid_, &status, 0);
        }
    }

    int index(const std::string& robot) const
    {
        const auto it = std::find(order_.begin(), order_.end(), robot);
        if (it == order_.end())
            throw std::runtime_error("worker: unknown robot " + robot);
        return int(it - order_.begin());
    }

    void keyframe(const std::string& robot, double stamp, const std::vector<std::uint8_t>& payload)
    {
        std::string body;
        put(body, std::uint8_t(index(robot)));
        put(body, stamp);
        body.append(reinterpret_cast<const char*>(payload.data()), payload.size());
        record('K', body);
    }

    void level(const std::string& robot, double stamp, double dbm, double level_1m, const std::string& anchor)
    {
        std::string body;
        put(body, std::uint8_t(index(robot)));
        put(body, stamp);
        put(body, dbm);
        put(body, level_1m);
        body += anchor;
        record('R', body);
    }

    // points == nullptr: the robot no longer has it (missing)
    void scan(const std::string& robot, std::uint64_t keyframe, const std::vector<Eigen::Vector3f>* points)
    {
        std::string body;
        put(body, std::uint8_t(index(robot)));
        put(body, keyframe);
        put(body, points ? std::uint32_t(points->size()) : std::uint32_t(0xFFFFFFFF));
        if (points)
            for (const auto& p : *points)
                for (int j = 0; j < 3; ++j) put(body, p(j));
        record('S', body);
    }

    void finish() { record('F', ""); }

    // Every record so far processed: the events it gave, each noted with replay_time.
    std::vector<Json::Value> sync(double replay_time)
    {
        record('P', "");
        fflush(to_);
        std::vector<Json::Value> events;
        char* line = nullptr;
        size_t cap = 0;
        Json::CharReaderBuilder b;
        while (getline(&line, &cap, from_) > 0) {
            Json::Value e;
            std::string err;
            std::istringstream is(line);
            if (!Json::parseFromStream(b, is, &e, &err))
                continue;
            const std::string ev = e["event"].asString();
            if (ev == "pong")
                break;
            e["replay_time"] = replay_time;
            events_ << json(e) << "\n";
            if (ev == "error")
                throw std::runtime_error("worker of " + order_[0] + ": " + e["reason"].asString());
            events.push_back(e);
        }
        free(line);
        events_.flush();
        return events;
    }

private:
    template <typename T>
    static void put(std::string& out, const T& v)
    {
        out.append(reinterpret_cast<const char*>(&v), sizeof(T));
    }
    void record(char kind, const std::string& body)
    {
        const std::uint32_t n = body.size();
        if (fwrite(&kind, 1, 1, to_) != 1 || fwrite(&n, 4, 1, to_) != 1
            || (n && fwrite(body.data(), 1, n, to_) != n))
            throw std::runtime_error("worker of " + order_[0] + " left");
    }

    std::vector<std::string> order_;
    std::ofstream events_;
    pid_t pid_ = -1;
    FILE* to_ = nullptr;
    FILE* from_ = nullptr;
};

// ------------------------------------------------------------------------------------------------ messages
struct KeyframeMsg
{
    std::string robot;
    std::uint64_t id;
    double stamp;
    std::vector<std::uint8_t> payload;
    double level_dbm;
};
struct ScanRequestMsg
{
    std::uint64_t keyframe;
};
struct ScanResponseMsg
{
    std::uint64_t keyframe;
    const std::vector<Eigen::Vector3f>* points;  // nullptr: not there
};
struct TransformMsg
{
    std::string publisher, child;  // fusion names
    Pose6D T_child_publisher;
};

// ------------------------------------------------------------------------------------------------ one robot
struct Robot
{
    std::string id, fusion_name;
    std::vector<KfdumpRecord> keyframes;
    std::map<std::uint64_t, size_t> by_id;
    std::vector<std::vector<std::uint8_t>> payloads;
    std::unique_ptr<Worker> worker;
    std::unique_ptr<skid_slam::MapFusion> fusion;
    std::ofstream fusion_log;
    std::ofstream graph_log;  // only with --graph-log on
    std::map<std::string, std::uint64_t> last_node;
    // --graph-log: held keyframes -> pose in this robot's frame last written (none before the first frames)
    std::map<std::pair<std::string, std::uint64_t>, std::optional<Eigen::Matrix4d>> node_map;
    std::map<std::string, std::vector<int>> loop_cross;  // --backend full: teammate -> cross ids of its loops, in order  // owner -> last keyframe held (odometry edges)
    // guided registration: scans asked of teammates, (owner, keyframe) -> time asked
    std::map<std::pair<std::string, std::uint64_t>, double> asked;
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
        std::map<std::string, std::string> robot_of_fusion;
        for (size_t i = 0; i < s.robots.size(); ++i) {
            Robot& r = robots[s.robots[i]];
            r.id = s.robots[i];
            r.fusion_name = "r" + std::to_string(i);  // robot number i: the first robot (0) anchors the frames
            robot_of_fusion[r.fusion_name] = r.id;
            const auto dump = skid_slam::replay::readKfdump(s.run + "/keyframes/" + r.id + ".kfdump");
            if (dump.truncated)
                std::cerr << r.id << ": last keyframe record cut, ignored\n";
            r.keyframes = dump.records;
            if (r.keyframes.empty())
                throw std::runtime_error(r.id + ": no keyframes");
            for (size_t k = 0; k < r.keyframes.size(); ++k) {
                const auto& kf = r.keyframes[k];
                r.by_id[kf.id] = k;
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

        skid_slam::link::LinkModel link(s.link, position);
        skid_slam::exchange::Bus bus(link);

        // per robot: worker (own robot first) + MapFusion
        for (const auto& id : s.robots) {
            Robot& r = robots[id];
            std::vector<std::string> order{id};
            for (const auto& o : s.robots)
                if (o != id) order.push_back(o);
            r.worker = std::make_unique<Worker>(s, order, s.out + "/events_" + id + ".jsonl");
            r.fusion_log.open(s.out + "/fusion_" + id + ".jsonl");
            if (s.graph_log)
                r.graph_log.open(s.out + "/graph_" + id + ".jsonl");
        }
        double now = 0;
        for (const auto& id : s.robots) {
            Robot& r = robots[id];
            skid_slam::MapFusionConfig cfg;
            cfg.robot_id = r.fusion_name;
            cfg.robot_initial = "r0";
            cfg.matching = "symmetric";
            cfg.pcm_matrix_dir = s.out;
            skid_slam::MapFusion::Callbacks cb;
            Robot* rp = &r;
            cb.map_transform = [rp, &now](const Pose6D& p) {
                Json::Value v;
                v["event"] = "map_transform";
                v["replay_time"] = now;
                v["T_map_odom"] = poseJson(p);
                rp->fusion_log << json(v) << "\n";
            };
            cb.robot_transform = [rp, &now, &bus, &robot_of_fusion, backend = s.backend](const std::string& other,
                                                                                         const Pose6D& p) {
                Json::Value v;
                v["event"] = "estimate";
                v["replay_time"] = now;
                v["other"] = robot_of_fusion.at(other);
                v["T_other_this"] = poseJson(p);
                rp->fusion_log << json(v) << "\n";
                auto m = std::make_shared<TransformMsg>(TransformMsg{rp->fusion_name, other, p});
                if (backend)
                    bus.broadcast(rp->id, "transform", 6 * 8 + 16, now, m);
            };
            cb.log = [rp, &now](bool debug, const std::string& text) {
                if (debug) return;
                Json::Value v;
                v["event"] = "log";
                v["replay_time"] = now;
                v["text"] = text;
                rp->fusion_log << json(v) << "\n";
            };
            // the robot-frame graph after each optimization: a "frames" line in fusion_<robot>.jsonl (always; a
            // few per run), with --graph-log also in graph_<robot>.jsonl plus node_update records
            cb.frame_graph = [rp, &now, &robot_of_fusion, &robots, graph_log = s.graph_log](
                                 const skid_slam::MapFusion::FrameGraph& g) {
                    // robot frames in this robot's frame (MapFusion's are in robot 0's), edges as factors
                    const std::string own_name = rp->fusion_name;
                    const int own = own_name.back() - '0';
                    if (!g.frames.count(own))
                        return;
                    const Eigen::Matrix4d inv_own = toMatrix(g.frames.at(own)).inverse();
                    Json::Value v;
                    v["type"] = "frames";
                    v["replay_time"] = now;
                    for (const auto& [n, p] : g.frames)
                        v["frames"][robot_of_fusion.at("r" + std::to_string(n))] = poseJson(toPose6D(inv_own * toMatrix(p)));
                    v["edges"] = Json::Value(Json::arrayValue);
                    for (const auto& e : g.edges) {
                        Json::Value x;
                        x["type"] = "robot_frame";
                        x["a"] = robot_of_fusion.at("r" + std::to_string(e.a));
                        x["b"] = robot_of_fusion.at("r" + std::to_string(e.b));
                        x["T_a_b"] = poseJson(e.T_a_b);
                        x["own"] = e.own;
                        x["status"] = "accepted";
                        v["edges"].append(x);
                    }
                    v["event"] = "frames";
                    rp->fusion_log << json(v) << "\n";
                    if (!graph_log)
                        return;
                    v.removeMember("event");
                    rp->graph_log << json(v) << "\n";
                    // node_update: the held keyframes whose pose in this robot's frame (owner's frame placed by
                    // this optimization x pose_local) moved > 1 cm since last written (pose_local itself is fixed)
                    std::map<std::string, Eigen::Matrix4d> frame;
                    for (const auto& [n, p] : g.frames)
                        frame[robot_of_fusion.at("r" + std::to_string(n))] = inv_own * toMatrix(p);
                    for (const auto& [key, last] : rp->node_map) {
                        const auto f = frame.find(key.first);
                        if (f == frame.end())
                            continue;
                        const Robot& o = robots.at(key.first);
                        const Eigen::Matrix4d& L = o.keyframes[o.by_id.at(key.second)].T_local_sensor;
                        const Eigen::Matrix4d P = f->second * L;
                        if (last.has_value() && (P.topRightCorner<3, 1>() - last->topRightCorner<3, 1>()).norm() <= 0.01)
                            continue;
                        rp->node_map[key] = P;
                        Json::Value u;
                        u["type"] = "node_update";
                        u["replay_time"] = now;
                        u["id"] = Json::UInt64(key.second);
                        u["owner"] = key.first;
                        u["pose_local"] = matrixJson(L);
                        u["pose_map"] = matrixJson(P);
                        rp->graph_log << json(u) << "\n";
                    }
                };
            r.fusion = std::make_unique<skid_slam::MapFusion>(cfg, cb);
        }

        // --graph-log: a keyframe the robot holds (own or a teammate's), in its owner's local frame; the frames
        // records place every owner's frame in this robot's frame after each optimization
        auto graphNode = [&](Robot& r, const std::string& owner, std::uint64_t k, double t) {
            if (!s.graph_log)
                return;
            const Robot& o = robots.at(owner);
            const auto it = o.by_id.find(k);
            if (it == o.by_id.end())
                return;
            Json::Value v;
            v["type"] = "node";
            v["replay_time"] = t;
            v["id"] = Json::UInt64(k);
            v["owner"] = owner;
            v["own"] = owner == r.id;
            v["pose_local"] = matrixJson(o.keyframes[it->second].T_local_sensor);
            r.graph_log << json(v) << "\n";
            const auto last = r.last_node.find(owner);
            if (last != r.last_node.end()) {
                Json::Value e;
                e["type"] = "edge";
                e["kind"] = "odometry";
                e["status"] = "accepted";
                e["replay_time"] = t;
                e["from"] = Json::Value(Json::arrayValue);
                e["from"].append(owner); e["from"].append(Json::UInt64(last->second));
                e["to"] = Json::Value(Json::arrayValue);
                e["to"].append(owner); e["to"].append(Json::UInt64(k));
                r.graph_log << json(e) << "\n";
            }
            r.last_node[owner] = k;
            r.node_map[{owner, k}] = std::nullopt;
        };
        // inter-robot loops from the worker's events: a pair's hypotheses (in the PCM clique: pending until the
        // join, then accepted; out of it: pcm_rejected), RSSI rejections, registrations that did not fit
        auto graphLoops = [&](Robot& r, const Json::Value& e, double t) {
            if (!s.graph_log)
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
                r.graph_log << json(x) << "\n";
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
        };

        // a worker's events: joins go to MapFusion, scans it wants are served (own) or asked over the link
        std::function<void(Robot&, double)> sync = [&](Robot& r, double t) {
            for (const auto& e : r.worker->sync(t)) {
                const std::string ev = e["event"].asString();
                graphLoops(r, e, t);
                if (ev == "join") {
                    // T = T_target_source of the joined pair (the worker's pose graph after the join)
                    const std::string target = e["target_robot_id"].asString(), source = e["source_robot_id"].asString();
                    if (!robots.count(target) || !robots.count(source) || target == source)
                        continue;
                    Eigen::Matrix4d T;
                    for (int i = 0; i < 4; ++i)
                        for (int j = 0; j < 4; ++j) T(i, j) = e["T"][i][j].asDouble();
                    now = t;
                    if (s.full)
                        continue;  // full: the frame transform comes from SKiD's PCM over the crosses
                    if (source == r.id)
                        r.fusion->addPairwiseEstimate(robots[target].fusion_name, toPose6D(T));
                    else if (target == r.id)
                        r.fusion->addPairwiseEstimate(robots[source].fusion_name, toPose6D(T.inverse()));
                    else  // two teammates joined in this robot's worker: kept here, not shared (only own estimates are)
                        r.fusion->addRobotTransform(robots[source].fusion_name, robots[target].fusion_name, toPose6D(T));
                } else if (ev == "cross" && s.full) {
                    const std::string target = e["target_robot_id"].asString(), source = e["source_robot_id"].asString();
                    const bool own_target = target == r.id, own_source = source == r.id;
                    if (own_target == own_source || !robots.count(target) || !robots.count(source))
                        continue;  // a cross between two teammates: Commerge++'s, not this robot's loop
                    auto M = [&](const char* key) {
                        Eigen::Matrix4d X;
                        for (int i = 0; i < 4; ++i)
                            for (int j = 0; j < 4; ++j) X(i, j) = e[key][i][j].asDouble();
                        return X;
                    };
                    const Eigen::Matrix4d T = M("T");  // target kf <- source kf
                    skid_slam::MapFusion::InterRobotLoop l;
                    l.other = robots[own_target ? source : target].fusion_name;
                    l.own_index = (own_target ? e["target_keyframe_id"] : e["source_keyframe_id"]).asInt();
                    l.other_index = (own_target ? e["source_keyframe_id"] : e["target_keyframe_id"]).asInt();
                    l.own_pose = toPose6D(own_target ? M("X_target") : M("X_source"));
                    l.other_pose = toPose6D(own_target ? M("X_source") : M("X_target"));
                    l.T_otherkf_ownkf = toPose6D(own_target ? Eigen::Matrix4d(T.inverse()) : T);
                    l.noise_variance = 0.01f;  // every cross alike (Commerge++ weighs them alike above its fit floor)
                    l.rot_sigma_rad = s.loop_rot_sigma_rad;
                    l.trans_sigma_m = s.loop_trans_sigma_m;
                    now = t;
                    const auto v = r.fusion->addInterRobotLoop(l);
                    const std::string other = own_target ? source : target;
                    auto& ids = r.loop_cross[other];
                    ids.push_back(e["cross_id"].asInt());
                    {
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
                        if (s.graph_log)
                            r.graph_log << json(x) << "\n";
                        x.removeMember("type");
                        x["event"] = "pcm";
                        r.fusion_log << json(x) << "\n";
                    }
                } else if (ev == "cross_verdict" && s.full) {
                    if (s.graph_log) {
                        Json::Value x;
                        x["type"] = "commerge_verdict";
                        x["replay_time"] = t;
                        x["cross_id"] = e["cross_id"];
                        x["accepted"] = e["accepted"];
                        x["gate"] = e["gate"];
                        r.graph_log << json(x) << "\n";
                    }
                } else if (ev == "scans_wanted") {
                    std::vector<std::pair<std::string, std::uint64_t>> own;
                    for (const auto& q : e["scans"]) {
                        const std::string owner = q[0].asString();
                        const std::uint64_t k = q[1].asUInt64();
                        if (owner == r.id) own.emplace_back(owner, k);
                        else if (!robots.count(owner)) r.worker->scan(owner, k, nullptr);
                        else if (!r.asked.count({owner, k})) {
                            r.asked[{owner, k}] = t;
                            bus.send(r.id, owner, "scan_request", 8 + 8 + 4, t,
                                     std::make_shared<ScanRequestMsg>(ScanRequestMsg{k}));
                        }
                    }
                    for (const auto& [owner, k] : own) {
                        const auto it = r.by_id.find(k);
                        r.worker->scan(owner, k, it == r.by_id.end() ? nullptr : &r.keyframes[it->second].points);
                    }
                    if (!own.empty())
                        sync(r, t);
                }
            }
        };

        for (const auto& id : s.robots) {
            Robot& r = robots[id];
            bus.join(id, [&, rp = &r](const skid_slam::link::Message& m, double at) {
                now = at;
                Robot& r = *rp;
                if (m.type == "keyframe") {
                    const auto& k = *std::static_pointer_cast<const KeyframeMsg>(m.payload);
                    if (s.rssi)
                        r.worker->level(k.robot, k.stamp, k.level_dbm, level_1m, s.anchor_id);
                    r.worker->keyframe(k.robot, k.stamp, k.payload);
                    graphNode(r, k.robot, k.id, at);
                    sync(r, at);
                } else if (m.type == "scan_request") {
                    const auto& q = *std::static_pointer_cast<const ScanRequestMsg>(m.payload);
                    const auto it = r.by_id.find(q.keyframe);
                    const std::vector<Eigen::Vector3f>* pts = it == r.by_id.end() ? nullptr : &r.keyframes[it->second].points;
                    bus.send(r.id, m.from, "scan_response", 8 + 4 + 1 + (pts ? 12 * pts->size() : 0), at,
                             std::make_shared<ScanResponseMsg>(ScanResponseMsg{q.keyframe, pts}));
                } else if (m.type == "scan_response") {
                    const auto& q = *std::static_pointer_cast<const ScanResponseMsg>(m.payload);
                    if (!r.asked.erase({m.from, q.keyframe}))
                        return;  // already answered as missing (timeout)
                    r.worker->scan(m.from, q.keyframe, q.points);
                    sync(r, at);
                } else if (m.type == "transform") {
                    const auto& q = *std::static_pointer_cast<const TransformMsg>(m.payload);
                    Json::Value v;
                    v["event"] = "received_estimate";
                    v["replay_time"] = at;
                    v["from"] = robot_of_fusion.at(q.publisher);
                    v["other"] = robot_of_fusion.at(q.child);
                    v["T_other_publisher"] = poseJson(q.T_child_publisher);
                    r.fusion_log << json(v) << "\n";
                    r.fusion->addRobotTransform(q.publisher, q.child, q.T_child_publisher);
                }
            });
        }

        // scans asked of a teammate and not answered within scan_timeout_s: missing (as Hexplore's server)
        auto timeouts = [&](double t) {
            for (auto& [id, r] : robots) {
                bool any = false;
                for (auto it = r.asked.begin(); it != r.asked.end();) {
                    if (t - it->second > s.scan_timeout_s) {
                        r.worker->scan(it->first.first, it->first.second, nullptr);
                        it = r.asked.erase(it);
                        any = true;
                    } else ++it;
                }
                if (any) sync(r, t);
            }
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
            now = ev.t;
            Robot& r = robots[ev.robot];
            const double level = anchorLevel(r.id, ev.t);
            if (s.rssi)
                r.worker->level(r.id, ev.t, level, level_1m, s.anchor_id);
            r.worker->keyframe(r.id, ev.t, r.payloads[ev.k]);
            graphNode(r, r.id, r.keyframes[ev.k].id, ev.t);
            sync(r, ev.t);
            const auto& p = r.payloads[ev.k];
            // payload + robot index + stamp + the measured anchor level (as an R record)
            bus.broadcast(r.id, "keyframe", p.size() + 9 + 25 + s.anchor_id.size(), ev.t,
                          std::make_shared<KeyframeMsg>(KeyframeMsg{r.id, r.keyframes[ev.k].id, ev.t, p, level}));
            if (++done % 100 == 0)
                std::cerr << "replayed " << done << " / " << events.size() << " keyframes, t = " << ev.t << "\n";
        }
        const double end = events.back().t + s.tail_s;
        for (double t = events.back().t; t < end;) {
            t = std::min(end, t + 1.0);
            bus.runUntil(t);
            timeouts(t);
        }
        for (const auto& id : s.robots) {
            robots[id].worker->finish();
            sync(robots[id], end);
        }

        std::ofstream(s.out + "/link_log.csv") << link.logCsv();
        if (s.link.mode == "rssi")
            std::ofstream(s.out + "/link_state.csv") << "t,a,b,rssi_dbm,up\n" << link_state.str();
        Json::Value o;
        for (const auto& [id, org] : origins) {
            o[id]["x"] = org.x; o[id]["y"] = org.y; o[id]["yaw_rad"] = org.yaw; o[id]["dz"] = org.dz; o[id]["t"] = org.t;
            o[id]["fusion_name"] = robots[id].fusion_name;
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
