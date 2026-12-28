// One Commerge++ worker process (core/commergepp/commergepp_worker.py) driven over its stdin/stdout records
// (ROS-free). Moved unchanged from tools/replay/skid_replay.cpp so the replay and the ROS nodes share it.
#pragma once

#include <json/json.h>
#include <sys/types.h>

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace skid_slam {
namespace merge {

struct WorkerOptions
{
    std::string python = "/opt/skidpp_commergepp/bin/python", worker, config;
    bool guided = true, rssi = true;
    std::string hold = "10:0.5";
    double guided_max_error = 0.5, guided_reach_m = 10.0;
    double rssi_sigma_db = 0.1, rssi_reach_m = 10.0, rssi_margin_m = 1.0, rssi_floor_dbm = -90.0;
    // SKID_MATCHER: "inlier" (default; the worker as before) | "solid": SOLiD finds the places, KISS-Matcher + small_gicp
    // register the scans (commergepp_solid.py). kiss_register: the skid_kiss_register executable it runs.
    std::string matcher = "inlier", kiss_register;
    bool join_close = false;  // SKID_JOIN_CLOSE: before a join a registration counts only with a teammate near by its radio level
    bool crosses = false;  // emit "cross" / "cross_verdict" events (SKiD back end); default off = no such events
};

class CommergeppWorker
{
public:
    // order: this robot first, then its teammates (the worker's map is the first robot's frame)
    CommergeppWorker(const WorkerOptions& o, const std::vector<std::string>& order, const std::string& events_path);
    ~CommergeppWorker();
    CommergeppWorker(const CommergeppWorker&) = delete;
    CommergeppWorker& operator=(const CommergeppWorker&) = delete;

    int index(const std::string& robot) const;
    void keyframe(const std::string& robot, double stamp, const std::vector<std::uint8_t>& payload);
    void level(const std::string& robot, double stamp, double dbm, double level_1m, const std::string& anchor);
    // SKID_MEET_DIRECT: the level the robot's own arrival rule reads (record A; the meeting trigger only)
    void arrival(const std::string& robot, double stamp, double dbm);
    // SKID_JOIN_CLOSE: the level this robot measures of a teammate's radio (record L; commergepp_near.py)
    void mateLevel(const std::string& mate, double stamp, double dbm, double level_1m);
    // SKID_MEET_MATE_REGISTER: the coop node's proximity meeting n with a teammate (record M): one meet_direct
    // registration episode of this robot with it; answered by one "meet_proximity" event
    void proximity(const std::string& mate, double stamp, std::uint32_t n);
    // SKID_MATCHER=solid: the keyframe's R-SOLiD, before the keyframe itself (record D)
    void solid(const std::string& robot, std::uint64_t keyframe, const std::vector<float>& rsolid);
    // points == nullptr: the robot no longer has it (missing)
    void scan(const std::string& robot, std::uint64_t keyframe, const std::vector<Eigen::Vector3f>* points);
    void finish();
    // Every record so far processed: the events it gave, each noted with replay_time (also written to events_path).
    std::vector<Json::Value> sync(double replay_time);
    // An event of the merge itself (not the worker's) in the same events file, e.g. SKID_INTRA_LOOP's batches.
    void note(Json::Value e, double replay_time);

private:
    void record(char kind, const std::string& body);

    std::vector<std::string> order_;
    std::ofstream events_;
    pid_t pid_ = -1;
    FILE* to_ = nullptr;
    FILE* from_ = nullptr;
};

// one-line JSON as the replay writes it
std::string json(const Json::Value& v);

}  // namespace merge
}  // namespace skid_slam
