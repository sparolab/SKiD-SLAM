// Region agreement after the merge, one robot (SKID_COOP_CBBA=on; part C of the cooperative exploration, DESIGN.md).
// ROS 2 twin of exploration/ros1/skid_coop/src/coop_node.cpp: the same parameters, topics, events and log.
// What differs from ROS 1 is ROS itself: latched topics are transient_local, the queue sizes are QoS depths, the timer
// runs on the node clock (use_sim_time), and two threads serve the callbacks as the ROS 1 AsyncSpinner(2) did (one
// reentrant callback group; mu_ guards the state as before).
// gbplanner/coop/team_known carries the cells that became known since the teammate's last message, and the node always
// adds them up, as the ROS 1 node does since "Region agreement: always keep the teammates' whole announced map, no
// switch" (no SKID_* variable, no launch argument).
// TEST ONLY: ~test_replace_mate_map (default false; not set by any launch file or profile) makes each message replace
// the teammate's cells, as the ROS 1 node of 6b88be5..388f144 did. It exists only so that the A/B replay
// (test/replay/drive_ros2.py --replace) can be compared line for line with that ROS 1 node; never use it in a run.
//
// A thin wrapper of SKiD core's coop library (core/include/skid_slam/coop): the terrain layer (terrain.hpp),
// the regions and bids (regions.hpp), the agreement (cbba.hpp) and who steers (steer.hpp). The planner only obeys
// gbplanner/coop_target and gbplanner/coop_assign (gbplanner_ros.patch, PlanningParams/coop_cbba).
//
// Params:  ~robot (default: the namespace), ~mates (list or comma-separated), ~platform (scout | anymal_c | drone),
//          ~config_dir (skid_hardware/config/coop), ~log_dir ('' = none), ~enabled (default true; false = the node
//          publishes nothing, as if absent), ~plan_period_s (5), ~terrain_period_s (2), ~tick_s (0.2)
// In  (/<robot>/...): registered_scan (PointCloud2, map frame), gbplanner/odometry, gbplanner/coop/known (own cells),
//          gbplanner/coop/self (announced speed), gbplanner/coop/team_known, gbplanner/coop/mate_frame,
//          gbplanner/coop/mate, coop/joined, rf_arrival_hold, rssi_post_join_guidance, rssi_guidance_active
//          (Bool, optional), rendezvous/wait_phase (String, optional: WaitExcursion's phase, branch m3-wait),
//          skid/link/<mate>/coop_auction, skid/link/<mate>/coop_terrain (UInt8MultiArray)
//          With ~no_route_giveback (SKID_ROUTE_RECHECK): gbplanner/no_route (Bool: no way to the target left / taken
//          back) and gbplanner_status; with ~ignore_empty_ok (SKID_COOP_IGNORE_EMPTY_OK): gbplanner/trajectory
//          (MultiDOFJointTrajectory); with ~stuck_word (SKID_AERIAL_ESCAPE_BY_TIME): aerial/stuck (Bool).
//          ~no_motion_giveback (SKID_COOP_NO_MOTION_GIVEBACK), ~log_dropped (SKID_COOP_LOG_DROPPED, log only: event
//          dropped_groups), ~fence_area with ~fence_spawn_x / _y / _yaw (SKID_COOP_REGION_FENCE: the scene's outline in
//          the world frame as x0, y0, x1, y1, ... and this robot's start pose there). All default off, as in ROS 1.
//          ~meet_mate_proximity_m (SKID_MEET_MATE_PROXIMITY_M, default 0 = off): a joined teammate within this many
//          metres (its pose from gbplanner/coop/mate, i.e. received over the link) after the pair parted is a natural
//          meeting (skid_coop/meeting_coordinator.hpp); events mate_proximity_enter / mate_proximity_leave /
//          the pair's 8 m gate reads skid/link/<mate>/coop_self (the teammate's own frame); mate_meeting_held (why: not_moved_8m, min_gap, fusion_pending, rendezvous_hold, stale_position)
//          ~meet_mate_register (SKID_MEET_MATE_REGISTER, default off; needs ~meet_mate_proximity_m > 0): the
//          proximity meeting as one ordered episode -- mate_meeting_open, mate_register_request (out
//          coop/meet_register {"mate","meeting"} to this robot's merge node, at the closest approach), its report
//          (in skid/meet_registered), mate_meeting_closed (the meeting's record), then the one fusion_complete; at
//          the latest ~meet_mate_register_timeout_s (SKID_MEET_MATE_REGISTER_TIMEOUT_S, default 60) after the
//          opening. CBBA is not touched before that fusion_complete.
//          ~meet_mate_register_at (SKID_MEET_MATE_REGISTER_AT, default closest = as above): distance | rssi delay
//          that one request until the teammate is within ~meet_mate_register_m (SKID_MEET_MATE_REGISTER_M, 5), or
//          (rssi) this robot's own radio level of the teammate is at least ~meet_mate_register_dbm
//          (SKID_MEET_MATE_REGISTER_DBM, -40): in ~rf_links (/sionna_observation/links,
//          skid_rf_sim/SionnaLinkObservation), the VALID observations with rx = this robot and tx = the teammate;
//          no position or distance is read from them. Otherwise it is asked when the pair parts again, or
//          ~meet_mate_register_max_wait_s (SKID_MEET_MATE_REGISTER_MAX_WAIT_S, 120) after the opening
//          (why: within_distance, within_rssi, parting, episode_end, max_wait); a teammate entering the range
//          meanwhile joins the meeting (mate_meeting_joined). meeting_coordinator.hpp has the rules.
// Out: skid/out/coop_auction, skid/out/coop_terrain (UInt8MultiArray, for the link relay),
//      gbplanner/coop_target (PointStamped; NaN point = none), gbplanner/coop_assign (PointCloud2 x y z intensity:
//      centres of the regions every robot holds, intensity 1 = this robot's, 0 = a teammate's; empty = rule 2),
//      coop/cbba_status (String, JSON events)
// Log: <log_dir>/coop_cbba_<robot>.jsonl: rounds and their reasons, the assigned region (key, centre, way, gain,
//      predicted arrival = way / announced speed, which includes turning and stops), arrival (within 10 m), every
//      change with its reason, and on leaving a region the predicted gain against the part of it the team has seen.
// Planned meetings (~meet_mode = SKID_MEET, default off; core coop/meet.hpp): in/out skid/link/<mate>/coop_epoch,
//      skid/out/coop_epoch (PROPOSE, COST, COMMIT, ACK); ~max_gap_s (SKID_MEET_MAX_GAP_S, default 360). Every round
//      apart carries the deadline (back at P by t_meet), going to P outranks the regions (steer.hpp), the wait at P is
//      skid_rendezvous's WaitExcursion around P. Log: meet_* events (gather, propose, cost, commit, commit_in, part,
//      arrive, missed, gather_timeout), meet_plan per plan apart (time left, way to P, return time of the bundle),
//      meet_wait (the wait's events), and the meeting fields of the state line.
// Debug (off unless set): SKID_COOP_CALLBACK_TRACE=<dir> writes <dir>/cb_trace_<robot>.csv, one line per callback
//      (subscriptions, the tick) and per /clock update: name, callback group, thread id, wall start/end (steady ns),
//      simulated start/end, and a note (why a tick returned early, the frame of a mate_frame). For timing studies only;
//      the node's decisions do not read it.
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <skid_msgs/msg/commerge_map_merge_state.hpp>
#include <skid_rf_sim/msg/sionna_link_observation.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include <Eigen/Geometry>

#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <thread>
#include <chrono>
#include <cstdlib>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <optional>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include "skid_rendezvous/wait_excursion.hpp"
#include "skid_coop/first_auction.hpp"
#include "skid_coop/meeting_coordinator.hpp"
#include "skid_slam/coop/cbba.hpp"
#include "skid_slam/coop/approach.hpp"
#include "skid_slam/coop/meet.hpp"
#include "skid_slam/coop/regions.hpp"
#include "skid_slam/coop/steer.hpp"
#include "skid_slam/coop/bidlog.hpp"
#include "skid_slam/coop/terrain.hpp"
#include "skid_slam/coop/wire.hpp"

using namespace skid_slam::coop;

namespace {

// ~mates: a list of names or one comma-separated string
std::vector<std::string> namesOf(const rclcpp::ParameterValue& v)
{
    std::vector<std::string> out;
    if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
        out = v.get<std::vector<std::string>>();
    } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
        std::stringstream ss(v.get<std::string>());
        for (std::string s; std::getline(ss, s, ',');) {
            s.erase(0, s.find_first_not_of(" \t"));
            s.erase(s.find_last_not_of(" \t") + 1);
            if (!s.empty()) out.push_back(s);
        }
    }
    return out;
}

std::string robotOfFrame(const std::string& frame)
{
    std::string f = frame;
    if (!f.empty() && f[0] == '/') f = f.substr(1);
    return f.substr(0, f.find('/'));
}

Eigen::Matrix4d matrixOf(const geometry_msgs::msg::Transform& t)
{
    Eigen::Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
    T.block<3, 1>(0, 3) = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
    return T;
}

std::string num(double v)
{
    if (!std::isfinite(v)) return "null";
    char b[32];
    std::snprintf(b, sizeof(b), "%.2f", v);
    return b;
}

std::int64_t cellKey3(double x, double y, double z, double c)
{
    const std::int64_t a = std::int64_t(std::floor(x / c)) & 0x1fffff, b = std::int64_t(std::floor(y / c)) & 0x1fffff,
                       d = std::int64_t(std::floor(z / c)) & 0x1fffff;
    return (a << 42) | (b << 21) | d;
}

// Seconds as ROS 1's ros::Time::toSec() computes them (sec + 1e-9 nsec), not rclcpp's (1e-9 ns): every comparison of
// times in this node (the 1 s state line, plan periods, gaps) then falls exactly as in the ROS 1 node.
double toSec(std::int64_t ns)
{
    const std::int64_t sec = ns >= 0 ? ns / 1000000000 : -((-ns + 999999999) / 1000000000);
    return double(sec) + 1e-9 * double(ns - sec * 1000000000);
}
double secondsOf(const builtin_interfaces::msg::Time& t) { return double(t.sec) + 1e-9 * double(t.nanosec); }

// The node's files (coop_cbba_<robot>.jsonl, the callback trace) are written by a thread of their own, line by line and
// flushed when the queue runs empty, in the order the callbacks wrote them. A callback only queues the line: a slow
// disk (an append to an ext4 file on a busy hard disk can block for tens of milliseconds to seconds) then never holds
// up a callback, the tick or mu_. The file's content and order are those of the ROS 1 node, which wrote in the callback.
class LineWriter
{
public:
    ~LineWriter() { close(); }
    bool open(const std::string& path, std::ios::openmode mode)
    {
        out_.open(path, mode);
        if (!out_) return false;
        thread_ = std::thread([this] { run(); });
        return true;
    }
    bool is_open() const { return out_.is_open(); }
    void write(std::string line)
    {
        {
            std::lock_guard<std::mutex> lock(m_);
            q_.push_back(std::move(line));
        }
        cv_.notify_one();
    }
    void close()
    {
        if (!thread_.joinable()) return;
        {
            std::lock_guard<std::mutex> lock(m_);
            stop_ = true;
        }
        cv_.notify_one();
        thread_.join();  // writes what is queued, then ends
        out_.close();
    }

private:
    void run()
    {
        std::unique_lock<std::mutex> lock(m_);
        for (;;) {
            cv_.wait(lock, [this] { return stop_ || !q_.empty(); });
            if (q_.empty()) return;  // stop_ and nothing left
            std::deque<std::string> batch;
            batch.swap(q_);
            lock.unlock();
            for (const auto& l : batch) out_ << l;
            out_ << std::flush;  // complete lines in the file while the run goes on, as before
            lock.lock();
        }
    }
    std::ofstream out_;
    std::thread thread_;
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<std::string> q_;
    bool stop_ = false;
};

// SKID_COOP_CALLBACK_TRACE: the per-callback timing log (see the head). A note set inside a callback goes into its line.
thread_local std::string trace_note;
void traceNote(const std::string& n) { trace_note = n; }
std::int64_t steadyNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class CoopNode : public rclcpp::Node
{
public:
    CoopNode() : rclcpp::Node("coop_node"), layer_(P_)
    {
        cbg_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        sub_opts_.callback_group = cbg_;
        robot_ = param<std::string>("robot", get_namespace());
        while (!robot_.empty() && robot_[0] == '/') robot_ = robot_.substr(1);
        coordinator_ = skid_coop::MeetingCoordinator(robot_);
        if (const char* dir = std::getenv("SKID_COOP_CALLBACK_TRACE"); dir && *dir) {
            if (!trace_.open(std::string(dir) + "/cb_trace_" + robot_ + ".csv", std::ios::out | std::ios::trunc)) throw std::runtime_error(std::string("coop_node: cannot open the callback trace in ") + dir);
            trace_.write("name,group,tid,wall_start_ns,wall_end_ns,sim_start_s,sim_end_s,note\n");
            // every /clock update (rclcpp's clock thread): a forward jump of at least 1 ns calls this
            rcl_jump_threshold_t th;
            th.on_clock_change = true;
            th.min_forward.nanoseconds = 1;
            th.min_backward.nanoseconds = -1;
            clock_jump_ = get_clock()->create_jump_callback(nullptr, [this](const rcl_time_jump_t&) {
                const std::int64_t w = steadyNs();
                const double t = nowS();
                // the note: how long the tick timer still has to wait at this time, in ns (<= 0: due)
                const auto timer = std::atomic_load(&trace_timer_);
                traceLine("clock", "clock_thread", w, w, t, t,
                          timer ? "until_ns=" + std::to_string(timer->time_until_trigger().count()) : std::string());
            }, th);
        }
        rcl_interfaces::msg::ParameterDescriptor any;
        any.dynamic_typing = true;
        for (const auto& m : namesOf(declare_parameter("mates", rclcpp::ParameterValue(), any)))
            if (m != robot_) mates_.push_back(m);
        const std::string platform = param<std::string>("platform", "");
        const std::string dir = param<std::string>("config_dir", "");
        enabled_ = param("enabled", true);
        plan_period_ = param("plan_period_s", 5.0);
        terrain_period_ = param("terrain_period_s", 2.0);
        const double tick = param("tick_s", 0.2);
        const std::string log_dir = param<std::string>("log_dir", "");
        if (robot_.empty() || platform.empty() || dir.empty()) throw std::runtime_error("coop_node: ~robot, ~platform, ~config_dir needed");
        cfg_ = readRobotConfig(dir + "/" + platform + ".yaml");
        // the terrain plane every robot fits and sends: the one the ANYmal's limits are defined on
        P_.terrain_fit = readRobotConfig(dir + "/anymal_c.yaml").fit;
        // part C option (a), SKID_COOP_KEEP (default off): the same region keeps its assignment across rounds
        P_.keep_while_progressing = param("keep_while_progressing", false);
        P_.no_exhausted_pin = param("no_exhausted_pin", false);
        P_.way_progress = param("way_progress", false);
        // SKID_STEER_CONTINUE_DEADLINE (default off): a continued region gets a new arrival deadline (params.hpp)
        P_.continue_deadline = param("continue_deadline", false);
        // SKID_COOP_CONTINUE_REKEY (default off): a continued region keeps its assignment's gain cells under the new
        // key; low_remaining / stalled_near give-backs after arrival (params.hpp)
        P_.continue_rekey = param("continue_rekey", false);
        // SKID_COOP_GAIN_ENVELOPE (default off): a region's gain counts voxels only up to the robot's reach (params.hpp)
        P_.gain_envelope = param("gain_envelope", false);
        // SKID_COOP_CONSUMED_CONFIRM (default off = 1): plans in a row without the agreed region before "consumed"
        P_.consumed_confirm_plans = param("consumed_confirm_plans", 1);
        // SKID_COOP_AIR_BAND (default off = 0): a drone's column is passable with a known free cell up to this height
        // above its ground (params.hpp air_band_top_m); ground robots unchanged
        P_.air_band_top_m = param("air_band_top_m", 0.0);
        // SKID_COOP_AGREED_REGION (default off): hold the agreed region itself (steer.hpp), and tell the planner bridge
        // at once when the assignment changes (coop/assigned), so the planner does not finish its old path first
        P_.agreed_region = param("agreed_region", false);
        // SKID_MEET (default off): planned meetings
        P_.meet_mode = param<std::string>("meet_mode", "off");
        P_.max_gap_s = param("max_gap_s", P_.max_gap_s);
        if (P_.meet_mode != "off" && P_.meet_mode != "periodic" && P_.meet_mode != "opportunistic")
            throw std::runtime_error("coop_node: ~meet_mode must be off, periodic, or opportunistic, not " + P_.meet_mode);
        P_.idle_round = param("idle_round", false);  // SKID_COOP_IDLE_ROUND (default off)
        P_.idle_gap = param("idle_gap", false);      // SKID_COOP_IDLE_GAP (default off)
        approach_on_ = param("meet_approach", false);        // SKID_MEET_APPROACH (coop/approach.hpp)
        P_.giveback_zone = param("giveback_zone", false);    // SKID_COOP_GIVEBACK_ZONE
        P_.meeting_join = param("meeting_join", false);      // SKID_COOP_MEETING_JOIN
        P_.target_spacing = param("target_spacing", false);  // SKID_COOP_TARGET_SPACING
        P_.heard_only = param("heard_only", false);          // SKID_COOP_HEARD_ONLY
        P_.consumed_seen = param("consumed_seen", false);    // SKID_COOP_CONSUMED_SEEN
        {   // SKID_COOP_REGION_FENCE: the scene's outline (world) and this robot's start pose, as scene_fence.py gets them.
            // ROS 1 takes a list of points; a ROS 2 parameter has no nested list, so here it is x0, y0, x1, y1, ...
            const auto area = declare_parameter("fence_area", rclcpp::ParameterValue(), any);
            const auto spawn_x = declare_parameter("fence_spawn_x", rclcpp::ParameterValue(), any);
            const double y0 = param("fence_spawn_y", 0.0), yaw = param("fence_spawn_yaw", 0.0);
            if (area.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
                std::vector<double> xy;
                if (area.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) xy = area.get<std::vector<double>>();
                else if (area.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
                    for (const std::int64_t v : area.get<std::vector<std::int64_t>>()) xy.push_back(double(v));
                const auto type = spawn_x.get_type();
                const bool has_spawn = type == rclcpp::ParameterType::PARAMETER_DOUBLE || type == rclcpp::ParameterType::PARAMETER_INTEGER;
                if (xy.size() < 6 || xy.size() % 2 != 0 || !has_spawn)
                    throw std::runtime_error("fence_area needs at least three points and the start pose");
                const double x0 = type == rclcpp::ParameterType::PARAMETER_INTEGER ? double(spawn_x.get<std::int64_t>()) : spawn_x.get<double>();
                for (std::size_t i = 0; i + 1 < xy.size(); i += 2) {
                    const double dx = xy[i] - x0, dy = xy[i + 1] - y0;
                    P_.keep_in.emplace_back(std::cos(yaw) * dx + std::sin(yaw) * dy, -std::sin(yaw) * dx + std::cos(yaw) * dy);
                }
                // console only (not in ROS 1, not in the log file): the fence as the region agreement gets it
                std::string line;
                for (const auto& p : P_.keep_in) {
                    char b[64];
                    std::snprintf(b, sizeof(b), " (%.3f, %.3f)", p.x(), p.y());
                    line += b;
                }
                RCLCPP_INFO(get_logger(), "region fence in this robot's start frame, %zu points:%s", P_.keep_in.size(), line.c_str());
            }
        }
        // TEST ONLY (see the head): the ROS 1 node of 6b88be5..388f144's team_known, for the A/B replay
        test_replace_mate_map_ = testOnlyFlag("test_replace_mate_map");
        // SKID_COOP_UNREACHABLE_GIVEBACK (default off): give the held region back when the navigation refuses near it
        // (params.hpp; inputs: the ART adapter's planner_adapter/status and the planner's gbplanner_status)
        P_.unreachable_giveback = param("unreachable_giveback", false);
        P_.no_route_giveback = param("no_route_giveback", false);  // SKID_ROUTE_RECHECK
        P_.no_motion_giveback = param("no_motion_giveback", false);  // SKID_COOP_NO_MOTION_GIVEBACK
        P_.unreachable_k = param("unreachable_k", P_.unreachable_k);
        P_.unreachable_no_path_s = param("unreachable_no_path_s", P_.unreachable_no_path_s);
        P_.unreachable_margin_m = param("unreachable_margin_m", P_.unreachable_margin_m);  // R = extent + this
        P_.unreachable_block_s = param("unreachable_block_s", P_.unreachable_block_s);
        // meeting rules R1-R4 (params.hpp; SKID_MEET_WAYS_ONLY / _TIMEBOX / _REFILL / _WINDOW, default off)
        P_.meet_ways_only = param("meet_ways_only", false);
        P_.meet_timebox = param("meet_timebox", false);
        P_.meet_refill = param("meet_refill", false);
        P_.meet_window = param("meet_window", false);
        P_.meet_copresence = param("meet_copresence", false);  // SKID_MEET_COPRESENCE
        P_.release_on_arrival = param("release_on_arrival", false);  // SKID_COOP_RELEASE_ON_ARRIVAL
        P_.keep_target = param("keep_target", false);  // SKID_COOP_KEEP_TARGET
        log_dropped_ = param("log_dropped", false);    // SKID_COOP_LOG_DROPPED, log only
        P_.free_local = param("free_local", false);    // SKID_COOP_FREE_LOCAL
        P_.auction_min_gap_s = param("auction_min_gap_s", P_.auction_min_gap_s);  // SKID_COOP_AUCTION_MIN_GAP_S
        P_.free_explore_s = param("free_explore_s", P_.free_explore_s);  // SKID_COOP_FREE_EXPLORE_S (0 = no timer)
        // SKID_MEET_MATE_PROXIMITY_M (default 0 = off): natural meetings of joined robots from their distance
        // (meeting_coordinator.hpp); leave at R + ~meet_mate_leave_margin_m, a teammate position older than
        // ~meet_mate_max_age_s (3 of its 2 s periods) starts nothing
        mate_proximity_m_ = param("meet_mate_proximity_m", 0.0);
        coordinator_.setMateProximity(mate_proximity_m_, param("meet_mate_leave_margin_m", 5.0),
                                      param("meet_mate_max_age_s", 6.0));
        // SKID_MEET_MATE_REGISTER (default off; with SKID_MEET_MATE_PROXIMITY_M): the proximity meeting as one
        // ordered episode -- registration, optimisation, exchange, one auction (meeting_coordinator.hpp);
        // ~meet_mate_register_timeout_s (SKID_MEET_MATE_REGISTER_TIMEOUT_S): the auction waits at most this long
        coordinator_.setMateRegister(param("meet_mate_register", false), param("meet_mate_register_timeout_s", 60.0));
        // SKID_MEET_MATE_REGISTER_AT (default closest = as before): when the meeting's one request is made
        // (meeting_coordinator.hpp); the three values beside it are read only by distance / rssi
        coordinator_.setMateRegisterAt(param<std::string>("meet_mate_register_at", "closest"),
                                       param("meet_mate_register_m", 5.0), param("meet_mate_register_dbm", -40.0),
                                       param("meet_mate_register_max_wait_s", 120.0));
        // SKID_COOP_FIRST_AUCTION_WHOLE_TEAM (default off): no auction before this robot's merge holds every teammate
        // (first_auction.hpp)
        std::set<std::string> whole(mates_.begin(), mates_.end());
        whole.insert(robot_);
        first_auction_ = skid_coop::FirstAuctionGate(param("first_auction_whole_team", false), whole);
        fusion_gate_ = skid_slam::coop::FusionAuction(P_.fusion_wait_s);
        P_.meet_near = param("meet_near", false);
        steer_ = Steer(P_);
        idle_ = IdleRound(P_);
        layer_ = TerrainLayer(P_);
        if (!log_dir.empty()) log_.open(log_dir + "/coop_cbba_" + robot_ + ".jsonl", std::ios::app);
        agent_ = std::make_unique<Agent>(robot_, P_, cfg_.body, [this]() { return computeRegions(); });
        if (P_.meetOn()) {
            std::vector<std::string> team = mates_;
            team.push_back(robot_);
            Meeting::Hooks h;
            h.candidates = [this]() { return meetCandidates(); };
            h.ways = [this](const std::vector<Eigen::Vector3d>& pts) { return meetWays(pts); };
            h.frame = [this](const std::string& r, Eigen::Matrix4d& T) {
                auto it = T_own_mate_.find(r);
                if (it == T_own_mate_.end()) return false;
                T = it->second;
                return true;
            };
            meet_ = std::make_unique<Meeting>(robot_, team, P_, h);
        }

        const std::string r = "/" + robot_ + "/";
        sub<sensor_msgs::msg::PointCloud2>(r + "registered_scan", 5, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onScan(m); });
        sub<nav_msgs::msg::Odometry>(r + "gbplanner/odometry", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdom(m); });
        sub<sensor_msgs::msg::PointCloud2>(r + "gbplanner/coop/known", 200, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onOwnKnown(m); });
        sub<nav_msgs::msg::Odometry>(r + "gbplanner/coop/self", 5, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onSelf(m); });
        sub<sensor_msgs::msg::PointCloud2>(r + "gbplanner/coop/team_known", 200, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onTeamKnown(m); });
        sub<geometry_msgs::msg::TransformStamped>(r + "gbplanner/coop/mate_frame", 20, [this](geometry_msgs::msg::TransformStamped::ConstSharedPtr m) { onMateFrame(m); });
        sub<nav_msgs::msg::Odometry>(r + "gbplanner/coop/mate", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onMate(m); });
        // SKID_MEET_MATE_PROXIMITY_M: each teammate's pose in its own odometry frame, as the link delivers it (the
        // message coop_view turns into gbplanner/coop/mate): the pair's 8 m gate measures the teammate's motion in
        // it, so that a change of the merge's frame transform is not taken for motion
        if (coordinator_.mateProximity())
            for (const auto& mate : mates_)
                sub<nav_msgs::msg::Odometry>(r + "skid/link/" + mate + "/coop_self", 20,
                    [this, mate](const nav_msgs::msg::Odometry::ConstSharedPtr m) {
                        std::lock_guard<std::mutex> lock(mu_);
                        const auto& q = m->pose.pose.position;
                        coordinator_.mateOdometry(mate, Eigen::Vector3d(q.x, q.y, q.z), secondsOf(m->header.stamp));
                    });
        // SKID_MEET_MATE_REGISTER: the request to this robot's merge node and its one report per request
        if (coordinator_.mateRegister()) {
            meet_register_pub_ = create_publisher<std_msgs::msg::String>(r + "coop/meet_register", rclcpp::QoS(10));
            sub<std_msgs::msg::String>(r + "skid/meet_registered", 10,
                [this](const std_msgs::msg::String::ConstSharedPtr m) {
                    std::lock_guard<std::mutex> lock(mu_);
                    std::string mate;
                    std::uint64_t meeting = 0;
                    skid_coop::MeetingCoordinator::Registered reg;
                    if (!skid_coop::MeetingCoordinator::parseRegistered(m->data, mate, meeting, reg)) {
                        RCLCPP_WARN(get_logger(), "[coop %s] meet_registered not understood: %s", robot_.c_str(), m->data.c_str());
                        return;
                    }
                    coordinator_.registered(mate, meeting, reg, nowS());
                });
        }
        // SKID_MEET_MATE_REGISTER_AT = rssi: this robot's own radio level of each teammate (rx = this robot, tx = the
        // teammate), as its radio reports it; nothing else of the observation is read
        if (coordinator_.mateRegisterAt() == skid_coop::MeetingCoordinator::RegisterAt::kRssi)
            sub<skid_rf_sim::msg::SionnaLinkObservation>(
                param<std::string>("rf_links", "/sionna_observation/links"), 200,
                [this](const skid_rf_sim::msg::SionnaLinkObservation::ConstSharedPtr m) {
                    if (m->rx_id != robot_ || m->status != "VALID" ||
                        std::find(mates_.begin(), mates_.end(), m->tx_id) == mates_.end())
                        return;
                    std::lock_guard<std::mutex> lock(mu_);
                    coordinator_.mateRssi(m->tx_id, m->simulated_rx_power_dbm, secondsOf(m->source_stamp));
                });
        sub<std_msgs::msg::Bool>(r + "rf_arrival_hold", 2, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(mu_);
            if (hold_ && !m->data && hold_seen_ && !T_own_mate_.empty()) disable_planned_meet_ = true;
            hold_seen_ = hold_seen_ || m->data;
            hold_ = m->data;
            coordinator_.proximity(m->data, "rssi_arrival");
        }, true);  // latched (the inlet)
        // Natural meetings do not use a second planned meeting point. A new accepted
        // map relation below is the only trigger for the post-registration CBBA round.
        sub<skid_msgs::msg::CommergeMapMergeState>(r + "skid/map_merge/state", 5, [this](skid_msgs::msg::CommergeMapMergeState::ConstSharedPtr m) { onMergeState(m); });
        sub<std_msgs::msg::Bool>(r + "rssi_post_join_guidance", 2, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(mu_);
            if (post_join_guidance_ && !m->data && post_join_guidance_seen_ && !T_own_mate_.empty())
                disable_planned_meet_ = true;
            post_join_guidance_seen_ = post_join_guidance_seen_ || m->data;
            post_join_guidance_ = m->data;
            coordinator_.proximity(m->data, "post_join_guidance");
        }, true);  // latched (the inlet)
        sub<std_msgs::msg::Bool>(r + "rssi_guidance_active", 2, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(mu_);
            guidance_active_ = m->data;
        }, true);  // latched (the inlet)
        sub<std_msgs::msg::String>(r + "rendezvous/wait_phase", 5, [this](const std_msgs::msg::String::ConstSharedPtr m) { wait_ = waitPhaseOf(m->data); });
        if (param("stuck_word", false))  // SKID_AERIAL_ESCAPE_BY_TIME: the drone's flight layer says that it is stuck
            sub<std_msgs::msg::Bool>(r + "aerial/stuck", 5, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(mu_);
                stuck_ = m->data;
            });
        if (P_.unreachable_giveback) {
            sub<std_msgs::msg::String>(r + "planner_adapter/status", 20, [this](const std_msgs::msg::String::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(mu_);
                nav_feed_.artStatus(m->data);
            });
            sub<std_msgs::msg::Bool>(r + "gbplanner_status", 20, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(mu_);
                nav_feed_.plannerStatus(nowS(), m->data);
            });
        }
        if (P_.no_route_giveback) {  // the planner's word that no way to its target is left, and its taking back
            sub<std_msgs::msg::Bool>(r + "gbplanner/no_route", 5, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(mu_);
                if (m->data) no_route_t_ = nowS();
                else if (agent_) agent_->endAvoids();
            });
            if (!P_.unreachable_giveback)
                sub<std_msgs::msg::Bool>(r + "gbplanner_status", 20, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
                    std::lock_guard<std::mutex> lock(mu_);
                    nav_feed_.plannerStatus(nowS(), m->data);
                });
        }
        ignore_empty_ok_ = param("ignore_empty_ok", false);
        if (ignore_empty_ok_) {  // SKID_COOP_IGNORE_EMPTY_OK (NavFeed)
            nav_feed_.ignoreEmptyOk(true);
            sub<trajectory_msgs::msg::MultiDOFJointTrajectory>(r + "gbplanner/trajectory", 5,
                [this](const trajectory_msgs::msg::MultiDOFJointTrajectory::ConstSharedPtr m) {
                    std::vector<Eigen::Vector3d> v;
                    for (const auto& p : m->points)
                        if (!p.transforms.empty())
                            v.emplace_back(p.transforms[0].translation.x, p.transforms[0].translation.y, p.transforms[0].translation.z);
                    std::lock_guard<std::mutex> lock(mu_);
                    nav_feed_.plannerPath(v);
                });
        }
        for (const auto& m : mates_) {
            sub<std_msgs::msg::UInt8MultiArray>(r + "skid/link/" + m + "/coop_auction", 50,
                [this](const std_msgs::msg::UInt8MultiArray::ConstSharedPtr msg) { onAuction(*msg); });
            sub<std_msgs::msg::UInt8MultiArray>(r + "skid/link/" + m + "/coop_terrain", 50,
                [this, m](const std_msgs::msg::UInt8MultiArray::ConstSharedPtr msg) { onTerrain(m, *msg); });
            if (meet_)
                sub<std_msgs::msg::UInt8MultiArray>(r + "skid/link/" + m + "/coop_epoch", 50,
                    [this](const std_msgs::msg::UInt8MultiArray::ConstSharedPtr msg) { onMeet(*msg); });
        }
        auction_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(r + "skid/out/coop_auction", rclcpp::QoS(50));
        terrain_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(r + "skid/out/coop_terrain", rclcpp::QoS(50));
        if (approach_on_) {  // the planned meetings' channel: subscribed above with SKID_MEET=periodic
            if (!meet_) throw std::runtime_error("coop_node: ~meet_approach needs ~meet_mode periodic");
            approach_ = Approach(robot_);
            approach_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(r + "skid/out/coop_epoch", rclcpp::QoS(50));
        }
        if (meet_) meet_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(r + "skid/out/coop_epoch", rclcpp::QoS(50));
        // the meeting phase for skid_merge (SKID_INTRA_LOOP: pose batches only at meetings), latched, on change
        intra_natural_ = param("intra_natural", false);  // SKID_INTRA_NATURAL: pose batches at natural meetings
        if (meet_ || intra_natural_) meet_state_pub_ = create_publisher<std_msgs::msg::String>(r + "coop/meet_state", rclcpp::QoS(2).transient_local());
        target_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(r + "gbplanner/coop_target", rclcpp::QoS(2).transient_local());
        assign_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(r + "gbplanner/coop_assign", rclcpp::QoS(2).transient_local());
        cbba_enabled_pub_ = create_publisher<std_msgs::msg::Bool>(r + "gbplanner/coop/cbba_enabled", rclcpp::QoS(1).transient_local());
        std_msgs::msg::Bool cbba_disabled;
        cbba_disabled.data = false;
        cbba_enabled_pub_->publish(cbba_disabled);
        status_pub_ = create_publisher<std_msgs::msg::String>(r + "coop/cbba_status", rclcpp::QoS(50));
        assigned_pub_ = create_publisher<std_msgs::msg::String>(r + "coop/assigned", rclcpp::QoS(2).transient_local());
        timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(tick), [this] {
            if (!trace_.is_open()) return onTick();
            const std::int64_t w0 = steadyNs();
            const double s0 = nowS();
            trace_note.clear();
            onTick();
            traceLine("tick", "reentrant", w0, steadyNs(), s0, nowS(), trace_note);
        }, cbg_);
        if (trace_.is_open()) std::atomic_store(&trace_timer_, timer_);
        event("start", "{\"platform\":\"" + cfg_.platform + "\",\"enabled\":" + (enabled_ ? "true" : "false") +
                         ",\"keep_while_progressing\":" + (P_.keep_while_progressing ? "true" : "false") +
                         ",\"no_exhausted_pin\":" + (P_.no_exhausted_pin ? "true" : "false") +
                         ",\"way_progress\":" + (P_.way_progress ? "true" : "false") +
                         ",\"continue_deadline\":" + (P_.continue_deadline ? "true" : "false") +
                         ",\"continue_rekey\":" + (P_.continue_rekey ? "true" : "false") +
                         ",\"gain_envelope\":" + (P_.gain_envelope ? "true" : "false") +
                         ",\"consumed_confirm_plans\":" + std::to_string(P_.consumed_confirm_plans) +
                         ",\"air_band_top_m\":" + num(P_.air_band_top_m) +
                         ",\"agreed_region\":" + (P_.agreed_region ? "true" : "false") +
                         ",\"idle_round\":" + (P_.idle_round ? "true" : "false") +
                         ",\"idle_gap\":" + (P_.idle_gap ? "true" : "false") +
                         (approach_on_ ? ",\"meet_approach\":true" : "") +
                         (P_.giveback_zone ? ",\"giveback_zone\":true" : "") +
                         (P_.no_route_giveback ? ",\"no_route_giveback\":true" : "") +
                         (ignore_empty_ok_ ? ",\"ignore_empty_ok\":true" : "") +
                         (P_.meeting_join ? ",\"meeting_join\":true" : "") +
                         (P_.target_spacing ? ",\"target_spacing\":true" : "") +
                         (P_.heard_only ? ",\"heard_only\":true" : "") +
                         (P_.consumed_seen ? ",\"consumed_seen\":true" : "") +
                         (P_.keep_in.empty() ? "" : ",\"region_fence_points\":" + std::to_string(P_.keep_in.size())) +
                         ",\"unreachable_giveback\":" + (P_.unreachable_giveback ? "true" : "false") +
                         ",\"unreachable_k\":" + std::to_string(P_.unreachable_k) + ",\"unreachable_no_path_s\":" +
                         num(P_.unreachable_no_path_s) + ",\"unreachable_margin_m\":" + num(P_.unreachable_margin_m) +
                         ",\"unreachable_block_s\":" + num(P_.unreachable_block_s) + ",\"meet_mode\":\"" +
                         P_.meet_mode + "\",\"max_gap_s\":" + num(P_.max_gap_s) + ",\"meet_wait_s\":" +
                         num(P_.meet_wait_s) + ",\"meet_margin_s\":" + num(P_.meet_margin_s) +
                         ",\"meet_ways_only\":" + (P_.meet_ways_only ? "true" : "false") +
                         ",\"meet_timebox\":" + (P_.meet_timebox ? "true" : "false") +
                         ",\"meet_refill\":" + (P_.meet_refill ? "true" : "false") +
                         ",\"meet_window\":" + (P_.meet_window ? "true" : "false") +
                         ",\"meet_copresence\":" + (P_.meet_copresence ? "true" : "false") +
                         ",\"release_on_arrival\":" + (P_.release_on_arrival ? "true" : "false") +
                         ",\"keep_target\":" + (P_.keep_target ? "true" : "false") +
                         ",\"free_local\":" + (P_.free_local ? "true" : "false") +
                         ",\"auction_min_gap_s\":" + num(P_.auction_min_gap_s) +
                         ",\"free_explore_s\":" + num(P_.free_explore_s) +
                         ",\"meet_window_s\":" + num(P_.meet_window_s) +
                         ",\"meet_near\":" + (P_.meet_near ? "true" : "false") + "}");
    }

private:
    // ---- inputs ------------------------------------------------------------------------------------------------
    void onScan(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!have_pose_) return;
        std::vector<Eigen::Vector3f> pts;
        pts.reserve(msg->width * msg->height);
        sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
        for (; x != x.end(); ++x, ++y, ++z)
            if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) pts.emplace_back(*x, *y, *z);
        std::vector<Eigen::Vector2d> bodies{pos_.head<2>()};
        for (const auto& kv : mate_pos_) bodies.push_back(kv.second.head<2>());
        layer_.addScan(pts, pos_, bodies);
    }
    void onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        pos_ = {m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z};
        if (!have_pose_ || (pos_ - track_.p.back()).norm() >= 0.4) track_.p.push_back(pos_);
        const double t = secondsOf(m->header.stamp);
        if (have_pose_ && (pos_ - last_pos_).norm() > 0.05 * std::max(1e-3, t - last_t_)) moving_s_ += t - last_t_;
        last_pos_ = pos_;
        last_t_ = t;
        have_pose_ = true;
    }
    void onSelf(const nav_msgs::msg::Odometry::ConstSharedPtr m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (m->twist.twist.linear.x > 0.01) speed_ = m->twist.twist.linear.x;
    }
    static void cellsOf(const sensor_msgs::msg::PointCloud2& msg, std::vector<KnownCell>& out)
    {
        bool has_i = false;
        for (const auto& f : msg.fields) has_i |= f.name == "intensity";
        if (!has_i) return;
        sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"), i(msg, "intensity");
        for (; x != x.end(); ++x, ++y, ++z, ++i)
            if (std::isfinite(*x + *y + *z + *i)) out.push_back({*x, *y, *z, *i});
    }
    void onOwnKnown(const sensor_msgs::msg::PointCloud2::ConstSharedPtr m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        cellsOf(*m, own_cells_);
    }
    void onTeamKnown(const sensor_msgs::msg::PointCloud2::ConstSharedPtr m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        traceNote(m->header.frame_id + "@" + std::to_string(secondsOf(m->header.stamp)) + "#" + std::to_string(m->width));
        std::vector<KnownCell> fresh;
        cellsOf(*m, fresh);
        if (fresh.empty()) return;
        // team_known carries the cells that became known since the teammate's last message (Rrg::coopKnownCallback adds
        // them up), so this node adds them up too: the regions, the ways and the seen volumes need the whole map.
        auto& cells = mate_cells_[robotOfFrame(m->header.frame_id)];
        if (test_replace_mate_map_) cells = std::move(fresh);  // TEST ONLY: the ROS 1 node of 6b88be5..388f144
        else cells.insert(cells.end(), fresh.begin(), fresh.end());
        ++team_known_serial_;
        if (fusion_round_pending_) {
            std::ostringstream z;
            z << "{\"mate\":\"" << robotOfFrame(m->header.frame_id) << "\",\"cells\":"
              << mate_cells_[robotOfFrame(m->header.frame_id)].size() << ",\"serial\":" << team_known_serial_
              << ",\"pending\":true}";
            event("fusion_team_known", z.str(), false);
        }
        // A fusion event and the teammate's first map message are separate ROS
        // callbacks.  If fusion_complete wins the race, its round can see the
        // old map and produce zero regions (the Run44 ANYmal failure).  Re-run
        // one round as soon as the post-fusion teammate cells arrive.
        fusion_gate_.teamMap(team_known_serial_);
        if (!P_.release_on_arrival && fusion_round_pending_ && team_known_serial_ > fusion_wait_serial_ && agent_ &&
            firstAuctionAllowed()) {
            first_auction_.begun();
            fusion_round_pending_ = false;
            cbba_enabled_ = true;
            agent_->setTeam(nowS(), T_own_mate_);
            std_msgs::msg::Bool cbba_enabled;
            cbba_enabled.data = true;
            cbba_enabled_pub_->publish(cbba_enabled);
            event("fusion_map_ready", "{\"serial\":" + std::to_string(team_known_serial_) + "}");
            agent_->trigger(nowS(), "fusion_complete_map_ready");
            fusion_tick_ = true;  // release_on_arrival: this round is the fusion's auction
            plan_t_ = -1e9;
        }
    }
    // SKID_COOP_FIRST_AUCTION_WHOLE_TEAM: the pending auction may start (off, or after the first one: always). Not when
    // a teammate has gone from the merge again: then it is held until the team is whole.
    bool firstAuctionAllowed()
    {
        if (first_auction_.keep(robot_, T_own_mate_)) return true;
        fusion_round_pending_ = false;
        event("first_auction_held", missingRobots());
        return false;
    }
    std::string missingRobots() const
    {
        std::string list;
        for (const auto& r : first_auction_.missing(robot_, T_own_mate_)) list += (list.empty() ? "\"" : ",\"") + r + "\"";
        return "{\"missing\":[" + list + "]}";
    }
    void onMateFrame(const geometry_msgs::msg::TransformStamped::ConstSharedPtr m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        // T = mate's frame <- own frame
        T_own_mate_[robotOfFrame(m->header.frame_id)] = matrixOf(m->transform).inverse();
        traceNote(m->header.frame_id + "@" + std::to_string(secondsOf(m->header.stamp)));
    }
    void onMergeState(const skid_msgs::msg::CommergeMapMergeState::ConstSharedPtr m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        // Use the transform only to identify a newly published relation. The coordinator
        // latches after the first one in this meeting episode, so pose-graph settling does
        // not produce repeated CBBA rounds; release clears the latch for the next meeting.
        std::ostringstream token;
        token.precision(9);
        for (std::size_t i = 0; i < m->aligned_robots.size(); ++i) {
            token << m->aligned_robots[i] << ":";
            if (i < m->transforms_common_from_local.size()) {
                const auto& t = m->transforms_common_from_local[i];
                token << t.translation.x << "," << t.translation.y << "," << t.translation.z << ","
                      << t.rotation.x << "," << t.rotation.y << "," << t.rotation.z << "," << t.rotation.w;
            }
            token << ";";
        }
        merge_token_ = token.str();
        first_auction_.aligned(m->aligned_robots);
        fusion_gate_.poseToken(merge_token_);  // release_on_arrival: the pose graph moved after the meeting
        coordinator_.mapState(m->accepted_alignment_count, m->aligned_robots, token.str(), pos_, nowS());
    }
    void onMate(const nav_msgs::msg::Odometry::ConstSharedPtr m)
    {
        std::lock_guard<std::mutex> lock(mu_);
        const std::string mate = robotOfFrame(m->child_frame_id);
        Eigen::Vector3d p(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z);
        mate_pos_[mate] = p;
        // SKID_MEET_MATE_PROXIMITY_M: the teammate's own pose as the link delivered it, in this robot's frame
        // (coop_view: merge frame transform x the teammate's gbplanner/coop/self), with the teammate's stamp
        if (coordinator_.mateProximity()) coordinator_.matePosition(mate, p, secondsOf(m->header.stamp));
        auto& tr = mate_track_[mate];
        if (tr.p.empty() || (p - tr.p.back()).norm() >= 0.4) tr.p.push_back(p);
    }
    void onAuction(const std_msgs::msg::UInt8MultiArray& msg)
    {
        std::lock_guard<std::mutex> lock(mu_);
        try {
            AuctionMsg a = decodeAuction(msg.data);
            mate_body_[a.sender] = a.body;
            if (meet_) meet_->heard(a.sender, nowS());
            // The RSSI rendezvous phase is not a CBBA phase.  Do not mutate the
            // auction state from packets received before registration/fusion.
            const double tnow = nowS();
            // One auction per natural meeting: this robot's own fusion round is still pending and the robot it has
            // just met sends a newer round (the partner's fusion round: its auction is off too until it starts one).
            // This robot takes part in that round fully and does not start a second one for the meeting.
            // SKID_COOP_MEETING_JOIN: the same while this robot's own meeting with the sender is still open (the partner
            // closed first): the partner's round is the meeting's auction, and this meeting's own is not started
            const std::uint64_t open_meeting = P_.meeting_join ? coordinator_.openMeetingWith(a.sender) : 0;
            if (enabled_ && P_.release_on_arrival && P_.free_local &&
                ((fusion_round_pending_ && a.sender == fusion_mate_) || open_meeting) && agent_ &&
                a.round > agent_->round() && firstAuctionAllowed()) {
                if (open_meeting) joined_meeting_ = open_meeting;
                first_auction_.begun();
                fusion_round_pending_ = false;
                fusion_gate_.cancel();
                cbba_enabled_ = true;
                agent_->setTeam(tnow, T_own_mate_, false);  // join() below is the round
                std_msgs::msg::Bool on;
                on.data = true;
                cbba_enabled_pub_->publish(on);
                event("fusion_round_joined", "{\"mate\":\"" + a.sender + "\",\"round\":" + std::to_string(a.round) +
                          (open_meeting ? ",\"open_meeting\":" + std::to_string(open_meeting) : std::string()) + "}");
                agent_->join(a, tnow);
                fusion_tick_ = true;
                plan_t_ = -1e9;
            } else if (enabled_ && cbba_enabled_) agent_->receive(a, tnow);
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[coop] bad auction message: %s", e.what());
        }
    }
    void onMeet(const std_msgs::msg::UInt8MultiArray& msg)
    {
        std::lock_guard<std::mutex> lock(mu_);
        try {
            MeetMsg m = decodeMeet(msg.data);
            if (m.kind == MeetMsg::kApproachPropose || m.kind == MeetMsg::kApproachAnswer) {  // SKID_MEET_APPROACH
                const auto T = T_own_mate_.find(m.sender);
                if (enabled_ && approach_on_ && T != T_own_mate_.end()) approach_.receive(m, T->second, nowS());
                return;
            }
            if (enabled_ && meet_) meet_->receive(m, nowS());
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[coop] bad meeting message: %s", e.what());
        }
    }
    void onTerrain(const std::string& mate, const std_msgs::msg::UInt8MultiArray& msg)
    {
        std::lock_guard<std::mutex> lock(mu_);
        try {
            std::string sender;
            TerrainCells c = decodeTerrain(msg.data, &sender);
            auto& L = mate_layer_[sender.empty() ? mate : sender];
            for (const auto& kv : c) L[kv.first] = kv.second;
            terrain_in_bytes_ += msg.data.size();
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[coop] bad terrain message: %s", e.what());
        }
    }

    // ---- regions -----------------------------------------------------------------------------------------------
    Snapshot snapshot()
    {
        Snapshot s;
        s.pos = pos_;
        s.speed = speed_;
        s.rate = moving_s_ > 1.0 ? std::max(1.0, own_cells_.size() * std::pow(P_.cell_m, 3) / moving_s_) : 50.0;
        s.own_cells = &own_cells_;
        s.own_terrain = &layer_.cells();
        s.own_track = track_;
        for (const auto& kv : T_own_mate_) {
            Mate m;
            m.name = kv.first;
            m.T_own_mate = kv.second;
            auto c = mate_cells_.find(kv.first);
            m.cells = c == mate_cells_.end() ? nullptr : &c->second;
            auto l = mate_layer_.find(kv.first);
            m.terrain = l == mate_layer_.end() ? nullptr : &l->second;
            auto b = mate_body_.find(kv.first);
            if (b != mate_body_.end()) m.body = b->second;
            else m.body.air = true;  // unknown body: its track is never taken as passable
            auto t = mate_track_.find(kv.first);
            if (t != mate_track_.end()) m.track = t->second;
            s.mates.push_back(m);
        }
        if (meet_ && meet_->record().valid()) s.places = {meet_->record().P.head<2>()};  // ways to P
        return s;
    }
    OwnRegions computeRegions()  // called by the agent at every new round (mu_ held)
    {
        round_pl_ = std::make_unique<RegionPlanner>(P_, cfg_);
        DroppedLog left_out;
        round_res_ = std::make_shared<RoundResult>(round_pl_->plan(snapshot(), log_dropped_ ? &left_out : nullptr));
        round_value_ = std::make_shared<BundleValue>(P_, cfg_, *round_res_, speed_, snapshot().rate);
        idle_.roundStarted(nowS(), own_cells_.size());
        double t_left = std::numeric_limits<double>::quiet_NaN();
        if (meet_ && meet_->phase() != Meeting::Phase::kIdle && meet_->record().valid() &&
            meet_->record().t_meet > nowS()) {  // apart, or at P early (it may leave again)
            t_left = meet_->record().t_meet - nowS();
            round_value_->setDeadline(t_left, 0, P_.meet_margin_s);  // back at P by t_meet
        }
        OwnRegions o;
        for (const auto& g : round_res_->regions) {
            o.centre.push_back(g.centre);
            o.gain_m3.push_back(g.gain_m3);
        }
        auto v = round_value_;
        o.value = [v](const std::vector<int>& p) { return (*v)(p); };
        o.lift = [v]() { return v->lift(); };
        std::ostringstream e;
        e << "{\"round\":" << agent_->round() << ",\"reason\":\"" << agent_->lastTrigger() << "\",\"role\":\""
          << agent_->role() << "\",\"heard_from\":\"" << agent_->heardFrom() << "\",\"regions\":"
          << round_res_->regions.size() << ",\"frontier_groups\":" << round_res_->frontier_groups
          << ",\"split_regions\":" << round_res_->split_regions << ",\"dropped\":" << round_res_->dropped
          << ",\"plan_ms\":" << num(round_res_->timing.total_ms()) << ",\"speed\":"
          << num(speed_) << ",\"meet_t_left\":" << num(t_left) << ",\"meet_way_m\":"
          << num(round_res_->place_way_m.empty() ? std::numeric_limits<double>::quiet_NaN() : round_res_->place_way_m[0]) << "}";
        event("round", e.str());
        if (log_dropped_) logDropped(left_out);
        return o;
    }
    // SKID_COOP_LOG_DROPPED, to the log only (not published, read by nothing): the frontier groups left out of this round
    void logDropped(const DroppedLog& d)
    {
        constexpr std::size_t kMost = 60;  // keeps a line below about 4 kB
        std::ostringstream e;
        e << "{\"round\":" << agent_->round() << ",\"min_gain_m3\":" << num(P_.min_gain_m3) << ",\"min_cells\":" << P_.min_region_cells
          << ",\"cells_no_way\":" << d.cells_no_way << ",\"cells_outside_fence\":" << d.cells_fenced
          << ",\"small_gain\":" << d.count(DroppedGroup::kSmallGain) << ",\"few_cells\":" << d.count(DroppedGroup::kFewCells) << ",\"columns\":[\"why\",\"cells\",\"gain_m3\",\"x\",\"y\",\"way_m\"],\"groups\":[";
        const std::vector<DroppedGroup> list = d.shown(kMost);  // the largest first, so that the cut takes the small ones
        for (std::size_t i = 0; i < list.size(); ++i) {
            const DroppedGroup& g = list[i];
            const bool small = g.why == DroppedGroup::kSmallGain;
            e << (i ? "," : "") << (small ? "[\"small_gain\"," : "[\"few_cells\",") << g.cells << ","
              << (small ? num(std::round(g.gain_m3)) : std::string("null")) << "," << num(std::round(g.at.x() * 10) / 10) << ","
              << num(std::round(g.at.y() * 10) / 10) << "," << num(std::round(g.way_m * 10) / 10) << "]";
        }
        e << "]}";
        event("dropped_groups", e.str(), false);
    }
    void replan()
    {
        fresh_pl_ = std::make_unique<RegionPlanner>(P_, cfg_);
        fresh_res_ = std::make_shared<RoundResult>(fresh_pl_->plan(snapshot()));
        fresh_t_ = nowS();
        // the held region's seen part, once per plan (agreed_region: "done" and progress after arrival; continue_rekey:
        // low_remaining / stalled_near, on the assignment's cells across "continued")
        cur_seen_ = ((P_.agreed_region || P_.continue_rekey) && !cur_.key.empty() && !cur_.gain_pts.empty())
                        ? seenOf(cur_.gain_pts) : -1.0;
    }
    // the assigned region in the latest plan: nearest centre within match_radius_m
    int freshRegion(const Eigen::Vector2d& c) const
    {
        if (!fresh_res_) return -1;
        int best = -1;
        double bd = P_.match_radius_m;
        for (std::size_t i = 0; i < fresh_res_->regions.size(); ++i) {
            double d = (fresh_res_->regions[i].centre - c).norm();
            if (d <= bd) { bd = d; best = int(i); }
        }
        return best;
    }
    // ---- planned meetings ---------------------------------------------------------------------------------------
    // Candidate places for the next meeting (the proposer): the centres of the team's regions of this round (close to
    // the assigned regions), not within match_radius_m of the current P (a new place gives the registration new
    // structure), with at least the median number of mapped surface cells within near_region_m (structure to
    // register on); the 8 nearest to this robot.
    std::vector<Eigen::Vector3d> meetCandidates()
    {
        std::vector<Eigen::Vector2d> c;
        for (const auto& k : agent_->keys())
            if (auto p = agent_->keyCentre(k)) c.push_back(*p);
        const bool have_p = meet_->record().valid();
        const Eigen::Vector2d P = meet_->record().P.head<2>();
        std::vector<Eigen::Vector2d> far;
        for (const auto& p : c)
            if (!have_p || (p - P).norm() >= P_.match_radius_m) far.push_back(p);
        std::vector<Eigen::Vector2d> surf;
        for (const auto& k : own_cells_)
            if (k.k < 0) surf.emplace_back(k.x, k.y);
        for (const auto& kv : mate_cells_) {
            auto T = T_own_mate_.find(kv.first);
            if (T == T_own_mate_.end()) continue;
            for (const auto& k : kv.second)
                if (k.k < 0) surf.push_back((T->second * Eigen::Vector4d(k.x, k.y, k.z, 1)).head<2>());
        }
        std::vector<std::pair<int, Eigen::Vector2d>> scored;
        for (const auto& p : far) {
            int n = 0;
            for (const auto& q : surf) n += (q - p).squaredNorm() <= P_.near_region_m * P_.near_region_m;
            scored.push_back({n, p});
        }
        std::vector<int> counts;
        for (const auto& sc : scored) counts.push_back(sc.first);
        std::sort(counts.begin(), counts.end());
        const int median = counts.empty() ? 0 : counts[counts.size() / 2];
        std::vector<Eigen::Vector2d> keep;
        for (const auto& sc : scored)
            if (sc.first >= median) keep.push_back(sc.second);
        const Eigen::Vector2d me = pos_.head<2>();
        std::sort(keep.begin(), keep.end(), [&](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
            return (a - me).norm() < (b - me).norm();
        });
        if (keep.size() > 8) keep.resize(8);
        // R5 meet_near: add the meet_near_n "far" centres nearest to P (to this robot before the first P), if missing
        int near_added = 0;
        if (P_.meet_near) near_added = addNearCandidates(keep, far, have_p ? P : me, P_.meet_near_n);
        std::vector<Eigen::Vector3d> out;
        for (const auto& p : keep) out.emplace_back(p.x(), p.y(), pos_.z());
        std::ostringstream e;
        e << "{\"keys\":" << c.size() << ",\"far\":" << far.size() << ",\"median_surface_cells\":" << median
          << ",\"kept\":" << out.size() << ",\"near_added\":" << near_added << "}";
        event("meet_candidates", e.str(), false);
        return out;
    }
    // this robot's own ways to points (own frame): one plan with the points as places
    std::vector<double> meetWays(const std::vector<Eigen::Vector3d>& pts)
    {
        RegionPlanner pl(P_, cfg_);
        Snapshot s = snapshot();
        s.places.clear();
        for (const auto& p : pts) s.places.push_back(p.head<2>());
        return pl.plan(s).place_way_m;
    }
    // SKID_MEET_APPROACH: open it with the meeting, plan what it asks for, send its messages; in: the steering target
    void approachTick(double now, SteerInput& in)
    {
        const std::string mate = approach_.mate();
        const auto mp = mate_pos_.find(mate);
        if (!mate.empty() && mp != mate_pos_.end()) {
            if (approach_.needsCandidates()) {
                // the ways to points on this robot's way to the teammate; its own position when it has no such way
                RegionPlanner pl(P_, cfg_);
                Snapshot s = snapshot();
                s.places = {mp->second.head<2>()};
                const auto r = pl.plan(s);
                std::vector<Eigen::Vector2d> xy{pos_.head<2>()};
                std::vector<double> way{0.0};
                if (!r.place_way_m.empty() && std::isfinite(r.place_way_m[0])) Approach::alongWay(pl.wayToPlace(0), xy, way);
                std::vector<Eigen::Vector3d> pts;
                for (const auto& p : xy) pts.emplace_back(p.x(), p.y(), pos_.z());
                approach_.candidates(pts, way, speed_, now);
            }
            if (approach_.needsWays()) approach_.ways(meetWays(approach_.points()), speed_, now);
        }
        std::vector<Eigen::Vector2d> way;
        double way_m = std::numeric_limits<double>::infinity();
        if (approach_.going()) {
            if (approach_plan_t_ < 0 || now - approach_plan_t_ >= plan_period_) {  // also while no auction plans
                approach_plan_t_ = now;
                approach_pl_ = std::make_unique<RegionPlanner>(P_, cfg_);
                Snapshot s = snapshot();
                s.places = {approach_.point()};
                const auto r = approach_pl_->plan(s);
                approach_way_m_ = r.place_way_m.empty() ? std::numeric_limits<double>::infinity() : r.place_way_m[0];
                approach_way_ = std::isfinite(approach_way_m_) ? approach_pl_->wayToPlace(0) : std::vector<Eigen::Vector2d>{};
            }
            way = approach_way_;
            way_m = approach_way_m_;
        }
        const double age = mate.empty() ? 0.0 : now - coordinator_.mateStamp(mate);
        approach_.tick(now, age, !mate.empty() && !coordinator_.waitsToRegister(mate), way_m);
        if (!approach_.going()) approach_plan_t_ = -1;
        coordinator_.approaching(approach_.going() ? approach_.mate() : std::string());
        for (const auto& m : approach_.takeMessages()) {
            std_msgs::msg::UInt8MultiArray out;
            out.data = encodeMeet(m);
            approach_pub_->publish(out);
        }
        for (const auto& e : approach_.takeEvents()) event("meet_" + e.name, "{" + e.detail + "}");
        if (approach_.going() && !way.empty()) {
            in.approach = true;
            in.approach_xy = Approach::aim(way, approach_.point(), P_.target_ahead_m);
        }
    }
    // the way to P of the latest plan (straight x sqrt 2 when the plan has none: the street bound of skidpp.env), and
    // the point target_ahead_m along it
    double wayToP(Eigen::Vector2d* ahead) const
    {
        const Eigen::Vector2d P = meet_->record().P.head<2>();
        *ahead = P;
        if (fresh_res_ && fresh_pl_ && !fresh_res_->place_way_m.empty() && std::isfinite(fresh_res_->place_way_m[0])) {
            const std::vector<Eigen::Vector2d> w = fresh_pl_->wayToPlace(0);
            double s = 0;
            for (std::size_t i = 1; i < w.size(); ++i) {
                s += (w[i] - w[i - 1]).norm();
                if (s >= P_.target_ahead_m) { *ahead = w[i]; break; }
            }
            return fresh_res_->place_way_m[0];
        }
        return std::sqrt(2.0) * (P - pos_.head<2>()).norm();
    }
    // own path of this round, as indices into the round's regions
    std::vector<int> ownPath() const
    {
        std::vector<int> o;
        for (const auto& k : agent_->path()) {
            const int i = agent_->ownRegionOf(k);
            if (i >= 0) o.push_back(i);
        }
        return o;
    }

    Eigen::Vector2d aheadOnWay(int region) const
    {
        std::vector<Eigen::Vector2d> w = fresh_pl_->wayTo(region);
        if (w.empty()) return fresh_res_->regions[region].centre;
        double s = 0;
        for (std::size_t i = 1; i < w.size(); ++i) {
            s += (w[i] - w[i - 1]).norm();
            if (s >= P_.target_ahead_m) return w[i];
        }
        return w.back();
    }
    double seenOf(const std::vector<Eigen::Vector3d>& gain_pts)
    {
        std::unordered_set<std::int64_t> known;
        const double c = P_.cell_m;
        for (const auto& k : own_cells_) known.insert(cellKey3(k.x, k.y, k.z, c));
        for (const auto& kv : mate_cells_) {
            auto T = T_own_mate_.find(kv.first);
            if (T == T_own_mate_.end()) continue;
            for (const auto& k : kv.second) {
                Eigen::Vector4d p = T->second * Eigen::Vector4d(k.x, k.y, k.z, 1);
                known.insert(cellKey3(p.x(), p.y(), p.z(), c));
            }
        }
        std::size_t n = 0;
        for (const auto& p : gain_pts) n += known.count(cellKey3(p.x(), p.y(), p.z(), c));
        return n * c * c * c;
    }

    // ---- the tick ----------------------------------------------------------------------------------------------
    void onTick()
    {
        std::lock_guard<std::mutex> lock(mu_);
        const double now = nowS();
        if (!enabled_ || !have_pose_) return traceNote("no_pose");
        // team: the teammates with a frame
        std::set<std::string> team;
        for (const auto& kv : T_own_mate_) team.insert(kv.first);
        if (team != team_ || now - team_sent_ > 2.0) {
            if (team != team_) event("team", "{\"mates\":" + std::to_string(team.size()) + "}");
            team_ = team;
            team_sent_ = now;
            if (cbba_enabled_ && !team.empty()) agent_->setTeam(now, T_own_mate_);
        }
        // terrain
        if (now - terrain_t_ >= terrain_period_) {
            terrain_t_ = now;
            TerrainCells ch = layer_.update();
            if (!ch.empty() && !team_.empty()) {
                std_msgs::msg::UInt8MultiArray out;
                out.data = encodeTerrain(robot_, now, ch);
                terrain_out_bytes_ += out.data.size();
                terrain_pub_->publish(out);
            }
        }
        if (disable_planned_meet_ && meet_) {
            meet_.reset();
            wait_p_.reset();
            event("meet_disabled_after_first_release", "{\"reason\":\"" + disable_reason_ + "\"}");
        }
        // Each new accepted relation means the robots met and registration succeeded.
        // Trigger one fresh CBBA round, then let the normal explorer continue; there is
        // deliberately no second scheduled rendezvous here.
        if (coordinator_.mateProximity()) {
            // a meeting starts no earlier than its auction may (auction_min_gap_s since the team's last round), and
            // not while the auction of the meeting before is still pending
            const char* hold = (hold_ || post_join_guidance_) ? "rendezvous_hold"  // the whole-team rendezvous owns
                               : fusion_round_pending_ ? "fusion_pending"
                               : (agent_ && now - agent_->roundStart() < P_.auction_min_gap_s) ? "min_gap" : nullptr;
            coordinator_.tick(pos_, now, hold);
        }
        for (const auto& e : coordinator_.takeEvents()) {
            if (e.dist_m >= 0) {  // SKID_MEET_MATE_PROXIMITY_M: enter / leave / held, and the meeting it starts
                std::ostringstream z;
                z << "{\"mate\":\"" << e.mate << "\",\"dist_m\":" << num(e.dist_m) << ",\"age_s\":" << num(e.age_s)
                  << ",\"range_m\":" << num(mate_proximity_m_) << ",\"armed\":" << (e.armed ? "true" : "false");
                if (!e.why.empty()) z << ",\"why\":\"" << e.why << "\"";
                if (std::isfinite(e.rssi_dbm)) z << ",\"rssi_dbm\":" << num(e.rssi_dbm);
                if (!e.mates.empty()) z << ",\"mates\":\"" << e.mates << "\"";
                if (!e.revision.empty()) z << ",\"revision\":\"" << e.revision << "\",\"trigger\":\"mate_proximity\"";
                if (e.meeting) {  // SKID_MEET_MATE_REGISTER: the meeting's number, and its record when it closes
                    z << ",\"meeting\":" << e.meeting;
                    if (e.name == "mate_meeting_closed" || e.name == "fusion_complete")
                        z << ",\"registered\":" << (e.registered ? "true" : "false");
                    if (!e.detail.empty()) z << "," << e.detail;
                }
                z << "}";
                if (e.name == "mate_register_request") {
                    std_msgs::msg::String ask;
                    ask.data = "{\"mate\":\"" + e.mate + "\",\"meeting\":" + std::to_string(e.meeting) + "}";
                    if (meet_register_pub_) meet_register_pub_->publish(ask);
                }
                event(e.name == "fusion_complete" ? "meeting_fusion_complete" : e.name, z.str());
                if (e.name == "mate_meeting_open" && approach_on_) {
                    const auto b = mate_body_.find(e.mate);
                    if (b != mate_body_.end())
                        approach_.open(e.mate, Approach::isHost(robot_, cfg_.body.air, e.mate, b->second.air), std::uint32_t(e.meeting), now);
                }
            } else if (!e.why.empty()) {  // held on old positions only
                event(e.name, "{\"mate\":\"" + e.mate + "\",\"why\":\"" + e.why + "\",\"mates\":\"" + e.mates + "\"}");
            } else
            event("meeting_" + e.name, "{\"mate\":\"" + e.mate + "\",\"revision\":\"" + e.revision + "\"}");
            if (e.name == "fusion_complete") {
                if (intra_natural_) {  // the merge node opens its natural-meeting episode (one per event)
                    std_msgs::msg::String ms;
                    ms.data = "{\"phase\":\"natural\",\"epoch\":" + std::to_string(++natural_n_) + "}";
                    meet_state_pub_->publish(ms);
                }
                if (joined_meeting_ && e.meeting == joined_meeting_) {  // its auction was the partner's round
                    joined_meeting_ = 0;
                    event("meeting_auction_held_already", "{\"mate\":\"" + e.mate + "\",\"meeting\":" + std::to_string(e.meeting) + "}");
                    continue;
                }
                // SKID_COOP_FIRST_AUCTION_WHOLE_TEAM: held while the team is not whole (off: never)
                fusion_round_pending_ = first_auction_.ask(robot_, T_own_mate_);
                if (!fusion_round_pending_) event("first_auction_held", missingRobots());
                fusion_mate_ = e.mate;
                fusion_wait_serial_ = team_known_serial_;
                fusion_gate_.fusion(now, merge_token_, team_known_serial_);
                cbba_enabled_ = false;
                plan_t_ = -1e9;
                // The first successful natural registration ends the planned-
                // meeting phase permanently. Later meetings are driven only by
                // accepted map relations after the motion gate in the coordinator.
                disable_planned_meet_ = true;
                disable_reason_ = "first_natural_fusion";
            }
        }
        if (first_auction_.due(robot_, T_own_mate_)) {   // the team is whole: the held auction, as from the last join
            fusion_round_pending_ = true;
            event("first_auction_open", missingRobots());
        }
        // release_on_arrival: the meeting's one auction, after the pose-graph update and a fresh teammate map, or
        // after fusion_wait_s at the latest
        if (P_.release_on_arrival && fusion_round_pending_ && agent_ &&
            now - agent_->roundStart() >= P_.auction_min_gap_s &&  // held until the gap has passed
            firstAuctionAllowed()) {
            const std::string why = fusion_gate_.poll(now);
            if (!why.empty()) {
                first_auction_.begun();
                fusion_round_pending_ = false;
                cbba_enabled_ = true;
                agent_->setTeam(now, T_own_mate_, !P_.free_local);  // free_local: the trigger below is the one round
                std_msgs::msg::Bool cbba_enabled;
                cbba_enabled.data = true;
                cbba_enabled_pub_->publish(cbba_enabled);
                event(why == "timeout" ? "fusion_wait_timeout" : "fusion_map_ready",
                      "{\"serial\":" + std::to_string(team_known_serial_) + ",\"wait_s\":" + num(P_.fusion_wait_s) + "}");
                agent_->trigger(now, why == "timeout" ? "fusion_complete_timeout" : "fusion_complete_map_ready");
                fusion_tick_ = true;
                plan_t_ = -1e9;
            }
        }
        // Region planning is a post-fusion operation.  Until this gate opens,
        // RSSI owns motion and no CBBA round is created or logged.
        if (cbba_enabled_ && now - plan_t_ >= plan_period_) {
            plan_t_ = now;
            replan();
            if (meet_ && meet_->phase() == Meeting::Phase::kApart && meet_->record().valid() && round_value_ &&
                round_value_->hasDeadline()) {
                Eigen::Vector2d ahead;
                const double way = wayToP(&ahead);
                const std::vector<int> path = ownPath();
                const double ret = round_value_->returnTime(path);
                std::ostringstream e;
                e << "{\"epoch\":" << meet_->record().epoch << ",\"t_left\":" << num(meet_->record().t_meet - now)
                  << ",\"way_to_P\":" << num(way) << ",\"bundle\":" << path.size() << ",\"return_s_at_round\":"
                  << num(ret) << ",\"going\":" << (steer_.goingToP() ? 1 : 0) << "}";
                event("meet_plan", e.str(), false);
            }
        }
        if (cbba_enabled_) if (auto m = agent_->poll(now)) {
            std_msgs::msg::UInt8MultiArray out;
            out.data = encodeAuction(*m);
            auction_pub_->publish(out);
        }
        // planned meetings: the agreement, parting, the wait at P
        if (meet_) {
            Meeting::Tick mt;
            mt.now = now;
            mt.pos = pos_;
            mt.speed = speed_;
            mt.team_joined = T_own_mate_.size() >= mates_.size();
            SteerInput probe;
            probe.guided_to_anchor = guidance_active_ || post_join_guidance_;
            probe.hold = hold_;
            probe.wait = wait_;
            mt.released = !Steer::rendezvousOwns(probe);
            const Meeting::Phase before = meet_->phase();
            const std::uint32_t before_epoch = meet_->record().epoch;
            for (const auto& m : meet_->step(mt)) {
                std_msgs::msg::UInt8MultiArray out;
                out.data = encodeMeet(m);
                meet_pub_->publish(out);
            }
            for (const auto& e : meet_->takeEvents()) event("meet_" + e.name, e.json);
            if (meet_->phase() != meet_state_phase_ || meet_->record().epoch != meet_state_epoch_ || !meet_state_sent_) {
                meet_state_phase_ = meet_->phase();
                meet_state_epoch_ = meet_->record().epoch;
                meet_state_sent_ = true;
                std_msgs::msg::String ms;
                ms.data = std::string("{\"phase\":\"") + Meeting::name(meet_state_phase_) + "\",\"epoch\":"
                          + std::to_string(meet_state_epoch_) + "}";
                meet_state_pub_->publish(ms);
            }
            if (meet_->phase() == Meeting::Phase::kApart && (before != Meeting::Phase::kApart || meet_->record().epoch != before_epoch)) {
                // parted (or a missed meeting): a new round, so that every bundle carries the new deadline
                wait_p_.reset();
                last_target_t_ = now;
                plan_t_ = -1e9;
                if (cbba_enabled_) agent_->trigger(now, "meet_part");
            }
            if (meet_->phase() == Meeting::Phase::kGather && before != Meeting::Phase::kGather && meet_->record().valid()) {
                const Eigen::Vector3d& P = meet_->record().P;
                wait_p_ = std::make_unique<skid_rendezvous::WaitExcursion>(skid_rendezvous::WaitConfig(), robot_);
                skid_rendezvous::WaitExcursion::Output w;
                wait_p_->Begin(now, P.x(), P.y(), P.z(), &w);
                logWait(w);
            }
        }
        // The initial planned rendezvous must run before any mate frame exists.
        // Once it has been disabled after the first release, an empty team means
        // there is no natural registration to process yet; keep the node alive
        // but do not run CBBA against an empty team.
        if (team_.empty() && !meet_) return traceNote("no_team");
        // who steers
        SteerInput in;
        in.now = now;
        in.pos = pos_.head<2>();
        in.option = true;
        in.joined = true;
        in.guided_to_anchor = guidance_active_ || post_join_guidance_;
        // Pre-fusion is rendezvous-only. RSSI remains the RF/arrival signal,
        // but it must not turn the initial meeting phase into exploration.
        // CBBA is enabled only by the post-fusion callback.
        in.hold = hold_;
        in.wait = wait_;
        in.speed_mps = speed_;  // as the "assigned" line's predicted_arrival_s (way_progress deadline)
        in.nav_unreachable = nav_feed_.unreachable();  // 0 / 0 unless SKID_COOP_UNREACHABLE_GIVEBACK subscribed
        in.no_path_s = nav_feed_.noPathS(now);
        in.no_route_t = no_route_t_;
        std::optional<Agent::Target> t;
        if (cbba_enabled_ && !Steer::rendezvousOwns(in)) t = agent_->target(now);  // driving starts only on the release
        int fr = -1;
        if (t) {
            in.assigned = true;
            in.key = t->key;
            in.region = t->centre;
            fr = freshRegion(t->centre);
            in.exhausted = fresh_res_ && fr < 0;
            in.matched = !fresh_res_ || fr >= 0;
            in.plan_t = fresh_res_ ? fresh_t_ : -std::numeric_limits<double>::infinity();
            if (round_res_ && t->region >= 0 && t->region < int(round_res_->regions.size())) {
                in.agreed_gain_m3 = round_res_->regions[t->region].gain_m3;
                // SKID_COOP_UNREACHABLE_GIVEBACK: the region's own radius (extent + margin), from the round's plan
                if ((P_.unreachable_giveback || P_.continue_rekey || P_.no_route_giveback) && round_pl_) in.region_extent_m = regionExtent(round_res_->regions[t->region], *round_pl_);
            }
            in.seen_m3 = cur_.seenFor(t->key, cur_seen_);
            if (fr >= 0) {
                in.way_m = fresh_res_->regions[fr].way_m;
                in.gain_m3 = fresh_res_->regions[fr].gain_m3;
                in.ahead = aheadOnWay(fr);
            } else {
                in.way_m = std::numeric_limits<double>::infinity();
            }
        }
        if (t) last_target_t_ = now;
        if (meet_ && meet_->record().valid()) {
            in.meet_apart = meet_->phase() == Meeting::Phase::kApart;
            in.meet_gather = meet_->phase() == Meeting::Phase::kGather;
            in.meet_busy = meet_->busy();
            in.meet_epoch = meet_->record().epoch;
            in.t_meet = meet_->record().t_meet;
            in.meet_way_m = wayToP(&in.meet_ahead);
            in.no_region_s = t ? 0.0 : now - last_target_t_;
            if (in.meet_gather && wait_p_ && !P_.meet_copresence) {  // copresence: no wait excursions
                std::set<std::string> unheard(mates_.begin(), mates_.end());
                for (const auto& m : meet_->inRange(now)) unheard.erase(m);
                const auto w = wait_p_->Step(now, pos_.x(), pos_.y(), pos_.z(), true, unheard);
                logWait(w);
                if (w.goal) {
                    in.meet_goal = true;
                    in.meet_goal_xy = {w.gx, w.gy};
                }
            }
        }
        in.stuck = stuck_;
        in.fusion = fusion_tick_;
        fusion_tick_ = false;
        in.map_cells = own_cells_.size();
        in.since_round_s = now - agent_->roundStart();
        if (approach_on_) approachTick(now, in);
        const std::string before = steer_.key();
        SteerOutput o = steer_.step(in);
        if (stuck_ != stuck_told_) {
            stuck_told_ = stuck_;
            agent_->sitOut(stuck_);
            event(stuck_ ? "stuck" : "stuck_end", "{\"key\":\"" + before + "\",\"bundle\":" + std::to_string(agent_->bundle().size()) + "}");
            // claims without a region in hand: one round without this robot's bids frees them (with one, the give-back does)
            if (stuck_ && cbba_enabled_ && !o.give_back && !agent_->bundle().empty()) agent_->trigger(now, "stuck");
        }
        logSteer(now, in, o, before, t);
        if (o.release) closeRegion(now, "arrived");  // release_on_arrival: dropped without a round
        const bool free_explore = P_.release_on_arrival && steer_.phase() == Steer::Phase::kFreeExplore;
        // keep_target: the region this robot is travelling to stays its own through the teammates' rounds
        if (P_.keep_target)
            agent_->hold(P_.release_on_arrival && steer_.phase() == Steer::Phase::kAssignedTravel && t
                             ? std::optional<Eigen::Vector2d>(t->centre) : std::nullopt);
        // free_local: in a round it did not start, a free explorer claims only the regions around itself
        if (P_.free_local)
            agent_->freeAt(free_explore ? std::optional<Eigen::Vector2d>(in.pos) : std::nullopt);
        if (o.auction && cbba_enabled_) agent_->trigger(now, "free_" + o.auction_reason);
        if (o.give_back) {
            if (o.avoid) {  // unreachable_giveback, continue_rekey: the robot bids on no region near it for
                            // unreachable_block_s
                // no_route: until the planner takes its word back; after a mere no-path it never gave one
                const bool no_end = o.reason == "no_route" && no_route_t_ >= now - 5.0;
                agent_->avoid(o.avoid_xy, o.avoid_radius_m, no_end ? std::numeric_limits<double>::infinity() : now + P_.unreachable_block_s);
                const bool unreachable = o.reason == "unreachable";
                std::ostringstream z;
                if (!unreachable) z << "{\"why\":\"" << o.reason << "\",\"seen_m3\":" << num(in.seen_m3) << ",";
                else z << "{";
                z << "\"centre\":[" << num(o.avoid_xy.x()) << "," << num(o.avoid_xy.y()) << "],\"radius_m\":"
                  << num(o.avoid_radius_m) << ",\"extent_m\":" << num(in.region_extent_m) << ",\"margin_m\":"
                  << num(P_.unreachable_margin_m) << ",\"until\":" << num(now + P_.unreachable_block_s)
                  << ",\"x\":" << num(in.pos.x()) << ",\"y\":" << num(in.pos.y()) << ",\"dist_m\":"
                  << num((in.pos - o.avoid_xy).norm()) << ",\"nav_unreachable\":" << in.nav_unreachable
                  << ",\"no_path_s\":" << num(in.no_path_s) << "}";
                event(unreachable ? "unreachable_zone" : "giveback_zone", z.str());
                RCLCPP_WARN(get_logger(), "coop %s: region given back as %s, zone %s", robot_.c_str(), o.reason.c_str(), z.str().c_str());
            }
            if (cbba_enabled_) agent_->trigger(now, o.reason);
        }
        else if (cbba_enabled_ && idle_.due(now, t.has_value() || free_explore || stuck_, own_cells_.size(), -std::numeric_limits<double>::infinity(),
                           meet_ && meet_->phase() == Meeting::Phase::kApart && meet_->record().valid() &&
                               !steer_.goingToP())) {  // R3 meet_refill: time left before the meeting
            event("idle_round", "{\"idle_s\":" + num(idle_.idleS(now)) + ",\"cells\":" +
                                    std::to_string(own_cells_.size()) + "}");
            agent_->trigger(now, "idle");
        }
        publishTarget(o);
        logBids();
        publishAssign(o.assigned_rule);
        if (now - status_t_ >= 1.0) {
            status_t_ = now;
            std::ostringstream s;
            s << "{\"owner\":" << int(o.owner) << ",\"key\":\"" << steer_.key() << "\",\"target\":" << (o.target ? 1 : 0)
              << ",\"x\":" << num(pos_.x()) << ",\"y\":" << num(pos_.y())
              << ",\"way\":" << num(in.way_m) << ",\"gain\":" << num(in.gain_m3);
            s << ",\"cbba_enabled\":" << (cbba_enabled_ ? 1 : 0);
            // logging only: the region of the latest plan the steer uses, and how far its centre is from the agreed one
            if (in.assigned && fr >= 0 && fresh_res_) {
                const Eigen::Vector2d mc = fresh_res_->regions[fr].centre;
                s << ",\"matched_centre\":[" << num(mc.x()) << "," << num(mc.y()) << "],\"matched_offset_m\":"
                  << num((mc - in.region).norm());
            } else if (in.assigned) {
                s << ",\"matched_centre\":null";
            }
            if (in.assigned)
                s << ",\"agreed_centre\":[" << num(in.region.x()) << "," << num(in.region.y()) << "],\"dist_m\":"
                  << num((in.pos - in.region).norm()) << ",\"seen_m3\":" << num(in.seen_m3);
            s << ",\"wait\":\"" << waitPhaseName(wait_)
              << "\",\"hold\":" << (hold_ ? 1 : 0) << ",\"guided\":" << (in.guided_to_anchor ? 1 : 0)
              << ",\"round\":" << agent_->round() << ",\"terrain_out_bytes\":" << terrain_out_bytes_
              << ",\"terrain_in_bytes\":" << terrain_in_bytes_;
            if (meet_)
                s << ",\"meet\":\"" << Meeting::name(meet_->phase()) << "\",\"meet_epoch\":" << meet_->record().epoch
                  << ",\"t_meet\":" << num(meet_->record().t_meet) << ",\"P\":[" << num(meet_->record().P.x()) << ","
                  << num(meet_->record().P.y()) << "],\"way_to_P\":" << num(in.meet_way_m) << ",\"going\":"
                  << (steer_.goingToP() ? 1 : 0) << ",\"in_range\":" << meet_->inRange(now).size() << ",\"bundle\":"
                  << agent_->path().size();
            s << "}";
            event("state", s.str(), false);
        }
    }

    // logging only (no decision reads it): this round's bundle and bids, when they change
    void logBids()
    {
        if (!round_res_ || !round_value_ || !log_.is_open()) return;
        std::vector<double> way, gain;
        std::vector<std::array<double, 2>> centres;
        for (const auto& g : round_res_->regions) {
            way.push_back(g.way_m);
            gain.push_back(g.gain_m3);
            centres.push_back({g.centre.x(), g.centre.y()});
        }
        auto v = round_value_;
        const std::string line = bidsJson(*agent_, way, gain, [v](int i) { return (*v)({i}); }, &centres);
        if (line == last_bids_) return;
        last_bids_ = line;
        event("bids", line, false);
    }
    void logSteer(double now, const SteerInput& in, const SteerOutput& o, const std::string& before,
                  const std::optional<Agent::Target>& t)
    {
        for (const auto& e : o.events) {
            std::ostringstream s;
            s << "{\"what\":\"" << e << "\",\"key\":\"" << (e.rfind("give_back", 0) == 0 || e == "changed" ? before : in.key)
              << "\",\"x\":" << num(in.pos.x()) << ",\"y\":" << num(in.pos.y());
            if (e == "assigned" || e == "changed") {
                if (e == "changed") closeRegion(now, "changed");
                if (P_.agreed_region) {  // the planner bridge restarts the planner on a new key (coop/assigned)
                    std_msgs::msg::String a;
                    a.data = in.key;
                    assigned_pub_->publish(a);
                    cur_seen_ = -1.0;
                }
                if (P_.continue_rekey) cur_seen_ = -1.0;  // the new cells' seen part comes with the next plan
                cur_ = Cur{in.key, now, in.way_m, in.gain_m3, in.way_m / std::max(0.05, speed_), {}};
                if (t && round_res_ && t->region >= 0 && t->region < int(round_res_->regions.size()))
                    for (int v : round_res_->regions[t->region].gain_cells) cur_.gain_pts.push_back(round_pl_->voxelCentre(v));
                s << ",\"centre\":[" << num(in.region.x()) << "," << num(in.region.y()) << "],\"way_m\":" << num(in.way_m)
                  << ",\"gain_m3\":" << num(in.gain_m3) << ",\"speed\":" << num(speed_) << ",\"predicted_arrival_s\":"
                  << num(cur_.predicted_s) << ",\"agreed\":" << (t && t->agreed ? 1 : 0)
                  << ",\"pinned\":" << (t && !t->key.empty() && t->key == agent_->pinned() ? 1 : 0);
            } else if (e == "continued" && P_.continue_rekey && !cur_.key.empty()) {
                // continue_rekey: the held region is re-keyed; its assignment's gain cells (and t0, gain) are kept
                s << ",\"from\":\"" << cur_.key << "\",\"centre\":[" << num(in.region.x()) << "," << num(in.region.y())
                  << "],\"seen_m3\":" << num(cur_seen_) << ",\"gain_cells\":" << cur_.gain_pts.size();
                cur_.rekey(in.key);
            } else if (e.rfind("phase:", 0) == 0) {
                s << ",\"round\":" << agent_->round() << ",\"cells\":" << own_cells_.size() << ",\"no_path_s\":"
                  << num(in.no_path_s) << ",\"centre_m\":" << num((in.pos - in.region).norm());
            } else if (e == "near") {
                s << ",\"arrival_s\":" << num(now - cur_.t0) << ",\"predicted_arrival_s\":" << num(cur_.predicted_s);
            } else if (e.rfind("give_back", 0) == 0) {
                closeRegion(now, o.reason);
            } else if (e.rfind("go_to_P", 0) == 0) {
                s << ",\"t_left\":" << num(in.t_meet - now) << ",\"way_to_P\":" << num(in.meet_way_m)
                  << ",\"speed\":" << num(speed_) << ",\"bundle_left\":" << agent_->path().size();
            }
            s << "}";
            event("steer", s.str());
        }
    }
    void logWait(const skid_rendezvous::WaitExcursion::Output& w)
    {
        for (const auto& e : w.events) {
            std::ostringstream s;
            s << "{\"what\":\"" << e.name << "\",\"cause\":\"" << e.cause << "\",\"value\":" << num(e.value)
              << ",\"phase\":\"" << skid_rendezvous::WaitExcursion::Name(wait_p_->phase()) << "\"}";
            event("meet_wait", s.str(), false);
        }
    }
    void closeRegion(double now, const std::string& why)
    {
        if (cur_.key.empty()) return;
        std::ostringstream s;
        s << "{\"key\":\"" << cur_.key << "\",\"why\":\"" << why << "\",\"held_s\":" << num(now - cur_.t0)
          << ",\"predicted_gain_m3\":" << num(cur_.gain_m3) << ",\"seen_m3\":" << num(seenOf(cur_.gain_pts)) << "}";
        event("region_end", s.str());
        cur_ = Cur();
    }

    void publishTarget(const SteerOutput& o)
    {
        const double now = nowS();
        const bool same = o.target == target_on_ && (!o.target || (o.target_xy - target_xy_).norm() < 0.5);
        if (same && now - target_t_ < 1.0) return;
        target_on_ = o.target;
        target_xy_ = o.target_xy;
        target_t_ = now;
        geometry_msgs::msg::PointStamped p;
        p.header.stamp = this->now();
        // coop_target is already expressed in each robot's planning/global
        // coordinates. Leave frame_id empty so GBPlanner accepts it regardless
        // of the platform-specific global_frame_id (map, robotX/map, ...).
        p.header.frame_id.clear();
        const double nan = std::numeric_limits<double>::quiet_NaN();
        p.point.x = o.target ? o.target_xy.x() : nan;
        p.point.y = o.target ? o.target_xy.y() : nan;
        p.point.z = o.target ? pos_.z() : nan;
        target_pub_->publish(p);
    }
    void publishAssign(bool on)
    {
        const double now = nowS();
        std::vector<std::array<float, 4>> pts;
        if (on)
            for (const auto& k : agent_->keys()) {
                const std::string w = agent_->winner(k);
                if (w.empty()) continue;
                auto c = agent_->keyCentre(k);
                if (!c) continue;
                pts.push_back({float(c->x()), float(c->y()), float(pos_.z()), w == robot_ ? 1.f : 0.f});
            }
        if (pts == assign_last_ && now - assign_t_ < 1.0) return;
        assign_last_ = pts;
        assign_t_ = now;
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = robot_ + "/map";
        sensor_msgs::PointCloud2Modifier mod(msg);
        mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                                 "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
        mod.resize(pts.size());
        sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"), i(msg, "intensity");
        for (const auto& p : pts) {
            *x = p[0]; *y = p[1]; *z = p[2]; *i = p[3];
            ++x; ++y; ++z; ++i;
        }
        assign_pub_->publish(msg);
    }

    // ---- ROS 2 helpers ----------------------------------------------------------------------------------------------
    double nowS() { return toSec(now().nanoseconds()); }
    // A private parameter with its ROS 1 default; a double also takes an integer (YAML 5 for 5.0), as ROS 1 did.
    template <class T>
    T param(const std::string& name, const T& def)
    {
        if constexpr (std::is_same_v<T, double>) {
            rcl_interfaces::msg::ParameterDescriptor any;
            any.dynamic_typing = true;
            const auto v = declare_parameter(name, rclcpp::ParameterValue(def), any);
            if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) return double(v.get<std::int64_t>());
            return v.get<double>();
        } else if constexpr (std::is_same_v<T, int>) {
            return int(declare_parameter<std::int64_t>(name, def));
        } else {
            return declare_parameter<T>(name, def);
        }
    }
    std::string param(const std::string& name, const char* def) { return param<std::string>(name, std::string(def)); }
    // A test-only switch: described as such in the parameter list, warned about when set, never in the start line
    // (the start line stays equal to the ROS 1 node's)
    bool testOnlyFlag(const std::string& name)
    {
        rcl_interfaces::msg::ParameterDescriptor d;
        d.description = "TEST ONLY (A/B replay against an old ROS 1 node); not a run option";
        const bool on = declare_parameter<bool>(name, false, d);
        if (on) RCLCPP_WARN(get_logger(), "coop_node: TEST ONLY parameter %s is set; not for runs", name.c_str());
        return on;
    }
    // latched: the topic's publisher is latched (transient_local); so is the subscription, so that it gets the last
    // message when it starts after it, as a ROS 1 subscriber of a latched topic does (exploration/ros2/QOS.md)
    template <class M, class F>
    void sub(const std::string& topic, int depth, F&& f, bool latched = false)
    {
        std::function<void(typename M::ConstSharedPtr)> cb(std::forward<F>(f));
        rclcpp::QoS qos(depth);
        if (latched) qos.transient_local();
        if (!trace_.is_open()) {
            subs_.push_back(create_subscription<M>(topic, qos, cb, sub_opts_));
            return;
        }
        // SKID_COOP_CALLBACK_TRACE: the same callback, timed, with the message's transport times (system clock):
        // publish -> receive (the middleware's delivery) and receive -> callback start (the executor's delay)
        std::function<void(typename M::ConstSharedPtr, const rclcpp::MessageInfo&)> traced =
            [this, topic, inner = std::move(cb)](typename M::ConstSharedPtr m, const rclcpp::MessageInfo& info) {
                const std::int64_t w0 = steadyNs();
                const std::int64_t sys0 = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count();
                const double s0 = nowS();
                trace_note.clear();
                inner(m);
                const auto& mi = info.get_rmw_message_info();
                char d[96];
                std::snprintf(d, sizeof(d), "pub_to_rcv_ms=%.3f;rcv_to_cb_ms=%.3f",
                              1e-6 * double(mi.received_timestamp - mi.source_timestamp),
                              1e-6 * double(sys0 - mi.received_timestamp));
                traceLine(topic, "reentrant", w0, steadyNs(), s0, nowS(),
                          trace_note.empty() ? std::string(d) : trace_note + ";" + d);
            };
        subs_.push_back(create_subscription<M>(topic, qos, traced, sub_opts_));
    }
    void traceLine(const std::string& name, const char* group, std::int64_t w0, std::int64_t w1, double s0, double s1,
                   const std::string& note)
    {
        char b[160];
        std::snprintf(b, sizeof(b), ",%s,%ld,%lld,%lld,%.9f,%.9f,", group, long(syscall(SYS_gettid)), (long long)w0,
                      (long long)w1, s0, s1);
        trace_.write(name + b + note + "\n");  // LineWriter keeps the lines whole and in order across threads
    }

    void event(const std::string& name, const std::string& body, bool publish = true)
    {
        std::ostringstream s;
        s << "{\"event\":\"" << name << "\",\"robot\":\"" << robot_ << "\",\"stamp_s\":" << num(nowS())
          << ",\"data\":" << body << "}";
        if (log_.is_open()) log_.write(s.str() + "\n");  // queued: written by log_'s own thread (LineWriter)
        if (publish) {
            std_msgs::msg::String m;
            m.data = s.str();
            status_pub_->publish(m);
        }
    }

    rclcpp::CallbackGroup::SharedPtr cbg_;
    rclcpp::SubscriptionOptions sub_opts_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr auction_pub_, terrain_pub_, meet_pub_, approach_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr assign_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cbba_enabled_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, assigned_pub_, meet_state_pub_, meet_register_pub_;
    Meeting::Phase meet_state_phase_ = Meeting::Phase::kIdle;
    std::uint64_t meet_state_epoch_ = 0;
    bool meet_state_sent_ = false;
    rclcpp::TimerBase::SharedPtr timer_;
    std::mutex mu_;
    LineWriter trace_;  // SKID_COOP_CALLBACK_TRACE (debug)
    rclcpp::JumpHandler::SharedPtr clock_jump_;
    rclcpp::TimerBase::SharedPtr trace_timer_;  // timer_ for the clock lines of the trace (set once it exists)
    std::string robot_;
    std::vector<std::string> mates_;
    bool enabled_ = true;
    double plan_period_ = 5, terrain_period_ = 2;
    Params P_;
    RobotConfig cfg_;
    TerrainLayer layer_;
    std::unique_ptr<Agent> agent_;
    std::unique_ptr<Meeting> meet_;                         // periodic planned meetings; null for off/opportunistic
    std::unique_ptr<skid_rendezvous::WaitExcursion> wait_p_; // the wait at P while gathering
    double last_target_t_ = 0;                              // the last time the agreement gave this robot a region
    Steer steer_{P_};
    IdleRound idle_{P_};
    bool stuck_ = false, stuck_told_ = false;  // SKID_AERIAL_ESCAPE_BY_TIME
    double no_route_t_ = -std::numeric_limits<double>::infinity();  // SKID_ROUTE_RECHECK: the planner's last word
    bool ignore_empty_ok_ = false;  // SKID_COOP_IGNORE_EMPTY_OK
    NavFeed nav_feed_;          // SKID_COOP_UNREACHABLE_GIVEBACK: the ART refusals and the planner no-path time
    std::string last_bids_;
    LineWriter log_;  // coop_cbba_<robot>.jsonl
    // own state
    Eigen::Vector3d pos_ = Eigen::Vector3d::Zero(), last_pos_ = Eigen::Vector3d::Zero();
    bool have_pose_ = false;
    double last_t_ = 0, moving_s_ = 0, speed_ = 0.3;
    Track track_;
    std::vector<KnownCell> own_cells_;
    // teammates
    std::map<std::string, Eigen::Matrix4d> T_own_mate_;
    std::map<std::string, std::vector<KnownCell>> mate_cells_;
    bool test_replace_mate_map_ = false;  // TEST ONLY (A/B replay against the ROS 1 node of 6b88be5..388f144)
    std::map<std::string, TerrainCells> mate_layer_;
    std::map<std::string, Body> mate_body_;
    std::map<std::string, Eigen::Vector3d> mate_pos_;
    std::map<std::string, Track> mate_track_;
    std::set<std::string> team_;
    // rendezvous
    bool hold_ = false, post_join_guidance_ = false, guidance_active_ = false;
    bool hold_seen_ = false, post_join_guidance_seen_ = false, disable_planned_meet_ = false;
    std::string disable_reason_ = "whole_team_release";
    skid_coop::MeetingCoordinator coordinator_;
    double mate_proximity_m_ = 0.0;  // SKID_MEET_MATE_PROXIMITY_M (0 = off)
    WaitPhase wait_ = WaitPhase::kNone;
    // plans
    std::unique_ptr<RegionPlanner> round_pl_, fresh_pl_;
    std::shared_ptr<RoundResult> round_res_, fresh_res_;
    bool log_dropped_ = false;  // SKID_COOP_LOG_DROPPED
    double fresh_t_ = 0, cur_seen_ = -1.0;  // when fresh_res_ was made; the held region's seen part then
    std::shared_ptr<BundleValue> round_value_;
    using Cur = HeldRegion;  // the held region (steer.hpp): key and gain cells of the assignment
    Cur cur_;
    // timers and outputs
    double team_sent_ = -1e9, terrain_t_ = -1e9, plan_t_ = -1e9, status_t_ = -1e9, target_t_ = -1e9, assign_t_ = -1e9;
    bool target_on_ = false;
    Eigen::Vector2d target_xy_ = Eigen::Vector2d::Zero();
    std::vector<std::array<float, 4>> assign_last_;
    std::uint64_t terrain_out_bytes_ = 0, terrain_in_bytes_ = 0;
    std::uint64_t team_known_serial_ = 0, fusion_wait_serial_ = 0;
    bool fusion_round_pending_ = false;
    bool approach_on_ = false;  // SKID_MEET_APPROACH
    Approach approach_;
    std::unique_ptr<RegionPlanner> approach_pl_;
    std::vector<Eigen::Vector2d> approach_way_;
    double approach_plan_t_ = -1, approach_way_m_ = std::numeric_limits<double>::infinity();
    std::uint64_t joined_meeting_ = 0;  // SKID_COOP_MEETING_JOIN: the open meeting whose auction was the partner's round
    std::string fusion_mate_;  // the robot of the pending fusion round's meeting
    bool fusion_tick_ = false;
    skid_slam::coop::FusionAuction fusion_gate_;
    skid_coop::FirstAuctionGate first_auction_;  // SKID_COOP_FIRST_AUCTION_WHOLE_TEAM
    std::string merge_token_;
    bool intra_natural_ = false;
    std::uint64_t natural_n_ = 0;
    // Exploration CBBA is blocked until the first accepted registration has a
    // fresh teammate map snapshot available.
    bool cbba_enabled_ = false;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        auto node = std::make_shared<CoopNode>();
        rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);  // ROS 1: AsyncSpinner(2)
        exec.add_node(node);
        exec.spin();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("coop_node"), "coop_node: %s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
