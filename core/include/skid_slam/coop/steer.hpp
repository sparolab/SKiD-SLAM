// Who steers the robot after the merge, the rendezvous or the region agreement (ROS-free).
// The coop node calls Steer::step() every tick; the planner only obeys its outputs (gbplanner/coop_target,
// gbplanner/coop_assign), so the priority lives here, in one place.
//
// Priority (the forced global step has two users, never both at once):
//   1. The rendezvous: a robot guided to the anchor (RSSI guidance before its join, or after it under the whole-team
//      rendezvous), held there (rf_arrival_hold), or waiting by the anchor (WaitExcursion phases dwell, out, ring,
//      back, group, release goal, revisit, revisit dwell). The agreement may go on meanwhile, but coop does not steer
//      and newly opened space follows the default rule (the robot that arrives sooner takes it).
//   2. Coop, from the release on (WaitExcursion kReleased / kDone, or no wait at all), once the robot is joined and
//      its region is agreed (or start_after_s passed): the target is the point target_ahead_m (15 m) along the
//      planned way to its region (chosen by the node) until that way is within near_region_m (10 m); then normal
//      local planning. Newly opened space goes to the nearest assigned region.
//   A comeback to the anchor (revisit) interrupts coop; the region is kept if the progress clock (no_progress_s,
//   60 s, running on through the interruption) has not run out when the robot is free again, else it is given back.
//
// Progress: the way to the region shrinks by a path cell (path_cell_m), or, within near_region_m of it, the region's
// gain shrinks by a coop cell (cell_m^3). No progress for no_progress_s: give back (the node starts a new round).
// way_progress (option, default off): before arrival progress is the way falling by a path cell below its last value
// (a longer replanned way is the new reference), and the region is also given back ("past_predicted_arrival") when the
// robot is not near it by the predicted arrival (way / speed at assignment, as the node logs it) + no_progress_s.
// Region exhausted (no longer among the robot's regions): give back at once; the default rule until the new round settles.
// agreed_region (option, default off): arrival is the straight distance to the agreed centre, the region is done when
// the unseen rest of its predicted gain is below min_gain_m3, and consumed when a plan made after the assignment has no
// region near it (with consumed_confirm_plans > 1: that many such plans in a row; params.hpp); "exhausted" is then not
// used.
// unreachable_giveback (option, default off): with the robot within R = the held region's extent + unreachable_margin_m
// of its centre, unreachable_k ART goals that became UNREACHABLE, or more than unreachable_no_path_s of planner
// no-path: give back ("unreachable"), with avoid_xy = that centre and avoid_radius_m = R for the agent. The count is
// kept across "continued" and starts again at "assigned" / "changed".
// continue_rekey (option, default off; params.hpp): the held region keeps its assignment's gain cells and gain across
// "continued"; once the robot has been near it, it is given back as "low_remaining" (held gain - seen < min_gain_m3)
// or "stalled_near" (seen not up by a coop cell for no_progress_s; the re-planned gain number is no progress), with
// avoid_xy = the centre and avoid_radius_m = max(unreachableRadius(extent), match_radius_m). With planned meetings also
// "cannot_finish": the unseen rest / the seen rate over the last no_progress_s exceeds the time left until the
// go-to-P deadline (t_meet - way to P / speed - meet_margin_s), so the region cannot be finished before the meeting.
// Option off: every output is off (the planner behaves as without coop).
//
// Planned meetings (Params::meet_mode, default off; meet.hpp), above both:
//   gather   at a meeting the wait at P owns the robot (the node's WaitExcursion around P: dwell, nearby trips
//            bounded by return time, back along the own track); its goal is the target, else local planning.
//   go to P  apart, once now + way to P / speed + meet_margin_s >= t_meet ("deadline"), or once the robot has had no
//            region for 2 x start_after_s ("no_region": nothing it can cover and still be back in time): the target
//            is the point target_ahead_m along the way to P, until the way is within near_region_m. Latched until
//            the next meeting. The region held is interrupted (not given back: no new round is started).
//   Rules R2 and R4 (params.hpp, default off): R2 drops the "no_region" reason (only the deadline sends the robot to P);
//   R4 steers a gathering robot whose way to P exceeds match_radius_m back toward P ("gather_pull_back").
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/coop/params.hpp"

namespace skid_slam {
namespace coop {

// skid_rendezvous::WaitExcursion::Phase (exploration/common/skid_rendezvous, wait_excursion.hpp) by name; kNone: no
// wait (kIdle).
enum class WaitPhase { kNone, kDwell, kOut, kRing, kBack, kGroup, kReleaseGoal, kReleased, kRevisit, kRevisitDwell, kDone };
// "dwell", "out", ... as the inlet names them (kIdle / "" / unknown: kNone)
WaitPhase waitPhaseOf(const std::string& name);
const char* waitPhaseName(WaitPhase p);

struct SteerInput
{
    double now = 0;
    Eigen::Vector2d pos = Eigen::Vector2d::Zero();
    bool option = false;            // SKID_COOP_CBBA
    bool joined = false;            // merged with at least one teammate
    bool guided_to_anchor = false;  // RSSI guidance toward the anchor is on (before the join, or the whole-team phase)
    bool hold = false;              // rf_arrival_hold
    WaitPhase wait = WaitPhase::kNone;
    // the agreement (Agent::target and the node's latest plan)
    bool assigned = false;          // the robot has a region to drive to (agreed, or start_after_s passed)
    std::string key;                // the region's key
    Eigen::Vector2d region = Eigen::Vector2d::Zero();  // its centre
    Eigen::Vector2d ahead = Eigen::Vector2d::Zero();   // the point the node chose on the way to it
    double way_m = std::numeric_limits<double>::infinity();  // the way to it (inf: none)
    double gain_m3 = 0;             // what is left of it for this robot
    bool exhausted = false;         // it is no longer among the robot's regions
    double speed_mps = 0;           // the robot's speed as the node predicts arrival (way_progress: the deadline)
    // agreed_region (option): the agreed region itself
    bool matched = true;            // the latest plan has a region within match_radius_m of the agreed centre
    double plan_t = -std::numeric_limits<double>::infinity();  // when that plan was made
    double agreed_gain_m3 = 0;      // the agreed region's predicted gain (the round's plan; 0: unknown)
    double seen_m3 = -1;            // of its gain cells, what the team has seen (< 0: unknown; continue_rekey: the
                                    // cells of the assignment, also after "continued")
    // planned meetings (meet_mode != off)
    bool meet_apart = false;        // heading to a meeting (Meeting phase apart)
    bool meet_gather = false;       // at a meeting (Meeting phase gather)
    std::uint32_t meet_epoch = 0;   // the meeting's number (the go-to-P latch is per meeting)
    double t_meet = std::numeric_limits<double>::infinity();
    double meet_way_m = std::numeric_limits<double>::infinity();  // way to P
    Eigen::Vector2d meet_ahead = Eigen::Vector2d::Zero();          // the point on the way to P the node chose
    double no_region_s = 0;         // how long the robot has had no region (no assignment)
    bool meet_goal = false;         // gather: the wait at P has a goal
    Eigen::Vector2d meet_goal_xy = Eigen::Vector2d::Zero();
    bool meet_busy = false;         // gather: the next meeting is being agreed (a PROPOSE or COMMIT made or heard)
    // unreachable_giveback (option): the navigation's refusals, as the node counts them (UnreachableFeed)
    std::uint32_t nav_unreachable = 0;  // ART goals that became UNREACHABLE so far (a running count)
    double no_path_s = 0;           // how long the exploration planner has had no path (0: it has one)
    double no_route_t = -std::numeric_limits<double>::infinity();  // no_route_giveback: when the planner last said that
                                                                   // no way to its target is left
    // SKID_MEET_APPROACH: on the way to a teammate's meeting point; the region held is interrupted and its clocks stop
    bool approach = false;
    Eigen::Vector2d approach_xy = Eigen::Vector2d::Zero();
    // SKID_AERIAL_ESCAPE_BY_TIME: the drone says that it finds no way out of a blocked hover. The region is given back ("stuck",
    // no zone), no auction is asked for, and at its end the robot explores freely, as after an arrival.
    bool stuck = false;
    // release_on_arrival (option)
    bool fusion = false;            // this tick: an accepted fusion's fresh teammate map started a round (the node's)
    double since_round_s = 1e18;    // time since the team's last round (auction_min_gap_s)
    std::size_t map_cells = 0;      // the robot's own map size (any measure that grows with it)
    double region_extent_m = -1;    // the held own region's extent (regionExtent; < 0: unknown, the margin alone;
                                    // unreachable_giveback and continue_rekey)
};

struct SteerOutput
{
    enum class Owner { kNone, kRendezvous, kCoop, kMeet };
    Owner owner = Owner::kNone;
    bool target = false;            // publish the target (else: clear it)
    Eigen::Vector2d target_xy = Eigen::Vector2d::Zero();
    bool assigned_rule = false;     // newly opened space: nearest assigned region (else the default rule)
    bool give_back = false;         // the node triggers a new round (reason)
    std::string reason;
    bool avoid = false;             // unreachable_giveback, continue_rekey: keep the robot off regions near avoid_xy
                                    // (Agent::avoid)
    Eigen::Vector2d avoid_xy = Eigen::Vector2d::Zero();
    double avoid_radius_m = 0;      // the region's own R (Params::unreachableRadius)
    // release_on_arrival: `release` = arrived, the node drops the held region (no round); `auction` = start one round
    // now (reason auction_reason: timer, stall, frontier_exhausted; a fusion's round is the node's own)
    bool release = false;
    bool auction = false;
    std::string auction_reason;
    std::vector<std::string> events;  // "assigned", "changed", "continued", "interrupted", "resumed", "near",
                                      // "give_back:<why>", "unmatched"
                                      // "give_back:<why>", "go_to_P:<why>", "gather"
};

class Steer
{
public:
    explicit Steer(const Params& P = Params()) : P_(P) {}
    SteerOutput step(const SteerInput& in);
    static bool rendezvousOwns(const SteerInput& in);
    const std::string& key() const { return key_; }
    double lastProgress() const { return t_prog_; }
    bool goingToP() const { return go_p_; }
    enum class Phase { kNone, kAssignedTravel, kFreeExplore, kAuctionPending };
    Phase phase() const { return phase_; }
    static const char* phaseName(Phase p);

private:
    double t_approach_ = -1;           // approach: since when
    double t_pending_ = -1;            // giveback_zone: since when the phase is auction_pending
    double unseen_logged_t_ = -std::numeric_limits<double>::infinity();  // consumed_seen: the plan logged last
    Params P_;
    std::string key_;
    double best_way_ = 0, best_gain_ = 0, t_prog_ = 0;
    bool interrupted_ = false, near_ = false;
    std::string given_back_;        // the key given back last (not taken again until the agreement moves on)
    Eigen::Vector2d region_ = Eigen::Vector2d::Zero();  // centre of the held region (keep_while_progressing)
    bool held_ = false;             // keep_while_progressing: a region is held across a round's settling
    double ref_way_ = 0;            // way_progress: the way progress is measured from
    double deadline_ = std::numeric_limits<double>::infinity();  // way_progress: give back if not near by then
    double t_interrupt_ = 0;        // when the comeback began (the deadline moves by its length)
    double t_assigned_ = 0;         // agreed_region: when the region was assigned (a plan before it does not decide)
    double best_seen_ = -1;         // agreed_region: progress after arrival is the seen part growing by a cell
    bool unmatched_logged_ = false; // agreed_region: "unmatched" logged for this key
    int unmatched_plans_ = 0;       // agreed_region: plans in a row after the assignment without the region
    double unmatched_plan_t_ = -std::numeric_limits<double>::infinity();  // the last plan counted
    bool unmatched_after_logged_ = false;  // "unmatched_after_assignment" logged for this run of plans
    bool isNear(const SteerInput& in) const;
    bool go_p_ = false;             // planned meeting: going to P (latched for meeting go_epoch_)
    bool go_due_ = false;           // ... because of the deadline (stays); for no_region it ends with a new assignment
    std::uint32_t go_epoch_ = 0;
    bool gathering_ = false;
    std::uint32_t nav_seen_ = 0;    // unreachable_giveback: the count of the last step
    int unreachable_n_ = 0;         // ... refusals near the held region since it was assigned
    Eigen::Vector2d still_at_ = Eigen::Vector2d::Zero();  // no_motion_giveback: the place not left yet
    double t_still_ = 0;            // ... and since when (from the assignment, or the end of an interruption)
    bool pulled_ = false;           // R4: steered back toward P while gathering (logged once per pull)
    // continue_rekey: kept from "assigned" / "changed" across "continued"
    double held_gain_ = 0;          // the assignment's predicted gain (agreed_gain_m3 then; 0: unknown)
    bool arrived_ = false;          // the robot has been near the region since the assignment
    double stall_seen_ = -1;        // the seen part when it last grew by a coop cell (< 0: not known yet)
    double t_stall_ = 0;            // ... and when
    std::deque<std::pair<double, double>> seen_hist_;  // (now, seen_m3) since the arrival (cannot_finish)
    // release_on_arrival
    Phase phase_ = Phase::kNone;
    bool stuck_ = false;            // in.stuck of the last step
    void setPhase(Phase p, const std::string& why, SteerOutput& o);
    double t_free_ = 0;             // when free_explore began
    std::size_t free_cells_ = 0;    // the own map size when it last grew in free_explore
    double t_free_grow_ = 0;        // ... and when
    std::string ignored_key_;       // the agreement's key while exploring freely (not this robot's auction)
};

// The region the coop node holds (its region_end line and the steer's seen_m3; ROS-free): the key and the gain cells
// of the assignment ("assigned" / "changed" set them). continue_rekey: a "continued" moves the key to the new round's
// and keeps the cells (the new round's are not added; params.hpp), so seenFor() stays >= 0 under the new key.
struct HeldRegion
{
    std::string key;
    double t0 = 0, way_m = 0, gain_m3 = 0, predicted_s = 0;  // at the assignment
    std::vector<Eigen::Vector3d> gain_pts;                   // the assignment's gain cells (centres, own frame)
    // "continued" under `next`: re-key, cells kept; false when nothing is held
    bool rekey(const std::string& next)
    {
        if (key.empty()) return false;
        key = next;
        return true;
    }
    // the steer's seen_m3: `seen` (the seen part of gain_pts) when the agreement's key is the held one, else -1
    double seenFor(const std::string& target_key, double seen) const
    {
        return (!key.empty() && key == target_key) ? seen : -1.0;
    }
};

// unreachable_giveback inputs (ROS-free; the node feeds the messages in, SteerInput reads the results).
class NavFeed
{
public:
    // One /<robot>/planner_adapter/status message (the ART adapter's JSON, art_nav_core.Navigator.status): a goal is
    // counted once, when "unreachable" turns true for a goal_id other than the one counted last, unless "reason" or
    // "last_failure" is the planner's own failure (timeout, no_service, no_map, service_failed: another goal would
    // not help; as gbplanner_robot_bridge.art_unreachable). Returns true when it counted.
    bool artStatus(const std::string& json);
    // One /<robot>/gbplanner_status message (the planner control interface: true = a path, false = none).
    void plannerStatus(double now, bool ok);
    // SKID_COOP_IGNORE_EMPTY_OK, default off: the planner also answers true when its local navigation has no goal and it
    // sends no path, every few seconds while it finds nothing. On: only a path that arrives (plannerPath) ends the time
    // without one; a true alone does not.
    void ignoreEmptyOk(bool on) { ignore_empty_ok_ = on; }
    // One path of the planner, its vertices in order. Below 0.05 m it is the hold at the robot's own place, no path (the
    // number of gbplanner_aerial_bridge). The length counts the height too: a drone's way straight up or down is a path.
    void plannerPath(const std::vector<Eigen::Vector3d>& vertices)
    {
        double length_m = 0;
        for (std::size_t i = 1; i < vertices.size(); ++i) length_m += (vertices[i] - vertices[i - 1]).norm();
        if (length_m >= 0.05) fail_since_ = -1;
    }
    std::uint32_t unreachable() const { return n_; }
    double noPathS(double now) const { return fail_since_ < 0 ? 0.0 : std::max(0.0, now - fail_since_); }

private:
    std::uint32_t n_ = 0;
    bool counted_valid_ = false;
    long counted_goal_ = 0;
    double fail_since_ = -1;
    bool ignore_empty_ok_ = false;
};

// release_on_arrival: when the one auction of a natural meeting may start (ROS-free; the node feeds it). Order at a
// meeting: corrected poses exchanged -> pose-graph update (the merge state's transforms change) -> a fresh teammate
// map after that update -> the auction. A lost message cannot block it: after wait_s the auction starts on the map
// the robot has ("timeout").
class FusionAuction
{
public:
    explicit FusionAuction(double wait_s = Params().fusion_wait_s) : wait_s_(wait_s) {}
    // a natural meeting at `now`: the merge state's token and the teammate-map serial then
    void fusion(double now, const std::string& pose_token, std::uint64_t map_serial)
    {
        pending_ = true;
        t0_ = now;
        token0_ = pose_token;
        posed_ = false;
        serial_ = serial_pose_ = map_serial;
    }
    void poseToken(const std::string& token)
    {
        if (pending_ && !posed_ && token != token0_) {
            posed_ = true;
            serial_pose_ = serial_;
        }
    }
    void teamMap(std::uint64_t serial) { serial_ = serial; }
    bool pending() const { return pending_; }
    void cancel() { pending_ = false; }  // the meeting's auction was the partner's round
    // "" = wait; "map_ready" or "timeout" exactly once per meeting
    std::string poll(double now)
    {
        if (!pending_) return {};
        const bool ready = posed_ && serial_ > serial_pose_;
        if (!ready && now - t0_ < wait_s_) return {};
        pending_ = false;
        return ready ? "map_ready" : "timeout";
    }

private:
    double wait_s_, t0_ = 0;
    bool pending_ = false, posed_ = false;
    std::string token0_;
    std::uint64_t serial_ = 0, serial_pose_ = 0;
};

// Idle round (Params::idle_round): whether a robot with no assignment starts a CBBA round itself.
class IdleRound
{
public:
    explicit IdleRound(const Params& P = Params()) : P_(P) {}
    // now; whether the robot has an assignment; how big its map is (any measure that grows with it, e.g. its known
    // cells); when the last round (of any cause) began. Call every tick; it counts the idle time itself.
    // meet_time_left: apart from a meeting and not going to P yet (R3 meet_refill: then a round may start without the
    // map having grown, at most one per meet_refill_period_s).
    bool due(double now, bool assigned, std::size_t map_size, double last_round_t, bool meet_time_left = false);
    // a round began (any cause): the map size the next idle round must exceed
    void roundStarted(double now, std::size_t map_size) { map_at_round_ = map_size; round_t_ = now; }
    double idleS(double now) const { return idle_since_ < 0 ? 0.0 : now - idle_since_; }

private:
    Params P_;
    double idle_since_ = -1, last_fired_ = -std::numeric_limits<double>::infinity();
    double round_t_ = -std::numeric_limits<double>::infinity();
    std::size_t map_at_round_ = 0;
};

}  // namespace coop
}  // namespace skid_slam
