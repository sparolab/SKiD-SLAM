#include <algorithm>
#include <cstdlib>
// Who steers: the rendezvous or the region agreement. See steer.hpp.
#include "skid_slam/coop/steer.hpp"

namespace skid_slam {
namespace coop {

namespace {
const char* kNames[] = {"", "dwell", "out", "ring", "back", "group", "release_goal", "released", "revisit",
                        "revisit_dwell", "done"};
}

WaitPhase waitPhaseOf(const std::string& name)
{
    for (int i = 1; i <= int(WaitPhase::kDone); ++i)
        if (name == kNames[i]) return WaitPhase(i);
    return WaitPhase::kNone;
}

const char* waitPhaseName(WaitPhase p) { return kNames[int(p)]; }

bool Steer::rendezvousOwns(const SteerInput& in)
{
    if (in.guided_to_anchor || in.hold) return true;
    switch (in.wait) {
    case WaitPhase::kNone:
    case WaitPhase::kReleased:
    case WaitPhase::kDone:
        return false;
    default:
        return true;  // waiting by the anchor, its release goal, or a comeback
    }
}

const char* Steer::phaseName(Phase p)
{
    switch (p) {
    case Phase::kAssignedTravel: return "assigned_travel";
    case Phase::kFreeExplore: return "free_explore";
    case Phase::kAuctionPending: return "auction_pending";
    default: return "none";
    }
}

void Steer::setPhase(Phase p, const std::string& why, SteerOutput& o)
{
    if (p == phase_) return;
    phase_ = p;
    o.events.push_back(std::string("phase:") + phaseName(p) + ":" + why);
}

bool Steer::isNear(const SteerInput& in) const
{
    if (P_.agreed_region) return (in.pos - in.region).norm() <= P_.near_region_m;  // the agreed centre itself
    return std::isfinite(in.way_m) && in.way_m <= P_.near_region_m;
}

SteerOutput Steer::step(const SteerInput& in)
{
    SteerOutput o;
    if (!in.option) return o;
    // unreachable_giveback: refusals since the last step (counted below only while a region is held near it)
    std::uint32_t nav_new = in.nav_unreachable >= nav_seen_ ? in.nav_unreachable - nav_seen_ : 0;
    nav_seen_ = in.nav_unreachable;
    const bool had = !key_.empty();
    auto giveBack = [&](const std::string& why) {
        o.give_back = true;
        o.reason = why;
        o.events.push_back("give_back:" + why);
        given_back_ = key_;
        key_.clear();
        held_ = false;
        interrupted_ = near_ = false;
        if (P_.release_on_arrival) {  // the node starts the round: one auction for this give-back
            ignored_key_.clear();
            setPhase(Phase::kAuctionPending, why, o);
        }
    };
    // the robot did not get to the region: with giveback_zone its zone is avoided, as by giveBackAvoid below
    auto giveBackNotReached = [&](const std::string& why) {
        const Eigen::Vector2d centre = region_;
        giveBack(why);
        if (!P_.giveback_zone) return;
        o.avoid = true;
        o.avoid_xy = centre;
        o.avoid_radius_m = std::max(P_.unreachableRadius(in.region_extent_m), P_.match_radius_m);
    };
    if (phase_ != Phase::kAuctionPending) t_pending_ = -1;
    else if (t_pending_ < 0) t_pending_ = in.now;
    if (in.stuck) {
        stuck_ = true;
        if (rendezvousOwns(in)) o.owner = SteerOutput::Owner::kRendezvous;
        if (had) giveBack("stuck");
        return o;
    }
    if (stuck_) {
        stuck_ = false;
        given_back_.clear();
        ignored_key_ = in.assigned ? in.key : std::string();
        if (P_.release_on_arrival && in.joined && phase_ != Phase::kNone) {  // kNone: no auction has been held yet
            t_free_ = t_free_grow_ = in.now;
            free_cells_ = in.map_cells;
            setPhase(Phase::kFreeExplore, "stuck_end", o);
        }
    }
    // planned meetings: the wait at P, then going to P, before the rendezvous and the regions
    // at P early, nothing being agreed yet, and a region assigned that the deadline still allows (the bundle holds
    // only regions it can be back from by t_meet): explore it; the Meeting goes back to apart once the robot is
    // beyond match_radius_m. The team meets when everyone is at P with nothing left to do, or at t_meet.
    const bool region_now = in.joined && in.assigned && !in.key.empty();
    const bool gather_yields = P_.meetOn() && in.meet_gather && !in.meet_busy && region_now &&
                               in.now + P_.meet_margin_s < in.t_meet;
    if (P_.meetOn() && in.meet_gather && !gather_yields) {
        o.owner = SteerOutput::Owner::kMeet;
        if (!gathering_) {
            gathering_ = true;
            o.events.push_back("gather");
            if (had && !interrupted_) { interrupted_ = true; t_interrupt_ = in.now; o.events.push_back("interrupted"); }
        }
        go_p_ = go_due_ = false;
        if (in.meet_goal) { o.target = true; o.target_xy = in.meet_goal_xy; }
        else if (P_.meet_window && std::isfinite(in.meet_way_m) &&
                 in.meet_way_m > (P_.meet_copresence ? P_.near_region_m : P_.match_radius_m)) {
            // R4: gathering but wandered off (the planner's own steps): back toward P, not out of the gathering
            o.target = true;
            o.target_xy = in.meet_ahead;
            if (!pulled_) { pulled_ = true; o.events.push_back("gather_pull_back"); }
        } else pulled_ = false;
        return o;
    }
    gathering_ = false;
    if (P_.meetOn() && (in.meet_apart || gather_yields)) {
        if (in.meet_epoch != go_epoch_) { go_epoch_ = in.meet_epoch; go_p_ = go_due_ = false; }
        // going to P for want of a region ends when a new round assigns one (re-bid while committed); the bundle
        // value's deadline keeps that region one it can be back from by t_meet
        if (go_p_ && !go_due_ && region_now) {
            go_p_ = false;
            o.events.push_back("go_to_P:released");
        }
        if (!go_p_) {
            const double back = in.meet_way_m / std::max(0.05, in.speed_mps);
            std::string why;
            if (in.now + back + P_.meet_margin_s >= in.t_meet) why = "deadline";
            else if (!P_.meet_timebox && in.no_region_s >= 2 * P_.start_after_s) why = "no_region";  // R2: not then
            if (!why.empty()) {
                go_p_ = true;
                go_due_ = why == "deadline";
                o.events.push_back("go_to_P:" + why);
            }
        }
        if (go_p_) {
            o.owner = SteerOutput::Owner::kMeet;
            if (had && !interrupted_) { interrupted_ = true; t_interrupt_ = in.now; o.events.push_back("interrupted"); }
            if (std::isfinite(in.meet_way_m) && in.meet_way_m > P_.near_region_m) { o.target = true; o.target_xy = in.meet_ahead; }
            return o;
        }
    }
    if (rendezvousOwns(in)) {
        o.owner = SteerOutput::Owner::kRendezvous;
        if (had && !interrupted_) {
            interrupted_ = true;
            t_interrupt_ = in.now;
            o.events.push_back("interrupted");
        }
        return o;  // no target, the default rule; the agreement goes on in the node
    }
    if (in.approach && in.joined) {
        o.owner = SteerOutput::Owner::kMeet;
        o.target = true;
        o.target_xy = in.approach_xy;
        if (t_approach_ < 0) t_approach_ = in.now;
        if (had && !interrupted_) {
            interrupted_ = true;
            t_interrupt_ = in.now;
            o.events.push_back("interrupted");
        }
        return o;
    }
    if (t_approach_ >= 0) {  // over: neither the region held nor the free exploration was stuck meanwhile
        const double pause = in.now - t_approach_;
        t_approach_ = -1;
        t_prog_ += pause;
        t_free_grow_ += pause;
        if (t_pending_ >= 0) t_pending_ += pause;
    }
    if (P_.release_on_arrival && in.joined && phase_ == Phase::kFreeExplore) {
        // free exploration: no target, no assigned rule; one auction per event
        ignored_key_ = in.assigned ? in.key : std::string();
        if (in.map_cells > free_cells_) {
            free_cells_ = in.map_cells;
            t_free_grow_ = in.now;
        }
        std::string why;
        if (in.fusion) why = "fusion";
        else if (in.since_round_s < P_.auction_min_gap_s) why.clear();  // too soon after the last auction
        else if (P_.free_explore_s > 0 && in.now - t_free_ >= P_.free_explore_s) why = "timer";
        else if (in.now - t_free_grow_ >= P_.no_progress_s) why = "stall";
        else if (in.no_path_s >= P_.free_exhausted_s && in.now - t_free_ >= P_.free_exhausted_s) why = "frontier_exhausted";
        if (!why.empty()) {
            setPhase(Phase::kAuctionPending, why, o);
            if (why != "fusion") {  // the fusion's round is already started by the node
                o.auction = true;
                o.auction_reason = why;
            }
        }
        return o;
    }
    if (P_.release_on_arrival && in.joined && phase_ == Phase::kAuctionPending && in.assigned &&
        in.key == ignored_key_ && !in.key.empty())
        return o;  // the key of a round before this robot's auction: wait for the new one
    if (!in.joined || !in.assigned || in.key.empty()) {
        if (P_.release_on_arrival && had && !in.assigned) setPhase(Phase::kAuctionPending, "round", o);
        if (had && !in.assigned) {  // the agreement dropped it (a new round): nothing to give back
            held_ = P_.keep_while_progressing;  // the timer (and "near") is kept for the round's settling
            key_.clear();
            interrupted_ = false;
            if (!held_) near_ = false;
        }
        if (held_ && in.now - t_prog_ > P_.no_progress_s) held_ = near_ = false;
        if (P_.giveback_zone && P_.release_on_arrival && in.joined && !in.assigned && phase_ == Phase::kAuctionPending &&
            in.now - t_pending_ >= 2 * P_.start_after_s && in.since_round_s >= 2 * P_.start_after_s) {
            // the round settled without a region for this robot (all in its zones, or won by others): free exploration,
            // whose stall / exhaustion events ask for the next auction
            ignored_key_.clear();
            given_back_.clear();
            t_free_ = t_free_grow_ = in.now;
            free_cells_ = in.map_cells;
            setPhase(Phase::kFreeExplore, "no_region", o);
        }
        return o;  // the default rule until the agreement settles
    }
    if (in.key == given_back_) return o;  // given back, the new round has not moved on yet
    given_back_.clear();
    if (in.key != key_) {
        const bool same = P_.keep_while_progressing && (had || held_) &&
                          (in.region - region_).norm() <= P_.match_radius_m;
        if (same) {  // keep_while_progressing: the same region under a new round's key; its no-progress timer runs on
            o.events.push_back("continued");
            key_ = in.key;
            best_way_ = in.way_m;   // progress is counted from the new way and gain; the timer is not reset
            best_gain_ = in.gain_m3;
            ref_way_ = in.way_m;    // way_progress: so is the deadline
            if (P_.continue_deadline)  // the arrival deadline of the moved region, as at assignment
                deadline_ = std::isfinite(in.way_m)
                                ? in.now + in.way_m / std::max(0.05, in.speed_mps) + P_.no_progress_s
                                : std::numeric_limits<double>::infinity();
            region_ = in.region;
            if (P_.agreed_region ? !isNear(in) : std::isfinite(in.way_m) && in.way_m > P_.near_region_m) near_ = false;
            held_ = false;
        } else {
            o.events.push_back(key_.empty() ? "assigned" : "changed");
            if (P_.release_on_arrival) {
                phase_ = Phase::kNone;  // a new assignment is always logged
                setPhase(Phase::kAssignedTravel, "assigned", o);
                ignored_key_.clear();
            }
            key_ = in.key;
            region_ = in.region;
            best_way_ = in.way_m;
            best_gain_ = in.gain_m3;
            t_prog_ = in.now;
            held_ = false;
            interrupted_ = near_ = false;
            t_assigned_ = in.now;
            still_at_ = in.pos;
            t_still_ = in.now;
            unreachable_n_ = 0;
            nav_new = 0;            // refusals before (or at) the assignment are not this region's
            best_seen_ = in.seen_m3;
            unmatched_logged_ = false;
            unmatched_plans_ = 0;
            unmatched_plan_t_ = -std::numeric_limits<double>::infinity();
            unmatched_after_logged_ = false;
            ref_way_ = in.way_m;
            deadline_ = std::isfinite(in.way_m)
                            ? in.now + in.way_m / std::max(0.05, in.speed_mps) + P_.no_progress_s
                            : std::numeric_limits<double>::infinity();
            held_gain_ = in.agreed_gain_m3;  // continue_rekey: kept across "continued"
            arrived_ = false;
            stall_seen_ = -1;
            t_stall_ = in.now;
            seen_hist_.clear();
        }
    } else if (interrupted_) {
        interrupted_ = false;
        still_at_ = in.pos;
        t_still_ = in.now;
        deadline_ += in.now - t_interrupt_;  // way_progress: the comeback does not count against the arrival
        o.events.push_back("resumed");
        if (in.now - t_prog_ > P_.no_progress_s) {
            giveBackNotReached("no_progress_after_comeback");
            return o;
        }
    }
    // continue_rekey: give back with the region's zone avoided (as "unreachable"), the node starts a new round
    auto giveBackAvoid = [&](const std::string& why) {
        const Eigen::Vector2d centre = region_;
        giveBack(why);
        o.avoid = true;
        o.avoid_xy = centre;
        // the region's own R, at least match_radius_m: a re-planned region within it is the same one ("continued")
        o.avoid_radius_m = std::max(P_.unreachableRadius(in.region_extent_m), P_.match_radius_m);
    };
    const double cell3 = P_.cell_m * P_.cell_m * P_.cell_m;
    if (P_.continue_rekey && arrived_ && in.seen_m3 >= 0 && held_gain_ > 0 && held_gain_ - in.seen_m3 < P_.min_gain_m3) {
        giveBackAvoid("low_remaining");
        return o;
    }
    if (P_.agreed_region) {
        const double total = P_.continue_rekey ? held_gain_ : in.agreed_gain_m3;  // rekey: the assignment's cells
        if (total > 0 && in.seen_m3 >= 0 && total - in.seen_m3 < P_.min_gain_m3) {
            giveBack("done");
            return o;
        }
        if (in.matched) {
            unmatched_plans_ = 0;  // consumed_confirm_plans: a plan with the region starts the count again
            unmatched_after_logged_ = false;
        } else {
            if (in.plan_t > t_assigned_) {  // a plan made after the assignment has nothing there
                if (in.plan_t > unmatched_plan_t_) {  // each plan counts once
                    unmatched_plan_t_ = in.plan_t;
                    ++unmatched_plans_;
                }
                const bool unseen = P_.consumed_seen && in.seen_m3 >= 0 && in.seen_m3 <= 0;
                if (unseen && unmatched_plans_ == std::max(1, P_.consumed_confirm_plans) && in.plan_t > unseen_logged_t_) {
                    unseen_logged_t_ = in.plan_t;
                    o.events.push_back("unmatched_but_unseen");  // kept: steered to the agreed centre
                }
                if (!unseen && unmatched_plans_ >= std::max(1, P_.consumed_confirm_plans)) {
                    // A re-keyed region can briefly disappear from the fresh plan even though it is
                    // still the same physical area.  Without a spatial exclusion, the next CBBA
                    // round may create a new key for that area and bid on it again.  Keep the
                    // assignment's zone out of the next rounds when re-key protection is enabled.
                    if (P_.continue_rekey)
                        giveBackAvoid("consumed");
                    else
                        giveBack("consumed");
                    return o;
                }
                // consumed_confirm_plans > 1: not yet; logged at the first such plan of a run
                if (unmatched_plans_ == 1 && in.plan_t == unmatched_plan_t_ && !unmatched_after_logged_) {
                    unmatched_after_logged_ = true;
                    o.events.push_back("unmatched_after_assignment");
                }
            } else if (!unmatched_logged_) {  // the plan predates the assignment: check again at the next plan
                unmatched_logged_ = true;
                o.events.push_back("unmatched");
            }
        }
    } else if (in.exhausted) {
        giveBack("exhausted");
        return o;
    }
    // progress
    const bool near = isNear(in);
    if (near && !near_) {
        near_ = true;
        best_gain_ = in.gain_m3;
        t_prog_ = in.now;
        best_seen_ = in.seen_m3;
        o.events.push_back("near");
    }
    if (P_.release_on_arrival && near) {
        // arrived: the steering target and the held region are dropped (no round); the local planner is free
        o.release = true;
        ignored_key_ = key_;
        given_back_.clear();
        key_.clear();
        held_ = false;
        interrupted_ = near_ = false;
        t_free_ = t_free_grow_ = in.now;
        free_cells_ = in.map_cells;
        setPhase(Phase::kFreeExplore, "arrival", o);
        return o;
    }
    if (P_.continue_rekey && near && !arrived_) {  // the stall clock starts at the first arrival
        arrived_ = true;
        stall_seen_ = in.seen_m3;
        t_stall_ = in.now;
    }
    // no_motion_giveback: judged by the robot's own position, whatever the plan says; "continued" does not restart it
    if (near || (in.pos - still_at_).norm() >= P_.no_motion_m) {
        still_at_ = in.pos;
        t_still_ = in.now;
    } else if (P_.no_motion_giveback && in.now - t_still_ > P_.no_progress_s) {
        giveBackNotReached("no_motion");
        return o;
    }
    // no_route_giveback: the word counts for the region held when it was said
    if (P_.no_route_giveback && !near &&
        (in.no_route_t > t_assigned_ ||
         (in.no_path_s > P_.no_route_no_path_s && in.now - t_still_ > P_.no_route_no_path_s))) {
        giveBackAvoid("no_route");
        return o;
    }
    if (P_.way_progress && !near) {
        if (std::isfinite(in.way_m)) {
            if (!std::isfinite(ref_way_) || in.way_m > ref_way_) {
                ref_way_ = in.way_m;  // a longer (re)planned way: the new reference, the timer runs on
            } else if (in.way_m <= ref_way_ - P_.path_cell_m) {
                ref_way_ = in.way_m;
                t_prog_ = in.now;
            }
        }
        if (!near_ && in.now > deadline_) {
            giveBackNotReached("past_predicted_arrival");
            return o;
        }
    } else if (!near && std::isfinite(in.way_m) && in.way_m <= best_way_ - P_.path_cell_m) {
        best_way_ = in.way_m;
        t_prog_ = in.now;
    } else if (near && in.gain_m3 <= best_gain_ - cell3) {
        best_gain_ = in.gain_m3;
        t_prog_ = in.now;
    } else if (P_.agreed_region && near && in.seen_m3 >= 0 && in.seen_m3 >= best_seen_ + cell3) {
        best_seen_ = in.seen_m3;  // agreed_region: after arrival the agreed region's seen part grows
        t_prog_ = in.now;
    } else if (!std::isfinite(best_way_) && std::isfinite(in.way_m)) {
        best_way_ = in.way_m;
        t_prog_ = in.now;
    }
    const double radius = P_.unreachableRadius(in.region_extent_m);  // the held region's own
    if (P_.unreachable_giveback && (in.pos - region_).norm() <= radius) {
        unreachable_n_ += int(nav_new);
        if (unreachable_n_ >= P_.unreachable_k || in.no_path_s > P_.unreachable_no_path_s) {
            const Eigen::Vector2d centre = region_;
            giveBack("unreachable");
            unreachable_n_ = 0;
            o.avoid = true;
            o.avoid_xy = centre;
            o.avoid_radius_m = radius;
            return o;
        }
    }
    if (P_.continue_rekey && arrived_ && in.seen_m3 >= 0) {
        // stalled_near: only the seen part of the assignment's cells growing by a coop cell is progress here
        if (stall_seen_ < 0 || in.seen_m3 >= stall_seen_ + cell3) {  // first known value, or a cell more seen
            stall_seen_ = in.seen_m3;
            t_stall_ = in.now;
        } else if (in.now - t_stall_ > P_.no_progress_s) {
            giveBackAvoid("stalled_near");
            return o;
        }
        // cannot_finish (planned meetings): at the seen rate of the last no_progress_s the unseen rest takes longer
        // than the time left until the robot must leave for P (the go-to-P deadline above)
        seen_hist_.emplace_back(in.now, in.seen_m3);
        while (seen_hist_.size() > 1 && seen_hist_[1].first <= in.now - P_.no_progress_s) seen_hist_.pop_front();
        const double span = in.now - seen_hist_.front().first;
        if (P_.meetOn() && in.meet_apart && std::isfinite(in.t_meet) && std::isfinite(in.meet_way_m) &&
            held_gain_ > 0 && span >= P_.no_progress_s) {
            const double rate = std::max(0.0, in.seen_m3 - seen_hist_.front().second) / span;
            const double left = in.t_meet - in.meet_way_m / std::max(0.05, in.speed_mps) - P_.meet_margin_s - in.now;
            const double rest = std::max(0.0, held_gain_ - in.seen_m3);
            if (left > 0 && rest > rate * left) {
                giveBackAvoid("cannot_finish");
                return o;
            }
        }
    }
    if (in.now - t_prog_ > P_.no_progress_s) {
        giveBackNotReached("no_progress");
        return o;
    }
    o.owner = SteerOutput::Owner::kCoop;
    o.assigned_rule = true;
    if (!near && P_.agreed_region && !in.matched) {
        o.target = true;           // agreed_region: no planned way to it yet, head for the agreed centre
        o.target_xy = in.region;
    } else if (!near && std::isfinite(in.way_m)) {
        o.target = true;
        o.target_xy = in.ahead;
    }
    return o;
}

namespace {
// the text right after "key": in a flat JSON object ("" if absent)
std::string jsonValue(const std::string& json, const std::string& key)
{
    const std::string k = "\"" + key + "\"";
    std::size_t p = json.find(k);
    if (p == std::string::npos) return "";
    p = json.find(':', p + k.size());
    if (p == std::string::npos) return "";
    ++p;
    while (p < json.size() && (json[p] == ' ' || json[p] == '\t')) ++p;
    if (p < json.size() && json[p] == '"') {
        const std::size_t e = json.find('"', p + 1);
        return e == std::string::npos ? "" : json.substr(p, e - p + 1);  // with its quotes
    }
    std::size_t e = p;
    while (e < json.size() && json[e] != ',' && json[e] != '}' && json[e] != ' ') ++e;
    return json.substr(p, e - p);
}
}  // namespace

bool NavFeed::artStatus(const std::string& json)
{
    if (jsonValue(json, "unreachable") != "true") return false;
    const std::string id = jsonValue(json, "goal_id");
    char* end = nullptr;
    const long goal = std::strtol(id.c_str(), &end, 10);
    if (id.empty() || end == id.c_str()) return false;
    for (const char* own : {"\"timeout\"", "\"no_service\"", "\"no_map\"", "\"service_failed\""})
        if (jsonValue(json, "reason") == own || jsonValue(json, "last_failure") == own) return false;
    if (counted_valid_ && goal == counted_goal_) return false;
    counted_valid_ = true;
    counted_goal_ = goal;
    ++n_;
    return true;
}

void NavFeed::plannerStatus(double now, bool ok)
{
    if (!ok) { if (fail_since_ < 0) fail_since_ = now; }
    else if (!ignore_empty_ok_) fail_since_ = -1;
}

bool IdleRound::due(double now, bool assigned, std::size_t map_size, double last_round_t, bool meet_time_left)
{
    if (assigned) { idle_since_ = -1; return false; }
    if (idle_since_ < 0) idle_since_ = now;
    const bool refill = P_.meet_refill && meet_time_left;  // R3: apart, not going to P yet
    if (!P_.idle_round && !refill) return false;
    const double since_round = now - std::max(last_round_t, round_t_);
    if (now - idle_since_ < 2 * P_.start_after_s) return false;   // the steer's no_region time
    if (map_size <= map_at_round_ && !(refill && now - last_fired_ >= P_.meet_refill_period_s))
        return false;                                              // nothing new to bid on (R3: or the period)
    const double gap = P_.idle_gap ? std::max(P_.start_after_s, P_.auction_min_gap_s) : P_.start_after_s;
    if (now - last_fired_ < gap || since_round < gap) return false;  // rate limit
    last_fired_ = now;
    return true;
}

}  // namespace coop
}  // namespace skid_slam
