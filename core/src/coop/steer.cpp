#include <algorithm>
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

SteerOutput Steer::step(const SteerInput& in)
{
    SteerOutput o;
    if (!in.option) return o;
    const bool had = !key_.empty();
    auto giveBack = [&](const std::string& why) {
        o.give_back = true;
        o.reason = why;
        o.events.push_back("give_back:" + why);
        given_back_ = key_;
        key_.clear();
        held_ = false;
        interrupted_ = near_ = false;
    };
    if (rendezvousOwns(in)) {
        o.owner = SteerOutput::Owner::kRendezvous;
        if (had && !interrupted_) {
            interrupted_ = true;
            t_interrupt_ = in.now;
            o.events.push_back("interrupted");
        }
        return o;  // no target, rule 2; the agreement goes on in the node
    }
    if (!in.joined || !in.assigned || in.key.empty()) {
        if (had && !in.assigned) {  // the agreement dropped it (a new round): nothing to give back
            held_ = P_.keep_while_progressing;  // option (a): the timer (and "near") is kept for the round's settling
            key_.clear();
            interrupted_ = false;
            if (!held_) near_ = false;
        }
        if (held_ && in.now - t_prog_ > P_.no_progress_s) held_ = near_ = false;
        return o;  // rule 2 until the agreement settles
    }
    if (in.key == given_back_) return o;  // given back, the new round has not moved on yet
    given_back_.clear();
    if (in.key != key_) {
        const bool same = P_.keep_while_progressing && (had || held_) &&
                          (in.region - region_).norm() <= P_.match_radius_m;
        if (same) {  // option (a): the same region under a new round's key; its no-progress timer runs on
            o.events.push_back("continued");
            key_ = in.key;
            best_way_ = in.way_m;   // progress is counted from the new way and gain; the timer is not reset
            best_gain_ = in.gain_m3;
            ref_way_ = in.way_m;    // way_progress: so is the deadline
            region_ = in.region;
            if (std::isfinite(in.way_m) && in.way_m > P_.near_region_m) near_ = false;
            held_ = false;
        } else {
            o.events.push_back(key_.empty() ? "assigned" : "changed");
            key_ = in.key;
            region_ = in.region;
            best_way_ = in.way_m;
            best_gain_ = in.gain_m3;
            t_prog_ = in.now;
            held_ = false;
            interrupted_ = near_ = false;
            ref_way_ = in.way_m;
            deadline_ = std::isfinite(in.way_m)
                            ? in.now + in.way_m / std::max(0.05, in.speed_mps) + P_.no_progress_s
                            : std::numeric_limits<double>::infinity();
        }
    } else if (interrupted_) {
        interrupted_ = false;
        deadline_ += in.now - t_interrupt_;  // way_progress: the comeback does not count against the arrival
        o.events.push_back("resumed");
        if (in.now - t_prog_ > P_.no_progress_s) {
            giveBack("no_progress_after_comeback");
            return o;
        }
    }
    if (in.exhausted) {
        giveBack("exhausted");
        return o;
    }
    // progress
    const bool near = std::isfinite(in.way_m) && in.way_m <= P_.near_region_m;
    if (near && !near_) {
        near_ = true;
        best_gain_ = in.gain_m3;
        t_prog_ = in.now;
        o.events.push_back("near");
    }
    const double cell3 = P_.cell_m * P_.cell_m * P_.cell_m;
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
            giveBack("past_predicted_arrival");
            return o;
        }
    } else if (!near && std::isfinite(in.way_m) && in.way_m <= best_way_ - P_.path_cell_m) {
        best_way_ = in.way_m;
        t_prog_ = in.now;
    } else if (near && in.gain_m3 <= best_gain_ - cell3) {
        best_gain_ = in.gain_m3;
        t_prog_ = in.now;
    } else if (!std::isfinite(best_way_) && std::isfinite(in.way_m)) {
        best_way_ = in.way_m;
        t_prog_ = in.now;
    }
    if (in.now - t_prog_ > P_.no_progress_s) {
        giveBack("no_progress");
        return o;
    }
    o.owner = SteerOutput::Owner::kCoop;
    o.assigned_rule = true;
    if (!near && std::isfinite(in.way_m)) {
        o.target = true;
        o.target_xy = in.ahead;
    }
    return o;
}

}  // namespace coop
}  // namespace skid_slam
