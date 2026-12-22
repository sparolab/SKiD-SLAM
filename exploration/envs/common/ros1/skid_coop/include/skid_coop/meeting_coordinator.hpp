#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace skid_coop {

// An accepted map relation is the event that matters. The arrival/guidance signal closes the
// current meeting episode so optimization updates cannot retrigger CBBA in that same episode.
//
// SKID_MEET_MATE_PROXIMITY_M = R > 0 (setMateProximity; default 0 = off, everything below as before): after the join
// a natural meeting is two joined robots coming near each other again, judged on board:
//   position   the teammate's own pose (its planner odometry), received over the robot-robot link and expressed in
//              this robot's frame through the merge's frame transform (matePosition; the node's gbplanner/coop/mate).
//              Never ground truth, never the link model's distance. A position older than max_age_s (the teammate's
//              stamp against this robot's clock) changes no state and fires nothing.
//   episode    per teammate: horizontal distance < R after it was seen at >= R enters (arms); > R + leave_margin_m
//              leaves (disarms). A teammate first seen inside R (the join itself, a restart) is near but not armed:
//              the pair must part first. The two robots judge the same pair of positions (each its own pose and the
//              other's as received), so both enter within one teammate-pose period and the transform's error.
//   meeting    tick(): an armed teammate in range, and this robot or that teammate has moved >= 8 m (horizontal)
//              since this robot's last fusion (the pair's gate: either robot's motion counts, so the robot that
//              stood still decides as the one that moved does; the teammate's motion is measured in ITS OWN
//              odometry frame, mateOdometry, so a change of the merge's frame transform is not motion; without
//              that only this robot's motion counts), and the node holds nothing back (hold: the auction
//              gap, a pending meeting) -> ONE fusion_complete for all armed teammates in range (mate = the nearest),
//              without a new map revision. Robots that stay inside R + leave_margin_m meet once.
//   arming     ONLY from this source: proximity() (the anchor's arrival hold / post-join guidance, which end at the
//              join) is ignored, and a same-topology map revision alone starts nothing.
//   mate       of a join event: the robot new in the aligned set (off: the first other name, as before).
// No registration is asked for and no acceptance check is touched.
class MeetingCoordinator
{
public:
    struct Event
    {
        std::string name, mate, revision;
        double stamp = 0;
        // mate proximity only (never set with the switch off)
        double dist_m = -1, age_s = -1;
        bool armed = false;
        std::string why, mates;  // why: leave / hold reason; mates: every teammate of the meeting, comma-separated
    };

    explicit MeetingCoordinator(std::string self = {}) : self_(std::move(self)) {}

    // SKID_MEET_MATE_PROXIMITY_M: range_m <= 0 = off
    void setMateProximity(double range_m, double leave_margin_m = 5.0, double max_age_s = 6.0)
    {
        range_m_ = std::isfinite(range_m) && range_m > 0 ? range_m : 0.0;
        leave_margin_m_ = std::max(0.0, leave_margin_m);
        max_age_s_ = std::max(0.0, max_age_s);
    }
    bool mateProximity() const { return range_m_ > 0; }

    // a joined teammate's position in this robot's frame, as received over the link; stamp = the teammate's
    void matePosition(const std::string& mate, const Eigen::Vector3d& pos, double stamp)
    {
        if (!mateProximity() || mate.empty() || mate == self_ || !std::isfinite(pos.x() + pos.y() + stamp)) return;
        Mate& m = mates_[mate];
        if (m.have && stamp < m.stamp) return;  // out of order
        m.pos = pos;
        m.stamp = stamp;
        m.have = true;
    }

    // the same teammate's pose in ITS OWN odometry frame, as the link delivered it (no frame transform in it): only
    // the pair's 8 m gate uses it
    void mateOdometry(const std::string& mate, const Eigen::Vector3d& pos, double stamp)
    {
        if (!mateProximity() || mate.empty() || mate == self_ || !std::isfinite(pos.x() + pos.y() + stamp)) return;
        Mate& m = mates_[mate];
        if (m.odom_have && stamp < m.odom_stamp) return;  // out of order
        m.odom = pos;
        m.odom_stamp = stamp;
        m.odom_have = true;
        if (fused_ && !m.ref_valid) {  // first one after a fusion: where it was then, as far as known
            m.ref = pos;
            m.ref_valid = true;
        }
    }

    // each node tick with the switch on. hold: nullptr = a meeting may start now, else why not (logged)
    void tick(const Eigen::Vector3d& self_pos, double now, const char* hold = nullptr)
    {
        if (!mateProximity() || !fused_) return;
        const Mate* best = nullptr;
        std::string best_name, all, stale;
        bool moved = !fusion_pos_valid_ || (self_pos - fusion_pos_).head<2>().norm() >= kEpisodeSeparationM;
        for (auto& kv : mates_) {
            Mate& m = kv.second;
            if (!m.have) continue;
            const double age = now - m.stamp;
            const bool fresh = age <= max_age_s_;
            if (!fresh) {
                if (m.near && m.armed) stale += (stale.empty() ? "" : ",") + kv.first;
                continue;  // no state change on an old position
            }
            const double d = (self_pos - m.pos).head<2>().norm();
            m.dist = d;
            if (!m.judged) {  // first fresh position: inside = near, not armed (the pair has not parted yet)
                m.judged = true;
                m.near = d < range_m_;
                if (m.near) events_.push_back(proximityEvent("mate_proximity_enter", kv.first, d, age, false, "first_seen", now));
            } else if (!m.near && d < range_m_) {
                m.near = m.armed = true;
                events_.push_back(proximityEvent("mate_proximity_enter", kv.first, d, age, true, "", now));
            } else if (m.near && d > range_m_ + leave_margin_m_) {
                m.near = m.armed = false;
                events_.push_back(proximityEvent("mate_proximity_leave", kv.first, d, age, false, "", now));
            }
            if (!m.near || !m.armed) continue;
            all += (all.empty() ? "" : ",") + kv.first;
            if (m.ref_valid && (m.odom - m.ref).head<2>().norm() >= kEpisodeSeparationM) moved = true;
            if (!best || d < best->dist) {
                best = &m;
                best_name = kv.first;
            }
        }
        if (!best) {
            held(stale.empty() ? "" : "stale_position", stale, -1, -1, now);
            return;
        }
        const double age = now - best->stamp;
        if (!moved) return held("not_moved_8m", all, best->dist, age, now);
        if (hold && *hold) return held(hold, all, best->dist, age, now);
        held("", "", -1, -1, now);
        Event e{"fusion_complete", best_name, "proximity|" + std::to_string(++proximity_n_), now};
        e.dist_m = best->dist;
        e.age_s = age;
        e.armed = true;
        e.mates = all;
        fusionAt(self_pos);
        events_.push_back(e);
    }

    void proximity(bool near, const std::string& mate)
    {
        if (mateProximity()) return;  // the anchor signals do not arm: only a teammate in range does
        const bool was_near = !near_sources_.empty();
        if (near) {
            near_sources_.insert(mate.empty() ? std::string{"unknown"} : mate);
            if (!was_near) episode_armed_ = true;
        } else {
            near_sources_.erase(mate.empty() ? std::string{"unknown"} : mate);
        }
    }

    void mapState(std::uint64_t accepted, const std::vector<std::string>& aligned, const std::string& state_token,
                  const Eigen::Vector3d& self_pos, double now)
    {
        std::set<std::string> robots(aligned.begin(), aligned.end());
        if (accepted == 0 || self_.empty() || !robots.count(self_) || robots.size() < 2) return;
        std::string mate;
        for (const auto& r : robots) if (r != self_) { mate = r; break; }
        if (mateProximity()) {  // the robot that is new in the aligned set, not the first other name
            for (const auto& r : robots)
                if (r != self_ && !last_robots_.count(r)) { mate = r; break; }
        }
        std::ostringstream s;
        s << accepted << "|" << state_token;
        const std::string revision = s.str();
        std::ostringstream topology_stream;
        for (const auto& r : robots) topology_stream << r << ";";
        const std::string topology = topology_stream.str();
        // Pose-graph settling can publish many different transforms for one
        // topology. Same-topology updates are accepted again only after a new
        // proximity episode and real motion away from the previous fusion.
        // A newly aligned robot is a new relation directly.
        if (fused_ && topology == last_topology_) {
            if (mateProximity()) return;  // meetings of a joined team come from tick()
            if (!episode_armed_ || !fusion_pos_valid_ ||
                (self_pos - fusion_pos_).head<2>().norm() < kEpisodeSeparationM)
                return;
        }
        if (revision == last_revision_) return;
        last_revision_ = revision;
        last_topology_ = topology;
        fused_ = true;
        episode_armed_ = false;
        fusion_pos_ = self_pos;
        fusion_pos_valid_ = true;
        if (mateProximity()) {
            last_robots_ = robots;
            fusionAt(self_pos);
        }
        events_.push_back({"map_state", mate, revision, now});
        events_.push_back({"fusion_complete", mate, revision, now});
    }

    std::vector<Event> takeEvents() { std::vector<Event> out; out.swap(events_); return out; }

private:
    struct Mate
    {
        Eigen::Vector3d pos = Eigen::Vector3d::Zero();                                   // this robot's frame
        Eigen::Vector3d odom = Eigen::Vector3d::Zero(), ref = Eigen::Vector3d::Zero();   // its own frame; ref: at the last fusion
        double stamp = 0, odom_stamp = 0, dist = 0;
        bool have = false, odom_have = false, judged = false, near = false, armed = false, ref_valid = false;
    };
    static Event proximityEvent(const char* name, const std::string& mate, double d, double age, bool armed,
                                const std::string& why, double now)
    {
        Event e{name, mate, "", now};
        e.dist_m = d;
        e.age_s = age;
        e.armed = armed;
        e.why = why;
        return e;
    }
    // a fusion (a join or a proximity meeting): every episode is used up, the 8 m gate starts again here
    void fusionAt(const Eigen::Vector3d& self_pos)
    {
        fusion_pos_ = self_pos;
        fusion_pos_valid_ = true;
        for (auto& kv : mates_) {
            kv.second.armed = false;
            kv.second.ref = kv.second.odom;
            kv.second.ref_valid = kv.second.odom_have;
        }
        held_why_.clear();
        held_mates_.clear();
    }
    // why an armed teammate in range starts no meeting: one event per change of (reason, teammates)
    void held(const std::string& why, const std::string& mates, double d, double age, double now)
    {
        if (why == held_why_ && mates == held_mates_) return;
        held_why_ = why;
        held_mates_ = mates;
        if (why.empty()) return;
        Event e{"mate_meeting_held", mates.substr(0, mates.find(',')), "", now};
        e.dist_m = d;
        e.age_s = age;
        e.armed = true;
        e.why = why;
        e.mates = mates;
        events_.push_back(e);
    }

    static constexpr double kEpisodeSeparationM = 8.0;
    double range_m_ = 0.0, leave_margin_m_ = 5.0, max_age_s_ = 6.0;
    std::map<std::string, Mate> mates_;
    std::set<std::string> last_robots_;
    std::string held_why_, held_mates_;
    std::uint64_t proximity_n_ = 0;
    bool fused_ = false, episode_armed_ = false;
    bool fusion_pos_valid_ = false;
    std::set<std::string> near_sources_;
    std::string self_, last_revision_, last_topology_;
    Eigen::Vector3d fusion_pos_ = Eigen::Vector3d::Zero();
    std::vector<Event> events_;
};

}  // namespace skid_coop
