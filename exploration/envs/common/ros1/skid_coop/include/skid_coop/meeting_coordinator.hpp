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
//
// SKID_MEET_MATE_REGISTER = on (setMateRegister; default off = everything above; needs R > 0): the proximity meeting
// becomes ONE ordered episode, per robot, of which the auction is the last step:
//   1 open      where the meeting above would fire (armed teammate in range, the pair's 8 m gate, no hold):
//               "mate_meeting_open" instead of fusion_complete. The episodes are used up as by a fusion.
//   2 register  per teammate of the meeting ONE request ("mate_register_request": the node asks its merge node for a
//               meet_direct registration episode with that teammate) at the closest approach, judged causally:
//               the distance is kPassedM above the meeting's minimum (passed_closest), or the minimum has not
//               dropped for kStillS (closest_held), or half the timeout has passed (deadline).
//   3 optimise  the merge node's answer (registered()): what was registered and accepted and how far the frame
//               transform moved. An accepted hypothesis is in the pose graph when the answer arrives.
//   4 auction   when every request is answered, or timeout_s after the opening at the latest: "mate_meeting_closed"
//               (the meeting's record: registered or not, hypotheses added, transform change, time per stage,
//               timeout) and then the ONE fusion_complete (corrected poses exchanged, one auction: the node's
//               existing path). A meeting where nothing registers still exchanges and re-auctions.
// Between 1 and 4 the coordinator starts nothing else and changes nothing in the node: CBBA stays as it is (on) until
// the fusion_complete, which each robot reaches by itself (answer or timeout), never by waiting for the other robot.
// A join (new robot in the aligned set) during an open meeting closes it (superseded): the join's fusion follows.
// No approach behaviour: the robots are not steered.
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
        // SKID_MEET_MATE_REGISTER only (0 / empty otherwise)
        std::uint64_t meeting = 0;  // the meeting's number (open, request, closed, its fusion_complete)
        bool registered = false;    // closed / fusion_complete: a hypothesis of this meeting was accepted
        std::string detail;         // closed: the meeting's record, JSON members without braces
    };

    // the merge node's answer to one mate_register_request (skid/meet_registered)
    struct Registered
    {
        bool attempted = false;    // false: the worker could not try (reason)
        std::string reason;
        unsigned registrations = 0, passed_fit = 0, passed_dense = 0, added = 0;  // added: passed every gate
        bool joined = false, pcm_updated = false;
        double change_m = 0, change_deg = 0, seconds = 0;  // frame transform to the teammate before / after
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

    // SKID_MEET_MATE_REGISTER; timeout_s: the auction waits at most this long after the opening
    // (SKID_MEET_MATE_REGISTER_TIMEOUT_S)
    void setMateRegister(bool on, double timeout_s = 60.0)
    {
        register_ = on;
        timeout_s_ = std::isfinite(timeout_s) && timeout_s > 0 ? timeout_s : 60.0;
    }
    bool mateRegister() const { return register_ && mateProximity(); }
    bool meetingOpen() const { return meeting_.open; }

    // The merge node's report (skid/meet_registered: one flat JSON object as jsoncpp writes it; the members read
    // here are top-level numbers, booleans and plain strings). false: not such a report.
    static bool parseRegistered(const std::string& json, std::string& mate, std::uint64_t& meeting, Registered& r)
    {
        const auto raw = [&json](const std::string& key, std::string& out) {
            const std::string k = "\"" + key + "\":";
            const auto at = json.find(k);
            if (at == std::string::npos) return false;
            std::size_t i = at + k.size();
            while (i < json.size() && json[i] == ' ') ++i;
            if (i >= json.size()) return false;
            if (json[i] == '"') {
                const auto end = json.find('"', i + 1);
                if (end == std::string::npos) return false;
                out = json.substr(i + 1, end - i - 1);
                return true;
            }
            std::size_t j = i;
            while (j < json.size() && json[j] != ',' && json[j] != '}' && json[j] != ']' && json[j] != ' ') ++j;
            out = json.substr(i, j - i);
            return !out.empty();
        };
        const auto number = [&raw](const std::string& key, double fallback) {
            std::string v;
            if (!raw(key, v)) return fallback;
            if (v == "true") return 1.0;
            if (v == "false" || v == "null") return 0.0;
            try {
                const double x = std::stod(v);
                return std::isfinite(x) ? x : fallback;
            } catch (...) {
                return fallback;
            }
        };
        std::string result, n;
        if (!raw("source_robot_id", mate) || !raw("meeting", n) || !raw("result", result)) return false;
        const double m = number("meeting", -1);
        if (m < 0) return false;
        meeting = static_cast<std::uint64_t>(m);
        r = Registered{};
        r.attempted = result == "done";
        raw("reason", r.reason);
        r.registrations = static_cast<unsigned>(number("registrations", 0));
        r.passed_fit = static_cast<unsigned>(number("passed_fit", 0));
        r.passed_dense = static_cast<unsigned>(number("passed_dense", 0));
        r.added = static_cast<unsigned>(number("added", 0));
        r.joined = number("joined", 0) > 0;
        r.pcm_updated = number("pcm_updated", 0) > 0;
        r.change_m = number("transform_change_m", 0);
        r.change_deg = number("transform_change_deg", 0);
        r.seconds = number("seconds", 0);
        return true;
    }

    void registered(const std::string& mate, std::uint64_t meeting, const Registered& r, double now)
    {
        if (!meeting_.open || meeting != meeting_.n) return;  // a closed meeting's late answer changes nothing here
        const auto it = meeting_.mates.find(mate);
        if (it == meeting_.mates.end() || !it->second.asked || it->second.done) return;
        it->second.done = true;
        it->second.t_done = now;
        it->second.r = r;
    }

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
        if (meeting_.open) return meetingTick(self_pos, now);  // nothing else starts before its auction
        if (!best) {
            held(stale.empty() ? "" : "stale_position", stale, -1, -1, now);
            return;
        }
        const double age = now - best->stamp;
        if (!moved) return held("not_moved_8m", all, best->dist, age, now);
        if (hold && *hold) return held(hold, all, best->dist, age, now);
        held("", "", -1, -1, now);
        if (mateRegister()) {  // the ordered episode: registration first, fusion_complete when it closes
            meeting_ = Meeting{};
            meeting_.open = true;
            meeting_.n = ++proximity_n_;
            meeting_.t_open = now;
            meeting_.best = best_name;
            meeting_.all = all;
            meeting_.d_open = best->dist;
            for (const auto& kv : mates_)
                if (kv.second.have && kv.second.near && kv.second.armed && now - kv.second.stamp <= max_age_s_) {
                    MeetingMate mm;
                    mm.dmin = kv.second.dist;
                    mm.t_dmin = now;
                    meeting_.mates[kv.first] = mm;
                }
            Event e{"mate_meeting_open", best_name, "", now};
            e.dist_m = best->dist;
            e.age_s = age;
            e.armed = true;
            e.mates = all;
            e.meeting = meeting_.n;
            fusionAt(self_pos);
            events_.push_back(e);
            return;
        }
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
            if (meeting_.open) closeMeeting(self_pos, now, "superseded_by_join");  // the join's fusion follows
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
    struct MeetingMate
    {
        double dmin = 0, t_dmin = 0, d_ask = -1, t_ask = -1, t_done = -1;
        bool asked = false, done = false;
        std::string why;
        Registered r;
    };
    struct Meeting
    {
        bool open = false;
        std::uint64_t n = 0;
        double t_open = 0, d_open = 0;
        std::string best, all;
        std::map<std::string, MeetingMate> mates;
    };
    // an open meeting: the registration request per teammate at its closest approach, then the closing
    void meetingTick(const Eigen::Vector3d& self_pos, double now)
    {
        bool all_done = true;
        for (auto& kv : meeting_.mates) {
            MeetingMate& mm = kv.second;
            if (!mm.asked) {
                const Mate& m = mates_[kv.first];
                const bool fresh = m.have && now - m.stamp <= max_age_s_;
                if (fresh && m.dist < mm.dmin - kCloserM) {
                    mm.dmin = m.dist;
                    mm.t_dmin = now;
                }
                const char* why = fresh && m.dist >= mm.dmin + kPassedM ? "passed_closest"
                                  : now - mm.t_dmin >= kStillS ? "closest_held"
                                  : now - meeting_.t_open >= 0.5 * timeout_s_ ? "deadline" : nullptr;
                if (why) {
                    mm.asked = true;
                    mm.t_ask = now;
                    mm.d_ask = fresh ? m.dist : mm.dmin;
                    mm.why = why;
                    Event e{"mate_register_request", kv.first, "", now};
                    e.dist_m = mm.d_ask;
                    e.age_s = m.have ? now - m.stamp : -1;
                    e.armed = true;
                    e.why = why;
                    e.meeting = meeting_.n;
                    events_.push_back(e);
                }
            }
            all_done = all_done && mm.asked && mm.done;
        }
        if (all_done) closeMeeting(self_pos, now, "");
        else if (now - meeting_.t_open >= timeout_s_) closeMeeting(self_pos, now, "timeout");
    }
    // the meeting's record, then (unless a join took over) its one fusion_complete
    void closeMeeting(const Eigen::Vector3d& self_pos, double now, const std::string& why)
    {
        unsigned asked = 0, answered = 0, attempted = 0, registrations = 0, fit = 0, dense = 0, added = 0;
        bool joined = false, pcm = false;
        double change_m = 0, change_deg = 0, t_first_ask = -1, t_last_done = -1;
        std::ostringstream per;
        per.precision(6);
        for (const auto& kv : meeting_.mates) {
            const MeetingMate& mm = kv.second;
            per << (per.tellp() > 0 ? "," : "") << "{\"mate\":\"" << kv.first << "\",\"closest_m\":" << mm.dmin
                << ",\"asked\":" << (mm.asked ? "true" : "false");
            if (mm.asked) {
                ++asked;
                if (t_first_ask < 0 || mm.t_ask < t_first_ask) t_first_ask = mm.t_ask;
                per << ",\"asked_why\":\"" << mm.why << "\",\"asked_at_m\":" << mm.d_ask << ",\"asked_after_s\":"
                    << mm.t_ask - meeting_.t_open;
            }
            per << ",\"answered\":" << (mm.done ? "true" : "false");
            if (mm.done) {
                ++answered;
                t_last_done = std::max(t_last_done, mm.t_done);
                const Registered& r = mm.r;
                attempted += r.attempted ? 1 : 0;
                registrations += r.registrations;
                fit += r.passed_fit;
                dense += r.passed_dense;
                added += r.added;
                joined = joined || r.joined;
                pcm = pcm || r.pcm_updated;
                change_m = std::max(change_m, r.change_m);
                change_deg = std::max(change_deg, r.change_deg);
                per << ",\"attempted\":" << (r.attempted ? "true" : "false");
                if (!r.reason.empty()) per << ",\"reason\":\"" << r.reason << "\"";
                per << ",\"registrations\":" << r.registrations << ",\"passed_fit\":" << r.passed_fit
                    << ",\"passed_dense\":" << r.passed_dense << ",\"added\":" << r.added << ",\"joined\":"
                    << (r.joined ? "true" : "false") << ",\"pcm_updated\":" << (r.pcm_updated ? "true" : "false")
                    << ",\"transform_change_m\":" << r.change_m << ",\"transform_change_deg\":" << r.change_deg
                    << ",\"answer_s\":" << mm.t_done - mm.t_ask << ",\"merge_s\":" << r.seconds;
            }
            per << "}";
        }
        std::ostringstream z;
        z.precision(6);
        z << "\"registered\":" << (added > 0 ? "true" : "false") << ",\"hypotheses_added\":" << added
          << ",\"requests\":" << asked << ",\"answers\":" << answered << ",\"attempted\":" << attempted
          << ",\"registrations\":" << registrations << ",\"passed_fit\":" << fit << ",\"passed_dense\":" << dense
          << ",\"joined\":" << (joined ? "true" : "false") << ",\"pcm_updated\":" << (pcm ? "true" : "false")
          << ",\"transform_change_m\":" << change_m << ",\"transform_change_deg\":" << change_deg
          << ",\"timeout\":" << (why == "timeout" ? "true" : "false") << ",\"timeout_s\":" << timeout_s_
          << ",\"opened_at_m\":" << meeting_.d_open
          << ",\"stage_s\":{\"open_to_request\":" << (t_first_ask < 0 ? -1.0 : t_first_ask - meeting_.t_open)
          << ",\"request_to_answer\":" << (t_first_ask < 0 || t_last_done < 0 ? -1.0 : t_last_done - t_first_ask)
          << ",\"total\":" << now - meeting_.t_open << "},\"per_mate\":[" << per.str() << "]";
        Event c{"mate_meeting_closed", meeting_.best, "", now};
        c.dist_m = mates_[meeting_.best].dist;
        c.age_s = now - mates_[meeting_.best].stamp;
        c.armed = true;
        c.why = why;
        c.mates = meeting_.all;
        c.meeting = meeting_.n;
        c.registered = added > 0;
        c.detail = z.str();
        events_.push_back(c);
        const bool fuse = why != "superseded_by_join";
        Event e{"fusion_complete", meeting_.best, "proximity|" + std::to_string(meeting_.n), now};
        e.dist_m = c.dist_m;
        e.age_s = c.age_s;
        e.armed = true;
        e.mates = meeting_.all;
        e.meeting = meeting_.n;
        e.registered = c.registered;
        meeting_ = Meeting{};
        if (!fuse) return;
        fusionAt(self_pos);
        events_.push_back(e);
    }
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
    // SKID_MEET_MATE_REGISTER: the closest approach, causally -- the minimum counts as lower only by kCloserM (the
    // position's noise), it is passed once the distance is kPassedM above it, and held after kStillS without a lower one
    static constexpr double kCloserM = 0.25, kPassedM = 1.0, kStillS = 10.0;
    bool register_ = false;
    double timeout_s_ = 60.0;
    Meeting meeting_;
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
