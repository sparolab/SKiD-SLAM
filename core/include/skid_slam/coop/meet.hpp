// Planned meetings (SKID_MEET, default off; ROS-free). Comm is range-limited: the team agrees its next meeting,
// place P and time t_meet, while it is together, and every robot's bundle holds only regions it can cover and still
// reach P by t_meet (BundleValue::setDeadline). P and t_meet never change while the robots are apart.
//
// One Meeting per robot. Phases:
//   idle    no meeting yet (or the option is off). Meeting 0 is the start rendezvous: it begins once this robot's
//           merge holds the whole team and the rendezvous has released the robot.
//   gather  at a meeting: for meeting k >= 1 from the arrival within near_region_m of P_k (or t_meet + meet_wait_s
//           passing). The robots agree meeting k+1:
//             PROPOSE  the proposer (lowest name among this robot and the teammates heard within heard_s) sends
//                      candidate places in its own frame, once every teammate is heard and it has been at P for
//                      meet_stand_s (meeting 0: at once); again every second until it commits
//             COST     every robot at P for meet_stand_s answers each PROPOSE with its own way to each candidate
//                      (moved into its own frame with its own transform) and its speed
//             COMMIT   with every robot's COST: P = the candidate with the smallest largest travel time (way / speed),
//                      ties by the sum, among those every robot can reach with largest travel time + meet_margin_s
//                      <= max_gap_s; none: the stay (the current P, always the
//                      last candidate); t_meet = now + max_gap_s (periodic); again every second while gathering
//             ACK      every robot that has the COMMIT acknowledges its hash, again every second while gathering
//           A robot parts with the COMMIT once every robot of the team has acknowledged it (the proposer by its
//           COMMIT). At t_meet + meet_wait_s (meeting 0: meet_wait_s after it began) it parts anyway: with the
//           COMMIT it has, else with the default.
//   apart   on the way: regions, then P. Arrival (the next gathering) needs the robot to have left P (beyond
//           match_radius_m) since parting, or t_meet: a team that stays at P meets again at t_meet, not at once.
//           A robot that arrived early and leaves again beyond match_radius_m (for a region the deadline allows)
//           before anything is being agreed goes back to apart. Messages of the protocol are ignored while apart
//           (a chance meeting re-plans regions through CBBA, never P or t_meet). Not at P by t_meet + meet_wait_s: the meeting is missed and the
//           default is taken. Params::meet_window (R4): arrival also needs now >= t_meet - meet_window_s.
// Default (needs no message, so a robot that missed the meeting has the same one): the same P, t_meet + max_gap_s.
// A partial team never commits (the proposer needs every teammate heard), so it always takes the default.
#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/coop/params.hpp"

namespace skid_slam {
namespace coop {

struct MeetMsg
{
    enum Kind : std::uint8_t { kPropose = 1, kCost = 2, kCommit = 3, kAck = 4,
                              kApproachPropose = 5, kApproachAnswer = 6 };  // approach.hpp; frame = the addressee
    std::string sender;
    std::uint32_t epoch = 0;            // the meeting being agreed (1, 2, ...)
    std::uint8_t kind = 0;
    double stamp = 0;
    std::string frame;                  // PROPOSE, COMMIT: whose frame the points are in; COST: the proposer answered
    std::vector<Eigen::Vector3d> points;  // PROPOSE: candidates; COMMIT: {P}
    std::vector<double> way_m;          // COST: per candidate (inf: no way)
    double speed = 0;                   // COST
    double t_meet = 0;                  // COMMIT
    std::uint64_t hash = 0;             // COMMIT, ACK
};

// The meeting a robot heads to.
struct MeetRecord
{
    std::uint32_t epoch = 0;            // 0: none
    Eigen::Vector3d P = Eigen::Vector3d::Zero();  // this robot's frame
    double t_meet = std::numeric_limits<double>::infinity();
    std::uint64_t hash = 0;             // the COMMIT's (0: default)
    std::string how;                    // "full_ack" | "ack_timeout" | "default" | "missed"
    bool valid() const { return epoch > 0; }
};

std::uint64_t meetHash(std::uint32_t epoch, const std::string& frame, const Eigen::Vector3d& P, double t_meet);

// R5 meet_near: appends to keep the n points of pool nearest to ref (xy) that keep does not hold yet; returns how many
// it added. pool: every candidate centre (already at least match_radius_m from the current P); ref: the current P.
inline int addNearCandidates(std::vector<Eigen::Vector2d>& keep, std::vector<Eigen::Vector2d> pool,
                             const Eigen::Vector2d& ref, int n)
{
    std::stable_sort(pool.begin(), pool.end(), [&](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
        return (a - ref).squaredNorm() < (b - ref).squaredNorm();
    });
    int added = 0;
    for (std::size_t i = 0; i < pool.size() && int(i) < n; ++i) {
        bool dup = false;
        for (const auto& k : keep) dup = dup || (k - pool[i]).norm() < 1e-6;
        if (!dup) { keep.push_back(pool[i]); ++added; }
    }
    return added;
}

class Meeting
{
public:
    enum class Phase { kIdle, kGather, kApart };
    struct Hooks
    {
        // proposer: candidate places, own frame (may be empty: then the current P, or the robot's position)
        std::function<std::vector<Eigen::Vector3d>()> candidates;
        // the robot's own way to each point (own frame), inf when none
        std::function<std::vector<double>(const std::vector<Eigen::Vector3d>&)> ways;
        // own frame <- the robot's frame; false when this robot has no transform to it
        std::function<bool(const std::string& robot, Eigen::Matrix4d& T_own_robot)> frame;
    };
    struct Tick
    {
        double now = 0;
        Eigen::Vector3d pos = Eigen::Vector3d::Zero();
        double speed = 0.3;
        bool team_joined = false;       // this robot's merge holds every teammate
        bool released = false;          // the start rendezvous no longer steers this robot
    };
    struct Event
    {
        std::string name;               // gather, propose, cost, commit, ack_seen, part, missed
        std::string json;               // the event's fields (a JSON object)
    };

    Meeting(std::string name, std::vector<std::string> team, const Params& P, Hooks hooks);

    void heard(const std::string& mate, double now);
    void receive(const MeetMsg& m, double now);
    // messages to send now
    std::vector<MeetMsg> step(const Tick& in);
    std::vector<Event> takeEvents();

    Phase phase() const { return phase_; }
    const MeetRecord& record() const { return rec_; }      // the meeting this robot heads to (apart) or is at
    std::uint32_t agreeing() const { return next_; }       // the meeting being agreed while gathering
    std::set<std::string> inRange(double now) const;
    std::string proposer(double now) const;
    double gatherEnd() const { return gather_end_; }
    bool parted() const { return phase_ == Phase::kApart; }
    // gather: the next meeting is being agreed (this robot proposed, heard a PROPOSE or holds a COMMIT)
    bool busy() const { return phase_ == Phase::kGather && (!proposal_.empty() || cost_heard_ || have_commit_); }
    static const char* name(Phase p);

private:
    void startGather(double now, std::uint32_t epoch_at, double end);
    void part(double now, const MeetRecord& r);
    MeetRecord defaultRecord() const;
    void event(const std::string& n, const std::string& json) { events_.push_back({n, json}); }
    bool settled(double now) const { return now - arrived_ >= stand_; }

    std::string name_;
    std::vector<std::string> team_;     // every robot, this one included, sorted
    Params P_;
    Hooks hooks_;
    Phase phase_ = Phase::kIdle;
    MeetRecord rec_;                    // the current meeting (P_k, t_meet_k)
    std::uint32_t next_ = 0;            // gather: the meeting being agreed (k + 1)
    double gather_start_ = 0, gather_end_ = 0, arrived_ = 0, stand_ = 0;
    bool left_ = false;                 // apart: has been beyond match_radius_m of P since parting
    Eigen::Vector3d gather_pos_ = Eigen::Vector3d::Zero();  // where this robot was when the gathering began
    std::map<std::string, double> heard_;
    // the proposer's state
    std::vector<Eigen::Vector3d> proposal_;  // own frame
    std::map<std::string, std::pair<std::vector<double>, double>> costs_;  // robot -> ways, speed
    double last_propose_ = -1e18, last_commit_ = -1e18;
    MeetMsg commit_;                    // the COMMIT this robot sent (proposer) or received
    bool have_commit_ = false;
    MeetRecord pending_;                // the COMMIT in this robot's frame
    std::map<std::uint64_t, std::set<std::string>> acks_;
    std::map<std::uint64_t, std::map<std::string, double>> ack_t_;  // meet_copresence: latest acknowledgement per robot
    double last_ack_ = -1e18, last_cost_ = -1e18;
    bool cost_due_ = false;
    bool cost_heard_ = false;           // gather: a PROPOSE of this meeting was heard
    MeetMsg last_proposal_in_;          // the PROPOSE this robot answers
    std::vector<Event> events_;
};

}  // namespace coop
}  // namespace skid_slam
