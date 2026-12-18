// Planned meetings: the P / t_meet agreement. See meet.hpp.
#include "skid_slam/coop/meet.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <stdexcept>

namespace skid_slam {
namespace coop {

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();

std::string num(double v)
{
    if (!std::isfinite(v)) return "null";
    char b[32];
    std::snprintf(b, sizeof(b), "%.2f", v);
    return b;
}
std::string vec(const Eigen::Vector3d& p) { return "[" + num(p.x()) + "," + num(p.y()) + "," + num(p.z()) + "]"; }
std::string hex(std::uint64_t h)
{
    char b[24];
    std::snprintf(b, sizeof(b), "%016llx", static_cast<unsigned long long>(h));
    return b;
}

void fnv(std::uint64_t& h, const void* p, std::size_t n)
{
    const auto* c = static_cast<const unsigned char*>(p);
    for (std::size_t i = 0; i < n; ++i) {
        h ^= c[i];
        h *= 1099511628211ull;
    }
}
}  // namespace

std::uint64_t meetHash(std::uint32_t epoch, const std::string& frame, const Eigen::Vector3d& P, double t_meet)
{
    std::uint64_t h = 1469598103934665603ull;
    fnv(h, &epoch, sizeof(epoch));
    fnv(h, frame.data(), frame.size());
    const double v[4] = {P.x(), P.y(), P.z(), t_meet};
    fnv(h, v, sizeof(v));
    return h == 0 ? 1 : h;  // 0 is "no COMMIT"
}

const char* Meeting::name(Phase p)
{
    switch (p) {
    case Phase::kIdle: return "idle";
    case Phase::kGather: return "gather";
    case Phase::kApart: return "apart";
    }
    return "?";
}

Meeting::Meeting(std::string name, std::vector<std::string> team, const Params& P, Hooks hooks)
    : name_(std::move(name)), team_(std::move(team)), P_(P), hooks_(std::move(hooks))
{
    if (std::find(team_.begin(), team_.end(), name_) == team_.end()) team_.push_back(name_);
    std::sort(team_.begin(), team_.end());
    team_.erase(std::unique(team_.begin(), team_.end()), team_.end());
    if (!hooks_.candidates || !hooks_.ways || !hooks_.frame) throw std::invalid_argument("Meeting: every hook is needed");
}

void Meeting::heard(const std::string& mate, double now)
{
    if (mate == name_) return;
    double& t = heard_[mate];
    t = std::max(t, now);
}

std::set<std::string> Meeting::inRange(double now) const
{
    std::set<std::string> s;
    for (const auto& kv : heard_)
        if (now - kv.second <= P_.heard_s) s.insert(kv.first);
    return s;
}

std::string Meeting::proposer(double now) const
{
    std::string p = name_;
    for (const auto& m : inRange(now))
        if (m < p) p = m;
    return p;
}

MeetRecord Meeting::defaultRecord() const
{
    MeetRecord r;
    r.epoch = next_;
    r.P = rec_.valid() ? rec_.P : gather_pos_;
    r.t_meet = (rec_.valid() ? rec_.t_meet : gather_start_) + P_.max_gap_s;
    r.hash = 0;
    r.how = "default";
    return r;
}

void Meeting::startGather(double now, std::uint32_t epoch_at, double end)
{
    phase_ = Phase::kGather;
    next_ = epoch_at + 1;
    gather_start_ = now;
    gather_end_ = end;
    proposal_.clear();
    costs_.clear();
    have_commit_ = false;
    pending_ = MeetRecord();
    acks_.clear();
    cost_due_ = false;
    cost_heard_ = false;
    last_propose_ = last_commit_ = last_ack_ = last_cost_ = -1e18;
    std::ostringstream e;
    e << "{\"at\":" << epoch_at << ",\"agreeing\":" << next_ << ",\"end\":" << num(end) << ",\"pos\":" << vec(gather_pos_)
      << "}";
    event("gather", e.str());
}

void Meeting::part(double now, const MeetRecord& r)
{
    rec_ = r;
    phase_ = Phase::kApart;
    left_ = false;
    std::ostringstream e;
    e << "{\"epoch\":" << r.epoch << ",\"how\":\"" << r.how << "\",\"P\":" << vec(r.P) << ",\"t_meet\":" << num(r.t_meet)
      << ",\"left_s\":" << num(r.t_meet - now) << ",\"hash\":\"" << hex(r.hash) << "\",\"gathered_s\":"
      << num(now - gather_start_) << "}";
    event("part", e.str());
}

void Meeting::receive(const MeetMsg& m, double now)
{
    heard(m.sender, now);
    if (phase_ != Phase::kGather || m.epoch != next_ || m.sender == name_) return;
    switch (m.kind) {
    case MeetMsg::kPropose:
        last_proposal_in_ = m;
        cost_due_ = true;
        cost_heard_ = true;
        break;
    case MeetMsg::kCost:
        // an answer to this robot's own proposal only (a COST names the proposer it answers in `frame`)
        if (m.frame == name_ && m.way_m.size() == proposal_.size() && !proposal_.empty())
            costs_[m.sender] = {m.way_m, m.speed};
        break;
    case MeetMsg::kCommit: {
        if (m.points.size() != 1) break;
        acks_[m.hash].insert(m.sender);  // the proposer's COMMIT is its acknowledgement
        if (!P_.meet_copresence) ack_t_[m.hash][m.sender] = now;
        if (have_commit_ && commit_.hash == m.hash) break;
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        if (m.frame != name_ && !hooks_.frame(m.frame, T)) {
            event("commit_unusable", "{\"from\":\"" + m.sender + "\",\"frame\":\"" + m.frame + "\"}");
            break;
        }
        commit_ = m;
        have_commit_ = true;
        pending_.epoch = m.epoch;
        pending_.P = (T * m.points[0].homogeneous()).head<3>();
        pending_.t_meet = m.t_meet;
        pending_.hash = m.hash;
        acks_[m.hash].insert(name_);
        last_ack_ = -1e18;  // acknowledge at once
        event("commit_in", "{\"from\":\"" + m.sender + "\",\"P\":" + vec(pending_.P) + ",\"t_meet\":" + num(m.t_meet) +
                               ",\"hash\":\"" + hex(m.hash) + "\"}");
        break;
    }
    case MeetMsg::kAck:
        acks_[m.hash].insert(m.sender);
        ack_t_[m.hash][m.sender] = now;
        break;
    default:
        break;
    }
}

std::vector<MeetMsg> Meeting::step(const Tick& in)
{
    std::vector<MeetMsg> out;
    if (!P_.meetOn()) return out;
    const double now = in.now;
    auto msg = [&](std::uint8_t kind) {
        MeetMsg m;
        m.sender = name_;
        m.epoch = next_;
        m.kind = kind;
        m.stamp = now;
        return m;
    };

    if (phase_ == Phase::kIdle) {
        if (!in.team_joined || !in.released) return out;
        gather_pos_ = in.pos;
        arrived_ = now;
        stand_ = 0;  // meeting 0: the start rendezvous was the stand
        startGather(now, 0, now + P_.meet_wait_s);
    } else if (phase_ == Phase::kApart) {
        const double d = (in.pos.head<2>() - rec_.P.head<2>()).norm();
        const double end = rec_.t_meet + P_.meet_wait_s;
        if (d > P_.match_radius_m) left_ = true;
        // a meeting is reached by coming back to P: a robot that never left P (beyond match_radius_m, the distance new
        // candidates keep from P) gathers at t_meet, not at once (no re-meeting right after parting)
        // R4 meet_window: arriving counts only from t_meet - meet_window_s on (before: still apart, still bidding)
        const bool window = !P_.meet_window || now >= rec_.t_meet - P_.meet_window_s;
        if (d <= P_.near_region_m && (left_ || now >= rec_.t_meet) && window) {
            gather_pos_ = in.pos;
            arrived_ = now;
            stand_ = P_.meet_stand_s;
            std::ostringstream e;
            e << "{\"epoch\":" << rec_.epoch << ",\"early_s\":" << num(rec_.t_meet - now) << "}";
            event("arrive", e.str());
            startGather(now, rec_.epoch, end);
        } else if (now > end) {
            next_ = rec_.epoch + 1;
            gather_start_ = now;
            MeetRecord r = defaultRecord();
            r.how = "missed";
            std::ostringstream e;
            e << "{\"epoch\":" << rec_.epoch << ",\"distance_m\":" << num(d) << "}";
            event("missed", e.str());
            part(now, r);
        }
        return out;
    }

    // ---- gather ----
    // left again before anything is being agreed (early arrival, then a region): apart again, same meeting
    if (rec_.valid() && !busy() && (in.pos.head<2>() - rec_.P.head<2>()).norm() > P_.match_radius_m) {
        phase_ = Phase::kApart;
        left_ = true;
        event("leave", "{\"epoch\":" + std::to_string(rec_.epoch) + "}");
        return out;
    }
    const std::set<std::string> range = inRange(now);
    bool all_in = true;
    for (const auto& r : team_)
        if (r != name_ && !range.count(r)) all_in = false;
    const bool i_propose = proposer(now) == name_;

    // proposer: PROPOSE, collect COSTs, COMMIT
    if (i_propose && all_in && settled(now) && !have_commit_) {
        if (proposal_.empty()) {
            proposal_ = hooks_.candidates();
            // the last point is always the stay: the current P (meeting 0: the proposer's position). It is costed
            // like the others but chosen only when no other candidate is reachable by every robot.
            proposal_.push_back(rec_.valid() ? rec_.P : in.pos);
            costs_.clear();
            std::ostringstream e;
            e << "{\"agreeing\":" << next_ << ",\"candidates\":[";
            for (std::size_t i = 0; i < proposal_.size(); ++i) e << (i ? "," : "") << vec(proposal_[i]);
            e << "]}";
            event("propose", e.str());
        }
        if (!costs_.count(name_)) costs_[name_] = {hooks_.ways(proposal_), in.speed};
        bool complete = true;
        for (const auto& r : team_)
            if (!costs_.count(r)) complete = false;
        if (!complete && now - last_propose_ >= 1.0) {
            last_propose_ = now;
            MeetMsg m = msg(MeetMsg::kPropose);
            m.frame = name_;
            m.points = proposal_;
            out.push_back(m);
        }
        if (complete) {
            // 1. a new place: the smallest largest travel time over every robot (ties by the sum)
            // 2. none reachable in time by every robot: stay at the current P ("stay"; the robots that cannot plan to it
            //    are standing within near_region_m of it, so the meeting stays one place for the whole team;
            //    the arrival rule makes them meet again at t_meet, not at once)
            const std::size_t stay = proposal_.size() - 1;
            auto travel = [&](std::size_t c, double& mx, double& sm) {
                mx = 0;
                sm = 0;
                for (const auto& kv : costs_) {
                    const double t = c < kv.second.first.size() ? kv.second.first[c] / std::max(0.05, kv.second.second) : kInf;
                    mx = std::max(mx, t);
                    sm += t;
                }
            };
            int best = -1;
            double bmax = kInf, bsum = kInf;
            for (std::size_t c = 0; c < stay; ++c) {
                double mx, sm;
                travel(c, mx, sm);
                // reachable by every robot, and in time: the slowest is back at it by t_meet with meet_margin_s to
                // spare (F9YENK meeting 3: P 388 s away for the ANYmal with t_meet 359 s ahead -> late from the start)
                if (!std::isfinite(mx) || mx + P_.meet_margin_s > P_.max_gap_s) continue;
                if (mx < bmax - 1e-9 || (std::fabs(mx - bmax) <= 1e-9 && sm < bsum)) { best = int(c); bmax = mx; bsum = sm; }
            }
            std::string why = "new";
            if (best < 0) {
                double mx, sm;
                travel(stay, mx, sm);
                best = int(stay);
                bmax = mx;
                why = std::isfinite(mx) ? "stay" : "stay_unplanned";
            }
            const Eigen::Vector3d P = proposal_[best];
            commit_ = msg(MeetMsg::kCommit);
            commit_.frame = name_;
            commit_.points = {P};
            commit_.t_meet = now + P_.max_gap_s;
            commit_.hash = meetHash(next_, name_, P, commit_.t_meet);
            have_commit_ = true;
            pending_.epoch = next_;
            pending_.P = P;
            pending_.t_meet = commit_.t_meet;
            pending_.hash = commit_.hash;
            acks_[commit_.hash].insert(name_);
            std::ostringstream e;
            e << "{\"agreeing\":" << next_ << ",\"chosen\":" << best << ",\"why\":\"" << why << "\",\"P\":" << vec(P) << ",\"t_meet\":"
              << num(commit_.t_meet) << ",\"max_travel_s\":" << num(bmax) << ",\"hash\":\"" << hex(commit_.hash)
              << "\",\"costs\":{";
            bool first = true;
            for (const auto& kv : costs_) {
                e << (first ? "" : ",") << "\"" << kv.first << "\":{\"speed\":" << num(kv.second.second) << ",\"way_m\":[";
                for (std::size_t c = 0; c < kv.second.first.size(); ++c) e << (c ? "," : "") << num(kv.second.first[c]);
                e << "]}";
                first = false;
            }
            e << "}}";
            event("commit", e.str());
        }
    }
    if (have_commit_ && commit_.sender == name_ && now - last_commit_ >= 1.0) {
        last_commit_ = now;
        MeetMsg m = commit_;
        m.stamp = now;
        out.push_back(m);
    }

    // everyone: COST to the PROPOSE heard (once settled), ACK of the COMMIT held
    if (cost_due_ && settled(now) && !have_commit_ && now - last_cost_ >= 1.0) {
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        const MeetMsg& p = last_proposal_in_;
        if (p.frame == name_ || hooks_.frame(p.frame, T)) {
            std::vector<Eigen::Vector3d> own;
            for (const auto& q : p.points) own.push_back((T * q.homogeneous()).head<3>());
            MeetMsg m = msg(MeetMsg::kCost);
            m.frame = p.sender;  // the proposer answered
            m.way_m = hooks_.ways(own);
            m.speed = in.speed;
            out.push_back(m);
            last_cost_ = now;
            cost_due_ = false;
            std::ostringstream e;
            e << "{\"to\":\"" << p.sender << "\",\"agreeing\":" << next_ << ",\"way_m\":[";
            for (std::size_t c = 0; c < m.way_m.size(); ++c) e << (c ? "," : "") << num(m.way_m[c]);
            e << "],\"speed\":" << num(in.speed) << "}";
            event("cost", e.str());
        }
    }
    // meet_copresence: this robot is at P (the meeting being held; meeting 0, the start rendezvous, is not gated)
    const bool here = !P_.meet_copresence || !rec_.valid() || rec_.epoch == 0 ||
                      (in.pos.head<2>() - rec_.P.head<2>()).norm() <= P_.near_region_m;
    if (have_commit_ && P_.meet_copresence && here) ack_t_[commit_.hash][name_] = now;
    if (have_commit_ && (commit_.sender != name_ || P_.meet_copresence) && here && now - last_ack_ >= 1.0) {
        last_ack_ = now;
        MeetMsg m = msg(MeetMsg::kAck);
        m.hash = commit_.hash;
        out.push_back(m);
    }

    // parting
    if (have_commit_) {
        const auto& a = acks_[pending_.hash];
        bool full = true;
        for (const auto& r : team_)
            if (!a.count(r)) full = false;
        if (full && P_.meet_copresence && rec_.valid() && rec_.epoch > 0) {  // every robot at P at the same time
            const auto& at = ack_t_[pending_.hash];
            for (const auto& r : team_) {
                const auto i = at.find(r);
                if (i == at.end() || now - i->second > P_.meet_copresence_s) full = false;
            }
        }
        if (full) {
            MeetRecord r = pending_;
            r.how = "full_ack";
            part(now, r);
            return out;
        }
    }
    if (now >= gather_end_) {
        MeetRecord r;
        if (have_commit_) {
            r = pending_;
            r.how = "ack_timeout";
        } else {
            r = defaultRecord();
        }
        std::ostringstream e;
        e << "{\"in_range\":" << range.size() << ",\"team\":" << team_.size() << ",\"acks\":"
          << (have_commit_ ? acks_[pending_.hash].size() : 0) << "}";
        event("gather_timeout", e.str());
        part(now, r);
    }
    return out;
}

std::vector<Meeting::Event> Meeting::takeEvents()
{
    std::vector<Event> e;
    e.swap(events_);
    return e;
}

}  // namespace coop
}  // namespace skid_slam
