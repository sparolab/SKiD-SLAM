// SKID_MEET_APPROACH (default off): two joined robots whose proximity meeting has opened drive to one meeting point, so
// that the meeting's registration is made close by (about 5 m) instead of wherever they happen to pass. ROS-free; the
// node feeds it and publishes its messages on the planned meetings' channel (MeetMsg, coop_epoch).
//
//   host     the ground robot of a ground-air pair, else the smaller name (the same answer on both robots). It proposes
//            points on its own way to the teammate, every kStepM, and its own position, each with its way.
//   answer   the teammate computes its own way to every point and takes the one both reach soonest (the later of the two
//            arrivals counts); it refuses when it has no way to any of them or that arrival is more than kMaxTravelS
//            away. Then both drive there. A lost message is repeated every kRepeatS; no answer in kAnswerS ends it.
//   spacing  a robot steers to a point kStandOffM short of the meeting point on its own way: two robots from opposite
//            sides stop 4 m apart, inside the 5 m of the request and clear of each other (the widest pair's circumscribed
//            bodies touch at 1.4 m). There is no steering target any more once the registration has been asked for.
//   ends     reached (the registration was asked for), time_limit (predicted arrival + kSlackS), no_path (kNoPathS
//            without a way), mate_lost (no position for kMateAgeS: the link is gone), refused, no_answer. After any of
//            them the meeting goes on as with the option off. The same pair does not approach again for kGapS.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/coop/meet.hpp"

namespace skid_slam {
namespace coop {

class Approach
{
public:
    static constexpr double kStepM = 5.0;        // between proposed points: the request's own distance
    static constexpr double kStandOffM = 2.0;
    static constexpr double kMaxTravelS = 60.0;  // half of SKID_MEET_MATE_REGISTER_MAX_WAIT_S (120): with kSlackS the
    static constexpr double kSlackS = 60.0;      // whole approach ends before the meeting asks anyway
    static constexpr double kRepeatS = 1.0, kAnswerS = 10.0, kNoPathS = 10.0, kMateAgeS = 6.0;
    static constexpr double kGapS = 300.0;       // as long as the zone of a region given back
    static constexpr std::size_t kMaxPoints = 16;
    static constexpr double kInf = std::numeric_limits<double>::infinity();

    enum class State { kIdle, kHost, kGuest, kGoing };
    struct Event { std::string name, detail; };  // detail: JSON members without braces

    explicit Approach(std::string self = {}) : self_(std::move(self)) {}

    static bool isHost(const std::string& self, bool self_air, const std::string& mate, bool mate_air)
    {
        return self_air == mate_air ? self < mate : !self_air;
    }

    // a proximity meeting with `mate` has opened (meeting: this robot's number of it)
    void open(const std::string& mate, bool host, std::uint32_t meeting, double now)
    {
        if (state_ != State::kIdle) return;
        const auto l = last_.find(mate);
        if (l != last_.end() && now - l->second < kGapS) return event("approach_held", "\"mate\":\"" + mate + "\",\"why\":\"gap\"");
        mate_ = mate;
        id_ = meeting;
        state_ = host ? State::kHost : State::kGuest;
        t_open_ = now;
        t_sent_ = -kInf;
        points_.clear();
        ways_.clear();
        asked_ways_ = false;
        event("approach_open", "\"mate\":\"" + mate + "\",\"host\":" + (host ? "true" : "false"));
    }

    State state() const { return state_; }
    const std::string& mate() const { return state_ == State::kIdle ? none_ : mate_; }
    bool going() const { return state_ == State::kGoing; }
    const Eigen::Vector2d& point() const { return P_; }

    // host: the points still have to be planned (then candidates())
    bool needsCandidates() const { return state_ == State::kHost && points_.empty(); }
    void candidates(std::vector<Eigen::Vector3d> points, std::vector<double> ways, double speed, double now)
    {
        if (!needsCandidates()) return;
        for (std::size_t i = 0; i < points.size() && points_.size() < kMaxPoints; ++i)
            if (i < ways.size() && std::isfinite(ways[i])) { points_.push_back(points[i]); ways_.push_back(ways[i]); }
        speed_ = std::max(0.05, speed);
        if (points_.empty()) end("no_path", now);
    }
    // the points every kStepM on a way (robot first) and their distance along it, the robot's own position first
    static void alongWay(const std::vector<Eigen::Vector2d>& way, std::vector<Eigen::Vector2d>& points, std::vector<double>& ways)
    {
        double s = 0, next = kStepM;
        for (std::size_t i = 1; i < way.size(); ++i) {
            const double d = (way[i] - way[i - 1]).norm();
            while (d > 0 && s + d >= next) {
                points.push_back(way[i - 1] + (way[i] - way[i - 1]) * ((next - s) / d));
                ways.push_back(next);
                next += kStepM;
            }
            s += d;
        }
    }

    // guest: a proposal waits for this robot's ways to its points (then ways())
    bool needsWays() const { return state_ == State::kGuest && asked_ways_; }
    const std::vector<Eigen::Vector3d>& points() const { return points_; }
    void ways(const std::vector<double>& own, double speed, double now)
    {
        if (!needsWays()) return;
        asked_ways_ = false;
        const double v = std::max(0.05, speed);
        double best = kInf, sum = kInf;
        std::size_t bi = 0;
        for (std::size_t i = 0; i < points_.size() && i < own.size(); ++i) {
            const double a = ways_[i] / speed_, b = own[i] / v, m = std::max(a, b);
            if (std::isfinite(m) && (m < best - 1e-9 || (m < best + 1e-9 && a + b < sum))) { best = m; sum = a + b; bi = i; }
        }
        MeetMsg r;
        r.sender = self_;
        r.frame = mate_;
        r.epoch = proposal_;
        r.kind = MeetMsg::kApproachAnswer;
        r.stamp = now;
        if (best <= kMaxTravelS) {
            r.way_m = {double(bi)};
            r.t_meet = best;
        }
        answer_ = r;
        answered_ = proposal_;
        answered_mate_ = mate_;
        out_.push_back(r);
        if (r.way_m.empty()) end(std::isfinite(best) ? "too_far" : "no_path", now);
        else go(points_[bi].head<2>(), best, now);
    }

    // T: this robot's frame <- the sender's
    void receive(const MeetMsg& m, const Eigen::Matrix4d& T, double now)
    {
        if (m.frame != self_) return;  // to another robot
        if (m.kind == MeetMsg::kApproachPropose) {
            if (answered_mate_ == m.sender && answered_ == m.epoch) {  // the answer was lost
                answer_.stamp = now;
                if (now - t_answer_ >= 0.5 * kRepeatS) { out_.push_back(answer_); t_answer_ = now; }
                return;
            }
            if (state_ != State::kGuest || m.sender != mate_ || asked_ways_ || m.points.size() != m.way_m.size()) return;
            points_.clear();
            for (const auto& p : m.points) points_.push_back((T * Eigen::Vector4d(p.x(), p.y(), p.z(), 1)).head<3>());
            ways_ = m.way_m;
            speed_ = std::max(0.05, m.speed);
            proposal_ = m.epoch;
            asked_ways_ = true;
        } else if (m.kind == MeetMsg::kApproachAnswer) {
            if (state_ != State::kHost || m.sender != mate_ || m.epoch != id_) return;
            const std::size_t i = m.way_m.empty() ? points_.size() : std::size_t(m.way_m[0]);
            if (i >= points_.size()) end("refused", now);
            else go(points_[i].head<2>(), m.t_meet, now);
        }
    }

    // every node tick. mate_age: of the teammate's last position; asked: the meeting has asked for the registration, or
    // is no longer open; way: this robot's way to the point (inf: none)
    void tick(double now, double mate_age, bool asked, double way)
    {
        if (state_ == State::kIdle) return;
        if (asked) return end(going() ? "reached" : "asked_before", now);
        if (mate_age > kMateAgeS) return end("mate_lost", now);
        if (state_ == State::kHost && !points_.empty() && now - t_sent_ >= kRepeatS && now - t_open_ < kAnswerS) {
            MeetMsg m;
            m.sender = self_;
            m.frame = mate_;
            m.epoch = id_;
            m.kind = MeetMsg::kApproachPropose;
            m.stamp = now;
            m.points = points_;
            m.way_m = ways_;
            m.speed = speed_;
            out_.push_back(m);
            t_sent_ = now;
        }
        if (!going()) {
            if (now - t_open_ >= kAnswerS) end("no_answer", now);
            return;
        }
        if (std::isfinite(way)) t_way_ = now;
        if (now - t_way_ >= kNoPathS) end("no_path", now);
        else if (now >= t_limit_) end("time_limit", now);
    }
    // where to steer: `ahead_m` along the way to the point, never closer to its end than kStandOffM
    static Eigen::Vector2d aim(const std::vector<Eigen::Vector2d>& way, const Eigen::Vector2d& P, double ahead_m)
    {
        double L = 0;
        for (std::size_t i = 1; i < way.size(); ++i) L += (way[i] - way[i - 1]).norm();
        const double stop = std::min(ahead_m, L - kStandOffM);
        if (way.size() < 2) return P;
        if (stop <= 0) return way.front();  // close enough: stay here
        double s = 0;
        for (std::size_t i = 1; i < way.size(); ++i) {
            const double d = (way[i] - way[i - 1]).norm();
            if (d > 0 && s + d >= stop) return way[i - 1] + (way[i] - way[i - 1]) * ((stop - s) / d);
            s += d;
        }
        return way.back();
    }

    std::vector<MeetMsg> takeMessages() { std::vector<MeetMsg> o; o.swap(out_); return o; }
    std::vector<Event> takeEvents() { std::vector<Event> o; o.swap(events_); return o; }

private:
    void go(const Eigen::Vector2d& P, double travel_s, double now)
    {
        P_ = P;
        state_ = State::kGoing;
        t_go_ = t_way_ = now;
        t_limit_ = now + travel_s + kSlackS;
        event("approach_go", "\"mate\":\"" + mate_ + "\",\"P\":[" + std::to_string(P.x()) + "," + std::to_string(P.y()) +
                                 "],\"travel_s\":" + std::to_string(travel_s));
    }
    void end(const std::string& why, double now)
    {
        event("approach_end", "\"mate\":\"" + mate_ + "\",\"why\":\"" + why + "\",\"after_s\":" + std::to_string(now - t_open_));
        last_[mate_] = now;
        state_ = State::kIdle;
        asked_ways_ = false;
    }
    void event(const std::string& n, const std::string& d) { events_.push_back({n, d}); }

    std::string self_, mate_, none_, answered_mate_;
    State state_ = State::kIdle;
    std::uint32_t id_ = 0, proposal_ = 0, answered_ = 0;
    double t_open_ = 0, t_sent_ = -kInf, t_go_ = 0, t_way_ = 0, t_limit_ = kInf, t_answer_ = -kInf, speed_ = 0.05;
    bool asked_ways_ = false;
    std::vector<Eigen::Vector3d> points_;
    std::vector<double> ways_;
    Eigen::Vector2d P_ = Eigen::Vector2d::Zero();
    MeetMsg answer_;
    std::map<std::string, double> last_;  // teammate -> end of the last approach
    std::vector<MeetMsg> out_;
    std::vector<Event> events_;
};

}  // namespace coop
}  // namespace skid_slam
