// SKID_MEET_BEFORE_JOIN (default off): when two robots that are not in one map yet are close to each other, judged by
// the level each one measures of the other's radio alone (never a position, a distance or the fixed anchor's level).
// The one thing it starts is one direct registration episode with that teammate (RobotMerge::proximityMeeting, the
// worker's meet_direct code); every check after it is as it is. Why: SKID_MEET_DIRECT asks for both robots standing at
// the anchor's hold level; a robot that never gets there passes its teammates without a single attempt (mine,
// seeds 104 and 106: 0.8 to 10 m apart for minutes, no attempt).
//   level     median of the last 5 samples of the teammate, >= level_dbm for hold_s without a gap of max_gap_s
//   retry     while the teammate stays close and is not joined, another attempt every retry_s, if one of the two has moved
//             new_ground_m since the last; none once it is joined.
//             One attempt can miss: what it registers depends on where the two paths end at that moment.
// level_dbm -48: 9.9 m in free space at the 2.412 GHz / 12 dBm of the RF model. 10 m is the registration's own scale:
// its target keyframes and the join's min_span cover 10 to 20 m of path, so two robots 10 m apart have, or are about to
// have, common ground in them. Behind rock the level is lower than in the open: the same number then means closer
// (10 dB of loss: 3 m), so an obstacle can only delay an attempt; +6 dB of multipath: 20 m.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace skid_slam {
namespace merge {

struct ClosePairOptions
{
    double level_dbm = -48.0, hold_s = 3.0, retry_s = 30.0, max_gap_s = 3.0;
    double new_ground_m = 2.0;  // RobotMerge: a further attempt only once one of the two has moved this far since the last
};

class ClosePair
{
public:
    explicit ClosePair(const ClosePairOptions& o = {}) : o_(o) {}

    // one sample of `mate`'s level; joined: it is in this robot's map already. new_ground: a
    // further attempt would see something new. true: start one registration episode now.
    bool sample(const std::string& mate, double stamp, double dbm, bool joined, bool new_ground = true)
    {
        if (!std::isfinite(stamp) || !std::isfinite(dbm)) return false;
        State& s = states_[mate];
        if (joined) { s = State{}; return false; }
        if (!s.levels.empty() && stamp <= s.stamp) return false;  // out of order, or the same measurement again
        if (!s.levels.empty() && stamp - s.stamp > o_.max_gap_s) { s.levels.clear(); s.since = kNever; }
        s.stamp = stamp;
        s.levels.push_back(dbm);
        while (s.levels.size() > 5) s.levels.pop_front();
        s.median = median(s.levels);
        if (s.median < o_.level_dbm) { s.since = kNever; return false; }
        if (s.since == kNever) s.since = stamp;
        if (stamp - s.since < o_.hold_s || (s.last != kNever && stamp - s.last < o_.retry_s)) return false;
        if (!new_ground) return false;
        s.last = stamp;
        ++s.attempts;
        return true;
    }
    double medianDbm(const std::string& mate) const { return at(mate).median; }
    std::uint64_t attempts(const std::string& mate) const { return at(mate).attempts; }

private:
    static constexpr double kNever = -1e300;
    struct State
    {
        std::deque<double> levels;
        double stamp = 0, median = -std::numeric_limits<double>::infinity(), since = kNever, last = kNever;
        std::uint64_t attempts = 0;
    };
    State at(const std::string& mate) const { const auto i = states_.find(mate); return i == states_.end() ? State{} : i->second; }
    static double median(const std::deque<double>& v)
    {
        std::vector<double> a(v.begin(), v.end());
        std::sort(a.begin(), a.end());
        return 0.5 * (a[(a.size() - 1) / 2] + a[a.size() / 2]);
    }
    ClosePairOptions o_;
    std::map<std::string, State> states_;
};

}  // namespace merge
}  // namespace skid_slam
