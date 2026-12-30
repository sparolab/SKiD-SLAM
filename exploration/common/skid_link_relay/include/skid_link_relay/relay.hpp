// ROS-free part of the link relay: which outbox topics exist, where each one is delivered, and link_log.csv. Every link
// decision is skid_slam::link::LinkModel's (SKiD core); this file only routes and logs, so the ROS 1 and ROS 2 nodes
// (src/skid_link_relay_node.cpp of either package) stay thin.
//
//   outbox    /<a>/skid/out/<name>
//   delivered /<b>/skid/link/<a>/<name>
//   names     keyframe, transform, coop_known, coop_self, coop_terrain, coop_auction, coop_epoch (planned meetings,
//             SKID_MEET): broadcast, to every teammate
//             b != a (coop_status is not relayed: no teammate reads it; the planner status is logged on the robot)
//             scan_req_to_<b>, scan_resp_to_<b>, kf_pose_to_<b>, kf_pose_ack_to_<b> (SKID_INTRA_LOOP batches): to b only
//             with ask_missing (SKID_COOP_ASK_MISSING): also coop_parts, broadcast, and coop_ask_to_<b>, coop_piece_to_<b>
//             extra (SKID_RELAY_EXTRA_BROADCAST, default none): further broadcast names, for a baseline planner's own
//             team messages (exploration/baselines/), so that they cross the same link and are in the same logs
//             extra directed (SKID_RELAY_EXTRA_DIRECTED, default none): further prefixes ending in _to_; <prefix><b> is
//             delivered to b only, as the fixed directed names are
// No other topic is relayed. Payloads are opaque (bytes only).
// Link modes (LinkModel): ideal (every message delivered at once) | rssi (a directed link is up while the RF sim's
// distance_only RSSI is >= the threshold, -70 dBm by default; held while down, dropped after max_queue_delay_s).
// rssi adds link_drops.csv (every dropped message) and link_state.csv (every up/down change); link_log.csv is the same
// in both modes.
#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <ostream>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "skid_slam/link/link_model.hpp"

namespace skid_link_relay {

inline const std::vector<std::string>& broadcastNames()
{
    // meet_state: merge's phase/epoch heartbeat; only published with meeting-only intra corrections enabled.
    static const std::vector<std::string> names{"keyframe", "transform", "coop_known", "coop_self", "coop_terrain",
                                                "coop_auction", "coop_epoch", "meet_state"};
    return names;
}
inline const std::vector<std::string>& directedPrefixes()
{
    static const std::vector<std::string> prefixes{"scan_req_to_", "scan_resp_to_", "kf_pose_to_", "kf_pose_ack_to_"};
    return prefixes;
}

inline std::string outboxTopic(const std::string& src, const std::string& name) { return "/" + src + "/skid/out/" + name; }
inline std::string inboxTopic(const std::string& dst, const std::string& src, const std::string& name)
{
    return "/" + dst + "/skid/link/" + src + "/" + name;
}

// One outbox topic and the robots it is delivered to.
struct Route
{
    std::string src, name;
    std::vector<std::string> dsts;
};

// Every route of a team. Throws on an empty, duplicated or malformed robot name, or fewer than two robots.
// extra: further broadcast names (none by default: the routes are then exactly the fixed ones). Throws on an empty or
// malformed name, one given twice, or one that is or could be taken for a fixed name.
// extra_directed: further directed prefixes (none by default), each ending in "_to_". Throws on a malformed prefix, one
// given twice, a fixed one, or one that an extra broadcast name starts with.
inline std::vector<Route> routes(const std::vector<std::string>& robots, bool ask_missing = false,
                                 const std::vector<std::string>& extra = {},
                                 const std::vector<std::string>& extra_directed = {})
{
    std::set<std::string> taken(broadcastNames().begin(), broadcastNames().end());
    taken.insert("coop_parts");
    taken.insert("coop_status");
    for (const auto& name : extra) {
        bool directed = name.rfind("coop_ask_to_", 0) == 0 || name.rfind("coop_piece_to_", 0) == 0;
        for (const auto& prefix : directedPrefixes())
            directed = directed || name.rfind(prefix, 0) == 0;
        if (name.empty() || name.find('/') != std::string::npos || name.find(' ') != std::string::npos || directed ||
            !taken.insert(name).second)
            throw std::invalid_argument("link relay: bad, fixed or duplicated extra broadcast name '" + name + "'");
    }
    std::set<std::string> prefixes(directedPrefixes().begin(), directedPrefixes().end());
    prefixes.insert("coop_ask_to_");
    prefixes.insert("coop_piece_to_");
    for (const auto& prefix : extra_directed) {
        const bool shaped = prefix.size() > 4 && prefix.compare(prefix.size() - 4, 4, "_to_") == 0 &&
                            prefix.find('/') == std::string::npos && prefix.find(' ') == std::string::npos;
        bool clash = false;  // a broadcast name that would read as this prefix and a robot
        for (const auto& name : taken)
            clash = clash || name.rfind(prefix, 0) == 0;
        if (!shaped || clash || !prefixes.insert(prefix).second)
            throw std::invalid_argument("link relay: bad, fixed or duplicated extra directed prefix '" + prefix + "'");
    }
    if (robots.size() < 2)
        throw std::invalid_argument("link relay: at least two robots");
    std::set<std::string> seen;
    for (const auto& r : robots) {
        if (r.empty() || r.find('/') != std::string::npos || !seen.insert(r).second)
            throw std::invalid_argument("link relay: bad or duplicated robot name '" + r + "'");
    }
    std::vector<Route> out;
    for (const auto& a : robots) {
        std::vector<std::string> mates;
        for (const auto& b : robots)
            if (b != a)
                mates.push_back(b);
        for (const auto& name : broadcastNames())
            out.push_back({a, name, mates});
        for (const auto& name : extra)
            out.push_back({a, name, mates});
        for (const auto& b : mates)
            for (const auto& prefix : directedPrefixes())
                out.push_back({a, prefix + b, {b}});
        for (const auto& b : mates)
            for (const auto& prefix : extra_directed)
                out.push_back({a, prefix + b, {b}});
        if (!ask_missing) continue;
        out.push_back({a, "coop_parts", mates});
        for (const auto& b : mates)
            for (const char* prefix : {"coop_ask_to_", "coop_piece_to_"})
                out.push_back({a, prefix + b, {b}});
    }
    return out;
}

// LinkModel plus link_log.csv: t,src,dst,name,bytes,delivered (t = send time in s, 6 decimals; one row per message once it is
// delivered, 1, or dropped, 0). Rows are written as messages finish, so the file is complete while the run goes on.
class Relay
{
public:
    using Deliver = std::function<void(const skid_slam::link::Message&, double delivered_at)>;

    Relay(skid_slam::link::LinkConfig cfg, skid_slam::link::PositionFn position, std::ostream* csv)
        : model_(std::move(cfg), std::move(position)), csv_(csv)
    {
        if (csv_)
            *csv_ << "t,src,dst,name,bytes,delivered\n" << std::flush;
    }

    const skid_slam::link::LinkModel& model() const { return model_; }

    // rssi link mode: link_drops.csv, one row per dropped message as it is dropped:
    //   t_sent,t_drop,topic,src,dst,bytes,rssi_at_send_dbm,rssi_at_drop_dbm,reason
    // topic = the delivered topic it was meant for; reason as LinkModel's log ("link_down_timeout", "queue_full").
    void setDropLog(std::ostream* drops)
    {
        drops_ = drops;
        if (drops_)
            *drops_ << "t_sent,t_drop,topic,src,dst,bytes,rssi_at_send_dbm,rssi_at_drop_dbm,reason\n" << std::flush;
    }

    // rssi link mode: link_state.csv, one row per directed link whenever it goes up or down (and its first state):
    //   t,src,dst,up,rssi_dbm
    void setStateLog(std::ostream* state, const std::vector<std::string>& robots)
    {
        state_ = state;
        robots_ = robots;
        if (state_)
            *state_ << "t,src,dst,up,rssi_dbm\n" << std::flush;
    }

    // Checks every directed link at t and logs the changes (setStateLog). Returns the number of rows written.
    int trackLinks(double t)
    {
        if (!state_)
            return 0;
        int n = 0;
        for (const auto& a : robots_)
            for (const auto& b : robots_) {
                if (a == b)
                    continue;
                const bool up = model_.up(a, b, t);
                const auto key = std::make_pair(a, b);
                const auto it = up_.find(key);
                if (it != up_.end() && it->second == up)
                    continue;
                up_[key] = up;
                writeRow(*state_, t, a, b, up ? 1 : 0, model_.rssiDbm(a, b, t));
                ++n;
            }
        state_->flush();
        return n;
    }
    std::uint64_t dropsWritten() const { return drops_rows_; }

    // Hands one outbox message to every destination of its route, then delivers what is due at t.
    void send(const Route& route, std::uint64_t bytes, double t, std::shared_ptr<const void> payload,
              const Deliver& deliver)
    {
        for (const auto& dst : route.dsts) {
            skid_slam::link::Message m;
            m.from = route.src;
            m.to = dst;
            m.type = route.name;
            m.bytes = bytes;
            m.sent = t;
            m.payload = payload;
            open_.insert(model_.send(std::move(m)));
        }
        advance(t, deliver);
    }

    void advance(double t, const Deliver& deliver)
    {
        model_.advance(t, deliver);
        flushLog();
    }

    std::uint64_t rowsWritten() const { return rows_; }

private:
    void flushLog()
    {
        const auto& log = model_.log();
        for (auto it = open_.begin(); it != open_.end();) {
            const auto& e = log.at(*it);
            if (e.delivered < 0 && !e.dropped) {
                ++it;
                continue;
            }
            if (csv_) {
                const auto flags = csv_->flags();
                const auto prec = csv_->precision(6);
                *csv_ << std::fixed << e.sent << ',' << e.from << ',' << e.to << ',' << e.type << ',' << e.bytes << ','
                      << (e.dropped ? 0 : 1) << '\n';
                csv_->precision(prec);
                csv_->flags(flags);
            }
            if (e.dropped && drops_) {
                const double rssi_drop = model_.rssiDbm(e.from, e.to, e.dropped_at);
                const auto flags = drops_->flags();
                const auto prec = drops_->precision(6);
                *drops_ << std::fixed << e.sent << ',' << e.dropped_at << ',' << inboxTopic(e.to, e.from, e.type) << ','
                        << e.from << ',' << e.to << ',' << e.bytes << ',';
                drops_->precision(2);
                *drops_ << e.rssi_dbm_at_send << ',' << rssi_drop << ',' << e.reason << '\n';
                drops_->precision(prec);
                drops_->flags(flags);
                ++drops_rows_;
            }
            ++rows_;
            it = open_.erase(it);
        }
        if (csv_)
            csv_->flush();
        if (drops_)
            drops_->flush();
    }

    static void writeRow(std::ostream& out, double t, const std::string& a, const std::string& b, int up, double rssi)
    {
        const auto flags = out.flags();
        const auto prec = out.precision(6);
        out << std::fixed << t << ',' << a << ',' << b << ',' << up << ',';
        out.precision(2);
        out << rssi << '\n';
        out.precision(prec);
        out.flags(flags);
    }

    skid_slam::link::LinkModel model_;
    std::ostream* csv_;
    std::set<std::uint64_t> open_;  // log entries not yet written
    std::uint64_t rows_ = 0;
    std::ostream* drops_ = nullptr;
    std::uint64_t drops_rows_ = 0;
    std::ostream* state_ = nullptr;
    std::vector<std::string> robots_;
    std::map<std::pair<std::string, std::string>, bool> up_;
};

}  // namespace skid_link_relay
