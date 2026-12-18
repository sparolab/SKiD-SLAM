// ROS-free part of the SKiD-SLAM++ link relay (M3_PLAN.md, "Interface contract"): which outbox topics exist, where
// each one is delivered, and link_log.csv. Every link decision is skid_slam::link::LinkModel's (SKiD core); this file
// only routes and logs, so the ROS 1 node (src/skid_link_relay_node.cpp) and a later ROS 2 node stay thin.
//
//   outbox    /<a>/skid/out/<name>
//   delivered /<b>/skid/link/<a>/<name>
//   names     keyframe, transform, coop_known, coop_self, coop_terrain, coop_auction: broadcast, to every teammate
//             b != a (coop_status is not relayed: no teammate reads it; the planner status is logged on the robot)
//             scan_req_to_<b>, scan_resp_to_<b>: to b only
// No other topic is relayed. Payloads are opaque (bytes only).
#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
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
    static const std::vector<std::string> names{"keyframe", "transform", "coop_known", "coop_self", "coop_terrain",
                                                "coop_auction"};
    return names;
}
inline const std::vector<std::string>& directedPrefixes()
{
    static const std::vector<std::string> prefixes{"scan_req_to_", "scan_resp_to_"};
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
inline std::vector<Route> routes(const std::vector<std::string>& robots)
{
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
        for (const auto& b : mates)
            for (const auto& prefix : directedPrefixes())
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
            ++rows_;
            it = open_.erase(it);
        }
        if (csv_)
            csv_->flush();
    }

    skid_slam::link::LinkModel model_;
    std::ostream* csv_;
    std::set<std::uint64_t> open_;  // log entries not yet written
    std::uint64_t rows_ = 0;
};

}  // namespace skid_link_relay
