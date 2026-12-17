// In-process peer-to-peer bus for offline replays (ROS-free). Every inter-robot message goes through the
// LinkModel: there is no other way for one robot's handler to reach another robot.
#pragma once

#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "skid_slam/link/link_model.hpp"

namespace skid_slam {
namespace exchange {

class Bus
{
public:
    // handler(message, delivery time) of the receiving robot
    using Handler = std::function<void(const link::Message&, double)>;

    explicit Bus(link::LinkModel& link) : link_(link) {}

    void join(const std::string& robot, Handler handler) { robots_[robot] = std::move(handler); }

    std::vector<std::string> robots() const
    {
        std::vector<std::string> out;
        for (const auto& kv : robots_) out.push_back(kv.first);
        return out;
    }

    // One message to one teammate.
    std::uint64_t send(const std::string& from, const std::string& to, const std::string& type, std::uint64_t bytes,
                       double t, std::shared_ptr<const void> payload = nullptr)
    {
        if (!robots_.count(from) || !robots_.count(to))
            throw std::invalid_argument("bus: unknown robot " + (robots_.count(from) ? to : from));
        link::Message m;
        m.from = from;
        m.to = to;
        m.type = type;
        m.bytes = bytes;
        m.sent = t;
        m.payload = std::move(payload);
        return link_.send(std::move(m));
    }

    // The same message to every teammate (one copy per directed link; each copy may be queued or dropped).
    void broadcast(const std::string& from, const std::string& type, std::uint64_t bytes, double t,
                   std::shared_ptr<const void> payload = nullptr)
    {
        for (const auto& kv : robots_)
            if (kv.first != from)
                send(from, kv.first, type, bytes, t, payload);
    }

    // Delivers everything due up to t, in time order, including messages sent by handlers on the way.
    void runUntil(double t)
    {
        while (true) {
            const double next = link_.nextEventTime();
            if (!(next <= t))
                break;
            link_.advance(next, [this](const link::Message& m, double at) { dispatch(m, at); });
        }
        link_.advance(t, [this](const link::Message& m, double at) { dispatch(m, at); });
    }

    std::uint64_t delivered() const { return delivered_; }

private:
    void dispatch(const link::Message& m, double at)
    {
        ++delivered_;
        robots_.at(m.to)(m, at);
    }

    link::LinkModel& link_;
    std::map<std::string, Handler> robots_;
    std::uint64_t delivered_ = 0;
};

}  // namespace exchange
}  // namespace skid_slam
