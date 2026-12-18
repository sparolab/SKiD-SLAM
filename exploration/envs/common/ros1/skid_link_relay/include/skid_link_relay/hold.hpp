// Delivery hold for a delivered topic the relay has just advertised (no ROS).
//
// The relay advertises /<b>/skid/link/<a>/<name> when the first message of that outbox arrives (it only learns the
// message type then). The teammate's subscriber connects to the new publisher a few milliseconds later, and every
// message published before that is lost; latching keeps only the last one. A burst on a new topic (the first scan
// requests of a robot pair: 8-41 at once) thus arrived as one message, and the others timed out at the requester.
//
// NewTopicHold keeps a new topic's messages, in order, until the topic has a subscriber or hold_s has passed, then
// lets them through; after that every message goes through at once. hold_s <= 0 lets everything through at once
// (the behaviour before).
//
// The hold sits after the link model: the relay node feeds it from LinkModel's deliver callback
// (src/skid_link_relay_node.cpp, deliverMessage), so only messages the model has delivered, at the model's (sim) time,
// are ever held; a dropped or delayed message is never released early. The hold's own clock is wall time because the
// subscriber's connection is a wall-time event.
#pragma once

#include <cstddef>
#include <deque>
#include <utility>
#include <vector>

namespace skid_link_relay {

template <class M>
class NewTopicHold
{
public:
    NewTopicHold(double advertised_at, double hold_s) : advertised_at_(advertised_at), hold_s_(hold_s), open_(hold_s <= 0)
    {
    }

    // A message to deliver at `now`; `connected`: the topic has a subscriber. Returns what to publish now, in order
    // (the held messages first).
    std::vector<M> push(M m, double now, bool connected)
    {
        std::vector<M> out = poll(now, connected);
        if (open_)
            out.push_back(std::move(m));
        else
            held_.push_back(std::move(m));
        return out;
    }

    // The held messages, in order, once the topic has a subscriber or the hold has passed; else nothing.
    std::vector<M> poll(double now, bool connected)
    {
        std::vector<M> out;
        if (open_ || !(connected || now - advertised_at_ >= hold_s_))
            return out;
        open_ = true;
        if (!connected)
            released_unconnected_ = held_.size();
        out.reserve(held_.size());
        for (auto& m : held_)
            out.push_back(std::move(m));
        held_.clear();
        return out;
    }

    bool open() const { return open_; }
    std::size_t held() const { return held_.size(); }
    // Messages released because the hold passed with no subscriber (0 if a subscriber was there). Published latched,
    // so a later subscriber gets only the last one.
    std::size_t releasedUnconnected() const { return released_unconnected_; }

private:
    double advertised_at_, hold_s_;
    bool open_;
    std::size_t released_unconnected_ = 0;
    std::deque<M> held_;
};

// What the relay says once a new topic's hold has released messages with no subscriber (n of them): the last one is
// latched, so n - 1 are lost. Lost > 0: WARN (once per topic). Nothing lost: INFO, once per topic (a topic no node
// reads, or a reader that connects later and gets the latched one).
struct HoldNote
{
    enum Level { kNone, kInfo, kWarn } level = kNone;
    std::size_t lost = 0;
};
inline HoldNote holdNote(std::size_t released_unconnected)
{
    HoldNote n;
    if (released_unconnected == 0) return n;
    n.lost = released_unconnected - 1;
    n.level = n.lost > 0 ? HoldNote::kWarn : HoldNote::kInfo;
    return n;
}

}  // namespace skid_link_relay
