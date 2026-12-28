#pragma once

// SKID_COOP_FIRST_AUCTION_WHOLE_TEAM (default off: every call below says yes at once, the behaviour before): this robot
// takes part in no auction before its own merge holds the whole team in one frame. A natural meeting of part of the team
// (a join at the gathering) then starts no round: nothing of it is left behind (no round number, no start of
// auction_min_gap_s), so the first auction of the whole team is not delayed by it. Everything else of the meeting (pose
// exchange, end of the planned meeting) goes on as before.
//
//   whole     every robot of the team is in the latest merge state's aligned set (aligned()) and this node has the
//             frame of every teammate. The aligned set alone decides who is connected; it is taken as published.
//   ask       a meeting wants its auction: true = go on; false = held.
//   due       every tick: a held request and the team is whole now -> true, once.
//   keep      while the auction is pending (it waits for the optimised poses and a fresh map): false = the team is no
//             longer whole (a teammate's frame has gone again), and the request is held until it is back.
//   begun     the round has started: the gate is over for good. After the first whole-team auction every later meeting
//             is handled as without the option, also when a frame goes missing then.
// ROS-free; coop_node runs it, core/test/test_coop_first_auction.cpp tests it.

#include <set>
#include <string>
#include <utility>
#include <vector>

namespace skid_coop {

class FirstAuctionGate
{
public:
    FirstAuctionGate() = default;
    // team: every robot, this one included
    FirstAuctionGate(bool whole_team, std::set<std::string> team) : on_(whole_team), team_(std::move(team)) {}

    void aligned(const std::vector<std::string>& robots) { aligned_ = {robots.begin(), robots.end()}; }

    // teammates that keep the team from being whole; frames: anything keyed by teammate (this node's transforms)
    template <class Frames>
    std::set<std::string> missing(const std::string& self, const Frames& frames) const
    {
        std::set<std::string> out;
        for (const auto& r : team_)
            if (!aligned_.count(r) || (r != self && !frames.count(r))) out.insert(r);
        return out;
    }
    template <class Frames>
    bool ask(const std::string& self, const Frames& frames)
    {
        held_ = on_ && !done_ && !missing(self, frames).empty();
        return !held_;
    }
    template <class Frames>
    bool due(const std::string& self, const Frames& frames)
    {
        if (!held_ || !missing(self, frames).empty()) return false;
        held_ = false;
        return true;
    }
    template <class Frames>
    bool keep(const std::string& self, const Frames& frames)
    {
        if (!on_ || done_) return true;
        held_ = !missing(self, frames).empty();
        return !held_;
    }
    void begun() { done_ = true; }
    bool on() const { return on_; }
    bool held() const { return held_; }
    bool done() const { return done_; }

private:
    bool on_ = false, held_ = false, done_ = false;
    std::set<std::string> team_, aligned_;
};

}  // namespace skid_coop
