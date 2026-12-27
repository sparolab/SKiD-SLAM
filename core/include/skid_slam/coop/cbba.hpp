// Agreement on regions between robots: CBBA (Choi, Brunet, How, "Consensus-Based Decentralized Auctions for Robust
// Task Allocation", IEEE T-RO 25(4), 2009), asynchronous over the existing link (ROS-free). DESIGN.md section 3.
//
// Every robot runs one Agent. Late and lost messages are normal: every message carries the sender's whole state
// (its regions, bids, winners and time stamps), it is sent on change and as a heartbeat, and the receive rule of the
// paper's Table 1 (decide()) uses the time stamps to keep newer information. The rule table was checked against
// github.com/keep9oing/consensus-based-bundle-algorithm (MIT) as a reference; no code was taken from it, and its
// bundle release (rebuilding the path in bundle order) is not used: a released region is removed from the path,
// which keeps its order.
//
// Regions are matched between robots by position, one to one (Params::match_one_to_one, the default): all regions
// announced in the round (own and teammates', moved into this robot's frame) are paired closest first within
// match_radius_m; two groups join only when they hold no region of the same robot, so a key holds at most one region
// of each robot; the key is the group's largest-gain region. The robot bids on its own region of each key, with its
// own valuation. The first rule (match_one_to_one false): keys by gain, more than match_radius_m apart, each own region
// to the nearest key; pieces of one robot under one key are not bid on.
//
// Rounds: a round number, the highest wins. A new round starts on a join (unless the current round is younger than
// start_after_s: it takes the newcomer in as it is), when the node reports that the robot's region has nothing left,
// shows no progress for no_progress_s, or its way turned out closed (trigger()). Robots that are busy keep their
// first region (pinned) in the new round; the robot that triggered does not.
// A robot with a first-region limit that holds no region start_after_s into the round lifts the limit and bids again.
// A robot drives to the first region of its path once every teammate agrees, or start_after_s after the round
// started without an answer, and corrects itself later.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/coop/params.hpp"

namespace skid_slam {
namespace coop {

// ---- the receive rule (Table 1) ----
enum class Action { Leave, Update, Reset };
using Stamps = std::map<std::string, double>;  // robot -> time of the latest information from it
// Receiver i, sender k, for one task: k's winner zk and bid yk, i's winner zi and bid yi ("" = none); sk, si the
// time stamps. Ties on the bid go to the lexicographically smaller robot name.
Action decide(const std::string& k, const std::string& i, const std::string& zk, double yk, const std::string& zi,
              double yi, const Stamps& sk, const Stamps& si);

// ---- the message (wire.hpp encodes it) ----
struct RegionAd
{
    std::string key;               // "<robot>:<round>:<index>"
    Eigen::Vector2d centre;        // in the sender's frame
    double gain_m3 = 0;
};
struct BidEntry
{
    std::string key;
    double y = 0;                  // winning bid known to the sender
    std::string z;                 // winner known to the sender ("" = none)
};
struct AuctionMsg
{
    std::string sender;
    std::uint32_t round = 0;
    double stamp = 0;              // sender's time at sending
    Body body;                     // the sender's limits (tracks: same-or-stricter rule)
    Stamps stamps;                 // sender's s (its own entry = stamp)
    std::vector<RegionAd> ads;     // the sender's own regions of this round
    std::vector<BidEntry> bids;    // every key the sender knows
    std::vector<std::string> path; // the sender's path (information only)
};

// ---- one robot ----
struct OwnRegions
{
    std::vector<Eigen::Vector2d> centre;  // this robot's frame
    std::vector<double> gain_m3;
    // value of an ordered list of own region indices (BundleValue); -inf: not possible
    std::function<double(const std::vector<int>&)> value;
    // lift the first-region limit when the robot got no region (BundleValue::lift); may be empty
    std::function<bool()> lift;
};

class Agent
{
public:
    using Compute = std::function<OwnRegions()>;  // this robot's regions now (called at every new round)
    Agent(std::string name, const Params& P, const Body& body, Compute compute);

    // The teammates this robot is merged with, and this robot's frame <- each teammate's frame. A new teammate starts
    // a new round (a join).
    // join_round false: a newcomer does not start a "join" round here, because the caller starts the meeting's one
    // round right after (seen in a run: a join round and the fusion round 0.02 s apart).
    void setTeam(double now, const std::map<std::string, Eigen::Matrix4d>& T_own_mate, bool join_round = true);
    // The node reports: region done, no progress, or way closed. New round; this robot is not busy.
    void trigger(double now, const std::string& reason);
    // keep_target: the centre (own frame) of the region this robot is travelling to; nullopt = none (arrived, free)
    void hold(const std::optional<Eigen::Vector2d>& centre) { hold_ = centre; }
    // free_local: where this robot is while it explores freely (nullopt otherwise), set by the node every tick
    void freeAt(const std::optional<Eigen::Vector2d>& pos) { free_at_ = pos; }
    bool localOnly() const { return bool(local_c_); }
    // SKID_AERIAL_ESCAPE_BY_TIME: a robot that is stuck bids on nothing. A bundle it has is dropped only by a new round (call
    // before trigger()); after it is free again it bids from the next round on.
    void sitOut(bool on) { sit_out_ = on; sits_ = sits_ || on; }
    // A natural meeting gives one auction that both robots take part in fully: the robot that hears the round its
    // meeting partner started enters it as a participant (not busy: it bids on everything and travels), in place of
    // starting its own round for that meeting.
    void join(const AuctionMsg& m, double now, const std::string& reason = "fusion_join");
    // this robot's part in the current round: starter | participant | traveller_kept | free_local | adopt
    const std::string& role() const { return role_; }
    const std::string& heardFrom() const { return heard_from_; }  // whose message brought it into the round ("" own)
    void receive(const AuctionMsg& m, double now);
    // unreachable_giveback: until `until`, no own region whose centre lies within radius_m (the given-back region's
    // Params::unreachableRadius) of centre (own frame) is bid on or pinned (call before trigger(), so that the new
    // round already leaves it out)
    void avoid(const Eigen::Vector2d& centre, double radius_m, double until);
    void endAvoids();  // no_route_giveback: the zones without an end (until = infinity) end now
    bool avoided(const Eigen::Vector2d& c) const;  // c (own frame) lies in such a zone now
    // The message to send now, if any (on change, at most every min_gap_s; else every heartbeat_s).
    std::optional<AuctionMsg> poll(double now);

    struct Target
    {
        std::string key;
        int region = -1;              // own region index
        Eigen::Vector2d centre;       // own frame
        bool agreed = false;          // every teammate agreed (else: start_after_s passed; heard_only: every teammate
                                      // heard recently, and at least one)
    };
    std::optional<Target> target(double now);

    // introspection
    const std::string& name() const { return name_; }
    std::uint32_t round() const { return round_; }
    const std::vector<std::string>& path() const { return p_; }
    std::optional<Eigen::Vector2d> centreOf(const std::string& key) const  // centre of a region this robot sees
    {
        auto it = own_of_rep_.find(key);
        return it == own_of_rep_.end() ? std::nullopt : std::optional<Eigen::Vector2d>(own_.centre[it->second]);
    }
    const std::vector<std::string>& bundle() const { return b_; }
    std::string winner(const std::string& key) const;
    double bid(const std::string& key) const;
    std::vector<std::string> keys() const;     // representatives
    std::optional<Eigen::Vector2d> keyCentre(const std::string& key) const;  // own frame
    int ownRegionOf(const std::string& key) const;
    // the key each own region falls under ("" none); only ownRegionOf(key) is bid on
    const std::vector<std::string>& ownKeys() const { return own_key_; }
    std::string lastTrigger() const { return last_reason_; }
    double roundStart() const { return round_start_; }      // when this robot entered its current round
    const std::string& pinned() const { return pinned_; }   // key pinned first this round ("" none)
    int rounds() const { return rounds_; }
    double changedAt() const { return changed_at_; }

    double min_gap_s = 0.2, heartbeat_s = 1.0;
    static constexpr double kPin = 1e9;          // a pinned (busy) robot's bid on its first region

private:
    void enterRound(std::uint32_t r, double now, bool busy, const std::string& reason);
    void recomputeReps();
    void releaseLost();
    // target_spacing: a teammate's region within match_radius_m of own region `centre`, held under another key than
    // `key` with a bid above `y` (ties: the smaller robot name); "" = none
    std::string spacedOut(const std::string& key, const Eigen::Vector2d& centre, double y) const;
    bool waitsFor(const std::string& mate, double now) const;  // heard_only: the agreement needs this teammate
    void buildBundle();
    bool agreesWith(const AuctionMsg& m) const;
    void changed(double now) { dirty_ = true; changed_at_ = now; }

    std::string name_;
    Params P_;
    Body body_;
    Compute compute_;
    std::map<std::string, Eigen::Matrix4d> team_;  // own <- mate
    std::uint32_t round_ = 0;
    double round_start_ = -1e9;
    OwnRegions own_;
    std::map<std::string, std::vector<RegionAd>> ads_;     // per robot (own included), centres in own frame
    std::vector<std::string> reps_;
    std::map<std::string, Eigen::Vector2d> rep_pos_;
    std::map<std::string, int> own_of_rep_;
    std::map<std::string, std::map<std::string, Eigen::Vector2d>> rep_at_;  // key -> robot -> its region (own frame)
    std::map<std::string, double> heard_at_;               // heard_only: own time of the last message per teammate
    std::vector<std::string> own_key_;
    std::map<std::string, double> y_;
    std::map<std::string, std::string> z_;
    Stamps s_;
    std::vector<std::string> b_, p_;
    std::string pinned_;                                   // key pinned first (busy robot), "" none
    std::set<std::string> agree_;
    bool driving_ = false;
    bool lifted_ = false;
    std::optional<Eigen::Vector2d> pin_c_;                 // keep_target: this round's pin, to follow a re-keyed region
    std::optional<Eigen::Vector2d> free_at_;               // free_local: its position while it explores freely
    std::optional<Eigen::Vector2d> local_c_;               // free_local: this round is bid on only around here
    std::optional<Eigen::Vector2d> hold_;                  // keep_target: the region it travels to
    std::optional<Eigen::Vector2d> last_target_;           // own frame, for the pin of the next round
    std::vector<Eigen::Vector2d> exhausted_;               // own frame: targets given back as exhausted
    struct Zone { Eigen::Vector2d centre; double radius_m, until; };
    std::vector<Zone> avoid_;                              // own frame: unreachable_giveback zones
    double now_ = -1e18;                                   // the latest time any call passed in
    bool sit_out_ = false, sits_ = false;                  // sitOut: asked for, and in this round
    bool dirty_ = true;
    double last_sent_ = -1e9, changed_at_ = 0;
    std::string last_reason_;
    std::string role_ = "starter", heard_from_;
    int rounds_ = 0;
};

}  // namespace coop
}  // namespace skid_slam
