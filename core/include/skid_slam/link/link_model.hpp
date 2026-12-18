// Inter-robot link model (ROS-free): which directed links are up, how many bytes they carry, and a log of every
// message.
//
//   mode "rssi" (default): a directed link a -> b is up while the free-space RSSI at b of a's transmitter is at
//        least threshold_dbm. Formula and radio settings of Hexplore's hexplore_rf_sim (distance_only model,
//        README): d = max(3D antenna distance, distance_min_m), gain = min(1, (c / (4 pi f d))^2),
//        RSSI = tx_power_dbm + 10 log10(gain); 2.412 GHz, 12 dBm, antenna 0.8 m above the base.
//   mode "ideal": every link is always up, no byte limit, no delay (the central merge's assumption).
//
// Per directed link: messages are sent one after another (FIFO) at bytes_per_second (0 = no limit), plus a fixed
// latency. A message waits in the link's queue while the link is down or busy; it is dropped when its wait would
// exceed max_queue_delay_s or the queue would hold more than max_queue_bytes. Single hop: no relaying.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/Core>

namespace skid_slam {
namespace link {

struct LinkConfig
{
    std::string mode = "rssi";          // "rssi" | "ideal"
    double threshold_dbm = -70.0;       // link up at or above this RSSI
    double frequency_hz = 2.412e9;      // hexplore_rf_sim
    double tx_power_dbm = 12.0;         // hexplore_rf_sim
    double distance_min_m = 1.0;        // hexplore_rf_sim
    double bytes_per_second = 0.0;      // per directed link; 0 = no limit
    double latency_s = 0.0;             // added to every delivered message
    double max_queue_delay_s = 30.0;    // a message waiting longer is dropped
    std::uint64_t max_queue_bytes = 64ull << 20;  // per directed link
};

// Free-space RSSI (dBm) at distance d (m), as hexplore_rf_sim's distance_only model.
double freeSpaceRssiDbm(double distance_m, double frequency_hz, double tx_power_dbm, double distance_min_m = 1.0);

struct Message
{
    std::string from, to;
    std::string type;          // e.g. "keyframe", "scan_request", "scan_response", "transform", "hint"
    std::uint64_t bytes = 0;   // size on the wire
    double sent = 0;           // time the sender handed it to the link (s)
    std::shared_ptr<const void> payload;  // opaque to the link
};

struct LogEntry
{
    std::uint64_t seq = 0;
    std::string from, to, type;
    std::uint64_t bytes = 0;
    double sent = 0;
    double delivered = -1;     // -1 while not delivered (dropped or still queued)
    double delay = -1;         // delivered - sent
    bool dropped = false;
    std::string reason;        // why dropped: "link_down_timeout", "queue_full"
    double dropped_at = -1;    // when dropped (s): sent + max_queue_delay_s for link_down_timeout, sent for queue_full
    double rssi_dbm_at_send = 0;
};

// Antenna position of a robot at a time (world frame); false when unknown (the link is then down, unless ideal).
using PositionFn = std::function<bool(const std::string& robot, double t, Eigen::Vector3d& position)>;

class LinkModel
{
public:
    LinkModel(LinkConfig cfg, PositionFn position);

    const LinkConfig& config() const { return cfg_; }
    bool ideal() const { return cfg_.mode == "ideal"; }

    // RSSI of a's transmitter at b (dBm); -inf when a position is unknown.
    double rssiDbm(const std::string& a, const std::string& b, double t) const;
    bool up(const std::string& a, const std::string& b, double t) const;

    // Hands a message to link msg.from -> msg.to at msg.sent. Returns its log sequence number.
    std::uint64_t send(Message msg);

    // Moves time to t: delivers every message whose transmission ends by t (in delivery order) and drops expired
    // ones. Calls deliver(message, delivery time) for each delivered message.
    void advance(double t, const std::function<void(const Message&, double)>& deliver);

    // Time of the next possible event after `t` on any link (a delivery or a retry), or +inf when idle.
    double nextEventTime() const;

    const std::vector<LogEntry>& log() const { return log_; }
    // log as CSV: seq,from,to,type,bytes,sent,delivered,delay,dropped,reason,rssi_dbm_at_send
    std::string logCsv() const;

private:
    struct Pending
    {
        Message msg;
        std::uint64_t seq;
    };
    struct Link
    {
        std::deque<Pending> queue;
        std::uint64_t queued_bytes = 0;
        double busy_until = 0;  // end of the current transmission
    };

    LinkConfig cfg_;
    PositionFn position_;
    std::map<std::pair<std::string, std::string>, Link> links_;
    std::vector<LogEntry> log_;
    std::vector<std::tuple<double, std::uint64_t, Message>> in_flight_;  // committed, delivered later
    double now_ = 0;
    double retry_step_s_ = 0.2;  // how often a down link is checked again (rf_sim updates at 5 Hz)
};

}  // namespace link
}  // namespace skid_slam
