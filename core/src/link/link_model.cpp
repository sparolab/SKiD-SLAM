#include "skid_slam/link/link_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace skid_slam {
namespace link {

double freeSpaceRssiDbm(double distance_m, double frequency_hz, double tx_power_dbm, double distance_min_m)
{
    const double d = std::max(distance_m, distance_min_m);
    const double gain = std::min(1.0, std::pow(299792458.0 / (4.0 * M_PI * frequency_hz * d), 2));
    return tx_power_dbm + 10.0 * std::log10(gain);
}

LinkModel::LinkModel(LinkConfig cfg, PositionFn position) : cfg_(std::move(cfg)), position_(std::move(position))
{
    if (cfg_.mode != "rssi" && cfg_.mode != "ideal")
        throw std::invalid_argument("link mode must be rssi or ideal, not '" + cfg_.mode + "'");
    if (cfg_.mode == "rssi" && !position_)
        throw std::invalid_argument("link mode rssi needs robot positions");
    if (cfg_.bytes_per_second < 0 || cfg_.latency_s < 0 || cfg_.max_queue_delay_s < 0)
        throw std::invalid_argument("link: negative rate, latency or queue delay");
}

double LinkModel::rssiDbm(const std::string& a, const std::string& b, double t) const
{
    Eigen::Vector3d pa, pb;
    if (!position_ || !position_(a, t, pa) || !position_(b, t, pb))
        return -std::numeric_limits<double>::infinity();
    return freeSpaceRssiDbm((pa - pb).norm(), cfg_.frequency_hz, cfg_.tx_power_dbm, cfg_.distance_min_m);
}

bool LinkModel::up(const std::string& a, const std::string& b, double t) const
{
    if (a == b)
        return false;
    return ideal() || rssiDbm(a, b, t) >= cfg_.threshold_dbm;
}

std::uint64_t LinkModel::send(Message msg)
{
    if (msg.from == msg.to)
        throw std::invalid_argument("link: a robot does not send to itself");
    LogEntry e;
    e.seq = log_.size();
    e.from = msg.from;
    e.to = msg.to;
    e.type = msg.type;
    e.bytes = msg.bytes;
    e.sent = msg.sent;
    e.rssi_dbm_at_send = ideal() ? 0.0 : rssiDbm(msg.from, msg.to, msg.sent);
    log_.push_back(e);

    Link& l = links_[{msg.from, msg.to}];
    if (!ideal() && l.queued_bytes + msg.bytes > cfg_.max_queue_bytes) {
        log_[e.seq].dropped = true;
        log_[e.seq].reason = "queue_full";
        log_[e.seq].dropped_at = msg.sent;
        return e.seq;
    }
    l.queued_bytes += msg.bytes;
    l.queue.push_back({std::move(msg), e.seq});
    return e.seq;
}

void LinkModel::advance(double t, const std::function<void(const Message&, double)>& deliver)
{
    std::vector<std::tuple<double, std::uint64_t, Message>> done;
    for (auto& kv : links_) {
        Link& l = kv.second;
        while (!l.queue.empty()) {
            Pending& head = l.queue.front();
            double start = std::max(l.busy_until, head.msg.sent);
            if (start > t)
                break;
            bool sent = false, expired = false;
            while (start <= t) {
                if (!ideal() && start - head.msg.sent > cfg_.max_queue_delay_s) {
                    expired = true;
                    break;
                }
                if (up(head.msg.from, head.msg.to, start)) {
                    sent = true;
                    break;
                }
                start += retry_step_s_;
            }
            if (expired) {
                log_[head.seq].dropped = true;
                log_[head.seq].reason = "link_down_timeout";
                log_[head.seq].dropped_at = head.msg.sent + cfg_.max_queue_delay_s;
                l.busy_until = std::max(l.busy_until, head.msg.sent);
                l.queued_bytes -= head.msg.bytes;
                l.queue.pop_front();
                continue;
            }
            if (!sent) {
                l.busy_until = start;  // try again from here
                break;
            }
            const double duration = cfg_.bytes_per_second > 0 ? double(head.msg.bytes) / cfg_.bytes_per_second : 0.0;
            const double finish = start + duration;
            l.busy_until = finish;
            const double at = finish + cfg_.latency_s;
            LogEntry& e = log_[head.seq];
            e.delivered = at;
            e.delay = at - head.msg.sent;
            l.queued_bytes -= head.msg.bytes;
            done.emplace_back(at, head.seq, std::move(head.msg));
            l.queue.pop_front();
        }
    }
    // Transmissions that end after t were committed above; they are delivered at their time by a later call.
    std::sort(done.begin(), done.end(),
              [](const auto& a, const auto& b) { return std::tie(std::get<0>(a), std::get<1>(a)) < std::tie(std::get<0>(b), std::get<1>(b)); });
    for (auto& d : done) {
        const double at = std::get<0>(d);
        if (at <= t)
            deliver(std::get<2>(d), at);
        else
            in_flight_.push_back(std::move(d));
    }
    // earlier committed transmissions now due
    std::sort(in_flight_.begin(), in_flight_.end(),
              [](const auto& a, const auto& b) { return std::tie(std::get<0>(a), std::get<1>(a)) < std::tie(std::get<0>(b), std::get<1>(b)); });
    size_t n = 0;
    while (n < in_flight_.size() && std::get<0>(in_flight_[n]) <= t) {
        deliver(std::get<2>(in_flight_[n]), std::get<0>(in_flight_[n]));
        ++n;
    }
    in_flight_.erase(in_flight_.begin(), in_flight_.begin() + n);
    now_ = std::max(now_, t);
}

double LinkModel::nextEventTime() const
{
    double next = std::numeric_limits<double>::infinity();
    for (const auto& d : in_flight_)
        next = std::min(next, std::get<0>(d));
    for (const auto& kv : links_)
        if (!kv.second.queue.empty()) {
            const double start = std::max(kv.second.busy_until, kv.second.queue.front().msg.sent);
            next = std::min(next, start > now_ ? start : now_ + retry_step_s_);
        }
    return next;
}

std::string LinkModel::logCsv() const
{
    std::ostringstream out;
    out.precision(9);
    out << "seq,from,to,type,bytes,sent,delivered,delay,dropped,reason,rssi_dbm_at_send\n";
    for (const auto& e : log_)
        out << e.seq << ',' << e.from << ',' << e.to << ',' << e.type << ',' << e.bytes << ',' << e.sent << ','
            << e.delivered << ',' << e.delay << ',' << (e.dropped ? 1 : 0) << ',' << e.reason << ','
            << e.rssi_dbm_at_send << '\n';
    return out.str();
}

}  // namespace link
}  // namespace skid_slam
