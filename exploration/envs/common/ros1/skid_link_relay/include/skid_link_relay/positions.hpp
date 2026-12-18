// Antenna positions of the robots over time, for the relay's rssi link mode (ROS-free; the node feeds it from
// /gazebo/model_states). The antenna is the rf_sim's: base position + base orientation x base_to_antenna_xyz
// (skid_rf_sim ipc_contract.antenna_pose; the antenna's own rotation does not move it), so the relay's RSSI is the RF
// sim's distance_only RSSI.
//
// LinkModel asks for positions at past times (a message waiting on a down link is tried again every 0.2 s from its
// send time, up to max_queue_delay_s), so every robot keeps a history of keep_s seconds, sampled at most every
// min_step_s, linearly interpolated. A time after the newest sample is answered with the newest sample while it is at
// most stale_s old; before the oldest kept sample, or with no sample: unknown (LinkModel: the link is down).
#pragma once

#include <deque>
#include <map>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace skid_link_relay {

class PositionHistory
{
public:
    PositionHistory(double keep_s = 120.0, double min_step_s = 0.05, double stale_s = 1.0)
        : keep_s_(keep_s), min_step_s_(min_step_s), stale_s_(stale_s)
    {
        if (keep_s <= 0 || min_step_s < 0 || stale_s < 0)
            throw std::invalid_argument("position history: keep_s > 0, min_step_s >= 0, stale_s >= 0");
    }

    void setAntennaOffset(const std::string& robot, const Eigen::Vector3d& base_to_antenna) { offset_[robot] = base_to_antenna; }

    // One pose of a robot's base (world frame) at time t. Samples closer than min_step_s to the last one are skipped;
    // a time going back (e.g. a simulation reset) clears that robot's history.
    void add(const std::string& robot, double t, const Eigen::Vector3d& base, const Eigen::Quaterniond& q)
    {
        auto& h = hist_[robot];
        if (!h.empty() && t < h.back().t)
            h.clear();
        if (!h.empty() && t - h.back().t < min_step_s_)
            return;
        const auto off = offset_.find(robot);
        const Eigen::Vector3d a = base + (off == offset_.end() ? Eigen::Vector3d::Zero() : Eigen::Vector3d(q.normalized() * off->second));
        h.push_back({t, a});
        while (h.size() > 1 && h.front().t < t - keep_s_)
            h.pop_front();
    }

    // Antenna position of a robot at time t; false when unknown.
    bool at(const std::string& robot, double t, Eigen::Vector3d& p) const
    {
        const auto it = hist_.find(robot);
        if (it == hist_.end() || it->second.empty())
            return false;
        const auto& h = it->second;
        if (t >= h.back().t) {
            if (t - h.back().t > stale_s_)
                return false;
            p = h.back().p;
            return true;
        }
        if (t < h.front().t)
            return false;
        // newest first: LinkModel mostly asks for recent times
        for (std::size_t i = h.size() - 1; i > 0; --i) {
            const auto& a = h[i - 1];
            const auto& b = h[i];
            if (t >= a.t) {
                const double w = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
                p = a.p + w * (b.p - a.p);
                return true;
            }
        }
        p = h.front().p;
        return true;
    }

    std::size_t samples(const std::string& robot) const
    {
        const auto it = hist_.find(robot);
        return it == hist_.end() ? 0 : it->second.size();
    }

private:
    struct Sample
    {
        double t;
        Eigen::Vector3d p;
    };
    double keep_s_, min_step_s_, stale_s_;
    std::map<std::string, Eigen::Vector3d> offset_;
    std::map<std::string, std::deque<Sample>> hist_;
};

}  // namespace skid_link_relay
