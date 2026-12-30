// SKiD-SLAM++ link relay (ROS 1, simulation side): forwards every /<a>/skid/out/<name> to /<b>/skid/link/<a>/<name>
// through SKiD core's LinkModel and writes link_log.csv. It never parses a payload (topic_tools::ShapeShifter) and
// decides nothing itself; routing and the log are in include/skid_link_relay/relay.hpp (no ROS).
//
// Parameters (private):
//   robots      list of robot namespaces, e.g. [robot1, robot2, robot3]
//   link_log    path of link_log.csv (default: link_log.csv in ROS_HOME)
//   link_mode   ideal (default: every message delivered at once) | rssi (SKID_RELAY_LINK_MODE): a directed link is up
//               while the RF sim's distance_only RSSI is >= threshold_dbm; held while down, dropped after
//               max_queue_delay_s (LinkModel). Positions: /gazebo/model_states (simulation side, as the RF sim), the
//               antenna and radio settings from the RF sim's own parameters under rf_config (model_name,
//               base_to_antenna_xyz, tx_power_dbm per robot; frequency_hz, distance_min_m), so both compute one RSSI.
//   threshold_dbm      rssi: link up at or above this (default -70, SKID_RELAY_THRESHOLD_DBM)
//   max_queue_delay_s  rssi: a message waiting longer on a down link is dropped (default 30, LinkModel's)
//   rf_config   rssi: the RF sim's parameter namespace (default /sionna_observation)
//   link_drops  rssi: path of link_drops.csv (default: link_drops.csv beside link_log)
//   link_state  rssi: path of link_state.csv (default: link_state.csv beside link_log)
//   queue_size  subscriber and publisher queue (default 100)
//   latch       latch the delivered topics (default true): a delivered topic is advertised when its first message
//               arrives, and latching hands that first message to subscribers that connect right after.
//   new_topic_hold_s  wall seconds a just-advertised delivered topic keeps its messages until it has a subscriber
//               (default 2.0; 0 = publish at once, which loses all but the last message of a
//               burst on a new topic: include/skid_link_relay/hold.hpp)
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <ros/ros.h>
#include <gazebo_msgs/ModelStates.h>
#include <topic_tools/shape_shifter.h>

#include "skid_link_relay/hold.hpp"
#include "skid_link_relay/positions.hpp"
#include "skid_link_relay/relay.hpp"

namespace {

using topic_tools::ShapeShifter;

std::string siblingPath(const std::string& path, const std::string& name)
{
    const auto slash = path.rfind('/');
    return slash == std::string::npos ? name : path.substr(0, slash + 1) + name;
}

class Node
{
public:
    Node()
    {
        std::vector<std::string> robots;
        if (!pnh_.getParam("robots", robots))
            throw std::runtime_error("~robots (list of robot namespaces) is required");
        std::string mode, path;
        pnh_.param<std::string>("link_mode", mode, "ideal");
        pnh_.param<std::string>("link_log", path, "link_log.csv");
        pnh_.param("queue_size", queue_, 100);
        pnh_.param("latch", latch_, true);
        pnh_.param("new_topic_hold_s", hold_s_, 2.0);
        if (mode != "ideal" && mode != "rssi")
            throw std::runtime_error("link_mode '" + mode + "': ideal or rssi");
        if (queue_ < 1)
            throw std::runtime_error("queue_size must be >= 1");
        csv_.open(path, std::ios::out | std::ios::trunc);
        if (!csv_)
            throw std::runtime_error("cannot open link_log " + path);
        skid_slam::link::LinkConfig cfg;
        cfg.mode = mode;
        skid_slam::link::PositionFn position;
        if (mode == "rssi") {
            pnh_.param("threshold_dbm", cfg.threshold_dbm, cfg.threshold_dbm);
            pnh_.param("max_queue_delay_s", cfg.max_queue_delay_s, cfg.max_queue_delay_s);
            readRadios(robots, cfg);
            position = [this](const std::string& r, double t, Eigen::Vector3d& p) { return positions_.at(r, t, p); };
            std::string drops_path, state_path;
            pnh_.param<std::string>("link_drops", drops_path, siblingPath(path, "link_drops.csv"));
            pnh_.param<std::string>("link_state", state_path, siblingPath(path, "link_state.csv"));
            drops_.open(drops_path, std::ios::out | std::ios::trunc);
            state_.open(state_path, std::ios::out | std::ios::trunc);
            if (!drops_ || !state_)
                throw std::runtime_error("cannot open " + drops_path + " or " + state_path);
            models_sub_ = nh_.subscribe("/gazebo/model_states", 1, &Node::onModels, this);
        }
        relay_ = std::make_unique<skid_link_relay::Relay>(cfg, position, &csv_);
        if (mode == "rssi") {
            relay_->setDropLog(&drops_);
            relay_->setStateLog(&state_, robots);
        }
        std::vector<std::string> extra;  // SKID_RELAY_EXTRA_BROADCAST (default none: the fixed names only)
        pnh_.getParam("extra_broadcast", extra);
        std::vector<std::string> extra_directed;  // SKID_RELAY_EXTRA_DIRECTED (default none)
        pnh_.getParam("extra_directed", extra_directed);
        routes_ = skid_link_relay::routes(robots, pnh_.param("ask_missing", false), extra,  // SKID_COOP_ASK_MISSING
                                          extra_directed);
        for (const auto& name : extra)
            ROS_INFO_STREAM("skid_link_relay: extra broadcast name " << name);
        for (const auto& prefix : extra_directed)
            ROS_INFO_STREAM("skid_link_relay: extra directed prefix " << prefix);
        for (std::size_t i = 0; i < routes_.size(); ++i) {
            const auto topic = skid_link_relay::outboxTopic(routes_[i].src, routes_[i].name);
            subs_.push_back(nh_.subscribe<ShapeShifter>(topic, queue_,
                [this, i](const ShapeShifter::ConstPtr& m) { onOutbox(i, m); }, ros::VoidConstPtr(),
                ros::TransportHints().tcpNoDelay()));
        }
        // Later deliveries (non-ideal links) and log rows; in ideal mode everything is delivered on send.
        timer_ = nh_.createWallTimer(ros::WallDuration(0.02), [this](const ros::WallTimerEvent&) {
            const double now = ros::Time::now().toSec();
            relay_->advance(now, deliver_);
            if (models_sub_ && now - last_track_ >= 0.2) {  // the RF sim's 5 Hz
                last_track_ = now;
                relay_->trackLinks(now);
            }
            for (auto& [key, out] : pubs_)
                if (!out.hold.open())
                    publish(out, out.hold.poll(ros::WallTime::now().toSec(), out.pub.getNumSubscribers() > 0));
        });
        ROS_INFO_STREAM("skid_link_relay: " << robots.size() << " robots, " << routes_.size() << " outbox topics, link "
                        << mode << ", log " << path);
        if (mode == "rssi")
            ROS_INFO_STREAM("skid_link_relay: rssi link up at >= " << cfg.threshold_dbm << " dBm (" << cfg.frequency_hz
                            << " Hz, " << cfg.tx_power_dbm << " dBm, d_min " << cfg.distance_min_m << " m; free-space range "
                            << rangeAt(cfg) << " m), dropped after " << cfg.max_queue_delay_s << " s down; positions from "
                            << "/gazebo/model_states");
    }

private:
    // The RF sim's radio settings (its parameter server entries), so the relay's RSSI is the RF sim's.
    void readRadios(const std::vector<std::string>& robots, skid_slam::link::LinkConfig& cfg)
    {
        std::string ns;
        pnh_.param<std::string>("rf_config", ns, "/sionna_observation");
        if (!nh_.getParam(ns + "/frequency_hz", cfg.frequency_hz))
            throw std::runtime_error("link_mode rssi: " + ns + "/frequency_hz not set (is the RF sim configured?)");
        nh_.getParam(ns + "/distance_min_m", cfg.distance_min_m);
        bool first = true;
        for (const auto& r : robots) {
            const std::string base = ns + "/radios/" + r;
            std::string model;
            std::vector<double> xyz;
            double power = 0;
            if (!nh_.getParam(base + "/model_name", model) || !nh_.getParam(base + "/base_to_antenna_xyz", xyz) ||
                xyz.size() != 3 || !nh_.getParam(base + "/tx_power_dbm", power))
                throw std::runtime_error("link_mode rssi: " + base + " needs model_name, base_to_antenna_xyz, tx_power_dbm");
            if (first)
                cfg.tx_power_dbm = power;
            else if (std::abs(power - cfg.tx_power_dbm) > 1e-9)
                throw std::runtime_error("link_mode rssi: robots with different tx_power_dbm (LinkModel has one)");
            first = false;
            model_of_[model] = r;
            positions_.setAntennaOffset(r, Eigen::Vector3d(xyz[0], xyz[1], xyz[2]));
        }
    }

    static double rangeAt(const skid_slam::link::LinkConfig& c)
    {
        // free space: RSSI = P + 20 log10(c / (4 pi f d))
        return 299792458.0 / (4.0 * M_PI * c.frequency_hz) * std::pow(10.0, (c.tx_power_dbm - c.threshold_dbm) / 20.0);
    }

    void onModels(const gazebo_msgs::ModelStates::ConstPtr& m)
    {
        const double t = ros::Time::now().toSec();
        for (std::size_t i = 0; i < m->name.size() && i < m->pose.size(); ++i) {
            const auto it = model_of_.find(m->name[i]);
            if (it == model_of_.end())
                continue;
            const auto& p = m->pose[i];
            positions_.add(it->second, t, Eigen::Vector3d(p.position.x, p.position.y, p.position.z),
                           Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z));
        }
    }

    void onOutbox(std::size_t route, const ShapeShifter::ConstPtr& m)
    {
        const auto& r = routes_[route];
        // The delivered topics take the outbox's type; advertise them all now so they exist before the first
        // delivery (a new publisher has no connected subscriber yet, hence latch).
        for (const auto& dst : r.dsts) {
            const auto key = std::make_tuple(dst, r.src, r.name);
            if (!pubs_.count(key))
                pubs_.emplace(key, Out{m->advertise(nh_, skid_link_relay::inboxTopic(dst, r.src, r.name), queue_, latch_),
                                       {ros::WallTime::now().toSec(), hold_s_}});
        }
        // The link holds the message as an opaque std::shared_ptr that keeps ROS's boost pointer alive.
        std::shared_ptr<const void> payload(m.get(), [m](const void*) {});
        relay_->send(r, m->size(), ros::Time::now().toSec(), std::move(payload), deliver_);
    }

    void deliverMessage(const skid_slam::link::Message& msg)
    {
        auto it = pubs_.find(std::make_tuple(msg.to, msg.from, msg.type));
        if (it == pubs_.end()) {
            ROS_ERROR_STREAM_THROTTLE(5, "skid_link_relay: no publisher for " << msg.from << " -> " << msg.to << " "
                                                                            << msg.type);
            return;
        }
        // The payload keeps ROS's boost pointer alive (onOutbox), also while the topic waits for its subscriber.
        // Fed from the link model's deliver callback: only messages the model delivered reach the hold.
        auto& out = it->second;
        publish(out, out.hold.push(msg.payload, ros::WallTime::now().toSec(), out.pub.getNumSubscribers() > 0));
    }

    template <class Out>
    void publish(Out& out, const std::vector<std::shared_ptr<const void>>& msgs)
    {
        for (const auto& p : msgs)
            out.pub.publish(*std::static_pointer_cast<const ShapeShifter>(p));
        const auto note = skid_link_relay::holdNote(out.hold.releasedUnconnected());
        if (note.level == skid_link_relay::HoldNote::kWarn && !out.warned) {
            out.warned = true;
            ROS_WARN_STREAM("skid_link_relay: " << out.pub.getTopic() << " had no subscriber " << hold_s_
                            << " s after it was advertised; released " << note.lost + 1 << " held messages latched, so a"
                            << " later subscriber gets only the last (" << note.lost << " lost)");
        } else if (note.level == skid_link_relay::HoldNote::kInfo && !out.informed) {
            out.informed = true;
            ROS_INFO_STREAM("skid_link_relay: " << out.pub.getTopic() << " had no subscriber " << hold_s_
                            << " s after it was advertised; its one message is latched (0 lost)");
        }
    }

    ros::NodeHandle nh_, pnh_{"~"};
    int queue_ = 100;
    bool latch_ = true;
    double hold_s_ = 2.0;
    struct Out
    {
        ros::Publisher pub;
        skid_link_relay::NewTopicHold<std::shared_ptr<const void>> hold;
        bool warned = false;
        bool informed = false;
    };
    std::ofstream csv_, drops_, state_;
    skid_link_relay::PositionHistory positions_;
    std::map<std::string, std::string> model_of_;  // Gazebo model name -> robot
    ros::Subscriber models_sub_;
    double last_track_ = -1e9;
    std::unique_ptr<skid_link_relay::Relay> relay_;
    std::vector<skid_link_relay::Route> routes_;
    std::vector<ros::Subscriber> subs_;
    std::map<std::tuple<std::string, std::string, std::string>, Out> pubs_;
    ros::WallTimer timer_;
    skid_link_relay::Relay::Deliver deliver_ = [this](const skid_slam::link::Message& m, double) { deliverMessage(m); };
};

}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "skid_link_relay");
    try {
        Node node;
        ros::spin();
    } catch (const std::exception& e) {
        ROS_FATAL_STREAM("skid_link_relay: " << e.what());
        return 1;
    }
    return 0;
}
