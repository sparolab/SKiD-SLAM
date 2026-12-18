// SKiD-SLAM++ link relay (ROS 1, simulation side): forwards every /<a>/skid/out/<name> to /<b>/skid/link/<a>/<name>
// through SKiD core's LinkModel and writes link_log.csv. It never parses a payload (topic_tools::ShapeShifter) and
// decides nothing itself; routing and the log are in include/skid_link_relay/relay.hpp (no ROS).
//
// Parameters (private):
//   robots      list of robot namespaces, e.g. [robot1, robot2, robot3]
//   link_log    path of link_log.csv (default: link_log.csv in ROS_HOME)
//   link_mode   ideal (only mode for now; rssi needs robot positions, not wired yet)
//   queue_size  subscriber and publisher queue (default 100)
//   latch       latch the delivered topics (default true): a delivered topic is advertised when its first message
//               arrives, and latching hands that first message to subscribers that connect right after.
//   new_topic_hold_s  wall seconds a just-advertised delivered topic keeps its messages until it has a subscriber
//               (default 2.0; 0 = publish at once, the behaviour before, which lost all but the last message of a
//               burst on a new topic: include/skid_link_relay/hold.hpp)
#include <fstream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <ros/ros.h>
#include <topic_tools/shape_shifter.h>

#include "skid_link_relay/hold.hpp"
#include "skid_link_relay/relay.hpp"

namespace {

using topic_tools::ShapeShifter;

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
        if (mode != "ideal")
            throw std::runtime_error("link_mode '" + mode + "': only ideal is wired (rssi needs robot positions)");
        if (queue_ < 1)
            throw std::runtime_error("queue_size must be >= 1");
        csv_.open(path, std::ios::out | std::ios::trunc);
        if (!csv_)
            throw std::runtime_error("cannot open link_log " + path);
        skid_slam::link::LinkConfig cfg;
        cfg.mode = mode;
        relay_ = std::make_unique<skid_link_relay::Relay>(cfg, nullptr, &csv_);
        routes_ = skid_link_relay::routes(robots);
        for (std::size_t i = 0; i < routes_.size(); ++i) {
            const auto topic = skid_link_relay::outboxTopic(routes_[i].src, routes_[i].name);
            subs_.push_back(nh_.subscribe<ShapeShifter>(topic, queue_,
                [this, i](const ShapeShifter::ConstPtr& m) { onOutbox(i, m); }, ros::VoidConstPtr(),
                ros::TransportHints().tcpNoDelay()));
        }
        // Later deliveries (non-ideal links) and log rows; in ideal mode everything is delivered on send.
        timer_ = nh_.createWallTimer(ros::WallDuration(0.02), [this](const ros::WallTimerEvent&) {
            relay_->advance(ros::Time::now().toSec(), deliver_);
            for (auto& [key, out] : pubs_)
                if (!out.hold.open())
                    publish(out, out.hold.poll(ros::WallTime::now().toSec(), out.pub.getNumSubscribers() > 0));
        });
        ROS_INFO_STREAM("skid_link_relay: " << robots.size() << " robots, " << routes_.size() << " outbox topics, link "
                        << mode << ", log " << path);
    }

private:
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
    std::ofstream csv_;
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
