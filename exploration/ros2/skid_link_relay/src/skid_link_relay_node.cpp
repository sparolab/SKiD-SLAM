// SKiD-SLAM++ link relay (ROS 2, simulation side): forwards every /<a>/skid/out/<name> to /<b>/skid/link/<a>/<name>
// through SKiD core's LinkModel and writes link_log.csv. ROS 2 twin of the ROS 1 node
// (exploration/ros1/skid_link_relay/src/skid_link_relay_node.cpp): routing, the hold and the log are the
// same ROS-free headers (include/skid_link_relay/{relay,hold,positions}.hpp of the ROS 1 package).
//
// What differs from ROS 1 (see README.md):
//   - payloads are rclcpp::SerializedMessage (generic subscription/publisher) instead of topic_tools::ShapeShifter.
//     A ROS 2 subscription needs the message type, so an outbox topic is subscribed once a publisher of it shows up
//     in the graph (checked every discovery_period_s); the type is the publisher's.
//   - bytes in link_log.csv (and link_drops.csv) are the ROS 2 serialized (CDR) size of the message as received (the
//     serialized buffer, padded to 4 bytes); ROS 1 logs its own wire size. The two are NOT comparable between a ROS 1
//     and a ROS 2 run, so both files start with one comment line that says so (kBytesNote; '#', before the CSV
//     header). Read them with csv.DictReader(l for l in f if not l.startswith('#')) or pandas comment='#'.
//   - latch = transient_local durability with depth queue_size (ROS 1 latching keeps only the last message).
//   - rssi positions: a tf2_msgs/TFMessage of model poses (child_frame_id = model name, transform = pose in world)
//     on model_poses_topic, instead of /gazebo/model_states (Gazebo Classic does not exist on Jazzy). The RF sim
//     node's parameters are read from the node named by rf_config through its parameter service.
//
// Parameters:
//   robots      list of robot namespaces, e.g. [robot1, robot2, robot3]
//   link_log    path of link_log.csv (default link_log.csv)
//   link_mode   ideal (default) | rssi (SKID_RELAY_LINK_MODE)
//   threshold_dbm      rssi: link up at or above this (default -70, SKID_RELAY_THRESHOLD_DBM)
//   max_queue_delay_s  rssi: a message waiting longer on a down link is dropped (default 30, LinkModel's)
//   rf_config   rssi: the RF sim node whose parameters hold the radio settings (default /sionna_observation):
//               frequency_hz, distance_min_m, radios.<robot>.{model_name, base_to_antenna_xyz, tx_power_dbm}
//   rf_config_timeout_s  rssi: how long to wait for that node's parameter service (default 30)
//   link_drops  rssi: path of link_drops.csv (default: beside link_log)
//   link_state  rssi: path of link_state.csv (default: beside link_log)
//   model_poses_topic  rssi: model poses (tf2_msgs/TFMessage; default /skid/model_poses)
//   queue_size  subscriber and publisher depth (default 100)
//   latch       transient_local delivered topics (default true)
//   new_topic_hold_s  wall seconds a just-created delivered topic keeps its messages until it has a subscriber
//               (default 2.0; 0 = publish at once)
//   discovery_period_s  wall seconds between graph checks for new outbox publishers (default 0.2)
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "skid_link_relay/hold.hpp"
#include "skid_link_relay/positions.hpp"
#include "skid_link_relay/relay.hpp"

namespace {

using rclcpp::SerializedMessage;

// The first line of link_log.csv and link_drops.csv (ROS 2 only): what the bytes column measures
constexpr const char* kBytesNote =
    "# skid_link_relay (ROS 2): bytes = ROS 2 serialized (CDR) size of each message as received; "
    "not comparable with the bytes of a ROS 1 run (ROS 1 wire size)\n";

std::string siblingPath(const std::string& path, const std::string& name)
{
    const auto slash = path.rfind('/');
    return slash == std::string::npos ? name : path.substr(0, slash + 1) + name;
}

class LinkRelay : public rclcpp::Node
{
public:
    LinkRelay() : rclcpp::Node("skid_link_relay")
    {
        const auto robots = declare_parameter<std::vector<std::string>>("robots", std::vector<std::string>{});
        if (robots.empty())
            throw std::runtime_error("robots (list of robot namespaces) is required");
        const auto mode = declare_parameter<std::string>("link_mode", "ideal");
        const auto path = declare_parameter<std::string>("link_log", "link_log.csv");
        queue_ = declare_parameter<int>("queue_size", 100);
        latch_ = declare_parameter<bool>("latch", true);
        hold_s_ = declare_parameter<double>("new_topic_hold_s", 2.0);
        const double discovery_s = declare_parameter<double>("discovery_period_s", 0.2);
        if (mode != "ideal" && mode != "rssi")
            throw std::runtime_error("link_mode '" + mode + "': ideal or rssi");
        if (queue_ < 1)
            throw std::runtime_error("queue_size must be >= 1");
        csv_.open(path, std::ios::out | std::ios::trunc);
        if (!csv_)
            throw std::runtime_error("cannot open link_log " + path);
        csv_ << kBytesNote;  // before Relay's CSV header
        skid_slam::link::LinkConfig cfg;
        cfg.mode = mode;
        skid_slam::link::PositionFn position;
        std::string poses_topic;
        if (mode == "rssi") {
            cfg.threshold_dbm = declare_parameter<double>("threshold_dbm", cfg.threshold_dbm);
            cfg.max_queue_delay_s = declare_parameter<double>("max_queue_delay_s", cfg.max_queue_delay_s);
            readRadios(robots, cfg);
            position = [this](const std::string& r, double t, Eigen::Vector3d& p) { return positions_.at(r, t, p); };
            const auto drops_path = declare_parameter<std::string>("link_drops", siblingPath(path, "link_drops.csv"));
            const auto state_path = declare_parameter<std::string>("link_state", siblingPath(path, "link_state.csv"));
            drops_.open(drops_path, std::ios::out | std::ios::trunc);
            state_.open(state_path, std::ios::out | std::ios::trunc);
            if (!drops_ || !state_)
                throw std::runtime_error("cannot open " + drops_path + " or " + state_path);
            drops_ << kBytesNote;  // before Relay's CSV header (setDropLog below)
            poses_topic = declare_parameter<std::string>("model_poses_topic", "/skid/model_poses");
            poses_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
                // best effort, as the RF sim's and the Rerun logger's subscriptions of the same topic: it connects to a
                // reliable or a best-effort pose publisher (a reliable subscription would miss a best-effort one); the
                // latest pose is enough (ROS 1: queue 1)
                poses_topic, rclcpp::QoS(1).best_effort(),
                [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) { onPoses(*m); });
        }
        relay_ = std::make_unique<skid_link_relay::Relay>(cfg, position, &csv_);
        if (mode == "rssi") {
            relay_->setDropLog(&drops_);
            relay_->setStateLog(&state_, robots);
        }
        routes_ = skid_link_relay::routes(robots, declare_parameter<bool>("ask_missing", false));  // SKID_COOP_ASK_MISSING
        for (std::size_t i = 0; i < routes_.size(); ++i)
            route_of_[skid_link_relay::outboxTopic(routes_[i].src, routes_[i].name)] = i;
        subs_.resize(routes_.size());
        discover();
        discovery_timer_ = create_wall_timer(std::chrono::duration<double>(discovery_s), [this] { discover(); });
        // Later deliveries (non-ideal links) and log rows; in ideal mode everything is delivered on send.
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
            const double now = this->now().seconds();
            relay_->advance(now, deliver_);
            if (poses_sub_ && now - last_track_ >= 0.2) {  // the RF sim's 5 Hz
                last_track_ = now;
                relay_->trackLinks(now);
            }
            for (auto& [key, out] : pubs_)
                if (!out.hold.open())
                    publish(out, out.hold.poll(wallNow(), out.pub->get_subscription_count() > 0));
        });
        RCLCPP_INFO_STREAM(get_logger(), "skid_link_relay: " << robots.size() << " robots, " << routes_.size()
                                                             << " outbox topics, link " << mode << ", log " << path);
        if (mode == "rssi")
            RCLCPP_INFO_STREAM(get_logger(),
                               "skid_link_relay: rssi link up at >= "
                                   << cfg.threshold_dbm << " dBm (" << cfg.frequency_hz << " Hz, " << cfg.tx_power_dbm
                                   << " dBm, d_min " << cfg.distance_min_m << " m; free-space range " << rangeAt(cfg)
                                   << " m), dropped after " << cfg.max_queue_delay_s << " s down; positions from "
                                   << poses_topic);
    }

private:
    double wallNow() const { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

    // The RF sim's radio settings (its node parameters), so the relay's RSSI is the RF sim's.
    void readRadios(const std::vector<std::string>& robots, skid_slam::link::LinkConfig& cfg)
    {
        const auto node = declare_parameter<std::string>("rf_config", "/sionna_observation");
        const double timeout = declare_parameter<double>("rf_config_timeout_s", 30.0);
        auto client = std::make_shared<rclcpp::SyncParametersClient>(this, node);
        if (!client->wait_for_service(std::chrono::duration<double>(timeout)))
            throw std::runtime_error("link_mode rssi: no parameter service of " + node + " (is the RF sim running?)");
        std::vector<std::string> names{"frequency_hz", "distance_min_m"};
        for (const auto& r : robots)
            for (const auto* k : {"model_name", "base_to_antenna_xyz", "tx_power_dbm"})
                names.push_back("radios." + r + "." + k);
        std::map<std::string, rclcpp::Parameter> got;
        for (const auto& p : client->get_parameters(names, std::chrono::duration<double>(timeout)))
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET)
                got.emplace(p.get_name(), p);
        auto number = [&](const std::string& n, double& out) {
            const auto it = got.find(n);
            if (it == got.end())
                return false;
            out = it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? double(it->second.as_int())
                                                                                     : it->second.as_double();
            return true;
        };
        if (!number("frequency_hz", cfg.frequency_hz))
            throw std::runtime_error("link_mode rssi: " + node + " frequency_hz not set (is the RF sim configured?)");
        number("distance_min_m", cfg.distance_min_m);
        bool first = true;
        for (const auto& r : robots) {
            const std::string base = "radios." + r + ".";
            double power = 0;
            const auto model = got.find(base + "model_name");
            const auto xyz_it = got.find(base + "base_to_antenna_xyz");
            if (model == got.end() || xyz_it == got.end() || !number(base + "tx_power_dbm", power))
                throw std::runtime_error("link_mode rssi: " + node + " " + base +
                                         " needs model_name, base_to_antenna_xyz, tx_power_dbm");
            const auto xyz = xyz_it->second.as_double_array();
            if (xyz.size() != 3)
                throw std::runtime_error("link_mode rssi: " + base + "base_to_antenna_xyz needs 3 values");
            if (first)
                cfg.tx_power_dbm = power;
            else if (std::abs(power - cfg.tx_power_dbm) > 1e-9)
                throw std::runtime_error("link_mode rssi: robots with different tx_power_dbm (LinkModel has one)");
            first = false;
            model_of_[model->second.as_string()] = r;
            positions_.setAntennaOffset(r, Eigen::Vector3d(xyz[0], xyz[1], xyz[2]));
        }
    }

    static double rangeAt(const skid_slam::link::LinkConfig& c)
    {
        // free space: RSSI = P + 20 log10(c / (4 pi f d))
        return 299792458.0 / (4.0 * M_PI * c.frequency_hz) * std::pow(10.0, (c.tx_power_dbm - c.threshold_dbm) / 20.0);
    }

    void onPoses(const tf2_msgs::msg::TFMessage& m)
    {
        const double t = now().seconds();
        for (const auto& tr : m.transforms) {
            const auto it = model_of_.find(tr.child_frame_id);
            if (it == model_of_.end())
                continue;
            const auto& p = tr.transform.translation;
            const auto& q = tr.transform.rotation;
            positions_.add(it->second, t, Eigen::Vector3d(p.x, p.y, p.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z));
        }
    }

    // Subscribes every outbox topic that has a publisher now (ROS 2 needs the type).
    void discover()
    {
        bool missing = false;
        for (const auto& s : subs_)
            missing = missing || !s;
        if (!missing)
            return;
        for (const auto& [topic, types] : get_topic_names_and_types()) {
            const auto it = route_of_.find(topic);
            if (it == route_of_.end() || subs_[it->second] || types.empty())
                continue;
            if (types.size() > 1)
                RCLCPP_WARN_STREAM(get_logger(), "skid_link_relay: " << topic << " has " << types.size()
                                                                     << " types; using " << types.front());
            const std::size_t i = it->second;
            types_[i] = types.front();
            subs_[i] = create_generic_subscription(
                topic, types.front(), rclcpp::QoS(queue_).reliable(),
                [this, i](std::shared_ptr<const SerializedMessage> m) { onOutbox(i, std::move(m)); });
        }
    }

    void onOutbox(std::size_t route, std::shared_ptr<const SerializedMessage> m)
    {
        const auto& r = routes_[route];
        // The delivered topics take the outbox's type; create them all now so they exist before the first delivery.
        for (const auto& dst : r.dsts) {
            const auto key = std::make_tuple(dst, r.src, r.name);
            if (!pubs_.count(key)) {
                auto qos = rclcpp::QoS(queue_).reliable();
                if (latch_)
                    qos.transient_local();
                pubs_.emplace(key, Out{create_generic_publisher(skid_link_relay::inboxTopic(dst, r.src, r.name),
                                                                types_.at(route), qos),
                                       {wallNow(), hold_s_}});
            }
        }
        const auto bytes = m->size();
        std::shared_ptr<const void> payload = m;
        relay_->send(r, bytes, now().seconds(), std::move(payload), deliver_);
    }

    void deliverMessage(const skid_slam::link::Message& msg)
    {
        auto it = pubs_.find(std::make_tuple(msg.to, msg.from, msg.type));
        if (it == pubs_.end()) {
            RCLCPP_ERROR_STREAM_THROTTLE(get_logger(), *get_clock(), 5000,
                                         "skid_link_relay: no publisher for " << msg.from << " -> " << msg.to << " "
                                                                              << msg.type);
            return;
        }
        auto& out = it->second;
        publish(out, out.hold.push(msg.payload, wallNow(), out.pub->get_subscription_count() > 0));
    }

    struct Out
    {
        rclcpp::GenericPublisher::SharedPtr pub;
        skid_link_relay::NewTopicHold<std::shared_ptr<const void>> hold;
        bool warned = false;
        bool informed = false;
    };

    void publish(Out& out, const std::vector<std::shared_ptr<const void>>& msgs)
    {
        for (const auto& p : msgs)
            out.pub->publish(*std::static_pointer_cast<const SerializedMessage>(p));
        const auto note = skid_link_relay::holdNote(out.hold.releasedUnconnected());
        if (note.level == skid_link_relay::HoldNote::kWarn && !out.warned) {
            out.warned = true;
            RCLCPP_WARN_STREAM(get_logger(), "skid_link_relay: " << out.pub->get_topic_name() << " had no subscriber "
                                                                 << hold_s_ << " s after it was advertised; released "
                                                                 << note.lost + 1 << " held messages (transient_local "
                                                                 << "depth " << queue_ << ")");
        } else if (note.level == skid_link_relay::HoldNote::kInfo && !out.informed) {
            out.informed = true;
            RCLCPP_INFO_STREAM(get_logger(), "skid_link_relay: " << out.pub->get_topic_name() << " had no subscriber "
                                                                 << hold_s_ << " s after it was advertised; its one "
                                                                 << "message is kept (transient_local)");
        }
    }

    int queue_ = 100;
    bool latch_ = true;
    double hold_s_ = 2.0;
    std::ofstream csv_, drops_, state_;
    skid_link_relay::PositionHistory positions_;
    std::map<std::string, std::string> model_of_;  // model name -> robot
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr poses_sub_;
    double last_track_ = -1e9;
    std::unique_ptr<skid_link_relay::Relay> relay_;
    std::vector<skid_link_relay::Route> routes_;
    std::map<std::string, std::size_t> route_of_;
    std::vector<rclcpp::GenericSubscription::SharedPtr> subs_;
    std::map<std::size_t, std::string> types_;
    std::map<std::tuple<std::string, std::string, std::string>, Out> pubs_;
    rclcpp::TimerBase::SharedPtr timer_, discovery_timer_;
    skid_link_relay::Relay::Deliver deliver_ = [this](const skid_slam::link::Message& m, double) { deliverMessage(m); };
};

}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<LinkRelay>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL_STREAM(rclcpp::get_logger("skid_link_relay"), "skid_link_relay: " << e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
