// The subset of rclcpp that HEHA's planner nodes use, on top of roscpp. It lets the ROS 1 build
// compile thirdparty/heha/src/planner/src/*_node.cpp and waypoint_converter.cpp unchanged.
//   parameters: "a.b" is read from the ROS 2 parameter file given as ~params_file (sections "/**"
//     and the node name, "ros__parameters"), then from the private parameter "~a/b" if set
//   callback groups: one ros::CallbackQueue each, served by its own single-thread spinner
//   QoS: depth, transient_local() = latched publisher
#pragma once

#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include "skid_heha_shim/messages.hpp"

namespace rclcpp
{

enum class ClockType {ROS_TIME};
enum class CallbackGroupType {MutuallyExclusive, Reentrant};

class Duration
{
public:
  explicit Duration(int64_t ns = 0) : ns_(ns) {}
  double seconds() const {return 1e-9 * static_cast<double>(ns_);}
  int64_t nanoseconds() const {return ns_;}

private:
  int64_t ns_;
};

class Time
{
public:
  Time() = default;
  Time(int32_t sec, uint32_t nsec, ClockType = ClockType::ROS_TIME)
  : ns_(static_cast<int64_t>(sec) * 1000000000LL + nsec) {}
  Time(const ros::Time & t) : ns_(static_cast<int64_t>(t.toNSec())) {}  // NOLINT: implicit as in rclcpp
  operator ros::Time() const {ros::Time t; t.fromNSec(static_cast<uint64_t>(std::max<int64_t>(ns_, 0))); return t;}
  int64_t nanoseconds() const {return ns_;}
  double seconds() const {return 1e-9 * static_cast<double>(ns_);}
  Duration operator-(const Time & other) const {return Duration(ns_ - other.ns_);}

private:
  int64_t ns_ = 0;
};

class Clock
{
public:
  ClockType get_clock_type() const {return ClockType::ROS_TIME;}
};

struct Logger {};

class QoS
{
public:
  QoS(size_t depth) : depth(static_cast<uint32_t>(std::max<size_t>(depth, 1))) {}  // NOLINT
  QoS & transient_local() {latched = true; return *this;}
  uint32_t depth;
  bool latched = false;
};

class CallbackGroup
{
public:
  ros::CallbackQueue queue;
  using SharedPtr = std::shared_ptr<CallbackGroup>;
};

struct SubscriptionOptions
{
  CallbackGroup::SharedPtr callback_group;
};

template<typename T>
class Subscription
{
public:
  using SharedPtr = std::shared_ptr<Subscription<T>>;
  ros::Subscriber subscriber;
};

template<typename T>
class Publisher
{
public:
  using SharedPtr = std::shared_ptr<Publisher<T>>;
  void publish(const T & msg) const {publisher.publish(msg);}
  size_t get_subscription_count() const {return publisher.getNumSubscribers();}
  ros::Publisher publisher;
};

class TimerBase
{
public:
  using SharedPtr = std::shared_ptr<TimerBase>;
  ros::WallTimer wall;
  ros::Timer timer;
};

namespace detail
{
inline int & argc() {static int value = 0; return value;}
inline char ** & argv() {static char ** value = nullptr; return value;}
}

inline void init(int argc, char ** argv) {detail::argc() = argc; detail::argv() = argv;}
inline void shutdown() {ros::shutdown();}

class Node
{
public:
  explicit Node(const std::string & name)
  {
    ros::init(detail::argc(), detail::argv(), name);
    nh_ = std::make_unique<ros::NodeHandle>();
    private_ = std::make_unique<ros::NodeHandle>("~");
    // ~topic_prefix: put this instance's absolute topics under a prefix (several HEHA instances).
    private_->param<std::string>("topic_prefix", prefix_, "");
    std::string file;
    if (private_->getParam("params_file", file) && !file.empty()) {
      const YAML::Node root = YAML::LoadFile(file);
      // Config section = the node name without namespace (instances run in their own namespaces).
      const std::string full = ros::this_node::getName();
      for (const std::string & section : {full.substr(full.rfind('/') + 1), std::string("/**")}) {
        if (root[section] && root[section]["ros__parameters"]) {
          sections_.push_back(root[section]["ros__parameters"]);
        }
      }
    }
  }
  virtual ~Node() = default;

  template<typename T>
  T declare_parameter(const std::string & name, const T & fallback)
  {
    std::string key = name;
    std::replace(key.begin(), key.end(), '.', '/');
    using Stored = std::conditional_t<
      std::is_same_v<T, bool> || std::is_same_v<T, std::string> ||
      std::is_same_v<T, std::vector<double>> || std::is_same_v<T, std::vector<std::string>>, T,
      std::conditional_t<std::is_integral_v<T>, int, double>>;
    Stored value = static_cast<Stored>(fallback);
    if (const YAML::Node node = from_file(name)) {
      value = node.as<Stored>();
    }
    private_->param(key, value, value);
    return static_cast<T>(value);
  }
  std::vector<std::string> declare_parameter(const std::string & name, const std::vector<std::string> & fallback)
  {
    return declare_parameter<std::vector<std::string>>(name, fallback);
  }

  CallbackGroup::SharedPtr create_callback_group(CallbackGroupType)
  {
    groups_.push_back(std::make_shared<CallbackGroup>());
    return groups_.back();
  }

  template<typename T, typename Callback>
  typename Subscription<T>::SharedPtr create_subscription(
    const std::string & topic, const QoS & qos, Callback && callback,
    const SubscriptionOptions & options = SubscriptionOptions())
  {
    auto sub = std::make_shared<Subscription<T>>();
    ros::SubscribeOptions so;
    const boost::function<void(const boost::shared_ptr<const T> &)> f =
      [callback](const boost::shared_ptr<const T> & msg) {callback(msg);};
    so.template init<T>(resolve(topic), qos.depth, f);
    so.callback_queue = options.callback_group ? &options.callback_group->queue : nullptr;
    so.transport_hints = ros::TransportHints().tcpNoDelay();
    sub->subscriber = nh_->subscribe(so);
    return sub;
  }

  template<typename T>
  typename Publisher<T>::SharedPtr create_publisher(const std::string & topic, const QoS & qos)
  {
    auto pub = std::make_shared<Publisher<T>>();
    pub->publisher = nh_->advertise<T>(resolve(topic), qos.depth, qos.latched);
    return pub;
  }

  template<typename Rep, typename Period, typename Callback>
  TimerBase::SharedPtr create_wall_timer(
    std::chrono::duration<Rep, Period> period, Callback && callback,
    CallbackGroup::SharedPtr group = nullptr)
  {
    auto timer = std::make_shared<TimerBase>();
    ros::NodeHandle nh;
    if (group) {
      nh.setCallbackQueue(&group->queue);
    }
    const double seconds = std::chrono::duration<double>(period).count();
    // ~timers = sim (default): the period counts in ROS time, i.e. simulated time with use_sim_time. A wall
    // timer fires 1 / (real-time factor) times per simulated second, so in a simulation slower than real
    // time HEHA would map, plan and send waypoints more often per simulated second than on a real-time
    // system, and how often would change with the load of the machine. ~timers = wall keeps wall timers.
    std::string clock;
    private_->param<std::string>("timers", clock, "sim");
    if (clock == "wall") {
      timer->wall = nh.createWallTimer(
        ros::WallDuration(seconds), [callback](const ros::WallTimerEvent &) {callback();});
    } else {
      timer->timer = nh.createTimer(
        ros::Duration(seconds), [callback](const ros::TimerEvent &) {callback();});
    }
    return timer;
  }

  Time now() const {return Time(ros::Time::now());}
  std::shared_ptr<Clock> get_clock() const {return std::make_shared<Clock>();}
  Logger get_logger() const {return {};}

  // Serve every callback group with its own thread, and the global queue with this one.
  void spin_all()
  {
    std::vector<std::unique_ptr<ros::AsyncSpinner>> spinners;
    for (const auto & group : groups_) {
      spinners.push_back(std::make_unique<ros::AsyncSpinner>(1, &group->queue));
      spinners.back()->start();
    }
    ros::spin();
  }

private:
  // Const lookups only: a non-const YAML::Node would create keys, and its operator= writes through.
  static YAML::Node lookup(const YAML::Node & node, const std::string & name, size_t begin)
  {
    if (!node || begin > name.size()) {
      return node;
    }
    const size_t end = std::min(name.find('.', begin), name.size());
    const YAML::Node child = node[name.substr(begin, end - begin)];
    return child ? lookup(child, name, end + 1) : YAML::Node(YAML::NodeType::Undefined);
  }

  YAML::Node from_file(const std::string & name) const
  {
    for (const YAML::Node & section : sections_) {
      const YAML::Node found = lookup(section, name, 0);
      if (found) {
        return found;
      }
    }
    return YAML::Node(YAML::NodeType::Undefined);
  }

  std::vector<YAML::Node> sections_;
  std::string resolve(const std::string & topic) const
  {
    return !prefix_.empty() && !topic.empty() && topic[0] == '/' ? prefix_ + topic : topic;
  }

  std::string prefix_;
  std::unique_ptr<ros::NodeHandle> nh_, private_;
  std::vector<CallbackGroup::SharedPtr> groups_;
};

template<typename NodeT>
void spin(const std::shared_ptr<NodeT> & node) {node->spin_all();}

struct ExecutorOptions {};

namespace executors
{
class MultiThreadedExecutor
{
public:
  MultiThreadedExecutor(const ExecutorOptions & = ExecutorOptions(), size_t = 0) {}
  void add_node(const std::shared_ptr<Node> & node) {node_ = node;}
  void spin() {node_->spin_all();}

private:
  std::shared_ptr<Node> node_;
};
}  // namespace executors

}  // namespace rclcpp

#define RCLCPP_DEBUG(logger, ...) do {(void)(logger); ROS_DEBUG(__VA_ARGS__);} while (0)
#define RCLCPP_INFO(logger, ...) do {(void)(logger); ROS_INFO(__VA_ARGS__);} while (0)
#define RCLCPP_WARN(logger, ...) do {(void)(logger); ROS_WARN(__VA_ARGS__);} while (0)
#define RCLCPP_ERROR(logger, ...) do {(void)(logger); ROS_ERROR(__VA_ARGS__);} while (0)
#define RCLCPP_INFO_THROTTLE(logger, clock, ms, ...) \
  do {(void)(logger); (void)(clock); ROS_INFO_THROTTLE((ms) / 1000.0, __VA_ARGS__);} while (0)
#define RCLCPP_WARN_THROTTLE(logger, clock, ms, ...) \
  do {(void)(logger); (void)(clock); ROS_WARN_THROTTLE((ms) / 1000.0, __VA_ARGS__);} while (0)
