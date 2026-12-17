#include <algorithm>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <boost/bind/bind.hpp>
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <visualization_msgs/Marker.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace {

using boost::placeholders::_1;

struct RelaySpec {
  std::string message_type;
  std::string input_topic;
  std::string output_topic;
  std::string output_frame;
  std::string output_child_frame;
  std::string expected_input_frame;
  bool latch{false};
  int queue_size{5};
};

bool Finite(double value) { return std::isfinite(value); }

bool ValidFrame(const std::string& frame) {
  return !frame.empty() && frame.front() != '/' && frame.back() != '/' &&
         frame.find("//") == std::string::npos &&
         frame.find_first_of(" \t\r\n") == std::string::npos;
}

bool FinitePoint(const geometry_msgs::Point& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z);
}

bool FiniteVector(const geometry_msgs::Vector3& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z);
}

bool FiniteQuaternion(const geometry_msgs::Quaternion& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z) &&
         Finite(value.w);
}

template <typename Covariance>
bool FiniteCovariance(const Covariance& covariance) {
  return std::all_of(covariance.begin(), covariance.end(),
                     [](double value) { return Finite(value); });
}

bool FinitePath(const nav_msgs::Path& path) {
  return std::all_of(
      path.poses.begin(), path.poses.end(),
      [](const geometry_msgs::PoseStamped& pose) {
        return FinitePoint(pose.pose.position) &&
               FiniteQuaternion(pose.pose.orientation);
      });
}

bool FiniteOdometry(const nav_msgs::Odometry& odometry) {
  return FinitePoint(odometry.pose.pose.position) &&
         FiniteQuaternion(odometry.pose.pose.orientation) &&
         FiniteVector(odometry.twist.twist.linear) &&
         FiniteVector(odometry.twist.twist.angular) &&
         FiniteCovariance(odometry.pose.covariance) &&
         FiniteCovariance(odometry.twist.covariance);
}

bool FiniteCloud(const sensor_msgs::PointCloud2& cloud) {
  try {
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      if (!Finite(*x) || !Finite(*y) || !Finite(*z)) return false;
    }
  } catch (const std::runtime_error&) {
    return false;
  }
  return true;
}

bool FiniteMarker(const visualization_msgs::Marker& marker) {
  if (!FinitePoint(marker.pose.position) ||
      !FiniteQuaternion(marker.pose.orientation) ||
      !FiniteVector(marker.scale) || !Finite(marker.color.r) ||
      !Finite(marker.color.g) || !Finite(marker.color.b) ||
      !Finite(marker.color.a) || !Finite(marker.lifetime.toSec())) {
    return false;
  }
  return std::all_of(marker.points.begin(), marker.points.end(), FinitePoint);
}

bool InputFrameAccepted(const RelaySpec& spec, const std::string& frame) {
  if (!ValidFrame(frame)) return false;
  return spec.expected_input_frame.empty() ||
         frame == spec.expected_input_frame;
}

std::string RequiredString(const XmlRpc::XmlRpcValue& value,
                           const std::string& member) {
  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !value.hasMember(member) ||
      value[member].getType() != XmlRpc::XmlRpcValue::TypeString) {
    throw std::invalid_argument("relay entry requires string '" + member +
                                "'");
  }
  return static_cast<std::string>(value[member]);
}

std::string OptionalString(const XmlRpc::XmlRpcValue& value,
                           const std::string& member) {
  if (!value.hasMember(member)) return {};
  if (value[member].getType() != XmlRpc::XmlRpcValue::TypeString) {
    throw std::invalid_argument("relay entry '" + member +
                                "' must be a string");
  }
  return static_cast<std::string>(value[member]);
}

bool OptionalBool(const XmlRpc::XmlRpcValue& value,
                  const std::string& member, bool fallback) {
  if (!value.hasMember(member)) return fallback;
  if (value[member].getType() != XmlRpc::XmlRpcValue::TypeBoolean) {
    throw std::invalid_argument("relay entry '" + member +
                                "' must be boolean");
  }
  return static_cast<bool>(value[member]);
}

int OptionalInt(const XmlRpc::XmlRpcValue& value, const std::string& member,
                int fallback) {
  if (!value.hasMember(member)) return fallback;
  if (value[member].getType() != XmlRpc::XmlRpcValue::TypeInt) {
    throw std::invalid_argument("relay entry '" + member +
                                "' must be an integer");
  }
  return static_cast<int>(value[member]);
}

RelaySpec ParseSpec(const XmlRpc::XmlRpcValue& value) {
  RelaySpec spec;
  spec.message_type = RequiredString(value, "message_type");
  spec.input_topic = RequiredString(value, "input_topic");
  spec.output_topic = RequiredString(value, "output_topic");
  spec.output_frame = RequiredString(value, "output_frame");
  spec.output_child_frame = OptionalString(value, "output_child_frame");
  spec.expected_input_frame = OptionalString(value, "expected_input_frame");
  spec.latch = OptionalBool(value, "latch", false);
  spec.queue_size = OptionalInt(value, "queue_size", 5);
  return spec;
}

void ValidateSpec(const ros::NodeHandle& node, const RelaySpec& spec) {
  if (spec.input_topic.empty() || spec.output_topic.empty()) {
    throw std::invalid_argument("relay topics must not be empty");
  }
  if (node.resolveName(spec.input_topic) == node.resolveName(spec.output_topic)) {
    throw std::invalid_argument("relay input and output topics must differ");
  }
  if (!ValidFrame(spec.output_frame) ||
      (!spec.output_child_frame.empty() &&
       !ValidFrame(spec.output_child_frame)) ||
      (!spec.expected_input_frame.empty() &&
       !ValidFrame(spec.expected_input_frame))) {
    throw std::invalid_argument(
        "relay frame IDs must be non-empty canonical tf2 names");
  }
  if (spec.queue_size <= 0) {
    throw std::invalid_argument("relay queue_size must be positive");
  }
}

}  // namespace

class FrameContractRelay {
 public:
  FrameContractRelay() : private_node_("~") {
    const std::vector<RelaySpec> specifications = LoadSpecifications();
    for (const RelaySpec& specification : specifications) {
      ValidateSpec(node_, specification);
      AddRelay(specification);
    }
    ROS_INFO_STREAM("frame_contract_relay owns " << specifications.size()
                    << " typed relay(s) in one process");
  }

 private:
  template <typename Message>
  struct Endpoint {
    RelaySpec spec;
    ros::Publisher publisher;
  };

  std::vector<RelaySpec> LoadSpecifications() {
    XmlRpc::XmlRpcValue relays;
    if (private_node_.getParam("relays", relays)) {
      if (relays.getType() != XmlRpc::XmlRpcValue::TypeArray ||
          relays.size() == 0) {
        throw std::invalid_argument("~relays must be a non-empty YAML list");
      }
      std::vector<RelaySpec> output;
      output.reserve(static_cast<std::size_t>(relays.size()));
      for (int index = 0; index < relays.size(); ++index) {
        output.push_back(ParseSpec(relays[index]));
      }
      return output;
    }

    // Type-per-process compatibility form, useful for direct launch files and
    // focused tests. The YAML-list form above is preferred for production.
    RelaySpec single;
    if (!private_node_.getParam("message_type", single.message_type) ||
        !private_node_.getParam("input_topic", single.input_topic) ||
        !private_node_.getParam("output_topic", single.output_topic) ||
        !private_node_.getParam("output_frame", single.output_frame)) {
      throw std::invalid_argument(
          "set ~relays or all of ~message_type/~input_topic/~output_topic/"
          "~output_frame");
    }
    private_node_.param<std::string>("output_child_frame",
                                     single.output_child_frame, "");
    private_node_.param<std::string>("expected_input_frame",
                                     single.expected_input_frame, "");
    private_node_.param("latch", single.latch, false);
    private_node_.param("queue_size", single.queue_size, 5);
    return {single};
  }

  void AddRelay(const RelaySpec& spec) {
    if (spec.message_type == "nav_msgs/Path" ||
        spec.message_type == "Path") {
      auto endpoint = std::make_shared<Endpoint<nav_msgs::Path>>();
      endpoint->spec = spec;
      endpoint->publisher = node_.advertise<nav_msgs::Path>(
          spec.output_topic, spec.queue_size, spec.latch);
      subscribers_.push_back(node_.subscribe<nav_msgs::Path>(
          spec.input_topic, spec.queue_size,
          boost::bind(&FrameContractRelay::PathCallback, this, _1,
                      endpoint)));
      endpoints_.push_back(endpoint);
      return;
    }
    if (spec.message_type == "geometry_msgs/PointStamped" ||
        spec.message_type == "PointStamped") {
      auto endpoint = std::make_shared<Endpoint<geometry_msgs::PointStamped>>();
      endpoint->spec = spec;
      endpoint->publisher = node_.advertise<geometry_msgs::PointStamped>(
          spec.output_topic, spec.queue_size, spec.latch);
      subscribers_.push_back(node_.subscribe<geometry_msgs::PointStamped>(
          spec.input_topic, spec.queue_size,
          boost::bind(&FrameContractRelay::PointCallback, this, _1,
                      endpoint)));
      endpoints_.push_back(endpoint);
      return;
    }
    if (spec.message_type == "sensor_msgs/PointCloud2" ||
        spec.message_type == "PointCloud2") {
      auto endpoint = std::make_shared<Endpoint<sensor_msgs::PointCloud2>>();
      endpoint->spec = spec;
      endpoint->publisher = node_.advertise<sensor_msgs::PointCloud2>(
          spec.output_topic, spec.queue_size, spec.latch);
      subscribers_.push_back(node_.subscribe<sensor_msgs::PointCloud2>(
          spec.input_topic, spec.queue_size,
          boost::bind(&FrameContractRelay::CloudCallback, this, _1,
                      endpoint)));
      endpoints_.push_back(endpoint);
      return;
    }
    if (spec.message_type == "nav_msgs/Odometry" ||
        spec.message_type == "Odometry") {
      auto endpoint = std::make_shared<Endpoint<nav_msgs::Odometry>>();
      endpoint->spec = spec;
      endpoint->publisher = node_.advertise<nav_msgs::Odometry>(
          spec.output_topic, spec.queue_size, spec.latch);
      subscribers_.push_back(node_.subscribe<nav_msgs::Odometry>(
          spec.input_topic, spec.queue_size,
          boost::bind(&FrameContractRelay::OdometryCallback, this, _1,
                      endpoint)));
      endpoints_.push_back(endpoint);
      return;
    }
    if (spec.message_type == "visualization_msgs/Marker" ||
        spec.message_type == "Marker") {
      auto endpoint = std::make_shared<Endpoint<visualization_msgs::Marker>>();
      endpoint->spec = spec;
      endpoint->publisher = node_.advertise<visualization_msgs::Marker>(
          spec.output_topic, spec.queue_size, spec.latch);
      subscribers_.push_back(node_.subscribe<visualization_msgs::Marker>(
          spec.input_topic, spec.queue_size,
          boost::bind(&FrameContractRelay::MarkerCallback, this, _1,
                      endpoint)));
      endpoints_.push_back(endpoint);
      return;
    }
    throw std::invalid_argument("unsupported relay message_type: " +
                                spec.message_type);
  }

  void PathCallback(
      const nav_msgs::Path::ConstPtr& input,
      const std::shared_ptr<Endpoint<nav_msgs::Path>>& endpoint) {
    if (!InputFrameAccepted(endpoint->spec, input->header.frame_id) ||
        !FinitePath(*input)) {
      ROS_WARN_STREAM_THROTTLE(2.0, "Rejected Path on "
          << endpoint->spec.input_topic << " due to frame/data contract");
      return;
    }
    for (const geometry_msgs::PoseStamped& pose : input->poses) {
      if (!pose.header.frame_id.empty() &&
          pose.header.frame_id != input->header.frame_id) {
        ROS_WARN_STREAM_THROTTLE(2.0, "Rejected Path on "
            << endpoint->spec.input_topic
            << " due to inconsistent embedded pose frame");
        return;
      }
    }
    nav_msgs::Path output = *input;
    output.header.frame_id = endpoint->spec.output_frame;
    for (geometry_msgs::PoseStamped& pose : output.poses) {
      pose.header = output.header;
    }
    endpoint->publisher.publish(output);
  }

  void PointCallback(
      const geometry_msgs::PointStamped::ConstPtr& input,
      const std::shared_ptr<Endpoint<geometry_msgs::PointStamped>>& endpoint) {
    if (!InputFrameAccepted(endpoint->spec, input->header.frame_id) ||
        !FinitePoint(input->point)) {
      ROS_WARN_STREAM_THROTTLE(2.0, "Rejected PointStamped on "
          << endpoint->spec.input_topic << " due to frame/data contract");
      return;
    }
    geometry_msgs::PointStamped output = *input;
    output.header.frame_id = endpoint->spec.output_frame;
    endpoint->publisher.publish(output);
  }

  void CloudCallback(
      const sensor_msgs::PointCloud2::ConstPtr& input,
      const std::shared_ptr<Endpoint<sensor_msgs::PointCloud2>>& endpoint) {
    if (!InputFrameAccepted(endpoint->spec, input->header.frame_id) ||
        !FiniteCloud(*input)) {
      ROS_WARN_STREAM_THROTTLE(2.0, "Rejected PointCloud2 on "
          << endpoint->spec.input_topic << " due to frame/data contract");
      return;
    }
    sensor_msgs::PointCloud2 output = *input;
    output.header.frame_id = endpoint->spec.output_frame;
    endpoint->publisher.publish(output);
  }

  void OdometryCallback(
      const nav_msgs::Odometry::ConstPtr& input,
      const std::shared_ptr<Endpoint<nav_msgs::Odometry>>& endpoint) {
    if (!InputFrameAccepted(endpoint->spec, input->header.frame_id) ||
        !FiniteOdometry(*input) || !ValidFrame(input->child_frame_id)) {
      ROS_WARN_STREAM_THROTTLE(2.0, "Rejected Odometry on "
          << endpoint->spec.input_topic << " due to frame/data contract");
      return;
    }
    nav_msgs::Odometry output = *input;
    output.header.frame_id = endpoint->spec.output_frame;
    if (!endpoint->spec.output_child_frame.empty()) {
      output.child_frame_id = endpoint->spec.output_child_frame;
    }
    endpoint->publisher.publish(output);
  }

  void MarkerCallback(
      const visualization_msgs::Marker::ConstPtr& input,
      const std::shared_ptr<Endpoint<visualization_msgs::Marker>>& endpoint) {
    if (!InputFrameAccepted(endpoint->spec, input->header.frame_id) ||
        !FiniteMarker(*input)) {
      ROS_WARN_STREAM_THROTTLE(2.0, "Rejected Marker on "
          << endpoint->spec.input_topic << " due to frame/data contract");
      return;
    }
    visualization_msgs::Marker output = *input;
    output.header.frame_id = endpoint->spec.output_frame;
    endpoint->publisher.publish(output);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  std::vector<ros::Subscriber> subscribers_;
  // Type-erased ownership keeps callback endpoints (and their publishers)
  // alive while one relay process serves all configured types/topics.
  std::vector<std::shared_ptr<void>> endpoints_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "frame_contract_relay");
  try {
    FrameContractRelay relay;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("frame_contract_relay configuration error: "
                     << error.what());
    return 2;
  }
  return 0;
}
