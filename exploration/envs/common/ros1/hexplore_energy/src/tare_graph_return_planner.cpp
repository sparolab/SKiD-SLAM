#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <visualization_msgs/Marker.h>

#include "hexplore_energy/pose_reference_contract.hpp"

namespace hexplore_energy {
namespace {

double Distance(const geometry_msgs::Point& lhs,
                const geometry_msgs::Point& rhs) {
  return std::sqrt(std::pow(lhs.x - rhs.x, 2.0) +
                   std::pow(lhs.y - rhs.y, 2.0) +
                   std::pow(lhs.z - rhs.z, 2.0));
}

bool Finite(const geometry_msgs::Point& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

bool Finite(const geometry_msgs::Quaternion& orientation) {
  return std::isfinite(orientation.x) && std::isfinite(orientation.y) &&
         std::isfinite(orientation.z) && std::isfinite(orientation.w);
}

struct QuantizedPoint {
  std::int64_t x;
  std::int64_t y;
  std::int64_t z;

  bool operator==(const QuantizedPoint& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct QuantizedPointHash {
  std::size_t operator()(const QuantizedPoint& point) const {
    std::size_t seed = std::hash<std::int64_t>{}(point.x);
    seed ^= std::hash<std::int64_t>{}(point.y) + 0x9e3779b9 +
            (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<std::int64_t>{}(point.z) + 0x9e3779b9 +
            (seed << 6U) + (seed >> 2U);
    return seed;
  }
};

}  // namespace

// Reconstructs a connected route from TARE's LINE_LIST visualization. The
// official planner publishes this marker before its later edge
// collision/connectivity maintenance, so the marker is not treated as a
// collision certificate. Only edges common to consecutive, fresh marker
// messages can replace the accepted snapshot. Dijkstra connectivity and
// bounded endpoint connectors are still required, and no distant direct
// charger fallback is emitted.
class TareGraphReturnPlanner {
 public:
  TareGraphReturnPlanner() : private_node_("~") {
    std::string graph_topic =
        "sensor_coverage_planner/keypose_graph_edge_marker";
    std::string odometry_topic = "state_estimation";
    std::string charger_topic = "active_charger_pose";
    std::string active_topic = "energy_return_active";
    std::string waypoint_topic = "energy_return_waypoint";
    std::string route_topic = "energy_return_route";
    std::string valid_topic = "energy_return_route_valid";
    private_node_.param<std::string>("pose_reference_mode",
                                     pose_reference_mode_,
                                     pose_reference_mode_);
    private_node_.param<std::string>("expected_navigation_frame",
                                     expected_navigation_frame_,
                                     expected_navigation_frame_);
    if (!ValidPoseReferenceContract(pose_reference_mode_,
                                    expected_navigation_frame_,
                                    node_.getNamespace())) {
      throw std::runtime_error(
          "invalid pose-reference contract for this robot namespace");
    }
    graph_frame_ = expected_navigation_frame_;
    private_node_.param<std::string>("keypose_graph_topic", graph_topic,
                                     graph_topic);
    private_node_.param<std::string>("odometry_topic", odometry_topic,
                                     odometry_topic);
    private_node_.param<std::string>("charger_pose_topic", charger_topic,
                                     charger_topic);
    private_node_.param<std::string>("return_active_topic", active_topic,
                                     active_topic);
    private_node_.param<std::string>("return_waypoint_topic", waypoint_topic,
                                     waypoint_topic);
    private_node_.param<std::string>("return_route_topic", route_topic,
                                     route_topic);
    private_node_.param<std::string>("route_valid_topic", valid_topic,
                                     valid_topic);
    private_node_.param("graph_quantization_m", quantization_m_,
                        quantization_m_);
    private_node_.param("max_robot_graph_connection_m",
                        max_robot_connection_m_, max_robot_connection_m_);
    private_node_.param("max_charger_graph_connection_m",
                        max_charger_connection_m_, max_charger_connection_m_);
    private_node_.param("lookahead_distance_m", lookahead_distance_m_,
                        lookahead_distance_m_);
    private_node_.param("graph_connector_reached_tolerance_m",
                        graph_connector_reached_tolerance_m_,
                        graph_connector_reached_tolerance_m_);
    private_node_.param("graph_freshness_timeout_s",
                        graph_freshness_timeout_s_,
                        graph_freshness_timeout_s_);
    private_node_.param("odometry_freshness_timeout_s",
                        odometry_freshness_timeout_s_,
                        odometry_freshness_timeout_s_);
    private_node_.param("charger_freshness_timeout_s",
                        charger_freshness_timeout_s_,
                        charger_freshness_timeout_s_);
    private_node_.param("future_stamp_tolerance_s",
                        future_stamp_tolerance_s_,
                        future_stamp_tolerance_s_);
    private_node_.param("required_consecutive_graph_markers",
                        required_consecutive_graph_markers_,
                        required_consecutive_graph_markers_);
    graph_freshness_timeout_s_ =
        std::max(0.01, graph_freshness_timeout_s_);
    odometry_freshness_timeout_s_ =
        std::max(0.01, odometry_freshness_timeout_s_);
    charger_freshness_timeout_s_ =
        std::max(0.01, charger_freshness_timeout_s_);
    future_stamp_tolerance_s_ = std::max(0.0, future_stamp_tolerance_s_);
    graph_connector_reached_tolerance_m_ =
        std::max(0.01, graph_connector_reached_tolerance_m_);
    // One complete intervening publication cycle is the minimum stabilization
    // contract. This is a temporal/topological guard, not collision checking.
    required_consecutive_graph_markers_ =
        std::max(2, required_consecutive_graph_markers_);

    graph_subscriber_ = node_.subscribe(
        graph_topic, 2, &TareGraphReturnPlanner::GraphCallback, this);
    odometry_subscriber_ = node_.subscribe(
        odometry_topic, 5, &TareGraphReturnPlanner::OdometryCallback, this);
    charger_subscriber_ = node_.subscribe(
        charger_topic, 2, &TareGraphReturnPlanner::ChargerCallback, this);
    active_subscriber_ = node_.subscribe(
        active_topic, 2, &TareGraphReturnPlanner::ActiveCallback, this);
    waypoint_publisher_ =
        node_.advertise<geometry_msgs::PointStamped>(waypoint_topic, 2);
    route_publisher_ = node_.advertise<nav_msgs::Path>(route_topic, 2, true);
    valid_publisher_ = node_.advertise<std_msgs::Bool>(valid_topic, 2, true);
    timer_ = node_.createTimer(ros::Duration(0.1),
                               &TareGraphReturnPlanner::TimerCallback, this);
    ROS_INFO_STREAM("TARE graph return planner pose_reference_mode="
                    << pose_reference_mode_
                    << " expected_navigation_frame="
                    << expected_navigation_frame_);
  }

 private:
  struct Edge {
    std::size_t to{0};
    double cost{0.0};
  };

  using EdgeSignature = std::array<std::int64_t, 6>;

  static bool QuantizedLess(const QuantizedPoint& lhs,
                            const QuantizedPoint& rhs) {
    return std::tie(lhs.x, lhs.y, lhs.z) <
           std::tie(rhs.x, rhs.y, rhs.z);
  }

  bool MakeEdgeSignature(const geometry_msgs::Point& from,
                         const geometry_msgs::Point& to,
                         EdgeSignature* signature) const {
    if (signature == nullptr || !Finite(from) || !Finite(to)) return false;
    const double cost = Distance(from, to);
    if (!(cost > 0.0) || !std::isfinite(cost)) return false;
    QuantizedPoint first = Quantize(from);
    QuantizedPoint second = Quantize(to);
    if (QuantizedLess(second, first)) std::swap(first, second);
    *signature = {first.x, first.y, first.z,
                  second.x, second.y, second.z};
    return true;
  }

  std::vector<EdgeSignature> MarkerSignature(
      const visualization_msgs::Marker& marker) const {
    std::vector<EdgeSignature> signature;
    signature.reserve(marker.points.size() / 2U);
    for (std::size_t index = 1; index < marker.points.size(); index += 2) {
      const auto& from = marker.points[index - 1];
      const auto& to = marker.points[index];
      EdgeSignature edge_signature;
      if (MakeEdgeSignature(from, to, &edge_signature)) {
        signature.push_back(edge_signature);
      }
    }
    std::sort(signature.begin(), signature.end());
    signature.erase(std::unique(signature.begin(), signature.end()),
                    signature.end());
    return signature;
  }

  void ResetGraphCandidate() {
    candidate_signature_.clear();
    candidate_frame_.clear();
    candidate_source_stamp_ = ros::Time();
    consecutive_graph_markers_ = 0;
  }

  QuantizedPoint Quantize(const geometry_msgs::Point& point) const {
    const double scale = 1.0 / std::max(1.0e-4, quantization_m_);
    return {static_cast<std::int64_t>(std::llround(point.x * scale)),
            static_cast<std::int64_t>(std::llround(point.y * scale)),
            static_cast<std::int64_t>(std::llround(point.z * scale))};
  }

  std::size_t AddVertex(
      const geometry_msgs::Point& point,
      std::unordered_map<QuantizedPoint, std::size_t,
                         QuantizedPointHash>* indices) {
    const auto key = Quantize(point);
    const auto found = indices->find(key);
    if (found != indices->end()) return found->second;
    const std::size_t index = vertices_.size();
    vertices_.push_back(point);
    adjacency_.emplace_back();
    indices->emplace(key, index);
    return index;
  }

  bool TimestampIsFresh(const ros::Time& stamp, const ros::Time& now,
                        double timeout_s) const {
    if (stamp.isZero() || now.isZero()) return false;
    const double age_s = (now - stamp).toSec();
    return std::isfinite(age_s) && age_s >= -future_stamp_tolerance_s_ &&
           age_s <= timeout_s;
  }

  bool SourceStampIsAcceptable(const ros::Time& stamp,
                               const ros::Time& previous_stamp,
                               const ros::Time& receipt_time,
                               double timeout_s) const {
    if (!TimestampIsFresh(stamp, receipt_time, timeout_s)) return false;
    if (!previous_stamp.isZero() &&
        (stamp - previous_stamp).toSec() < -future_stamp_tolerance_s_) {
      return false;
    }
    return true;
  }

  bool InputIsFresh(const ros::Time& receipt_time,
                    const ros::Time& source_stamp, const ros::Time& now,
                    double timeout_s) const {
    return TimestampIsFresh(receipt_time, now, timeout_s) &&
           TimestampIsFresh(source_stamp, now, timeout_s);
  }

  bool FramesMatchExactly() const {
    return FrameMatchesExpected(graph_frame_, expected_navigation_frame_) &&
           FrameMatchesExpected(robot_frame_, expected_navigation_frame_) &&
           FrameMatchesExpected(charger_frame_, expected_navigation_frame_);
  }

  bool CanLockGraphSnapshot(const ros::Time& now) const {
    return graph_received_ && robot_received_ && charger_received_ &&
           FramesMatchExactly() &&
           InputIsFresh(graph_receipt_time_, graph_source_stamp_, now,
                        graph_freshness_timeout_s_) &&
           InputIsFresh(robot_receipt_time_, robot_source_stamp_, now,
                        odometry_freshness_timeout_s_) &&
           InputIsFresh(charger_receipt_time_, charger_source_stamp_, now,
                        charger_freshness_timeout_s_);
  }

  bool CandidateCanLockGraphSnapshot(
      const std::string& candidate_frame,
      const ros::Time& candidate_receipt_time,
      const ros::Time& candidate_source_stamp,
      const ros::Time& now) const {
    return robot_received_ && charger_received_ &&
           FrameMatchesExpected(candidate_frame,
                                expected_navigation_frame_) &&
           robot_frame_ == candidate_frame &&
           charger_frame_ == candidate_frame &&
           InputIsFresh(candidate_receipt_time, candidate_source_stamp, now,
                        graph_freshness_timeout_s_) &&
           InputIsFresh(robot_receipt_time_, robot_source_stamp_, now,
                        odometry_freshness_timeout_s_) &&
           InputIsFresh(charger_receipt_time_, charger_source_stamp_, now,
                        charger_freshness_timeout_s_);
  }

  void InvalidateGraph(bool clear_source_stamp = false) {
    graph_received_ = false;
    graph_snapshot_locked_ = false;
    graph_receipt_time_ = ros::Time();
    if (clear_source_stamp) {
      graph_source_stamp_ = ros::Time();
      graph_source_high_water_stamp_ = ros::Time();
    }
    ResetGraphCandidate();
    accepted_signature_.clear();
    vertices_.clear();
    adjacency_.clear();
    graph_route_points_.clear();
    graph_connector_key_valid_ = false;
    graph_connector_reached_ = false;
    route_valid_ = false;
    route_dirty_ = true;
    graph_frame_ = expected_navigation_frame_;
  }

  void InvalidateRobot(bool clear_source_stamp = false) {
    robot_received_ = false;
    robot_receipt_time_ = ros::Time();
    if (clear_source_stamp) robot_source_stamp_ = ros::Time();
    route_valid_ = false;
    route_dirty_ = true;
  }

  void InvalidateCharger(bool clear_source_stamp = false) {
    charger_received_ = false;
    charger_receipt_time_ = ros::Time();
    if (clear_source_stamp) charger_source_stamp_ = ros::Time();
    route_valid_ = false;
    route_dirty_ = true;
  }

  void InvalidateForClockReset() {
    // A confirmed ROS clock reset establishes a new epoch, so only this path
    // clears per-stream source-stamp high-water marks. Invalid messages keep
    // those marks and cannot make a regressed stream look new on its next
    // callback.
    InvalidateGraph(true);
    InvalidateRobot(true);
    InvalidateCharger(true);
    route_.poses.clear();
  }

  void ObserveClock(const ros::Time& now) {
    const bool reset_to_zero = now.isZero() && !last_clock_time_.isZero();
    const bool moved_backwards =
        !now.isZero() && !last_clock_time_.isZero() &&
        (now - last_clock_time_).toSec() < -future_stamp_tolerance_s_;
    if (reset_to_zero || moved_backwards) {
      ROS_WARN_STREAM("ROS time reset detected by TARE graph return planner; "
                      "discarding all pre-reset route inputs");
      InvalidateForClockReset();
    }
    last_clock_time_ = now;
  }

  void GraphCallback(const visualization_msgs::Marker::ConstPtr& message) {
    const ros::Time receipt_time = ros::Time::now();
    ObserveClock(receipt_time);
    if (message->type != visualization_msgs::Marker::LINE_LIST) {
      ROS_WARN_THROTTLE(5.0, "TARE keypose graph marker is not LINE_LIST");
      InvalidateGraph();
      return;
    }
    if (!FrameMatchesExpected(message->header.frame_id,
                              expected_navigation_frame_)) {
      ROS_WARN_STREAM_THROTTLE(
          2.0, "Rejecting TARE keypose graph outside configured frame "
                   << expected_navigation_frame_ << ": received "
                   << message->header.frame_id);
      InvalidateGraph();
      return;
    }
    if (!SourceStampIsAcceptable(
            message->header.stamp, graph_source_high_water_stamp_, receipt_time,
            graph_freshness_timeout_s_)) {
      ROS_WARN_STREAM_THROTTLE(
          2.0, "Rejecting stale, future, zero, or regressed TARE graph stamp "
                   << message->header.stamp << " at receipt "
                   << receipt_time);
      InvalidateGraph();
      return;
    }

    // No backwards source-time movement is allowed, including movement inside
    // the future-stamp tolerance. A duplicate source sample is less severe but
    // still cannot satisfy the consecutive-publication guard.
    if (!graph_source_high_water_stamp_.isZero() &&
        message->header.stamp < graph_source_high_water_stamp_) {
      ROS_WARN_THROTTLE(
          2.0, "Rejecting regressed TARE graph source stamp");
      InvalidateGraph();
      return;
    }
    if (!graph_source_high_water_stamp_.isZero() &&
        message->header.stamp == graph_source_high_water_stamp_) {
      ROS_WARN_THROTTLE(
          2.0, "Ignoring duplicate TARE graph source stamp; it cannot count "
               "as a consecutive fresh marker");
      ResetGraphCandidate();
      return;
    }
    graph_source_high_water_stamp_ = message->header.stamp;

    const auto signature = MarkerSignature(*message);
    if (signature.empty()) {
      ROS_WARN_THROTTLE(2.0, "Rejecting empty TARE keypose graph marker");
      InvalidateGraph();
      return;
    }

    // Edge removal is safety-significant. Additions may wait for the normal
    // consecutive-publication guard, but a marker that omits any edge in the
    // accepted snapshot invalidates that snapshot immediately, including a
    // snapshot locked during return.
    if (graph_received_ &&
        !std::includes(signature.begin(), signature.end(),
                       accepted_signature_.begin(),
                       accepted_signature_.end())) {
      // The exact configured frame has already been checked above. During
      // exploration, graph maintenance may remove edges from this prospective
      // return cache; that is not an active-return failure or a frame change.
      // Severity changes with the consumer state, never the safety response:
      // both cases discard every old edge and require fresh stable evidence.
      std::size_t removed_edges = 0;
      for (const auto& edge : accepted_signature_) {
        if (!std::binary_search(signature.begin(), signature.end(), edge)) {
          ++removed_edges;
        }
      }
      if (return_active_) {
        ROS_WARN_STREAM_THROTTLE(
            2.0, "TARE graph refresh: removed_accepted_edges=" << removed_edges
                     << " frame=" << message->header.frame_id
                     << " return_active=true; invalidating active return "
                        "snapshot and waiting for stable publications");
      } else {
        ROS_INFO_STREAM_THROTTLE(
            2.0, "TARE graph refresh: removed_accepted_edges=" << removed_edges
                     << " frame=" << message->header.frame_id
                     << " return_active=false; invalidating cached graph "
                        "and waiting for stable publications");
      }
      InvalidateGraph();
    }
    if (candidate_frame_ != message->header.frame_id ||
        candidate_signature_.empty() ||
        (!candidate_source_stamp_.isZero() &&
         message->header.stamp <= candidate_source_stamp_)) {
      candidate_frame_ = message->header.frame_id;
      candidate_signature_ = signature;
      consecutive_graph_markers_ = 1;
      candidate_source_stamp_ = message->header.stamp;
      ROS_INFO_STREAM_THROTTLE(
          2.0, "Waiting for stable TARE graph edges (1/"
                   << required_consecutive_graph_markers_
                   << "); marker edges are not a collision certificate");
      return;
    }

    // TARE's graph normally grows while exploration continues. Requiring the
    // entire LINE_LIST signature to be identical makes a return route
    // impossible until graph growth happens to stop. Instead, accept only the
    // edge intersection seen in consecutive fresh publications. New or
    // changed edges remain excluded until a later publication repeats them;
    // removed edges disappear immediately from the candidate intersection.
    std::vector<EdgeSignature> stable_signature;
    stable_signature.reserve(
        std::min(candidate_signature_.size(), signature.size()));
    std::set_intersection(candidate_signature_.begin(),
                          candidate_signature_.end(), signature.begin(),
                          signature.end(),
                          std::back_inserter(stable_signature));
    if (stable_signature.empty()) {
      candidate_frame_ = message->header.frame_id;
      candidate_signature_ = signature;
      consecutive_graph_markers_ = 1;
      candidate_source_stamp_ = message->header.stamp;
      ROS_INFO_STREAM_THROTTLE(
          2.0, "TARE graph publications share no stable edges; restarting "
               "the consecutive-publication guard");
      return;
    }
    candidate_signature_ = std::move(stable_signature);
    ++consecutive_graph_markers_;
    candidate_source_stamp_ = message->header.stamp;
    if (consecutive_graph_markers_ < required_consecutive_graph_markers_) {
      ROS_INFO_STREAM_THROTTLE(
          2.0, "Waiting for stable TARE graph edges ("
                   << consecutive_graph_markers_ << "/"
                   << required_consecutive_graph_markers_
                   << "); marker edges are not a collision certificate");
      return;
    }

    const std::vector<EdgeSignature> accepted_signature =
        candidate_signature_;

    // A return-active replacement is an atomic transaction. If the new graph
    // cannot be locked with contemporaneous odometry and charger data, retain
    // the previous locked snapshot instead of partially replacing its
    // vertices and then clearing the lock. Accepted-edge removal above is the
    // intentional exception: it already invalidated the old snapshot.
    const bool candidate_can_lock = CandidateCanLockGraphSnapshot(
        message->header.frame_id, receipt_time, message->header.stamp,
        receipt_time);
    if (return_active_ && !candidate_can_lock) {
      candidate_frame_ = message->header.frame_id;
      candidate_signature_ = signature;
      candidate_source_stamp_ = message->header.stamp;
      consecutive_graph_markers_ = 1;
      ROS_WARN_THROTTLE(
          2.0, "Retaining the previous TARE return snapshot because a new "
               "stable graph candidate lacks contemporaneous odometry or "
               "charger data");
      return;
    }

    vertices_.clear();
    adjacency_.clear();
    std::unordered_map<QuantizedPoint, std::size_t, QuantizedPointHash>
        indices;
    for (std::size_t index = 1; index < message->points.size(); index += 2) {
      const auto& from = message->points[index - 1];
      const auto& to = message->points[index];
      EdgeSignature edge_signature;
      if (!MakeEdgeSignature(from, to, &edge_signature) ||
          !std::binary_search(accepted_signature.begin(),
                              accepted_signature.end(), edge_signature)) {
        continue;
      }
      const double cost = Distance(from, to);
      const std::size_t from_index = AddVertex(from, &indices);
      const std::size_t to_index = AddVertex(to, &indices);
      adjacency_[from_index].push_back({to_index, cost});
      adjacency_[to_index].push_back({from_index, cost});
    }
    graph_frame_ = message->header.frame_id;
    graph_received_ = !vertices_.empty();
    graph_receipt_time_ = receipt_time;
    graph_source_stamp_ = message->header.stamp;
    accepted_signature_ = accepted_signature;
    // Start a fresh window from the complete current marker. This lets an edge
    // added in this publication enter a later accepted snapshot only after it
    // is observed again.
    candidate_frame_ = message->header.frame_id;
    candidate_signature_ = signature;
    candidate_source_stamp_ = message->header.stamp;
    consecutive_graph_markers_ = 1;
    if (return_active_) {
      // A consecutive-fresh, topologically stable graph received during
      // return atomically replaces the locked snapshot. It is locked only with
      // contemporaneous odometry/charger data and the exact route frame
      // contract. This still does not certify marker-edge collision status.
      graph_snapshot_locked_ = true;
    }
    route_dirty_ = true;
  }

  void OdometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    const ros::Time receipt_time = ros::Time::now();
    ObserveClock(receipt_time);
    const auto& point = message->pose.pose.position;
    if (!Finite(point) || !Finite(message->pose.pose.orientation) ||
        !FrameMatchesExpected(message->header.frame_id,
                              expected_navigation_frame_) ||
        !SourceStampIsAcceptable(
            message->header.stamp, robot_source_stamp_, receipt_time,
            odometry_freshness_timeout_s_)) {
      ROS_WARN_THROTTLE(
          2.0,
          "Rejecting invalid, stale, future, zero, regressed, or wrong-frame "
          "odometry");
      InvalidateRobot();
      return;
    }
    robot_position_ = point;
    robot_frame_ = message->header.frame_id;
    robot_received_ = true;
    robot_receipt_time_ = receipt_time;
    robot_source_stamp_ = message->header.stamp;
    route_dirty_ = true;
  }

  void ChargerCallback(const geometry_msgs::PoseStamped::ConstPtr& message) {
    const ros::Time receipt_time = ros::Time::now();
    ObserveClock(receipt_time);
    if (!Finite(message->pose.position) ||
        !Finite(message->pose.orientation) ||
        !FrameMatchesExpected(message->header.frame_id,
                              expected_navigation_frame_) ||
        !SourceStampIsAcceptable(
            message->header.stamp, charger_source_stamp_, receipt_time,
            charger_freshness_timeout_s_)) {
      ROS_WARN_THROTTLE(
          2.0,
          "Rejecting invalid, stale, future, zero, regressed, or wrong-frame "
          "charger pose");
      InvalidateCharger();
      return;
    }
    charger_position_ = message->pose.position;
    charger_frame_ = message->header.frame_id;
    charger_received_ = true;
    charger_receipt_time_ = receipt_time;
    charger_source_stamp_ = message->header.stamp;
    route_dirty_ = true;
  }

  void ActiveCallback(const std_msgs::Bool::ConstPtr& message) {
    const ros::Time now = ros::Time::now();
    ObserveClock(now);
    const bool rising_edge = message->data && !return_active_;
    return_active_ = message->data;
    if (rising_edge || !return_active_) {
      // A connector reached during ordinary exploration is not evidence that
      // the robot followed it for this return transaction.
      graph_connector_key_valid_ = false;
      graph_connector_reached_ = false;
    }
    if (rising_edge) {
      // Official TARE's registered-scan gate intentionally stops graph
      // publication during return. Freeze only a graph that was fresh before
      // that gate closed; odometry and charger data remain live requirements.
      graph_snapshot_locked_ = CanLockGraphSnapshot(now);
      if (!graph_snapshot_locked_) {
        ROS_WARN("Energy return rising edge had no fresh, frame-compatible "
                 "graph/odometry/charger snapshot");
      }
    } else if (!return_active_) {
      graph_snapshot_locked_ = false;
    }
    route_dirty_ = true;
  }

  std::pair<std::size_t, double> NearestVertex(
      const geometry_msgs::Point& point) const {
    std::size_t best = vertices_.size();
    double best_distance = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < vertices_.size(); ++index) {
      const double distance = Distance(point, vertices_[index]);
      if (distance < best_distance) {
        best_distance = distance;
        best = index;
      }
    }
    return {best, best_distance};
  }

  std::size_t FindVertex(const QuantizedPoint& key) const {
    for (std::size_t index = 0; index < vertices_.size(); ++index) {
      if (Quantize(vertices_[index]) == key) return index;
    }
    return vertices_.size();
  }

  bool BuildRoute(const ros::Time& now) {
    route_.header.frame_id = expected_navigation_frame_;
    route_.header.stamp = now;
    route_.poses.clear();
    graph_route_points_.clear();
    graph_connector_available_ = false;
    if (!graph_received_ || !robot_received_ || !charger_received_) {
      return false;
    }
    const bool graph_is_fresh =
        return_active_ && graph_snapshot_locked_
            ? true
            : InputIsFresh(graph_receipt_time_, graph_source_stamp_, now,
                           graph_freshness_timeout_s_);
    const bool robot_is_fresh =
        InputIsFresh(robot_receipt_time_, robot_source_stamp_, now,
                     odometry_freshness_timeout_s_);
    const bool charger_is_fresh =
        InputIsFresh(charger_receipt_time_, charger_source_stamp_, now,
                     charger_freshness_timeout_s_);
    if (!graph_is_fresh || !robot_is_fresh || !charger_is_fresh) {
      ROS_WARN_STREAM_THROTTLE(
          2.0, "Refusing energy return with stale inputs: graph="
                   << graph_is_fresh << " odometry=" << robot_is_fresh
                   << " charger=" << charger_is_fresh
                   << " graph_snapshot_locked=" << graph_snapshot_locked_);
      return false;
    }
    if (!FramesMatchExactly()) {
      ROS_WARN_STREAM_THROTTLE(
          2.0, "Refusing energy return across untransformed frames: graph="
                   << graph_frame_ << " robot=" << robot_frame_
                   << " charger=" << charger_frame_);
      return false;
    }

    auto start = NearestVertex(robot_position_);
    const auto goal = NearestVertex(charger_position_);
    // The bounded robot-to-graph connector is part of one return
    // transaction.  Do not chase a different nearest vertex while the robot
    // is still driving to the connector selected for that transaction.  A
    // dense or folded keypose graph can otherwise move the connector across
    // nearby branches at every odometry callback and make the local planner
    // orbit without ever entering the charger-bound graph route.
    if (return_active_ && graph_connector_key_valid_ &&
        !graph_connector_reached_) {
      const std::size_t locked_start = FindVertex(graph_connector_key_);
      if (locked_start >= vertices_.size()) {
        ROS_WARN_THROTTLE(
            2.0, "Locked energy-return graph connector disappeared; "
                 "refusing to switch branches inside the return transaction");
        return false;
      }
      start = {locked_start,
               Distance(robot_position_, vertices_[locked_start])};
    }
    if (start.first >= vertices_.size() || goal.first >= vertices_.size() ||
        start.second > max_robot_connection_m_ ||
        goal.second > max_charger_connection_m_) {
      return false;
    }
    graph_connector_available_ = true;
    if (!graph_connector_key_valid_) {
      graph_connector_point_ = vertices_[start.first];
      graph_connector_key_ = Quantize(graph_connector_point_);
      graph_connector_key_valid_ = true;
      graph_connector_reached_ = false;
    }
    if (!graph_connector_reached_ &&
        Distance(robot_position_, graph_connector_point_) <=
            graph_connector_reached_tolerance_m_) {
      graph_connector_reached_ = true;
    }

    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> distance(vertices_.size(), infinity);
    std::vector<std::size_t> predecessor(vertices_.size(), vertices_.size());
    using QueueEntry = std::pair<double, std::size_t>;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>,
                        std::greater<QueueEntry>> queue;
    distance[start.first] = 0.0;
    queue.emplace(0.0, start.first);
    while (!queue.empty()) {
      const auto current = queue.top();
      queue.pop();
      if (current.first > distance[current.second]) continue;
      if (current.second == goal.first) break;
      for (const Edge& edge : adjacency_[current.second]) {
        const double candidate = current.first + edge.cost;
        if (candidate < distance[edge.to]) {
          distance[edge.to] = candidate;
          predecessor[edge.to] = current.second;
          queue.emplace(candidate, edge.to);
        }
      }
    }
    if (!std::isfinite(distance[goal.first])) return false;

    std::vector<std::size_t> indices;
    for (std::size_t current = goal.first; current < vertices_.size();) {
      indices.push_back(current);
      if (current == start.first) break;
      current = predecessor[current];
    }
    if (indices.empty() || indices.back() != start.first) return false;
    std::reverse(indices.begin(), indices.end());

    AddRoutePose(robot_position_);
    const auto add_graph_route_point =
        [this](const geometry_msgs::Point& point) {
      if (graph_route_points_.empty() ||
          Distance(graph_route_points_.back(), point) >= 1.0e-4) {
        graph_route_points_.push_back(point);
      }
    };
    for (const std::size_t index : indices) {
      AddRoutePose(vertices_[index]);
      add_graph_route_point(vertices_[index]);
    }
    AddRoutePose(charger_position_);
    add_graph_route_point(charger_position_);
    if (route_.poses.size() < 2 || graph_route_points_.empty()) return false;
    // A graph accepted before the return rising edge may initially be
    // unlocked because odometry or charger data was stale at that instant.
    // Successful construction with all inputs fresh promotes it atomically;
    // otherwise the scan gate could close for one TTL and lose the route.
    if (return_active_ && !graph_snapshot_locked_) {
      graph_snapshot_locked_ = true;
      ROS_INFO("Promoted a fresh connected TARE route to a locked return "
               "snapshot after odometry/charger recovery");
    }
    return true;
  }

  void AddRoutePose(const geometry_msgs::Point& point) {
    if (!route_.poses.empty() &&
        Distance(route_.poses.back().pose.position, point) < 1.0e-4) {
      return;
    }
    geometry_msgs::PoseStamped pose;
    pose.header = route_.header;
    pose.pose.position = point;
    pose.pose.orientation.w = 1.0;
    route_.poses.push_back(pose);
  }

  geometry_msgs::Point LookaheadPoint() const {
    if (route_.poses.empty()) return robot_position_;

    // Follow the explicitly recorded bounded connector to the nearest TARE
    // graph vertex before applying arc-length lookahead on the graph itself.
    // Without this guard, a robot
    // lying near the middle of a long graph edge can be connected to one end
    // and immediately routed back past its current pose.  The accumulated
    // arc length is then large while the selected carrot is inside the local
    // planner's goal-clear radius, producing a permanent zero-command loop.
    if (graph_connector_available_ && !graph_connector_reached_) {
      return graph_connector_point_;
    }

    if (graph_route_points_.empty()) return route_.poses.back().pose.position;
    double accumulated = 0.0;
    bool nominal_lookahead_reached = false;
    // Once the connector is reached, omit the live robot-to-connector
    // backtrack segment. Look ahead only from the graph vertex along the
    // Dijkstra route, so a hairpin cannot place the carrot back near the robot.
    for (std::size_t index = 1; index < graph_route_points_.size(); ++index) {
      const auto& from = graph_route_points_[index - 1];
      const auto& to = graph_route_points_[index];
      const double length = Distance(from, to);
      if (!nominal_lookahead_reached && length > 0.0 &&
          accumulated + length >= lookahead_distance_m_) {
        const double ratio =
            (lookahead_distance_m_ - accumulated) / length;
        geometry_msgs::Point point;
        point.x = from.x + ratio * (to.x - from.x);
        point.y = from.y + ratio * (to.y - from.y);
        point.z = from.z + ratio * (to.z - from.z);
        if (Distance(robot_position_, point) >
            graph_connector_reached_tolerance_m_) {
          return point;
        }
        nominal_lookahead_reached = true;
      }
      // Arc length alone is insufficient on a folded graph: the nominal
      // carrot may lie back inside AEDE localPlanner's goal-clear radius even
      // after 1.5 m of graph travel. Advance monotonically along the same
      // Dijkstra route until the waypoint is also spatially outside the
      // connector/goal-clear hand-off tolerance. Do not jump to another graph
      // branch or create a direct charger fallback.
      if (nominal_lookahead_reached &&
          Distance(robot_position_, to) >
              graph_connector_reached_tolerance_m_) {
        return to;
      }
      accumulated += length;
    }
    return graph_route_points_.back();
  }

  void TimerCallback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    ObserveClock(now);
    // Robot motion changes the graph connection continuously. Recompute at
    // 10 Hz; Dijkstra is small compared with TARE's own planning cycle.
    if (route_dirty_ || robot_received_) {
      route_valid_ = BuildRoute(now);
      route_dirty_ = false;
    }
    std_msgs::Bool valid;
    valid.data = route_valid_;
    valid_publisher_.publish(valid);
    if (!route_valid_) {
      nav_msgs::Path empty;
      empty.header.frame_id = expected_navigation_frame_;
      empty.header.stamp = now;
      route_publisher_.publish(empty);
      if (return_active_) {
        ROS_WARN_THROTTLE(
            2.0,
            "Energy return requested, but charger is not connected to the "
            "published TARE keypose graph; no direct fallback is emitted");
      }
      return;
    }
    route_.header.stamp = now;
    for (auto& pose : route_.poses) pose.header = route_.header;
    route_publisher_.publish(route_);
    if (return_active_) {
      geometry_msgs::PointStamped waypoint;
      waypoint.header = route_.header;
      waypoint.point = LookaheadPoint();
      waypoint_publisher_.publish(waypoint);
    }
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Subscriber graph_subscriber_;
  ros::Subscriber odometry_subscriber_;
  ros::Subscriber charger_subscriber_;
  ros::Subscriber active_subscriber_;
  ros::Publisher waypoint_publisher_;
  ros::Publisher route_publisher_;
  ros::Publisher valid_publisher_;
  ros::Timer timer_;
  std::vector<geometry_msgs::Point> vertices_;
  std::vector<std::vector<Edge>> adjacency_;
  std::vector<geometry_msgs::Point> graph_route_points_;
  nav_msgs::Path route_;
  geometry_msgs::Point robot_position_;
  geometry_msgs::Point charger_position_;
  geometry_msgs::Point graph_connector_point_;
  QuantizedPoint graph_connector_key_{0, 0, 0};
  std::string graph_frame_;
  std::string robot_frame_;
  std::string charger_frame_;
  std::string pose_reference_mode_{"global_known"};
  std::string expected_navigation_frame_{"map"};
  double quantization_m_{0.01};
  double max_robot_connection_m_{2.0};
  double max_charger_connection_m_{1.5};
  double lookahead_distance_m_{1.5};
  // AEDE localPlanner uses goalClearRange=0.5 m in the integrated stack.  A
  // slightly larger hand-off tolerance guarantees it can leave the connector
  // phase after declaring that first waypoint reached.
  double graph_connector_reached_tolerance_m_{0.6};
  double graph_freshness_timeout_s_{2.0};
  double odometry_freshness_timeout_s_{1.0};
  double charger_freshness_timeout_s_{1.0};
  double future_stamp_tolerance_s_{0.1};
  int required_consecutive_graph_markers_{2};
  ros::Time graph_receipt_time_;
  ros::Time graph_source_stamp_;
  ros::Time graph_source_high_water_stamp_;
  ros::Time candidate_source_stamp_;
  ros::Time robot_receipt_time_;
  ros::Time robot_source_stamp_;
  ros::Time charger_receipt_time_;
  ros::Time charger_source_stamp_;
  ros::Time last_clock_time_;
  std::vector<EdgeSignature> candidate_signature_;
  std::vector<EdgeSignature> accepted_signature_;
  std::string candidate_frame_;
  int consecutive_graph_markers_{0};
  bool graph_received_{false};
  bool graph_connector_available_{false};
  bool graph_connector_key_valid_{false};
  bool graph_connector_reached_{false};
  bool robot_received_{false};
  bool charger_received_{false};
  bool return_active_{false};
  bool graph_snapshot_locked_{false};
  bool route_dirty_{true};
  bool route_valid_{false};
};

}  // namespace hexplore_energy

int main(int argc, char** argv) {
  ros::init(argc, argv, "tare_graph_return_planner");
  try {
    hexplore_energy::TareGraphReturnPlanner node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("Failed to initialize TARE graph return planner: "
                     << error.what());
    return 1;
  }
  return 0;
}
