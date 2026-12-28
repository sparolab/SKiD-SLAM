#include "skid_exploration/gravity_frame_transform.hpp"

#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include <ros/ros.h>
#include <std_msgs/String.h>

namespace {
using skid_exploration::GravityFrameConfig;
using skid_exploration::GravityFrameTransform;

struct Triple {
  geometry_msgs::Vector3Stamped::ConstPtr gravity;
  nav_msgs::Odometry::ConstPtr odometry;
  sensor_msgs::PointCloud2::ConstPtr cloud;
  std::array<double, 3> receipts{};
};

class Adapter {
 public:
  Adapter() : private_("~") {
    private_.param<std::string>("robot_id", robot_, "");
    if (!skid_exploration::CanonicalGravityName(robot_)) throw std::invalid_argument("robot_id required");
    // These fields describe configured input provenance; the adapter itself
    // only applies the same frozen coordinate transform to both streams.
    private_.param("input_odometry_is_gt", odometry_is_gt_, false);
    private_.param("input_gravity_is_gt", gravity_is_gt_, false);
    GravityFrameConfig config;
    private_.param<std::string>("expected_source_frame", config.source_frame, "camera_init");
    private_.param<std::string>("expected_child_frame", config.child_frame, "body");
    private_.param<std::string>("output_frame", config.output_frame, robot_ + "/fastlio_gravity_aligned");
    private_.param("maximum_source_age_s", config.maximum_source_age_s, .5);
    private_.param("maximum_receipt_age_s", config.maximum_receipt_age_s, .5);
    // SKID_GRAVITY_LATCH_FIX (gravity_frame_transform.hpp): defaults = the behaviour before
    private_.param("future_tolerance_s", config.future_tolerance_s, 1e-6);
    private_.param("future_reset_triples", config.future_reset_triples, 0);
    // every change of status / reason, and every latch and reset, as a line of JSON in this file ("" = none): the
    // status topic is latched and not recorded, so a FAILED adapter was visible only live
    private_.param<std::string>("status_log", status_log_path_, "");
    if (!status_log_path_.empty()) status_log_.open(status_log_path_, std::ios::app);
    transform_ = std::make_unique<GravityFrameTransform>(config);
    private_.param<std::string>("session_id", session_, robot_ + "_" + std::to_string(ros::WallTime::now().toNSec()));
    if (!skid_exploration::CanonicalGravityName(session_)) throw std::invalid_argument("invalid session_id");
    // A process restart must not change the basis under a still-latched consumer.
    // The guard deliberately survives node shutdown; a fresh owned ROS session
    // (and downstream local origins) is required to initialize another basis.
    if (private_.hasParam("latched_frame_guard"))
      throw std::invalid_argument("frame already used in this ROS session; restart complete local-origin pipeline in a fresh ROS session");
    private_.param("maximum_pending_triples", maximum_pending_, 20);
    if (maximum_pending_ < 1 || maximum_pending_ > 100) throw std::invalid_argument("invalid maximum_pending_triples");
    std::string gravity, odometry, cloud, output_odometry, output_cloud;
    private_.param<std::string>("input_gravity_topic", gravity, "/" + robot_ + "/fastlio/gravity");
    private_.param<std::string>("input_odometry_topic", odometry, "/" + robot_ + "/fastlio/odometry");
    private_.param<std::string>("input_cloud_topic", cloud, "/" + robot_ + "/fastlio/cloud_registered");
    private_.param<std::string>("output_odometry_topic", output_odometry, "/" + robot_ + "/fastlio/gravity_aligned/odometry");
    private_.param<std::string>("output_cloud_topic", output_cloud, "/" + robot_ + "/fastlio/gravity_aligned/cloud_registered");
    if (odometry == output_odometry || cloud == output_cloud) throw std::invalid_argument("raw outputs must remain separate");
    status_pub_ = private_.advertise<std_msgs::String>("status", 1, true);
    odometry_pub_ = node_.advertise<nav_msgs::Odometry>(output_odometry, 10);
    cloud_pub_ = node_.advertise<sensor_msgs::PointCloud2>(output_cloud, 5);
    gravity_sub_ = node_.subscribe(gravity, 20, &Adapter::gravityCallback, this);
    odometry_sub_ = node_.subscribe(odometry, 20, &Adapter::odometryCallback, this);
    cloud_sub_ = node_.subscribe(cloud, 20, &Adapter::cloudCallback, this);
    timer_ = node_.createTimer(ros::Duration(.2), &Adapter::tick, this);
    publishStatus();
  }

 private:
  bool header(std::size_t stream, const std_msgs::Header& value) {
    if (!transform_->observeHeader(stream, value)) { pending_.clear(); publishStatus(); return false; }
    return true;
  }
  void gravityCallback(const geometry_msgs::Vector3Stamped::ConstPtr& message) {
    if (!header(0, message->header)) return;
    const double norm2 = message->vector.x * message->vector.x + message->vector.y * message->vector.y + message->vector.z * message->vector.z;
    if (!std::isfinite(message->vector.x) || !std::isfinite(message->vector.y) || !std::isfinite(message->vector.z) || !std::isfinite(norm2) || norm2 < 1e-12) {
      transform_->fail("invalid_gravity_vector"); pending_.clear(); publishStatus(); return;
    }
    auto& row = pending_[message->header.stamp.toNSec()];
    row.gravity = message; row.receipts[0] = ros::Time::now().toSec();
    current_gravity_ = message->vector; current_gravity_stamp_ = message->header.stamp.toSec();
    drain();
  }
  void odometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    if (!header(1, message->header)) return;
    auto& row = pending_[message->header.stamp.toNSec()];
    row.odometry = message; row.receipts[1] = ros::Time::now().toSec();
    drain();
  }
  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!header(2, message->header)) return;
    auto& row = pending_[message->header.stamp.toNSec()];
    row.cloud = message; row.receipts[2] = ros::Time::now().toSec();
    drain();
  }
  void drain() {
    if (transform_->failed() && !transform_->resettableLatch()) return;
    const double now = ros::Time::now().toSec();
    if (now < last_now_) { transform_->fail("simulation_clock_regression_restart_required"); pending_.clear(); publishStatus(); return; }
    last_now_ = now;
    for (auto it = pending_.begin(); it != pending_.end();) {
      const double stamp = double(it->first) * 1e-9;
      if (now - stamp > transform_->config().maximum_source_age_s) { ++dropped_; it = pending_.erase(it); continue; }
      auto& row = it->second;
      if (!row.gravity || !row.odometry || !row.cloud) { ++it; continue; }
      nav_msgs::Odometry odometry;
      sensor_msgs::PointCloud2 cloud;
      if (transform_->transform(*row.gravity, *row.odometry, *row.cloud, row.receipts, now, &odometry, &cloud)) {
        if (published_ == 0) private_.setParam("latched_frame_guard", session_);
        odometry_pub_.publish(odometry);
        cloud_pub_.publish(cloud);
        ++published_;
      } else ++dropped_;
      it = pending_.erase(it);
      if (transform_->failed() && !transform_->resettableLatch()) { pending_.clear(); break; }
    }
    while (pending_.size() > std::size_t(maximum_pending_)) { pending_.erase(pending_.begin()); ++dropped_; }
    publishStatus();
  }
  void tick(const ros::TimerEvent&) { drain(); publishStatus(); }
  void publishStatus() {
    const double now = ros::Time::now().toSec();
    const auto& q = transform_->rotation();
    const auto& g = transform_->initialGravity();
    const auto& config = transform_->config();
    const bool fresh = transform_->ready() && now >= transform_->lastOutputStamp() && now - transform_->lastOutputStamp() <= config.maximum_source_age_s;
    const char* state = transform_->failed() ? "FAILED" : (fresh ? "READY" : "WAITING");
    // Configured strings are validated canonical names; reason strings are literals.
    std::ostringstream out;
    out << std::setprecision(17) << "{\"schema\":\"fastlio.fixed_gravity_frame.v1\",\"status\":\"" << state
        << "\",\"robot_id\":\"" << robot_ << "\",\"session_id\":\"" << session_
        << "\",\"source_frame\":\"" << config.source_frame << "\",\"output_frame\":\"" << config.output_frame
        << "\",\"child_frame\":\"" << config.child_frame << "\",\"reason\":\"" << transform_->reason()
        << "\",\"stamp_s\":" << now << ",\"latched\":" << (transform_->ready() ? "true" : "false")
        << ",\"frame_epoch\":" << (transform_->ready() ? 1 : 0) << ",\"rotation_frozen\":true"
        << ",\"GT_used\":" << ((odometry_is_gt_ || gravity_is_gt_) ? "true" : "false")
        << ",\"gt_odometry_configured\":" << (odometry_is_gt_ ? "true" : "false")
        << ",\"gt_gravity_configured\":" << (gravity_is_gt_ ? "true" : "false")
        << ",\"initial_source_stamp_s\":" << transform_->latchStamp() << ",\"last_triple_source_stamp_s\":" << transform_->lastOutputStamp()
        << ",\"rotation_xyzw\":[" << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ']'
        << ",\"initial_gravity_xyz\":[" << g.x << ',' << g.y << ',' << g.z << ']'
        << ",\"current_gravity_source_stamp_s\":" << current_gravity_stamp_
        << ",\"current_gravity_xyz\":[" << current_gravity_.x << ',' << current_gravity_.y << ',' << current_gravity_.z << ']'
        << ",\"published_triples\":" << published_ << ",\"dropped_triples\":" << dropped_
        << ",\"pending_triples\":" << pending_.size()
        << ",\"future_latches\":" << transform_->latches() << ",\"future_resets\":" << transform_->resets()
        << ",\"consistent_triples\":" << transform_->consistentTriples()
        << ",\"child_twist_unchanged\":true,\"reset_requires_fresh_ros_session\":"
        << (transform_->failed() && transform_->resettableLatch() ? "false" : "true") << "}";
    std_msgs::String message; message.data = out.str(); status_pub_.publish(message);
    // the file gets a line when the state, the reason or the latch / reset counts change
    const std::string key = std::string(state) + "|" + transform_->reason() + "|" + std::to_string(transform_->latches()) +
                            "|" + std::to_string(transform_->resets());
    if (status_log_.is_open() && key != last_logged_) {
      status_log_ << message.data << "\n";
      status_log_.flush();
      last_logged_ = key;
    }
  }
  ros::NodeHandle node_, private_;
  ros::Subscriber gravity_sub_, odometry_sub_, cloud_sub_;
  ros::Publisher status_pub_, odometry_pub_, cloud_pub_;
  ros::Timer timer_;
  std::unique_ptr<GravityFrameTransform> transform_;
  std::map<uint64_t, Triple> pending_;
  std::string robot_, session_, status_log_path_, last_logged_;
  std::ofstream status_log_;
  bool odometry_is_gt_ = false, gravity_is_gt_ = false;
  int maximum_pending_ = 20;
  double last_now_ = 0, current_gravity_stamp_ = 0;
  geometry_msgs::Vector3 current_gravity_;
  uint64_t published_ = 0, dropped_ = 0;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "fastlio_gravity_adapter");
  try { Adapter adapter; ros::spin(); }
  catch (const std::exception& error) { ROS_FATAL_STREAM("Gravity frame adapter: " << error.what()); return 1; }
  return 0;
}
