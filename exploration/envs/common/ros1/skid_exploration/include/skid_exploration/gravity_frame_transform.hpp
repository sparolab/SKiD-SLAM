#pragma once

#include <array>
#include <string>

#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Quaternion.h>

namespace skid_exploration {

struct GravityFrameConfig {
  std::string source_frame = "camera_init";
  std::string child_frame = "body";
  std::string output_frame;
  double maximum_source_age_s = 0.5;
  double maximum_receipt_age_s = 0.5;
  // SKID_GRAVITY_LATCH_FIX (defaults = the behaviour before: 1 us tolerance, latched for ever). A source stamp
  // later than "now" or than a receipt (future_source_or_receipt) is the adapter's /clock lagging the stamping
  // node under load (a recorded run: 1 ms /clock steps), not bad data. With the fix:
  //   future_tolerance_s     skew accepted as equal times; 0.05 s = half the 10 Hz FAST-LIO / LiDAR period, so a
  //                          triple cannot be taken for its neighbour
  //   future_reset_triples   after a future_source_or_receipt latch, this many consecutive consistent triples
  //                          (within the tolerance) clear FAILED; 10 = one sensor-second at 10 Hz. 0 = never.
  // Every other failure still latches for ever.
  double future_tolerance_s = 1e-6;
  int future_reset_triples = 0;
};

// A single fixed change of parent coordinate basis. No estimator update,
// gravity refit, origin reset, or GT input is performed by this class.
class GravityFrameTransform {
 public:
  explicit GravityFrameTransform(GravityFrameConfig config);
  bool observeHeader(std::size_t stream, const std_msgs::Header& header);
  bool transform(const geometry_msgs::Vector3Stamped& gravity,
                 const nav_msgs::Odometry& odometry,
                 const sensor_msgs::PointCloud2& cloud,
                 const std::array<double, 3>& receipts, double now,
                 nav_msgs::Odometry* output_odometry,
                 sensor_msgs::PointCloud2* output_cloud);
  void fail(const std::string& reason);
  // fail() with the times of the offending triple in the log line (ROS_ERROR once per latch)
  void fail(const std::string& reason, const std::string& detail);
  bool ready() const { return ready_; }
  bool failed() const { return failed_; }
  const std::string& reason() const { return reason_; }
  const tf2::Quaternion& rotation() const { return rotation_; }
  const geometry_msgs::Vector3& initialGravity() const { return initial_gravity_; }
  double latchStamp() const { return latch_stamp_; }
  double lastOutputStamp() const { return last_output_stamp_; }
  const GravityFrameConfig& config() const { return config_; }
  // future_source_or_receipt latches that may clear (future_reset_triples > 0), and how often each happened
  bool resettableLatch() const { return failed_ && future_latched_; }
  uint64_t latches() const { return latches_; }
  uint64_t resets() const { return resets_; }
  int consistentTriples() const { return consistent_; }

 private:
  GravityFrameConfig config_;
  bool ready_ = false, failed_ = false;
  std::string reason_ = "awaiting_exact_source_triple";
  tf2::Quaternion rotation_{0, 0, 0, 1};
  geometry_msgs::Vector3 initial_gravity_;
  double latch_stamp_ = 0, last_output_stamp_ = 0;
  std::array<ros::Time, 3> last_seen_stamp_;
  std::array<uint32_t, 3> last_seen_sequence_{};
  bool future_latched_ = false;
  int consistent_ = 0;
  uint64_t latches_ = 0, resets_ = 0;
};

bool CanonicalGravityName(const std::string& name);

}  // namespace skid_exploration
