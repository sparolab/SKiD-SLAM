#pragma once

#include <array>
#include <string>

#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Quaternion.h>

namespace hexplore_server_bringup {

struct GravityFrameConfig {
  std::string source_frame = "camera_init";
  std::string child_frame = "body";
  std::string output_frame;
  double maximum_source_age_s = 0.5;
  double maximum_receipt_age_s = 0.5;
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
  bool ready() const { return ready_; }
  bool failed() const { return failed_; }
  const std::string& reason() const { return reason_; }
  const tf2::Quaternion& rotation() const { return rotation_; }
  const geometry_msgs::Vector3& initialGravity() const { return initial_gravity_; }
  double latchStamp() const { return latch_stamp_; }
  double lastOutputStamp() const { return last_output_stamp_; }
  const GravityFrameConfig& config() const { return config_; }

 private:
  GravityFrameConfig config_;
  bool ready_ = false, failed_ = false;
  std::string reason_ = "awaiting_exact_source_triple";
  tf2::Quaternion rotation_{0, 0, 0, 1};
  geometry_msgs::Vector3 initial_gravity_;
  double latch_stamp_ = 0, last_output_stamp_ = 0;
  std::array<ros::Time, 3> last_seen_stamp_;
  std::array<uint32_t, 3> last_seen_sequence_{};
};

bool CanonicalGravityName(const std::string& name);

}  // namespace hexplore_server_bringup
