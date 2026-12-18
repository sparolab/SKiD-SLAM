#include "skid_exploration/gravity_frame_transform.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

#include <cstdio>
#include <sstream>

#include <ros/console.h>
#include <sensor_msgs/PointField.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>

namespace skid_exploration {
namespace {
bool finite(double value) { return std::isfinite(value); }
bool finiteVector(const geometry_msgs::Vector3& v) {
  return finite(v.x) && finite(v.y) && finite(v.z);
}
template <typename Array> bool finiteArray(const Array& a) {
  return std::all_of(a.begin(), a.end(), [](double x) { return finite(x); });
}
tf2::Vector3 vector(const geometry_msgs::Vector3& v) { return {v.x, v.y, v.z}; }
bool xyzOffsets(const sensor_msgs::PointCloud2& cloud, std::array<uint32_t, 3>* offsets) {
  if (cloud.is_bigendian || cloud.height == 0 || cloud.width == 0 || cloud.point_step == 0 ||
      uint64_t(cloud.row_step) < uint64_t(cloud.point_step) * cloud.width ||
      uint64_t(cloud.data.size()) != uint64_t(cloud.row_step) * cloud.height) return false;
  const std::array<std::string, 3> names{{"x", "y", "z"}};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    int count = 0;
    for (const auto& field : cloud.fields) {
      if (field.name != names[axis]) continue;
      ++count;
      if (field.datatype != sensor_msgs::PointField::FLOAT32 || field.count != 1 ||
          uint64_t(field.offset) + sizeof(float) > cloud.point_step) return false;
      (*offsets)[axis] = field.offset;
    }
    if (count != 1) return false;
  }
  for (std::size_t a = 0; a < 3; ++a) for (std::size_t b = a + 1; b < 3; ++b)
    if (std::abs(int64_t((*offsets)[a]) - int64_t((*offsets)[b])) < int64_t(sizeof(float))) return false;
  return true;
}
tf2::Vector3 cloudPoint(const sensor_msgs::PointCloud2& cloud, std::size_t base,
                       const std::array<uint32_t, 3>& offsets) {
  std::array<float, 3> xyz;
  for (std::size_t i = 0; i < 3; ++i) std::memcpy(&xyz[i], &cloud.data[base + offsets[i]], sizeof(float));
  return {xyz[0], xyz[1], xyz[2]};
}
}  // namespace

bool CanonicalGravityName(const std::string& name) {
  return !name.empty() && name.front() != '/' && name.back() != '/' &&
         name.find("//") == std::string::npos &&
         name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_/.-") == std::string::npos;
}

GravityFrameTransform::GravityFrameTransform(GravityFrameConfig config) : config_(std::move(config)) {
  if (!CanonicalGravityName(config_.source_frame) || !CanonicalGravityName(config_.child_frame) ||
      !CanonicalGravityName(config_.output_frame) || config_.source_frame == config_.output_frame ||
      !finite(config_.maximum_source_age_s) || config_.maximum_source_age_s <= 0 ||
      !finite(config_.maximum_receipt_age_s) || config_.maximum_receipt_age_s <= 0 ||
      !finite(config_.future_tolerance_s) || config_.future_tolerance_s < 0 || config_.future_reset_triples < 0)
    throw std::invalid_argument("invalid gravity frame configuration");
}

void GravityFrameTransform::fail(const std::string& reason) { fail(reason, ""); }

void GravityFrameTransform::fail(const std::string& reason, const std::string& detail) {
  // any other failure latches for ever, also one that comes while a resettable latch is open (logged as a new latch)
  const bool was_resettable = failed_ && future_latched_;
  if (reason != "future_source_or_receipt") future_latched_ = false;
  if (!failed_ || (was_resettable && !future_latched_)) {
    ++latches_;
    ROS_ERROR("[gravity_frame] FAILED %s (latch %llu%s)%s%s", reason.c_str(), (unsigned long long)latches_,
              future_latched_ ? ", clears after consistent triples" : ", until a fresh ROS session",
              detail.empty() ? "" : ": ", detail.c_str());
  }
  failed_ = true;
  reason_ = reason;
}

bool GravityFrameTransform::observeHeader(std::size_t stream, const std_msgs::Header& header) {
  if (failed_ && !future_latched_) return false;   // a resettable latch keeps checking the headers
  if (stream >= 3 || header.frame_id != config_.source_frame || header.stamp.isZero()) {
    fail("invalid_source_frame_or_stamp"); return false;
  }
  if (!last_seen_stamp_[stream].isZero() &&
      (header.stamp < last_seen_stamp_[stream] || header.seq < last_seen_sequence_[stream])) {
    fail("source_session_regression_restart_required"); return false;
  }
  last_seen_stamp_[stream] = header.stamp;
  last_seen_sequence_[stream] = header.seq;
  return true;
}

bool GravityFrameTransform::transform(const geometry_msgs::Vector3Stamped& gravity,
    const nav_msgs::Odometry& odometry, const sensor_msgs::PointCloud2& cloud,
    const std::array<double, 3>& receipts, double now,
    nav_msgs::Odometry* output_odometry, sensor_msgs::PointCloud2* output_cloud) {
  if (failed_ && !future_latched_) return false;
  if (!output_odometry || !output_cloud) { fail("null_output"); return false; }
  if (gravity.header.frame_id != config_.source_frame || odometry.header.frame_id != config_.source_frame ||
      cloud.header.frame_id != config_.source_frame || odometry.child_frame_id != config_.child_frame ||
      gravity.header.stamp.isZero()) { fail("invalid_frame_or_child_contract"); return false; }
  if (gravity.header.stamp != odometry.header.stamp || gravity.header.stamp != cloud.header.stamp) {
    reason_ = "awaiting_exact_source_triple"; return false;
  }
  const double stamp = gravity.header.stamp.toSec();
  if (stamp < last_output_stamp_) { fail("source_session_regression_restart_required"); return false; }
  if (stamp == last_output_stamp_) { reason_ = "duplicate_source_triple"; return false; }
  if (!finite(now) || !finiteArray(receipts)) { fail("invalid_receipt_time"); return false; }
  const double tol = config_.future_tolerance_s;
  const bool future = stamp > now + tol ||
      std::any_of(receipts.begin(), receipts.end(), [now, stamp, tol](double t) { return t > now + tol || t + tol < stamp; });
  if (failed_) {   // a future_source_or_receipt latch that may clear (future_reset_triples > 0)
    consistent_ = future ? 0 : consistent_ + 1;
    if (consistent_ < config_.future_reset_triples) return false;     // the triple is dropped meanwhile
    failed_ = future_latched_ = false;
    consistent_ = 0;
    ++resets_;
    ROS_ERROR("[gravity_frame] RESET future_source_or_receipt after %d consistent triples (reset %llu, latch %llu): "
              "stamp %.6f now %.6f", config_.future_reset_triples, (unsigned long long)resets_,
              (unsigned long long)latches_, stamp, now);
  } else if (future) {
    char detail[200];
    std::snprintf(detail, sizeof(detail), "stamp %.6f now %.6f receipts %.6f %.6f %.6f tolerance %g", stamp, now,
                  receipts[0], receipts[1], receipts[2], tol);
    future_latched_ = config_.future_reset_triples > 0;
    consistent_ = 0;
    fail("future_source_or_receipt", detail); return false;
  }
  if (now - stamp > config_.maximum_source_age_s ||
      std::any_of(receipts.begin(), receipts.end(), [this, now](double t) { return now - t > config_.maximum_receipt_age_s; })) {
    reason_ = "stale_exact_source_triple"; return false;
  }
  if (!finiteVector(gravity.vector) || !finite(vector(gravity.vector).length2()) || vector(gravity.vector).length2() < 1e-12) {
    fail("invalid_gravity_vector"); return false;
  }
  const auto& p = odometry.pose.pose.position;
  const auto& q = odometry.pose.pose.orientation;
  const tf2::Quaternion input_q(q.x, q.y, q.z, q.w);
  if (!finite(p.x) || !finite(p.y) || !finite(p.z) ||
      !finite(q.x) || !finite(q.y) || !finite(q.z) || !finite(q.w) ||
      std::abs(input_q.length2() - 1) > .01 ||
      !finiteArray(odometry.pose.covariance) || !finiteArray(odometry.twist.covariance) ||
      !finiteVector(odometry.twist.twist.linear) || !finiteVector(odometry.twist.twist.angular)) {
    fail("invalid_odometry_geometry"); return false;
  }
  std::array<uint32_t, 3> offsets;
  if (!xyzOffsets(cloud, &offsets)) { fail("unsupported_cloud_layout"); return false; }
  for (uint32_t row = 0; row < cloud.height; ++row) for (uint32_t col = 0; col < cloud.width; ++col) {
    const auto point = cloudPoint(cloud, std::size_t(row) * cloud.row_step + std::size_t(col) * cloud.point_step, offsets);
    if (!finite(point.x()) || !finite(point.y()) || !finite(point.z())) { fail("nonfinite_registered_cloud"); return false; }
  }
  // This is the only assignment of the basis rotation. Later g is diagnostic.
  if (!ready_) {
    rotation_ = tf2::shortestArcQuat(vector(gravity.vector).normalized(), tf2::Vector3(0, 0, -1));
    rotation_.normalize();
    initial_gravity_ = gravity.vector;
    latch_stamp_ = stamp;
    ready_ = true;
  }
  const tf2::Matrix3x3 R(rotation_);
  *output_odometry = odometry;
  output_odometry->header.frame_id = config_.output_frame;
  const auto out_p = R * tf2::Vector3(p.x, p.y, p.z);
  output_odometry->pose.pose.position.x = out_p.x();
  output_odometry->pose.pose.position.y = out_p.y();
  output_odometry->pose.pose.position.z = out_p.z();
  auto out_q = rotation_ * input_q.normalized(); out_q.normalize();
  output_odometry->pose.pose.orientation.x = out_q.x();
  output_odometry->pose.pose.orientation.y = out_q.y();
  output_odometry->pose.pose.orientation.z = out_q.z();
  output_odometry->pose.pose.orientation.w = out_q.w();
  for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) {
    double value = 0;
    for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b)
      value += R[i % 3][a] * odometry.pose.covariance[(i / 3 * 3 + a) * 6 + j / 3 * 3 + b] * R[j % 3][b];
    output_odometry->pose.covariance[i * 6 + j] = value;
  }
  // Odometry twist and its covariance are in CHILD coordinates; child is unchanged.
  *output_cloud = cloud;
  output_cloud->header.frame_id = config_.output_frame;
  for (uint32_t row = 0; row < cloud.height; ++row) for (uint32_t col = 0; col < cloud.width; ++col) {
    const std::size_t base = std::size_t(row) * cloud.row_step + std::size_t(col) * cloud.point_step;
    const auto out = R * cloudPoint(cloud, base, offsets);
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const float value = static_cast<float>(out[axis]);
      if (!std::isfinite(value)) { fail("transformed_cloud_overflow"); return false; }
      std::memcpy(&output_cloud->data[base + offsets[axis]], &value, sizeof(float));
    }
  }
  last_output_stamp_ = stamp;
  reason_ = "fixed_gravity_frame_triple_published";
  return true;
}
}  // namespace skid_exploration
