#include "hexplore_server_bringup/pose_reference_transform.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace hexplore_server_bringup {
namespace {

constexpr double kQuaternionNormEpsilon = 1e-12;

bool Finite(double value) { return std::isfinite(value); }

bool FiniteVector(const geometry_msgs::Vector3& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z);
}

bool FinitePoint(const geometry_msgs::Point& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z);
}

bool FiniteQuaternion(const geometry_msgs::Quaternion& value) {
  return Finite(value.x) && Finite(value.y) && Finite(value.z) &&
         Finite(value.w);
}

bool FiniteTransform(const tf2::Transform& value) {
  const tf2::Vector3& origin = value.getOrigin();
  const tf2::Quaternion rotation = value.getRotation();
  return Finite(origin.x()) && Finite(origin.y()) && Finite(origin.z()) &&
         Finite(rotation.x()) && Finite(rotation.y()) &&
         Finite(rotation.z()) && Finite(rotation.w()) &&
         Finite(rotation.length2()) &&
         rotation.length2() >= kQuaternionNormEpsilon;
}

template <typename Covariance>
bool FiniteCovariance(const Covariance& covariance) {
  return std::all_of(covariance.begin(), covariance.end(),
                     [](double value) { return Finite(value); });
}

geometry_msgs::Quaternion QuaternionMessage(tf2::Quaternion quaternion) {
  quaternion.normalize();
  geometry_msgs::Quaternion output;
  output.x = quaternion.x();
  output.y = quaternion.y();
  output.z = quaternion.z();
  output.w = quaternion.w();
  return output;
}

geometry_msgs::Point PointMessage(const tf2::Vector3& point) {
  geometry_msgs::Point output;
  output.x = point.x();
  output.y = point.y();
  output.z = point.z();
  return output;
}

double Yaw(const tf2::Transform& transform) {
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(transform.getRotation()).getRPY(roll, pitch, yaw);
  return yaw;
}

double AngularDistance(double first, double second) {
  return std::abs(std::atan2(std::sin(first - second),
                            std::cos(first - second)));
}

template <typename Covariance>
void RotateCovariance(const tf2::Matrix3x3& rotation,
                      const Covariance& input, Covariance* output) {
  double jacobian[6][6] = {};
  for (int block = 0; block < 2; ++block) {
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        jacobian[3 * block + row][3 * block + column] =
            rotation[row][column];
      }
    }
  }

  double intermediate[6][6] = {};
  double result[6][6] = {};
  for (int row = 0; row < 6; ++row) {
    for (int column = 0; column < 6; ++column) {
      for (int index = 0; index < 6; ++index) {
        intermediate[row][column] +=
            jacobian[row][index] * input[index * 6 + column];
      }
    }
  }
  for (int row = 0; row < 6; ++row) {
    for (int column = 0; column < 6; ++column) {
      for (int index = 0; index < 6; ++index) {
        result[row][column] += intermediate[row][index] *
                               jacobian[column][index];
      }
      (*output)[row * 6 + column] = result[row][column];
    }
  }
}

}  // namespace

PoseReferenceTransform::PoseReferenceTransform(
    const PoseReferenceConfig& config)
    : config_(config) {
  config_.robot_namespace = CanonicalName(config_.robot_namespace);
  if (!IsCanonicalFrameName(config_.robot_namespace)) {
    throw std::invalid_argument(
        "robot namespace must derive a valid canonical tf2 name");
  }
  if (config_.local_map_frame.empty()) {
    config_.local_map_frame =
        LocalMapFrameForNamespace(config_.robot_namespace);
  }
  if (!IsCanonicalFrameName(config_.global_map_frame) ||
      !IsCanonicalFrameName(config_.local_map_frame) ||
      !IsCanonicalFrameName(config_.base_frame) ||
      !IsCanonicalFrameName(config_.sensor_frame) ||
      !IsCanonicalFrameName(config_.expected_odom_frame) ||
      !IsCanonicalFrameName(config_.expected_odom_child_frame) ||
      !IsCanonicalFrameName(config_.expected_cloud_frame)) {
    throw std::invalid_argument(
        "pose-reference frame IDs must be canonical tf2 names without "
        "leading slash, whitespace, or duplicate separators");
  }
  if (!FiniteTransform(config_.global_from_initial_base) ||
      !FiniteTransform(config_.base_to_sensor)) {
    throw std::invalid_argument(
        "pose-reference transforms must be finite with non-zero rotation");
  }

  const LocalOriginStabilityConfig& stability = config_.local_origin;
  if (stability.required_consecutive_samples == 0U ||
      !Finite(stability.minimum_stable_duration_s) ||
      stability.minimum_stable_duration_s < 0.0 ||
      !Finite(stability.maximum_position_spread_m) ||
      stability.maximum_position_spread_m < 0.0 ||
      !Finite(stability.maximum_yaw_spread_rad) ||
      stability.maximum_yaw_spread_rad < 0.0 ||
      !Finite(stability.initialization_timeout_s) ||
      stability.initialization_timeout_s <= 0.0) {
    throw std::invalid_argument("invalid local-origin stability configuration");
  }

  if (config_.mode == PoseReferenceMode::kGlobalKnown) {
    output_frame_ = config_.global_map_frame;
    // Preserve the established adapter exactly: the configured initial pose is
    // base_link, while A-LOAM's numerical origin is the initial tracked sensor.
    output_from_source_ =
        config_.global_from_initial_base * config_.base_to_sensor;
    transform_ready_ = true;
  } else {
    output_frame_ = config_.local_map_frame;
  }
}

PoseReferenceMode PoseReferenceTransform::ParseMode(const std::string& value) {
  if (value == "global_known") return PoseReferenceMode::kGlobalKnown;
  if (value == "local_origin") return PoseReferenceMode::kLocalOrigin;
  throw std::invalid_argument(
      "pose_reference_mode must be global_known or local_origin");
}

const char* PoseReferenceTransform::ModeName(PoseReferenceMode mode) {
  return mode == PoseReferenceMode::kGlobalKnown ? "global_known"
                                                 : "local_origin";
}

std::string PoseReferenceTransform::CanonicalName(const std::string& input) {
  std::string value = input;
  while (!value.empty() && value.front() == '/') value.erase(value.begin());
  while (!value.empty() && value.back() == '/') value.pop_back();
  return value;
}

bool PoseReferenceTransform::IsCanonicalFrameName(
    const std::string& value) {
  return !value.empty() && value == CanonicalName(value) &&
         value.find("//") == std::string::npos &&
         value.find_first_of(" \t\r\n") == std::string::npos;
}

std::string PoseReferenceTransform::LocalMapFrameForNamespace(
    const std::string& robot_namespace) {
  const std::string canonical = CanonicalName(robot_namespace);
  if (canonical.empty()) {
    throw std::invalid_argument("robot namespace must not be empty");
  }
  return canonical + "/map";
}

void PoseReferenceTransform::StartInitialization(double wall_time_s) {
  if (config_.mode != PoseReferenceMode::kLocalOrigin ||
      origin_initialized_ || failed_ || initialization_started_) {
    return;
  }
  if (!Finite(wall_time_s) || wall_time_s < 0.0) {
    Fail("invalid_initialization_wall_time");
    return;
  }
  initialization_start_wall_s_ = wall_time_s;
  initialization_started_ = true;
}

bool PoseReferenceTransform::ValidateOdometry(
    const nav_msgs::Odometry& input, tf2::Transform* source_from_sensor) {
  if (failed_) return false;
  // A zero stamp after a previously accepted non-zero stamp is also a clock
  // regression (the common Gazebo-reset signature), not merely a malformed
  // sample.  Detect it before the ordinary finite/source-contract checks so
  // an already latched map can never resume in a reset clock epoch.
  if (!last_odom_stamp_.isZero() && input.header.stamp < last_odom_stamp_) {
    Fail("source_timestamp_regression");
    return false;
  }
  const std::string& frame = input.header.frame_id;
  const std::string& child = input.child_frame_id;
  if (!IsCanonicalFrameName(frame) || !IsCanonicalFrameName(child) ||
      frame != config_.expected_odom_frame ||
      child != config_.expected_odom_child_frame) {
    return false;
  }
  if (input.header.stamp.isZero() || !FinitePoint(input.pose.pose.position) ||
      !FiniteQuaternion(input.pose.pose.orientation) ||
      !FiniteVector(input.twist.twist.linear) ||
      !FiniteVector(input.twist.twist.angular) ||
      !FiniteCovariance(input.pose.covariance) ||
      !FiniteCovariance(input.twist.covariance)) {
    return false;
  }

  tf2::Quaternion rotation(input.pose.pose.orientation.x,
                           input.pose.pose.orientation.y,
                           input.pose.pose.orientation.z,
                           input.pose.pose.orientation.w);
  if (!Finite(rotation.length2()) ||
      rotation.length2() < kQuaternionNormEpsilon) {
    return false;
  }
  rotation.normalize();
  source_from_sensor->setOrigin(
      tf2::Vector3(input.pose.pose.position.x, input.pose.pose.position.y,
                   input.pose.pose.position.z));
  source_from_sensor->setRotation(rotation);

  if (!last_odom_stamp_.isZero()) {
    if (input.header.stamp == last_odom_stamp_) return false;
  }
  last_odom_stamp_ = input.header.stamp;
  return true;
}

bool PoseReferenceTransform::ObserveOdometry(
    const nav_msgs::Odometry& input, bool sample_stability_gate,
    double wall_time_s) {
  tf2::Transform source_from_sensor;
  if (!ValidateOdometry(input, &source_from_sensor)) return false;

  if (config_.mode == PoseReferenceMode::kGlobalKnown) {
    if (!origin_initialized_) {
      origin_initialized_ = true;
      origin_epoch_ = 1U;
      origin_source_stamp_ = input.header.stamp;
    }
    return true;
  }

  if (origin_initialized_) return true;
  // Spawn readiness alone does not mean the estimator can supply a pose.
  // Spend the unchanged stabilization budget only after its first valid input.
  StartInitialization(wall_time_s);
  if (failed_) return false;
  if (!sample_stability_gate) {
    stable_candidates_.clear();
    return false;
  }

  StableCandidate candidate;
  candidate.stamp = input.header.stamp;
  candidate.source_from_base =
      source_from_sensor * config_.base_to_sensor.inverse();
  stable_candidates_.push_back(candidate);
  while (stable_candidates_.size() >
         config_.local_origin.required_consecutive_samples) {
    stable_candidates_.pop_front();
  }

  if (!StabilityWindowAccepted()) return false;
  LatchLocalOrigin(stable_candidates_.back());
  return transform_ready();
}

bool PoseReferenceTransform::StabilityWindowAccepted() const {
  if (stable_candidates_.size() !=
      config_.local_origin.required_consecutive_samples) {
    return false;
  }
  const double duration =
      (stable_candidates_.back().stamp - stable_candidates_.front().stamp)
          .toSec();
  if (!Finite(duration) ||
      duration + std::numeric_limits<double>::epsilon() <
          config_.local_origin.minimum_stable_duration_s) {
    return false;
  }

  double maximum_position_spread = 0.0;
  double maximum_yaw_spread = 0.0;
  for (std::size_t first = 0; first < stable_candidates_.size(); ++first) {
    for (std::size_t second = first + 1;
         second < stable_candidates_.size(); ++second) {
      maximum_position_spread = std::max(
          maximum_position_spread,
          (stable_candidates_[first].source_from_base.getOrigin() -
           stable_candidates_[second].source_from_base.getOrigin())
              .length());
      maximum_yaw_spread = std::max(
          maximum_yaw_spread,
          AngularDistance(Yaw(stable_candidates_[first].source_from_base),
                          Yaw(stable_candidates_[second].source_from_base)));
    }
  }
  return maximum_position_spread <=
             config_.local_origin.maximum_position_spread_m &&
         maximum_yaw_spread <=
             config_.local_origin.maximum_yaw_spread_rad;
}

void PoseReferenceTransform::LatchLocalOrigin(
    const StableCandidate& candidate) {
  const double base_yaw = Yaw(candidate.source_from_base);
  tf2::Quaternion gravity_aligned_yaw;
  gravity_aligned_yaw.setRPY(0.0, 0.0, base_yaw);
  gravity_aligned_yaw.normalize();
  const tf2::Transform source_from_local(
      gravity_aligned_yaw, candidate.source_from_base.getOrigin());
  output_from_source_ = source_from_local.inverse();
  transform_ready_ = true;
  origin_initialized_ = true;
  origin_epoch_ = 1U;
  origin_source_stamp_ = candidate.stamp;
  stable_candidates_.clear();
}

bool PoseReferenceTransform::CheckInitializationTimeout(double wall_time_s) {
  if (config_.mode != PoseReferenceMode::kLocalOrigin ||
      origin_initialized_ || failed_ || !initialization_started_) {
    return false;
  }
  if (!Finite(wall_time_s) || wall_time_s < initialization_start_wall_s_) {
    Fail("initialization_wall_time_regression");
    return true;
  }
  if (wall_time_s - initialization_start_wall_s_ >=
      config_.local_origin.initialization_timeout_s) {
    Fail("local_origin_initialization_timeout");
    return true;
  }
  return false;
}

bool PoseReferenceTransform::ObserveCloud(
    const sensor_msgs::PointCloud2& input) {
  if (!transform_ready()) return false;
  if (!last_cloud_stamp_.isZero() && input.header.stamp < last_cloud_stamp_) {
    Fail("cloud_timestamp_regression");
    return false;
  }
  const std::string& frame = input.header.frame_id;
  if (!IsCanonicalFrameName(frame) || frame != config_.expected_cloud_frame ||
      input.header.stamp.isZero()) {
    return false;
  }
  if (!last_cloud_stamp_.isZero()) {
    if (input.header.stamp == last_cloud_stamp_) return false;
  }
  last_cloud_stamp_ = input.header.stamp;
  return true;
}

bool PoseReferenceTransform::TransformOdometry(
    const nav_msgs::Odometry& input, nav_msgs::Odometry* output,
    tf2::Transform* output_from_base) const {
  if (!transform_ready() || output == nullptr || output_from_base == nullptr) {
    return false;
  }
  if (input.header.stamp.isZero() ||
      input.header.frame_id != config_.expected_odom_frame ||
      input.child_frame_id != config_.expected_odom_child_frame ||
      !FinitePoint(input.pose.pose.position) ||
      !FiniteQuaternion(input.pose.pose.orientation) ||
      !FiniteVector(input.twist.twist.linear) ||
      !FiniteVector(input.twist.twist.angular) ||
      !FiniteCovariance(input.pose.covariance) ||
      !FiniteCovariance(input.twist.covariance)) {
    return false;
  }
  tf2::Quaternion source_rotation(input.pose.pose.orientation.x,
                                  input.pose.pose.orientation.y,
                                  input.pose.pose.orientation.z,
                                  input.pose.pose.orientation.w);
  if (source_rotation.length2() < kQuaternionNormEpsilon) return false;
  source_rotation.normalize();
  const tf2::Transform source_from_sensor(
      source_rotation,
      tf2::Vector3(input.pose.pose.position.x, input.pose.pose.position.y,
                   input.pose.pose.position.z));
  const tf2::Transform selected_from_sensor =
      output_from_source_ * source_from_sensor;

  *output = input;
  output->header.frame_id = output_frame_;
  output->child_frame_id = config_.sensor_frame;
  output->pose.pose.position = PointMessage(selected_from_sensor.getOrigin());
  output->pose.pose.orientation =
      QuaternionMessage(selected_from_sensor.getRotation());

  if (config_.mode == PoseReferenceMode::kLocalOrigin) {
    const tf2::Matrix3x3& rotation = output_from_source_.getBasis();
    RotateCovariance(rotation, input.pose.covariance,
                     &output->pose.covariance);
    // nav_msgs/Odometry twist and its covariance are in child-frame axes.
    // Only the parent/map frame changes here; the physical sensor child frame
    // does not, so rotating its GT twist would corrupt the velocity.
  }

  *output_from_base =
      selected_from_sensor * config_.base_to_sensor.inverse();
  return true;
}

geometry_msgs::Point PoseReferenceTransform::TransformPoint(
    const geometry_msgs::Point& source_point) const {
  if (!transform_ready()) {
    throw std::logic_error("pose-reference transform is not initialized");
  }
  if (!FinitePoint(source_point)) {
    throw std::invalid_argument("source point must be finite");
  }
  return PointMessage(output_from_source_ *
                      tf2::Vector3(source_point.x, source_point.y,
                                   source_point.z));
}

void PoseReferenceTransform::Fail(const std::string& reason) {
  if (failed_) return;
  failed_ = true;
  transform_ready_ = false;
  failure_reason_ = reason;
  stable_candidates_.clear();
}

}  // namespace hexplore_server_bringup
