#pragma once

// Pure C++ received-power-gradient inference. No ROS, simulator, range model,
// inter-map transform, or ground-truth dependency. Invalid guidance means TARE
// fallback at the caller, not a command to stop or perform mandatory probes.
#include <Eigen/Core>
#include <json/json.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace hexplore_rf_exploration {
namespace rssi {

struct GradientConfig {
  // Fixed-source identity is configured, never inferred from a quiet robot or
  // fabricated transmitter pose. The receiver supplies only its own odometry.
  std::string rf_source_mode = "moving_peer";
  std::string rf_source_id;
  // Opt-in exploratory mixed-motion cue. This does not identify peer bearing
  // or relax the unchanged geometry/noise/statistical IDENTIFIABLE criteria.
  bool allow_moving_peer_cue = false;
  double peer_position_tolerance_m = .08;
  double peer_yaw_tolerance_rad = .08;
  double minimum_location_step_m = .25;
  int minimum_distinct_locations = 6;
  double minimum_position_std_m = .25;
  double minimum_excitation_eigenratio = .05;
  int minimum_residual_dof = 3;
  double minimum_effective_locations = 4.;
  double noise_floor_db = 1.;
  double correlation_fraction = .75;
  double correlation_length_m = 1.;
  double history_window_s = 30.;
  double local_radius_m = 4.;
  // Raw guidance keeps computing from retained RF history across reception
  // gaps. Legacy modes retain their age policy; live pose/context guards are
  // independent. maximum_source_age_s also remains the guarded cue decay scale.
  bool enforce_source_age_limit = true;
  double maximum_source_age_s = 5.;
  double maximum_pose_skew_s = .25;
  double confidence_level = .95;
  double lack_of_fit_alpha = .01;
  double minimum_directional_resultant = .7;
  int angle_bin_count = 36;
};

struct FrameIdentity {
  std::string frame_id;
  std::uint64_t origin_epoch = 0;
  double origin_source_stamp_s = 0.;
};

struct GradientSample {
  std::string tx_source_type = "moving_peer";
  std::string rf_id;
  std::string tx_id;
  std::string rx_id;
  std::string source_session;
  std::string stationary_segment_id;
  // Continuous own AND peer pose context; changes at pose gaps/origin changes,
  // not ordinary motion. Empty retains legacy stationary-segment partitioning.
  std::string continuity_context_id;
  double source_stamp_s = 0.;
  double receipt_stamp_s = 0.;
  double rssi_dbm = 0.;
  Eigen::Vector2d own_xy = Eigen::Vector2d::Zero();
  // Absent for fixed_anchor (NaN storage sentinel, serialized as null).
  Eigen::Vector2d peer_xy = Eigen::Vector2d::Zero(); // PEER's own frame only.
  double peer_yaw_rad = 0.;
  std::optional<double> own_source_stamp_s;
  std::optional<double> peer_source_stamp_s;
  FrameIdentity own_frame;
  FrameIdentity peer_frame;
};

struct DirectionResult {
  std::string tx_source_type = "moving_peer";
  std::string schema = "commerge.rssi_change_direction.cpp.v1";
  std::string status = "INSUFFICIENT";
  std::vector<std::string> reasons;
  std::string direction_kind = "local_received_power_increase_not_peer_bearing";
  std::string tx_id;
  std::string rx_id;
  std::string source_session;
  std::string stationary_segment_id;
  std::string continuity_context_id;
  std::optional<double> source_stamp_s;
  std::optional<double> receipt_stamp_s;
  std::optional<Eigen::Vector2d> gradient_xy;
  std::optional<Eigen::Matrix2d> gradient_covariance;
  std::optional<double> best_angle_rad;
  std::optional<double> diagnostic_angle_rad;
  std::vector<double> angle_centers_rad;
  std::vector<double> angle_probability; // Uniform unless IDENTIFIABLE.
  std::vector<double> diagnostic_angle_probability; // Empty for rank deficiency.
  double directional_resultant = 0.;
  double cue_weight = 0.; // Uncalibrated mixed-motion heuristic, bounded <= .35.
  Json::Value diagnostics{Json::objectValue};
  std::vector<GradientSample> history; // Used/thinned actual samples, never synthetic.
  std::vector<std::string> used_rf_ids;
  GradientConfig config;
  bool identifiable() const { return status == "IDENTIFIABLE"; }
};

// Throws std::invalid_argument only for invalid configuration. Malformed data
// fail closed with uniform mass. Frame/session/link histories are never mixed.
DirectionResult inferDirection(const std::vector<GradientSample>& samples,
                               std::optional<double> now = std::nullopt,
                               const GradientConfig& config = GradientConfig{});
Json::Value directionResultValue(const DirectionResult& result);
std::string directionResultJson(const DirectionResult& result);
Json::Value gradientConfigValue(const GradientConfig& config);
// Recompute the opt-in cue ONLY from the unchanged estimator diagnostics.
// Grid uses this after its own uncertainty and disagreement guards. It never
// promotes status, public angle_probability, or a failed geometry guard.
void updateMovingPeerCue(DirectionResult& result);

struct LocalPose {
  std::string robot_id;
  FrameIdentity frame;
  double source_stamp_s = 0.;
  double receipt_stamp_s = 0.;
  Eigen::Vector2d xy = Eigen::Vector2d::Zero();
  double yaw_rad = 0.;
};

struct DirectedMeasurement {
  // Legacy callers default to moving_peer. Fixed mode requires explicit type.
  std::string tx_source_type = "moving_peer";
  std::string rf_id;
  std::string tx_id;
  std::string rx_id;
  std::string source_session; // E.g. Sionna run ID. Never pool different runs.
  double source_stamp_s = 0.;
  double receipt_stamp_s = 0.;
  double rssi_dbm = 0.;
};

struct HistoryConfig {
  double maximum_pose_gap_s = .5;
  double stationary_confirmation_s = 1.;
  double maximum_live_pose_age_s = .5;
  double pose_history_s = 120.;
  std::size_t maximum_pose_samples = 4096;
  std::size_t maximum_rf_samples_per_link = 512;
};

// Not internally synchronized: serialize callbacks or hold the node's mutex.
// addPose consumes EACH local odometry observation, so between-RF motion cannot
// masquerade as a stationary peer returning to its previous RF sample position.
// addMeasurement creates exactly one receiver-local sample for the ACTUAL link;
// it never mirrors that RSSI into a nonexistent reverse link.
class DirectedRssiHistory {
 public:
  explicit DirectedRssiHistory(GradientConfig config = GradientConfig{},
                               HistoryConfig history_config = HistoryConfig{});
  ~DirectedRssiHistory();
  DirectedRssiHistory(DirectedRssiHistory&&) noexcept;
  DirectedRssiHistory& operator=(DirectedRssiHistory&&) noexcept;
  DirectedRssiHistory(const DirectedRssiHistory&) = delete;
  DirectedRssiHistory& operator=(const DirectedRssiHistory&) = delete;
  bool addPose(const LocalPose& pose, std::string* reason = nullptr);
  bool addMeasurement(const DirectedMeasurement& measurement,
                      std::string* reason = nullptr);
  DirectionResult estimate(const std::string& receiver_id,
                           const std::string& transmitter_id, double now) const;
  std::vector<GradientSample> samples(const std::string& receiver_id,
                                      const std::string& transmitter_id) const;
  void invalidateRobot(const std::string& robot_id,
                       const std::string& reason = "local_pose_or_origin_invalidated");
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace rssi
} // namespace hexplore_rf_exploration
