#pragma once

#include <array>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace hexplore_energy {

enum class RuntimeMode { AUTO, GAZEBO_DYNAMICS, AEDE_KINEMATIC };

struct RuntimeState {
  double stamp_s = 0.0;
  double body_linear_x_mps = 0.0;
  double body_linear_y_mps = 0.0;
  double body_linear_z_mps = 0.0;
  double yaw_rate_radps = 0.0;
  double com_world_z_m = 0.0;
  double left_tread_speed_mps = 0.0;
  double right_tread_speed_mps = 0.0;
  std::array<double, 4> wheel_angular_velocity_radps{{0.0, 0.0, 0.0, 0.0}};
  std::array<double, 4> wheel_effort_nm{{0.0, 0.0, 0.0, 0.0}};
  // Resolved once from Gazebo link inertials when gazebo_dynamics is active.
  // NaN explicitly requests the configured fallback in the power model.
  double mass_kg{std::numeric_limits<double>::quiet_NaN()};
  double yaw_inertia_kg_m2{std::numeric_limits<double>::quiet_NaN()};
  double com_offset_x_m{std::numeric_limits<double>::quiet_NaN()};
  double com_offset_y_m{std::numeric_limits<double>::quiet_NaN()};
  double com_offset_z_m{std::numeric_limits<double>::quiet_NaN()};
  bool wheel_effort_valid = false;
  bool model_inertials_valid = false;
  bool valid = false;
};

// ROS-independent input/output for aggregating a Gazebo model's per-link
// inertials in one common base/canonical-link frame. Quaternion arrays use
// Gazebo/ROS xyzw ordering and inertia is [ixx, ixy, ixz, iyy, iyz, izz].
struct LinkInertialData {
  std::string link_name;
  double mass_kg{0.0};
  std::array<double, 3> link_position_in_reference_m{{0.0, 0.0, 0.0}};
  std::array<double, 4> link_orientation_in_reference_xyzw{{0.0, 0.0, 0.0,
                                                            1.0}};
  std::array<double, 3> com_position_in_link_m{{0.0, 0.0, 0.0}};
  std::array<double, 4> inertia_orientation_in_link_xyzw{{0.0, 0.0, 0.0,
                                                          1.0}};
  std::array<double, 6> inertia_kg_m2{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
};

struct ModelInertialSummary {
  double total_mass_kg{std::numeric_limits<double>::quiet_NaN()};
  std::array<double, 3> com_offset_in_reference_m{{
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::quiet_NaN()}};
  double yaw_inertia_kg_m2{std::numeric_limits<double>::quiet_NaN()};
  std::size_t link_count{0};
  bool valid{false};
  std::string status;
};

class RuntimeStateProvider {
 public:
  virtual ~RuntimeStateProvider() = default;
  virtual bool ready() const = 0;
  virtual RuntimeState state() const = 0;
  virtual std::string reason() const = 0;
};

RuntimeMode ParseRuntimeMode(const std::string& value);
std::string RuntimeModeName(RuntimeMode mode);

struct RuntimeModeDecision {
  bool selected{false};
  RuntimeMode mode{RuntimeMode::AUTO};
};

// Pure helpers used by the runtime wrappers and deterministic tests.
RuntimeModeDecision SelectAutoRuntimeMode(bool gazebo_dynamics_ready,
                                          bool aede_kinematic_ready,
                                          double elapsed_s,
                                          double detection_timeout_s);
bool ValidWheelVelocities(const std::array<double, 4>& velocity_radps);
std::pair<double, double> InferTreadSpeeds(double body_linear_x_mps,
                                           double yaw_rate_radps,
                                           double effective_icr_half_width_m);
ModelInertialSummary AggregateModelInertials(
    const std::vector<LinkInertialData>& links);

}  // namespace hexplore_energy
