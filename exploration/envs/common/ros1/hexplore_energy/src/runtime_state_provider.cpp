#include "hexplore_energy/runtime_state_provider.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace hexplore_energy {

namespace {

using Matrix3 = std::array<std::array<double, 3>, 3>;
using Vector3 = std::array<double, 3>;

bool FiniteVector(const Vector3& vector) {
  return std::all_of(vector.begin(), vector.end(),
                     [](double value) { return std::isfinite(value); });
}

bool QuaternionMatrix(const std::array<double, 4>& quaternion,
                      Matrix3* rotation) {
  if (rotation == nullptr ||
      !std::all_of(quaternion.begin(), quaternion.end(),
                   [](double value) { return std::isfinite(value); })) {
    return false;
  }
  const double norm_squared =
      quaternion[0] * quaternion[0] + quaternion[1] * quaternion[1] +
      quaternion[2] * quaternion[2] + quaternion[3] * quaternion[3];
  if (!std::isfinite(norm_squared) || norm_squared < 1.0e-16) return false;
  const double inverse_norm = 1.0 / std::sqrt(norm_squared);
  const double x = quaternion[0] * inverse_norm;
  const double y = quaternion[1] * inverse_norm;
  const double z = quaternion[2] * inverse_norm;
  const double w = quaternion[3] * inverse_norm;
  *rotation = {{{1.0 - 2.0 * (y * y + z * z),
                 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)},
                {2.0 * (x * y + z * w),
                 1.0 - 2.0 * (x * x + z * z),
                 2.0 * (y * z - x * w)},
                {2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
                 1.0 - 2.0 * (x * x + y * y)}}};
  return true;
}

Matrix3 Multiply(const Matrix3& lhs, const Matrix3& rhs) {
  Matrix3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      for (std::size_t inner = 0; inner < 3; ++inner) {
        result[row][column] += lhs[row][inner] * rhs[inner][column];
      }
    }
  }
  return result;
}

Matrix3 Transpose(const Matrix3& matrix) {
  Matrix3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      result[row][column] = matrix[column][row];
    }
  }
  return result;
}

Vector3 Rotate(const Matrix3& rotation, const Vector3& vector) {
  Vector3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      result[row] += rotation[row][column] * vector[column];
    }
  }
  return result;
}

}  // namespace

RuntimeMode ParseRuntimeMode(const std::string& value) {
  std::string normalized = value;
  std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                 [](unsigned char character) {
                   return static_cast<char>(std::tolower(character));
                 });
  if (normalized == "auto") return RuntimeMode::AUTO;
  if (normalized == "gazebo_dynamics") return RuntimeMode::GAZEBO_DYNAMICS;
  if (normalized == "aede_kinematic") return RuntimeMode::AEDE_KINEMATIC;
  throw std::invalid_argument("unknown runtime_mode: " + value);
}

std::string RuntimeModeName(RuntimeMode mode) {
  switch (mode) {
    case RuntimeMode::AUTO:
      return "auto";
    case RuntimeMode::GAZEBO_DYNAMICS:
      return "gazebo_dynamics";
    case RuntimeMode::AEDE_KINEMATIC:
      return "aede_kinematic";
  }
  return "unknown";
}

RuntimeModeDecision SelectAutoRuntimeMode(
    bool gazebo_dynamics_ready, bool aede_kinematic_ready, double elapsed_s,
    double detection_timeout_s) {
  if (gazebo_dynamics_ready) {
    return {true, RuntimeMode::GAZEBO_DYNAMICS};
  }
  if (std::isfinite(elapsed_s) && std::isfinite(detection_timeout_s) &&
      detection_timeout_s >= 0.0 && elapsed_s >= detection_timeout_s &&
      aede_kinematic_ready) {
    return {true, RuntimeMode::AEDE_KINEMATIC};
  }
  return {};
}

bool ValidWheelVelocities(
    const std::array<double, 4>& velocity_radps) {
  return std::all_of(velocity_radps.begin(), velocity_radps.end(),
                     [](double value) { return std::isfinite(value); });
}

std::pair<double, double> InferTreadSpeeds(
    double body_linear_x_mps, double yaw_rate_radps,
    double effective_icr_half_width_m) {
  if (!std::isfinite(body_linear_x_mps) || !std::isfinite(yaw_rate_radps) ||
      !std::isfinite(effective_icr_half_width_m) ||
      effective_icr_half_width_m <= 0.0) {
    return {0.0, 0.0};
  }
  return {body_linear_x_mps -
              effective_icr_half_width_m * yaw_rate_radps,
          body_linear_x_mps +
              effective_icr_half_width_m * yaw_rate_radps};
}

ModelInertialSummary AggregateModelInertials(
    const std::vector<LinkInertialData>& links) {
  ModelInertialSummary summary;
  if (links.empty()) {
    summary.status = "model contains no body links";
    return summary;
  }

  struct TransformedLink {
    double mass_kg{0.0};
    Vector3 com_m{{0.0, 0.0, 0.0}};
    double yaw_inertia_at_com_kg_m2{0.0};
  };
  std::vector<TransformedLink> transformed;
  transformed.reserve(links.size());
  double total_mass_kg = 0.0;
  Vector3 weighted_com{{0.0, 0.0, 0.0}};

  for (const auto& link : links) {
    if (!std::isfinite(link.mass_kg) || link.mass_kg <= 0.0 ||
        !FiniteVector(link.link_position_in_reference_m) ||
        !FiniteVector(link.com_position_in_link_m) ||
        !std::all_of(link.inertia_kg_m2.begin(), link.inertia_kg_m2.end(),
                     [](double value) { return std::isfinite(value); }) ||
        link.inertia_kg_m2[0] < 0.0 || link.inertia_kg_m2[3] < 0.0 ||
        link.inertia_kg_m2[5] < 0.0) {
      summary.status = "non-finite or non-physical inertial data for link '" +
                       link.link_name + "'";
      return summary;
    }

    Matrix3 reference_from_link{};
    Matrix3 link_from_inertia{};
    if (!QuaternionMatrix(link.link_orientation_in_reference_xyzw,
                          &reference_from_link) ||
        !QuaternionMatrix(link.inertia_orientation_in_link_xyzw,
                          &link_from_inertia)) {
      summary.status = "invalid inertial quaternion for link '" +
                       link.link_name + "'";
      return summary;
    }
    const Vector3 rotated_com =
        Rotate(reference_from_link, link.com_position_in_link_m);
    Vector3 com_in_reference{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
      com_in_reference[axis] =
          link.link_position_in_reference_m[axis] + rotated_com[axis];
    }
    if (!FiniteVector(com_in_reference)) {
      summary.status = "COM transform overflow for link '" + link.link_name +
                       "'";
      return summary;
    }

    const Matrix3 inertia_in_its_frame{{
        {link.inertia_kg_m2[0], link.inertia_kg_m2[1],
         link.inertia_kg_m2[2]},
        {link.inertia_kg_m2[1], link.inertia_kg_m2[3],
         link.inertia_kg_m2[4]},
        {link.inertia_kg_m2[2], link.inertia_kg_m2[4],
         link.inertia_kg_m2[5]}}};
    const Matrix3 reference_from_inertia =
        Multiply(reference_from_link, link_from_inertia);
    const Matrix3 inertia_in_reference =
        Multiply(Multiply(reference_from_inertia, inertia_in_its_frame),
                 Transpose(reference_from_inertia));
    double yaw_inertia = inertia_in_reference[2][2];
    if (!std::isfinite(yaw_inertia) || yaw_inertia < -1.0e-10) {
      summary.status = "invalid rotated yaw inertia for link '" +
                       link.link_name + "'";
      return summary;
    }
    yaw_inertia = std::max(0.0, yaw_inertia);
    transformed.push_back({link.mass_kg, com_in_reference, yaw_inertia});
    total_mass_kg += link.mass_kg;
    for (std::size_t axis = 0; axis < 3; ++axis) {
      weighted_com[axis] += link.mass_kg * com_in_reference[axis];
    }
  }

  if (!std::isfinite(total_mass_kg) || total_mass_kg <= 0.0 ||
      !FiniteVector(weighted_com)) {
    summary.status = "aggregate model mass or weighted COM is invalid";
    return summary;
  }
  Vector3 aggregate_com{};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    aggregate_com[axis] = weighted_com[axis] / total_mass_kg;
  }

  double aggregate_yaw_inertia = 0.0;
  for (const auto& link : transformed) {
    const double dx = link.com_m[0] - aggregate_com[0];
    const double dy = link.com_m[1] - aggregate_com[1];
    aggregate_yaw_inertia += link.yaw_inertia_at_com_kg_m2 +
                             link.mass_kg * (dx * dx + dy * dy);
  }
  if (!std::isfinite(aggregate_yaw_inertia) ||
      aggregate_yaw_inertia <= 0.0) {
    summary.status = "aggregate yaw inertia is not finite and positive";
    return summary;
  }

  summary.total_mass_kg = total_mass_kg;
  summary.com_offset_in_reference_m = aggregate_com;
  summary.yaw_inertia_kg_m2 = aggregate_yaw_inertia;
  summary.link_count = transformed.size();
  summary.valid = true;
  summary.status = "aggregated all model body-link inertials";
  return summary;
}

}  // namespace hexplore_energy
