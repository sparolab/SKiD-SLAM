#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace hexplore_energy {

// Cell, viewpoint, and opaque task identifiers are kept in separate typed
// sets. The energy layer does not interpret planner identifiers or choose a
// destination robot.
struct ExplorationTaskIds {
  std::vector<std::string> cell_ids;
  std::vector<std::string> viewpoint_ids;
  std::vector<std::string> task_ids;

  [[nodiscard]] bool empty() const noexcept;
  [[nodiscard]] bool operator==(const ExplorationTaskIds& other) const
      noexcept;
};

struct ExplorationAssignmentSnapshot {
  bool initialized{false};
  std::uint64_t generation{0};
  ExplorationTaskIds unfinished;
};

struct AssignmentUpdateResult {
  bool accepted{false};
  bool changed{false};
  std::string message;
  ExplorationAssignmentSnapshot assignment;
};

struct RelayAcknowledgementSnapshot {
  bool valid{false};
  std::string target_robot_id;
  std::uint64_t source_generation{0};
  std::uint64_t resulting_generation{0};
  ExplorationTaskIds relayed;
};

struct RelayAcknowledgementResult {
  bool accepted{false};
  std::string message;
  ExplorationAssignmentSnapshot assignment;
};

// A per-robot, transport-only assignment ledger. It deliberately performs no
// allocation, optimization, target mutation, or planner-ID interpretation.
// ROS owns one instance inside each robot namespace.
class ExplorationAssignmentLedger {
 public:
  explicit ExplorationAssignmentLedger(std::string robot_id);

  // A newer generation replaces the complete assignment. Repeating the same
  // generation with the same typed ID sets is accepted without changing
  // state; a conflicting same-generation or older update is rejected.
  [[nodiscard]] AssignmentUpdateResult setAssignment(
      std::uint64_t generation, ExplorationTaskIds unfinished);

  // A successful acknowledgement removes exactly the supplied typed subset
  // from this source ledger and increments its generation. It never contacts
  // or mutates target_robot_id. The caller must establish repair_active from
  // this robot's RETURNING_TO_CHARGER/CRITICAL_STOP mission mode.
  [[nodiscard]] RelayAcknowledgementResult acknowledgeRelay(
      std::uint64_t expected_source_generation,
      const std::string& target_robot_id, ExplorationTaskIds relayed,
      bool repair_active);

  [[nodiscard]] const std::string& robotId() const noexcept {
    return robot_id_;
  }
  [[nodiscard]] const ExplorationAssignmentSnapshot& assignment() const
      noexcept {
    return assignment_;
  }
  [[nodiscard]] const RelayAcknowledgementSnapshot& lastAcknowledgement()
      const noexcept {
    return last_acknowledgement_;
  }

 private:
  std::string robot_id_;
  ExplorationAssignmentSnapshot assignment_;
  RelayAcknowledgementSnapshot last_acknowledgement_;
};

}  // namespace hexplore_energy
