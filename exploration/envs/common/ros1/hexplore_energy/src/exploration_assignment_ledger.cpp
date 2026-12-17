#include "hexplore_energy/exploration_assignment_ledger.hpp"

#include <algorithm>
#include <cctype>
#include <iterator>
#include <limits>
#include <set>
#include <utility>

namespace hexplore_energy {
namespace {

bool HasVisibleCharacter(const std::string& value) {
  return std::any_of(value.begin(), value.end(), [](unsigned char character) {
    return !std::isspace(character);
  });
}

bool NormalizeIdSet(std::vector<std::string>* ids) {
  if (ids == nullptr) return false;
  if (std::any_of(ids->begin(), ids->end(), [](const std::string& id) {
        return !HasVisibleCharacter(id);
      })) {
    return false;
  }
  std::sort(ids->begin(), ids->end());
  return std::adjacent_find(ids->begin(), ids->end()) == ids->end();
}

bool NormalizeTaskIds(ExplorationTaskIds* ids) {
  return ids != nullptr && NormalizeIdSet(&ids->cell_ids) &&
         NormalizeIdSet(&ids->viewpoint_ids) &&
         NormalizeIdSet(&ids->task_ids);
}

bool IsSubset(const std::vector<std::string>& subset,
              const std::vector<std::string>& values) {
  return std::includes(values.begin(), values.end(), subset.begin(),
                       subset.end());
}

bool IsSubset(const ExplorationTaskIds& subset,
              const ExplorationTaskIds& values) {
  return IsSubset(subset.cell_ids, values.cell_ids) &&
         IsSubset(subset.viewpoint_ids, values.viewpoint_ids) &&
         IsSubset(subset.task_ids, values.task_ids);
}

void RemoveSubset(const std::vector<std::string>& subset,
                  std::vector<std::string>* values) {
  std::vector<std::string> remaining;
  remaining.reserve(values->size() - subset.size());
  std::set_difference(values->begin(), values->end(), subset.begin(),
                      subset.end(), std::back_inserter(remaining));
  *values = std::move(remaining);
}

void RemoveSubset(const ExplorationTaskIds& subset,
                  ExplorationTaskIds* values) {
  RemoveSubset(subset.cell_ids, &values->cell_ids);
  RemoveSubset(subset.viewpoint_ids, &values->viewpoint_ids);
  RemoveSubset(subset.task_ids, &values->task_ids);
}

}  // namespace

bool ExplorationTaskIds::empty() const noexcept {
  return cell_ids.empty() && viewpoint_ids.empty() && task_ids.empty();
}

bool ExplorationTaskIds::operator==(
    const ExplorationTaskIds& other) const noexcept {
  return cell_ids == other.cell_ids && viewpoint_ids == other.viewpoint_ids &&
         task_ids == other.task_ids;
}

ExplorationAssignmentLedger::ExplorationAssignmentLedger(std::string robot_id)
    : robot_id_(std::move(robot_id)) {}

AssignmentUpdateResult ExplorationAssignmentLedger::setAssignment(
    std::uint64_t generation, ExplorationTaskIds unfinished) {
  AssignmentUpdateResult result;
  if (!NormalizeTaskIds(&unfinished)) {
    result.message =
        "assignment IDs must be non-empty and unique within each ID type";
    result.assignment = assignment_;
    return result;
  }

  if (assignment_.initialized && generation < assignment_.generation) {
    result.message = "stale assignment generation";
    result.assignment = assignment_;
    return result;
  }
  if (assignment_.initialized && generation == assignment_.generation) {
    if (!(unfinished == assignment_.unfinished)) {
      result.message = "conflicting payload for existing assignment generation";
      result.assignment = assignment_;
      return result;
    }
    result.accepted = true;
    result.message = "assignment already applied (idempotent replay)";
    result.assignment = assignment_;
    return result;
  }

  assignment_.initialized = true;
  assignment_.generation = generation;
  assignment_.unfinished = std::move(unfinished);
  result.accepted = true;
  result.changed = true;
  result.message = "assignment replaced";
  result.assignment = assignment_;
  return result;
}

RelayAcknowledgementResult ExplorationAssignmentLedger::acknowledgeRelay(
    std::uint64_t expected_source_generation,
    const std::string& target_robot_id, ExplorationTaskIds relayed,
    bool repair_active) {
  RelayAcknowledgementResult result;
  if (!repair_active) {
    result.message =
        "relay acknowledgement is allowed only during RETURNING_TO_CHARGER "
        "or CRITICAL_STOP repair";
    result.assignment = assignment_;
    return result;
  }
  if (!HasVisibleCharacter(target_robot_id)) {
    result.message = "target robot ID must not be empty";
    result.assignment = assignment_;
    return result;
  }
  if (target_robot_id == robot_id_) {
    result.message = "target robot must differ from source robot";
    result.assignment = assignment_;
    return result;
  }
  if (!NormalizeTaskIds(&relayed)) {
    result.message =
        "relay IDs must be non-empty and unique within each ID type";
    result.assignment = assignment_;
    return result;
  }
  if (relayed.empty()) {
    result.message = "relay acknowledgement subset must not be empty";
    result.assignment = assignment_;
    return result;
  }
  if (!assignment_.initialized ||
      expected_source_generation != assignment_.generation) {
    result.message = "wrong or stale source assignment generation";
    result.assignment = assignment_;
    return result;
  }
  if (!IsSubset(relayed, assignment_.unfinished)) {
    result.message = "relay acknowledgement contains unknown source IDs";
    result.assignment = assignment_;
    return result;
  }
  if (assignment_.generation ==
      std::numeric_limits<std::uint64_t>::max()) {
    result.message = "source assignment generation is exhausted";
    result.assignment = assignment_;
    return result;
  }

  const std::uint64_t acknowledged_generation = assignment_.generation;
  RemoveSubset(relayed, &assignment_.unfinished);
  ++assignment_.generation;
  last_acknowledgement_.valid = true;
  last_acknowledgement_.target_robot_id = target_robot_id;
  last_acknowledgement_.source_generation = acknowledged_generation;
  last_acknowledgement_.resulting_generation = assignment_.generation;
  last_acknowledgement_.relayed = std::move(relayed);

  result.accepted = true;
  result.message =
      "source subset acknowledged and removed; target assignment is unchanged";
  result.assignment = assignment_;
  return result;
}

}  // namespace hexplore_energy
