#include "hexplore_energy/exploration_assignment_ledger.hpp"

#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace hexplore_energy {
namespace {

ExplorationTaskIds Ids(std::vector<std::string> cells,
                       std::vector<std::string> viewpoints,
                       std::vector<std::string> tasks) {
  ExplorationTaskIds ids;
  ids.cell_ids = std::move(cells);
  ids.viewpoint_ids = std::move(viewpoints);
  ids.task_ids = std::move(tasks);
  return ids;
}

TEST(ExplorationAssignmentLedgerTest,
     SetIsIdempotentByGenerationAndRejectsConflictsAndStaleUpdates) {
  ExplorationAssignmentLedger ledger("robot1");

  const auto applied = ledger.setAssignment(
      7, Ids({"cell_b", "cell_a"}, {"view_a"}, {"task_b", "task_a"}));
  ASSERT_TRUE(applied.accepted);
  EXPECT_TRUE(applied.changed);
  EXPECT_EQ(applied.assignment.generation, 7U);
  EXPECT_EQ(applied.assignment.unfinished.cell_ids,
            (std::vector<std::string>{"cell_a", "cell_b"}));

  const auto replay = ledger.setAssignment(
      7, Ids({"cell_a", "cell_b"}, {"view_a"}, {"task_a", "task_b"}));
  EXPECT_TRUE(replay.accepted);
  EXPECT_FALSE(replay.changed);

  const auto conflicting = ledger.setAssignment(
      7, Ids({"cell_a"}, {"view_a"}, {"task_a", "task_b"}));
  EXPECT_FALSE(conflicting.accepted);
  EXPECT_EQ(ledger.assignment().unfinished.cell_ids,
            (std::vector<std::string>{"cell_a", "cell_b"}));

  const auto stale = ledger.setAssignment(6, Ids({}, {}, {"old"}));
  EXPECT_FALSE(stale.accepted);
  EXPECT_EQ(ledger.assignment().generation, 7U);

  const auto duplicate = ledger.setAssignment(
      8, Ids({}, {"view", "view"}, {}));
  EXPECT_FALSE(duplicate.accepted);
  EXPECT_EQ(ledger.assignment().generation, 7U);
}

TEST(ExplorationAssignmentLedgerTest,
     RelayRejectsInvalidContextGenerationTargetAndSubsetWithoutMutation) {
  ExplorationAssignmentLedger ledger("robot1");
  ASSERT_TRUE(ledger
                  .setAssignment(
                      12, Ids({"cell1", "cell2"}, {"view1"},
                              {"task1", "task2"}))
                  .accepted);
  const auto initial = ledger.assignment();

  EXPECT_FALSE(ledger
                   .acknowledgeRelay(12, "robot2", Ids({}, {}, {"task1"}),
                                     false)
                   .accepted);
  EXPECT_FALSE(ledger
                   .acknowledgeRelay(11, "robot2", Ids({}, {}, {"task1"}),
                                     true)
                   .accepted);
  EXPECT_FALSE(ledger
                   .acknowledgeRelay(12, "   ", Ids({}, {}, {"task1"}),
                                     true)
                   .accepted);
  EXPECT_FALSE(ledger
                   .acknowledgeRelay(12, "robot1", Ids({}, {}, {"task1"}),
                                     true)
                   .accepted);
  EXPECT_FALSE(ledger
                   .acknowledgeRelay(
                       12, "robot2", Ids({}, {}, {"task1", "task1"}), true)
                   .accepted);
  EXPECT_FALSE(ledger
                   .acknowledgeRelay(12, "robot2", Ids({}, {}, {"unknown"}),
                                     true)
                   .accepted);
  EXPECT_FALSE(
      ledger.acknowledgeRelay(12, "robot2", Ids({}, {}, {}), true).accepted);

  EXPECT_EQ(ledger.assignment().generation, initial.generation);
  EXPECT_TRUE(ledger.assignment().unfinished == initial.unfinished);
  EXPECT_FALSE(ledger.lastAcknowledgement().valid);
}

TEST(ExplorationAssignmentLedgerTest,
     RelayRemovesOnlyExactSourceSubsetAndRecordsAuditSnapshot) {
  ExplorationAssignmentLedger ledger("robot1");
  ASSERT_TRUE(ledger
                  .setAssignment(
                      30, Ids({"cell1", "cell2"}, {"view1", "view2"},
                              {"task1", "task2"}))
                  .accepted);

  const auto result = ledger.acknowledgeRelay(
      30, "robot2", Ids({"cell2"}, {"view1"}, {"task2"}), true);
  ASSERT_TRUE(result.accepted);
  EXPECT_EQ(result.assignment.generation, 31U);
  EXPECT_EQ(result.assignment.unfinished.cell_ids,
            (std::vector<std::string>{"cell1"}));
  EXPECT_EQ(result.assignment.unfinished.viewpoint_ids,
            (std::vector<std::string>{"view2"}));
  EXPECT_EQ(result.assignment.unfinished.task_ids,
            (std::vector<std::string>{"task1"}));

  const auto& acknowledgement = ledger.lastAcknowledgement();
  ASSERT_TRUE(acknowledgement.valid);
  EXPECT_EQ(acknowledgement.target_robot_id, "robot2");
  EXPECT_EQ(acknowledgement.source_generation, 30U);
  EXPECT_EQ(acknowledgement.resulting_generation, 31U);
  EXPECT_EQ(acknowledgement.relayed.cell_ids,
            (std::vector<std::string>{"cell2"}));
  EXPECT_EQ(acknowledgement.relayed.viewpoint_ids,
            (std::vector<std::string>{"view1"}));
  EXPECT_EQ(acknowledgement.relayed.task_ids,
            (std::vector<std::string>{"task2"}));

  // A retry carries the now-stale source generation and cannot remove more.
  EXPECT_FALSE(ledger
                   .acknowledgeRelay(
                       30, "robot2", Ids({"cell2"}, {}, {}), true)
                   .accepted);
  EXPECT_EQ(ledger.assignment().generation, 31U);
  EXPECT_EQ(ledger.assignment().unfinished.cell_ids,
            (std::vector<std::string>{"cell1"}));
}

TEST(ExplorationAssignmentLedgerTest,
     ScoutOneRelayCannotMutateScoutTwoOrScoutThreeLedgers) {
  ExplorationAssignmentLedger robot1("robot1");
  ExplorationAssignmentLedger robot2("robot2");
  ExplorationAssignmentLedger robot3("robot3");
  ASSERT_TRUE(robot1.setAssignment(1, Ids({}, {}, {"one_a", "one_b"})).accepted);
  ASSERT_TRUE(robot2.setAssignment(8, Ids({}, {}, {"two_a"})).accepted);
  ASSERT_TRUE(robot3.setAssignment(15, Ids({}, {}, {"three_a"})).accepted);
  const auto robot2_before = robot2.assignment();
  const auto robot3_before = robot3.assignment();

  ASSERT_TRUE(
      robot1
          .acknowledgeRelay(1, "robot2", Ids({}, {}, {"one_a"}), true)
          .accepted);

  EXPECT_EQ(robot1.assignment().generation, 2U);
  EXPECT_EQ(robot1.assignment().unfinished.task_ids,
            (std::vector<std::string>{"one_b"}));
  EXPECT_EQ(robot2.assignment().generation, robot2_before.generation);
  EXPECT_TRUE(robot2.assignment().unfinished == robot2_before.unfinished);
  EXPECT_EQ(robot3.assignment().generation, robot3_before.generation);
  EXPECT_TRUE(robot3.assignment().unfinished == robot3_before.unfinished);
}

TEST(ExplorationAssignmentLedgerTest, GenerationOverflowFailsWithoutMutation) {
  ExplorationAssignmentLedger ledger("robot1");
  const auto maximum = std::numeric_limits<std::uint64_t>::max();
  ASSERT_TRUE(ledger.setAssignment(maximum, Ids({}, {}, {"task"})).accepted);
  EXPECT_FALSE(
      ledger.acknowledgeRelay(maximum, "robot2", Ids({}, {}, {"task"}), true)
          .accepted);
  EXPECT_EQ(ledger.assignment().generation, maximum);
  EXPECT_EQ(ledger.assignment().unfinished.task_ids,
            (std::vector<std::string>{"task"}));
}

}  // namespace
}  // namespace hexplore_energy
