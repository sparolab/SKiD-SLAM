#include "skid_rendezvous/experiment_controls.hpp"
#include <gtest/gtest.h>
#include <limits>
using skid_rendezvous::ExperimentControls;

TEST(ExperimentControls, DefaultPreservesObservationAndSafetyPolicies) {
  ExperimentControls c;c.validate();
  EXPECT_TRUE(c.guidanceAllowed(true));EXPECT_FALSE(c.hold("robot1",1.));
  for(const auto& mode:{"LOCAL_PLANNER","OBSERVE","REOBSERVE","WAIT_NATIVE","STOPPED","COMPLETE"})
    EXPECT_EQ(mode,c.motionMode(mode));
  for(const auto& mode:{"WAIT_RESULT","WAIT_RELATION","WAIT_MAP"})EXPECT_EQ("LOCAL_PLANNER",c.motionMode(mode));
}
TEST(ExperimentControls, BaselineNavigatesDuringRegistration) {
  ExperimentControls c;c.gradient_guidance_enabled=false;c.active_observation_enabled=false;
  EXPECT_FALSE(c.guidanceAllowed(false));EXPECT_FALSE(c.guidanceAllowed(true));
  for(const auto& mode:{"OBSERVE","REOBSERVE","WAIT_NATIVE","CONTINUE_SEGMENT"})EXPECT_EQ("LOCAL_PLANNER",c.motionMode(mode));
  for(const auto& mode:{"WAIT_RESULT","WAIT_RELATION","WAIT_MAP"})EXPECT_EQ("LOCAL_PLANNER",c.motionMode(mode));
  for(const auto& mode:{"STOPPED","COMPLETE"})EXPECT_EQ(mode,c.motionMode(mode));
}
TEST(ExperimentControls, CandidateEndsPreOverlapGuidanceOnly) {
  ExperimentControls c;c.pre_overlap_guidance_only=true;
  EXPECT_TRUE(c.guidanceAllowed(false));EXPECT_FALSE(c.guidanceAllowed(true));
  c.pre_overlap_guidance_only=false;EXPECT_TRUE(c.guidanceAllowed(true));
}
TEST(ExperimentControls, DualCueAfterCommonCandidatePreservesActiveAndSafetyModes) {
  ExperimentControls c;c.pre_overlap_guidance_only=false;
  c.gradient_guidance_enabled=true;c.active_observation_enabled=true;
  c.stop_on_first_merged_map=true;c.validate();
  EXPECT_TRUE(c.guidanceAllowed(false));EXPECT_TRUE(c.guidanceAllowed(true));
  // Eligibility is not a policy-mode override: the node still uses it only
  // in its existing LOCAL_PLANNER/CONTINUE_SEGMENT guidance branches.
  for(const auto& mode:{"LOCAL_PLANNER","OBSERVE","REOBSERVE","WAIT_NATIVE","CONTINUE_SEGMENT",
                       "STOPPED","COMPLETE"})
    EXPECT_EQ(mode,c.motionMode(mode));
  for(const auto& mode:{"WAIT_RESULT","WAIT_RELATION","WAIT_MAP"})EXPECT_EQ("LOCAL_PLANNER",c.motionMode(mode));
  c.gradient_guidance_enabled=false;
  EXPECT_FALSE(c.guidanceAllowed(false));EXPECT_FALSE(c.guidanceAllowed(true));
}
TEST(ExperimentControls, ControlledHoldIsRobotSpecificAndFinite) {
  ExperimentControls c;c.startup_hold_s=3;c.stationary_robot_id="robot2";c.stationary_hold_until_s=120;c.validate();
  EXPECT_TRUE(c.hold("robot1",2.));EXPECT_FALSE(c.hold("robot1",3.));
  EXPECT_TRUE(c.hold("robot2",119.9));EXPECT_FALSE(c.hold("robot2",120.));
}
TEST(ExperimentControls, StartupHoldWaitsForBothLocalPoses) {
  ExperimentControls c;c.startup_hold_s=3;
  EXPECT_TRUE(c.hold("robot1",20.,std::nullopt));
  EXPECT_TRUE(c.hold("robot2",21.,20.));
  EXPECT_FALSE(c.hold("robot1",23.,20.));
  c.startup_hold_s=0;EXPECT_FALSE(c.hold("robot1",1.,std::nullopt));
}
TEST(ExperimentControls, DiagnosticContinuationDoesNotSuppressSafety) {
  ExperimentControls c;c.stop_on_first_merged_map=false;
  EXPECT_EQ("LOCAL_PLANNER",c.motionMode("COMPLETE"));EXPECT_EQ("STOPPED",c.motionMode("STOPPED"));
}
TEST(ExperimentControls, GradientOnlyPremergeDoesNotYieldToCommonCandidate) {
  ExperimentControls c;c.gradient_only_premerge=true;c.gradient_estimator="grid";
  c.stop_on_first_merged_map=false;c.validate();
  EXPECT_TRUE(c.gradientOnlyActive(false));
  EXPECT_EQ("PRE_MERGE_GRADIENT_ONLY",c.explorationPhase(false));
  EXPECT_FALSE(c.guidanceAllowed(false));EXPECT_FALSE(c.guidanceAllowed(true));
  EXPECT_FALSE(c.observationOverrideAllowed());
  EXPECT_TRUE(c.observationBudgetActive(false));
  for(const auto& mode:{"LOCAL_PLANNER","OBSERVE","REOBSERVE","WAIT_NATIVE","CONTINUE_SEGMENT",
                       "WAIT_RESULT","WAIT_RELATION","WAIT_MAP"})
    EXPECT_EQ("LOCAL_PLANNER",c.motionMode(mode));
  EXPECT_EQ("STOPPED",c.motionMode("STOPPED"));
}
TEST(ExperimentControls, VerifiedMergeReleasesOnlyFulfilledObservationBudget) {
  ExperimentControls c;c.gradient_only_premerge=true;c.gradient_estimator="grid";
  c.stop_on_first_merged_map=false;c.validate();
  EXPECT_FALSE(c.gradientOnlyActive(true));
  EXPECT_EQ("POST_MERGE_LOCAL",c.explorationPhase(true));
  EXPECT_FALSE(c.observationBudgetActive(true));EXPECT_EQ("LOCAL_PLANNER",c.motionMode("COMPLETE"));
  EXPECT_EQ("STOPPED",c.motionMode("STOPPED"));
  // Existing diagnostic continuation retains its previous budget contract.
  c.gradient_only_premerge=false;
  EXPECT_TRUE(c.observationBudgetActive(true));EXPECT_TRUE(c.explorationPhase(true).empty());
}
TEST(ExperimentControls, GradientOnlyRejectsConflictingCompletionAndStationaryModes) {
  ExperimentControls c;c.gradient_only_premerge=true;c.gradient_estimator="grid";
  EXPECT_THROW(c.validate(),std::invalid_argument);
  c.stop_on_first_merged_map=false;EXPECT_NO_THROW(c.validate());
  c.gradient_estimator="gls";EXPECT_THROW(c.validate(),std::invalid_argument);
  c.gradient_estimator="grid";c.stationary_robot_id="robot2";
  EXPECT_THROW(c.validate(),std::invalid_argument);
}
TEST(ExperimentControls, InvalidParametersFailClosed) {
  ExperimentControls c;c.gradient_estimator="range";EXPECT_THROW(c.validate(),std::invalid_argument);
  c.gradient_estimator="grid";c.stationary_hold_until_s=10;EXPECT_THROW(c.validate(),std::invalid_argument);
  c.stationary_robot_id="robot3";EXPECT_THROW(c.validate(),std::invalid_argument);
  c.stationary_robot_id="robot2";c.startup_hold_s=std::numeric_limits<double>::infinity();EXPECT_THROW(c.validate(),std::invalid_argument);
}
TEST(ExperimentControls, UntilMergedDisablesOnlyExperimentBudgetDeadlines) {
  ExperimentControls c;c.gradient_only_premerge=true;c.gradient_estimator="grid";
  c.run_until_merged=true;c.stop_on_first_merged_map=true;c.validate();
  EXPECT_FALSE(c.observationBudgetActive(false));EXPECT_FALSE(c.observationBudgetActive(true));
  EXPECT_FALSE(c.mapWaitDeadlineReached(1000000.,1.,false));
  EXPECT_TRUE(c.gradientOnlyActive(false));EXPECT_FALSE(c.gradientOnlyActive(true));
  EXPECT_EQ("COMPLETE",c.motionMode("COMPLETE"));
  for(const auto& mode:{"WAIT_RESULT","WAIT_RELATION","WAIT_MAP"})EXPECT_EQ("LOCAL_PLANNER",c.motionMode(mode));
  EXPECT_EQ("STOPPED",c.motionMode("STOPPED"));
  c.run_until_merged=false;c.stop_on_first_merged_map=false;c.validate();
  EXPECT_TRUE(c.observationBudgetActive(false));
  EXPECT_FALSE(c.mapWaitDeadlineReached(11.,1.,false));
  EXPECT_TRUE(c.mapWaitDeadlineReached(11.001,1.,false));
  EXPECT_FALSE(c.mapWaitDeadlineReached(1000000.,1.,true));
}
TEST(ExperimentControls, UntilMergedCannotSilentlyAffectOlderModesOrContinueAfterMerge) {
  ExperimentControls c;c.run_until_merged=true;
  EXPECT_THROW(c.validate(),std::invalid_argument);
  c.gradient_only_premerge=true;c.gradient_estimator="grid";EXPECT_NO_THROW(c.validate());
  c.stop_on_first_merged_map=false;EXPECT_THROW(c.validate(),std::invalid_argument);
}
