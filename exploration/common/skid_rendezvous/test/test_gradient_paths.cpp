#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "skid_rendezvous/gradient_paths.hpp"
using namespace skid_rendezvous::gradient_paths;
TEST(GradientPaths, UnknownIsNotFree) {
  TerrainSupport support({});
  EXPECT_EQ(support.rejection({Point(0,0,0),Point(1,0,0)}),"unobserved_corridor");
}
TEST(GradientPaths, MeasuredFloorAndObstaclePriority) {
  std::vector<TerrainPoint> points;
  for (double x=-.5;x<2.;x+=.1) for (double y=-1.;y<1.;y+=.1) points.push_back({x,y,0});
  EXPECT_TRUE(TerrainSupport(points).rejection({Point(0,0,0),Point(1,0,0)}).empty());
  points.push_back({.6,.3,.4});
  EXPECT_EQ(TerrainSupport(points).rejection({Point(0,0,0),Point(1,0,0)}),"observed_obstacle_in_corridor");
}
TEST(GradientPaths, MissingGradientUsesLocalPlannerNotStopOrProbe) {
  auto choice=chooseGuidance({}, {}, {}, false);
  EXPECT_FALSE(choice.guided); EXPECT_EQ(choice.reason,"LOCAL_PLANNER_FALLBACK_invalid_direction");
}
TEST(GradientPaths, CueRanksOnlySuppliedAdmittedRoutes) {
  Route east{"east",10,{Point(0,0,0),Point(2,0,0)},2};
  Route west{"west",10,{Point(0,0,0),Point(-2,0,0)},2};
  auto choice=chooseGuidance({west,east},{0},{1},true);
  EXPECT_TRUE(choice.guided); EXPECT_EQ(choice.route.id,"east");
  EXPECT_FALSE(chooseGuidance({west},{0},{1},true).guided);
}
TEST(GradientPaths, CropUsesActualLatestPositionAndBounds) {
  Route route{"p",10,{Point(0,0,0),Point(4,0,0)},4};
  auto cropped=boundedPrefix(Point(.01,0,0),route,1.);
  EXPECT_LE(cropped.length_m,1.); EXPECT_GE(cropped.points.size(),2u);
  EXPECT_TRUE(localCandidates(Point(0,0,0),{route},13).empty());
  EXPECT_TRUE(localCandidates(Point(0,4,0),{route},10).empty());
}
TEST(GradientPaths, BoundedCueRecordsActualRankingChange) {
  Route east{"east",10,{Point(0,0,0),Point(2,0,0)},2};
  const double angle=.4;
  Route turn{"turn",10,{Point(0,0,0),Point(2*std::cos(angle),2*std::sin(angle),0)},2};
  auto choice=chooseLocalCue({east,turn},Eigen::Vector2d(2,0),{1.5707963267948966},{1},1.);
  EXPECT_TRUE(choice.changed_selection);EXPECT_EQ(choice.baseline_candidate_id,"east");
  EXPECT_EQ(choice.selected_candidate_id,"turn");EXPECT_EQ(choice.scores.size(),2u);
  EXPECT_FALSE(chooseLocalCue({east,turn},Eigen::Vector2d(2,0),{1.5707963267948966},{1},.05).changed_selection);
  EXPECT_FALSE(chooseLocalCue({east,turn},Eigen::Vector2d(2,0),{1.5707963267948966},{1},0).changed_selection);
}
TEST(GradientPaths, CueNeverCreatesRoutesOrOverridesReverseLocalSafety) {
  Route east{"east",10,{Point(0,0,0),Point(2,0,0)},2};
  Route west{"west",10,{Point(0,0,0),Point(-2,0,0)},2};
  const auto choice=chooseLocalCue({west,east},Eigen::Vector2d(2,0),{3.141592653589793},{1},1.);
  EXPECT_FALSE(choice.changed_selection);EXPECT_EQ(choice.selected_candidate_id,"east");
  EXPECT_EQ(choice.scores.size(),1u);
  EXPECT_FALSE(chooseLocalCue({},Eigen::Vector2d(2,0),{0},{1},1).changed_selection);
  EXPECT_FALSE(chooseLocalCue({east},Eigen::Vector2d(2,0),{0},{1},2).changed_selection);
}
TEST(GradientPaths, CueUncertaintyAndTiesCannotInventInfluence) {
  Route a{"a",10,{Point(0,0,0),Point(2,0,0)},2};
  Route b=a;b.id="b";
  const auto choice=chooseLocalCue({b,a},Eigen::Vector2d(2,0),{0,3.141592653589793},{.5,.5},1.);
  EXPECT_FALSE(choice.changed_selection);EXPECT_EQ(choice.baseline_candidate_id,"a");
  EXPECT_EQ(choice.selected_candidate_id,"a");
}
TEST(GradientPaths, RawRanksSafeReverseWithoutMixedCueAttenuation) {
  Route east{"east",10,{Point(0,0,0),Point(2,0,0)},2};
  Route west{"west",10,{Point(0,0,0),Point(-2,0,0)},2};
  const auto raw=chooseLocalRaw({east,west},Eigen::Vector2d(2,0),Eigen::Vector2d(-.001,0));
  EXPECT_TRUE(raw.changed_selection);EXPECT_EQ(raw.baseline_candidate_id,"east");
  EXPECT_EQ(raw.selected_candidate_id,"west");ASSERT_EQ(raw.scores.size(),2u);
  EXPECT_DOUBLE_EQ(raw.scores[0].cue_contribution,-2.);
  EXPECT_DOUBLE_EQ(raw.scores[1].cue_contribution,2.);
  EXPECT_DOUBLE_EQ(raw.cue_weight,2.);
  // Magnitude and statistical confidence do not reweight a raw direction.
  EXPECT_EQ(chooseLocalRaw({east,west},Eigen::Vector2d(2,0),Eigen::Vector2d(-100,0)).selected_candidate_id,"west");
  EXPECT_FALSE(chooseLocalCue({east,west},Eigen::Vector2d(2,0),{3.141592653589793},{1},1.).changed_selection);
}
TEST(GradientPaths, RawInvalidZeroOrWrongFixedWeightFallsBackWithoutNewRoute) {
  Route east{"east",10,{Point(0,0,0),Point(2,0,0)},2};
  EXPECT_FALSE(chooseLocalRaw({east},Eigen::Vector2d(2,0),Eigen::Vector2d::Zero()).changed_selection);
  EXPECT_TRUE(chooseLocalRaw({east},Eigen::Vector2d(2,0),Eigen::Vector2d::Zero()).scores.empty());
  EXPECT_TRUE(chooseLocalRaw({east},Eigen::Vector2d(2,0),Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(),0)).scores.empty());
  EXPECT_TRUE(chooseLocalRaw({east},Eigen::Vector2d(2,0),Eigen::Vector2d(1,0),1.).scores.empty());
  EXPECT_TRUE(chooseLocalRaw({},Eigen::Vector2d(2,0),Eigen::Vector2d(1,0)).scores.empty());
  EXPECT_FALSE(chooseLocalRaw({east},Eigen::Vector2d(2,0),Eigen::Vector2d(1,0)).changed_selection);
}
TEST(GradientPaths, RawTiesAndMalformedRoutesDoNotInventInfluence) {
  Route a{"a",10,{Point(0,0,0),Point(2,0,0)},2};Route b=a;b.id="b";
  const auto tie=chooseLocalRaw({b,a},Eigen::Vector2d(2,0),Eigen::Vector2d(0,1));
  EXPECT_FALSE(tie.changed_selection);EXPECT_EQ(tie.selected_candidate_id,"a");
  Route bad=a;bad.id="bad";bad.points.insert(bad.points.begin()+1,Point(0,std::numeric_limits<double>::infinity(),0));
  EXPECT_TRUE(chooseLocalRaw({bad},Eigen::Vector2d(2,0),Eigen::Vector2d(1,0)).scores.empty());
}
