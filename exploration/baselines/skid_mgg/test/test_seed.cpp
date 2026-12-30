// MGGPlanner.patch: the samplers' seeds come from PlanningParams/seed (setPlannerRandomSeed); -1 = std::random_device.
#include <gtest/gtest.h>
#include <ros/ros.h>

#include <vector>

#include <mgg_planner_common/random_sampler.h>

namespace {

const char* kNs = "/test_seed/Sampler";

void setAxis(const std::string& axis, double lo, double hi) {
  ros::param::set(std::string(kNs) + "/" + axis + "/pdf_type", std::string("kUniform"));
  ros::param::set(std::string(kNs) + "/" + axis + "/sample_mode", std::string("kManual"));
  ros::param::set(std::string(kNs) + "/" + axis + "/min_val", lo);
  ros::param::set(std::string(kNs) + "/" + axis + "/max_val", hi);
}

// The first n samples of a fresh sampler after setPlannerRandomSeed(seed, stream).
std::vector<StateVec> draw(long long seed, int stream, int n) {
  setPlannerRandomSeed(seed, stream);
  RandomSampler sampler;
  EXPECT_TRUE(sampler.loadParams(kNs));
  Eigen::Vector3d no_rotation(0.0, 0.0, 0.0);
  sampler.setRotation(no_rotation);  // the planner sets it through setParams; unset it is uninitialised
  Eigen::Vector3d lo(-10.0, -10.0, -1.0), hi(10.0, 10.0, 1.0);
  sampler.setBound(lo, hi);  // resets the sampler: its generators take their seeds here
  StateVec current(0.0, 0.0, 0.0, 0.0), s;
  std::vector<StateVec> out;
  for (int i = 0; i < n; ++i) {
    sampler.generate(current, s);
    out.push_back(s);
  }
  return out;
}

bool same(const std::vector<StateVec>& a, const std::vector<StateVec>& b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i)
    if ((a[i] - b[i]).norm() > 0.0) return false;
  return true;
}

}  // namespace

TEST(Seed, SeedSourceRepeats) {
  setPlannerRandomSeed(103, 1);
  std::vector<unsigned int> a, b;
  for (int i = 0; i < 8; ++i) a.push_back(nextPlannerRandomSeed());
  setPlannerRandomSeed(103, 1);
  for (int i = 0; i < 8; ++i) b.push_back(nextPlannerRandomSeed());
  EXPECT_EQ(a, b);
}

TEST(Seed, SameSeedSameSamples) {
  EXPECT_TRUE(same(draw(103, 1, 50), draw(103, 1, 50)));
}

TEST(Seed, OtherSeedOrRobotOtherSamples) {
  const auto base = draw(103, 1, 50);
  EXPECT_FALSE(same(base, draw(104, 1, 50)));
  EXPECT_FALSE(same(base, draw(103, 2, 50)));
}

TEST(Seed, RandomDeviceDiffers) {
  // seed -1: upstream behaviour, a new std::random_device seed at every reset
  EXPECT_FALSE(same(draw(-1, 1, 50), draw(-1, 1, 50)));
}

TEST(Seed, SamplesWithinBounds) {
  for (const auto& s : draw(7, 3, 200)) {
    EXPECT_GE(s[0], -10.0);
    EXPECT_LE(s[0], 10.0);
    EXPECT_GE(s[2], -1.0);
    EXPECT_LE(s[2], 1.0);
  }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_seed");
  ros::NodeHandle nh;
  setAxis("X", -10.0, 10.0);
  setAxis("Y", -10.0, 10.0);
  setAxis("Z", -1.0, 1.0);
  setAxis("Heading", -3.14159, 3.14159);
  return RUN_ALL_TESTS();
}
