#include "hexplore_energy/stop_arbiter.hpp"

#include <limits>

#include <gtest/gtest.h>

namespace hexplore_energy {
namespace {

TEST(StopArbiterTest, MaximumFreshValidRequestWins) {
  StopArbiterConfig config;
  config.inputs[static_cast<std::size_t>(StopInputSource::Existing)].timeout_s =
      1.0;
  config.inputs[static_cast<std::size_t>(StopInputSource::Battery)].timeout_s =
      1.0;
  auto& operator_policy =
      config.inputs[static_cast<std::size_t>(StopInputSource::Operator)];
  operator_policy.enabled = true;
  operator_policy.timeout_s = 1.0;

  StopArbiter arbiter(config);
  EXPECT_TRUE(arbiter.update(StopInputSource::Existing, 1, 10.0));
  EXPECT_TRUE(arbiter.update(StopInputSource::Battery, 0, 10.0));
  EXPECT_TRUE(arbiter.update(StopInputSource::Operator, 2, 10.0));

  const auto result = arbiter.evaluate(10.25);
  EXPECT_EQ(result.final_stop, 2);
  EXPECT_FALSE(result.any_stale);
  for (const auto& input : result.inputs) {
    EXPECT_TRUE(input.valid);
  }
}

TEST(StopArbiterTest, LevelsAreSaturatedToPathFollowerRange) {
  StopArbiter arbiter;
  ASSERT_TRUE(arbiter.update(StopInputSource::Existing, -8, 2.0));
  EXPECT_EQ(arbiter.evaluate(2.0).final_stop, 0);

  ASSERT_TRUE(arbiter.update(StopInputSource::Existing, 42, 3.0));
  EXPECT_EQ(arbiter.evaluate(3.0).final_stop, 2);
}

TEST(StopArbiterTest, StaleInputCanBeIgnoredDeterministically) {
  StopArbiterConfig config;
  auto& existing =
      config.inputs[static_cast<std::size_t>(StopInputSource::Existing)];
  existing.timeout_s = 0.5;
  existing.stale_policy = StaleStopPolicy::Ignore;
  auto& battery =
      config.inputs[static_cast<std::size_t>(StopInputSource::Battery)];
  battery.timeout_s = 5.0;
  battery.stale_policy = StaleStopPolicy::Ignore;

  StopArbiter arbiter(config);
  ASSERT_TRUE(arbiter.update(StopInputSource::Existing, 2, 1.0));
  ASSERT_TRUE(arbiter.update(StopInputSource::Battery, 1, 2.0));

  const auto result = arbiter.evaluate(2.0);
  EXPECT_TRUE(result.any_stale);
  EXPECT_TRUE(result.inputs[static_cast<std::size_t>(StopInputSource::Existing)]
                  .stale);
  EXPECT_EQ(result.inputs[static_cast<std::size_t>(StopInputSource::Existing)]
                .contributed_level,
            0);
  EXPECT_EQ(result.final_stop, 1);
}

TEST(StopArbiterTest, StaleBatterySignalFailsClosedByDefault) {
  StopArbiter arbiter;
  ASSERT_TRUE(arbiter.update(StopInputSource::Battery, 0, 5.0));

  const auto fresh = arbiter.evaluate(5.5);
  EXPECT_EQ(fresh.final_stop, 0);
  EXPECT_FALSE(fresh.any_stale);

  const auto stale = arbiter.evaluate(6.01);
  EXPECT_TRUE(stale.any_stale);
  EXPECT_EQ(stale.final_stop, 2);
}

TEST(StopArbiterTest, FutureStampAfterSimulationResetIsStale) {
  StopArbiterConfig config;
  auto& battery =
      config.inputs[static_cast<std::size_t>(StopInputSource::Battery)];
  battery.timeout_s = 5.0;
  battery.stale_policy = StaleStopPolicy::FullStop;

  StopArbiter arbiter(config);
  ASSERT_TRUE(arbiter.update(StopInputSource::Battery, 0, 100.0));
  const auto result = arbiter.evaluate(0.0);
  EXPECT_TRUE(result.any_stale);
  EXPECT_EQ(result.final_stop, 2);
}

TEST(StopArbiterTest, MissingRequiredInputCanFailSafe) {
  StopArbiterConfig config;
  auto& battery =
      config.inputs[static_cast<std::size_t>(StopInputSource::Battery)];
  battery.fail_safe_when_missing = true;

  StopArbiter arbiter(config);
  EXPECT_EQ(arbiter.evaluate(0.0).final_stop, 2);
  ASSERT_TRUE(arbiter.update(StopInputSource::Battery, 0, 0.0));
  EXPECT_EQ(arbiter.evaluate(0.0).final_stop, 0);

  arbiter.clear(StopInputSource::Battery);
  EXPECT_EQ(arbiter.evaluate(0.0).final_stop, 2);
}

TEST(StopArbiterTest, RejectsNonFiniteTimestampsAndDisabledSources) {
  StopArbiter arbiter;
  EXPECT_FALSE(arbiter.update(StopInputSource::Battery, 2,
                              std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(arbiter.update(StopInputSource::Operator, 2, 0.0));
  EXPECT_EQ(arbiter.evaluate(0.0).final_stop, 0);
}

}  // namespace
}  // namespace hexplore_energy
