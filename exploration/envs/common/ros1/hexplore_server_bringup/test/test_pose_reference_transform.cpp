#include <array>
#include <cmath>
#include <set>
#include <string>

#include <gtest/gtest.h>
#include <nav_msgs/Odometry.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include "hexplore_server_bringup/pose_reference_transform.hpp"

namespace {

using hexplore_server_bringup::PoseReferenceConfig;
using hexplore_server_bringup::PoseReferenceMode;
using hexplore_server_bringup::PoseReferenceTransform;

constexpr double kTolerance = 1e-10;

ros::Time Stamp(double seconds) {
  ros::Time output;
  output.fromSec(seconds);
  return output;
}

tf2::Transform Transform(double x, double y, double z, double roll,
                         double pitch, double yaw) {
  tf2::Quaternion rotation;
  rotation.setRPY(roll, pitch, yaw);
  rotation.normalize();
  return tf2::Transform(rotation, tf2::Vector3(x, y, z));
}

tf2::Transform TransformFromPose(const geometry_msgs::Pose& pose) {
  tf2::Quaternion rotation(pose.orientation.x, pose.orientation.y,
                           pose.orientation.z, pose.orientation.w);
  rotation.normalize();
  return tf2::Transform(
      rotation,
      tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
}

PoseReferenceConfig LocalConfig(const std::string& robot = "robot1") {
  PoseReferenceConfig config;
  config.mode = PoseReferenceMode::kLocalOrigin;
  config.robot_namespace = robot;
  config.local_map_frame = robot + "/map";
  config.global_map_frame = "map";
  config.base_frame = robot + "/base_link";
  config.sensor_frame = robot + "/velodyne";
  config.expected_odom_frame = "map";
  config.expected_odom_child_frame = "sensor";
  config.expected_cloud_frame = "map";
  config.base_to_sensor = Transform(0.0, 0.0, 0.4877, 0.0, 0.0, 0.0);
  config.local_origin.required_consecutive_samples = 2;
  config.local_origin.minimum_stable_duration_s = 0.1;
  config.local_origin.maximum_position_spread_m = 0.05;
  config.local_origin.maximum_yaw_spread_rad = 0.03;
  config.local_origin.initialization_timeout_s = 15.0;
  return config;
}

nav_msgs::Odometry Odometry(double stamp, const tf2::Transform& source_from_base,
                            const PoseReferenceConfig& config) {
  const tf2::Transform source_from_sensor =
      source_from_base * config.base_to_sensor;
  nav_msgs::Odometry output;
  output.header.stamp = Stamp(stamp);
  output.header.frame_id = config.expected_odom_frame;
  output.child_frame_id = config.expected_odom_child_frame;
  output.pose.pose.position.x = source_from_sensor.getOrigin().x();
  output.pose.pose.position.y = source_from_sensor.getOrigin().y();
  output.pose.pose.position.z = source_from_sensor.getOrigin().z();
  const tf2::Quaternion rotation = source_from_sensor.getRotation();
  output.pose.pose.orientation.x = rotation.x();
  output.pose.pose.orientation.y = rotation.y();
  output.pose.pose.orientation.z = rotation.z();
  output.pose.pose.orientation.w = rotation.w();
  return output;
}

void ExpectVectorNear(const tf2::Vector3& actual,
                      const tf2::Vector3& expected,
                      double tolerance = kTolerance) {
  EXPECT_NEAR(actual.x(), expected.x(), tolerance);
  EXPECT_NEAR(actual.y(), expected.y(), tolerance);
  EXPECT_NEAR(actual.z(), expected.z(), tolerance);
}

void ExpectRotationNear(const tf2::Quaternion& actual,
                        const tf2::Quaternion& expected,
                        double tolerance = kTolerance) {
  tf2::Quaternion normalized_actual = actual;
  tf2::Quaternion normalized_expected = expected;
  normalized_actual.normalize();
  normalized_expected.normalize();
  EXPECT_NEAR(normalized_actual.angleShortestPath(normalized_expected), 0.0,
              tolerance);
}

tf2::Transform OutputBase(PoseReferenceTransform* transform,
                          const nav_msgs::Odometry& input) {
  nav_msgs::Odometry output;
  tf2::Transform selected_from_base;
  EXPECT_TRUE(transform->TransformOdometry(input, &output,
                                           &selected_from_base));
  return selected_from_base;
}

void Latch(PoseReferenceTransform* transform, const PoseReferenceConfig& config,
           const tf2::Transform& source_from_base, double first_stamp = 1.0) {
  EXPECT_FALSE(transform->ObserveOdometry(
      Odometry(first_stamp, source_from_base, config), true, 0.0));
  EXPECT_TRUE(transform->ObserveOdometry(
      Odometry(first_stamp + 0.2, source_from_base, config), true, 0.2));
  ASSERT_TRUE(transform->origin_initialized());
}

TEST(PoseReferenceTransform, ZeroTranslationOrigin) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const tf2::Transform source_from_base =
      Transform(12.0, -4.0, 2.0, 0.0, 0.0, 0.3);
  Latch(&transform, config, source_from_base);
  ExpectVectorNear(OutputBase(
                       &transform,
                       Odometry(1.4, source_from_base, config)).getOrigin(),
                   tf2::Vector3(0.0, 0.0, 0.0));
}

TEST(PoseReferenceTransform, ZeroYawOrigin) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const tf2::Transform source_from_base =
      Transform(1.0, 2.0, 0.0, 0.0, 0.0, 1.2);
  Latch(&transform, config, source_from_base);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(OutputBase(
      &transform, Odometry(1.4, source_from_base, config)).getRotation())
      .getRPY(roll, pitch, yaw);
  EXPECT_NEAR(yaw, 0.0, kTolerance);
}

TEST(PoseReferenceTransform, PreserveGravityAlignment) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const tf2::Transform source_from_base =
      Transform(3.0, -1.0, 0.8, 0.12, -0.08, 0.7);
  Latch(&transform, config, source_from_base);

  double map_roll = 0.0;
  double map_pitch = 0.0;
  double map_yaw = 0.0;
  tf2::Matrix3x3(transform.output_from_source().getRotation())
      .getRPY(map_roll, map_pitch, map_yaw);
  EXPECT_NEAR(map_roll, 0.0, kTolerance);
  EXPECT_NEAR(map_pitch, 0.0, kTolerance);

  double base_roll = 0.0;
  double base_pitch = 0.0;
  double base_yaw = 0.0;
  tf2::Matrix3x3(OutputBase(
      &transform, Odometry(1.4, source_from_base, config)).getRotation())
      .getRPY(base_roll, base_pitch, base_yaw);
  EXPECT_NEAR(base_roll, 0.12, kTolerance);
  EXPECT_NEAR(base_pitch, -0.08, kTolerance);
  EXPECT_NEAR(base_yaw, 0.0, kTolerance);
}

TEST(PoseReferenceTransform, SensorBaseExtrinsic) {
  PoseReferenceConfig config = LocalConfig();
  config.base_to_sensor = Transform(0.15, -0.04, 0.4877, 0.01, -0.02, 0.03);
  PoseReferenceTransform transform(config);
  const tf2::Transform source_from_base =
      Transform(7.0, 9.0, -0.3, 0.0, 0.0, -0.5);
  Latch(&transform, config, source_from_base);
  const nav_msgs::Odometry input = Odometry(1.4, source_from_base, config);
  nav_msgs::Odometry output;
  tf2::Transform local_from_base;
  ASSERT_TRUE(transform.TransformOdometry(input, &output, &local_from_base));
  ExpectVectorNear(local_from_base.getOrigin(), tf2::Vector3(0.0, 0.0, 0.0));
  const tf2::Transform local_from_sensor =
      local_from_base * config.base_to_sensor;
  EXPECT_NEAR(output.pose.pose.position.x,
              local_from_sensor.getOrigin().x(), kTolerance);
  EXPECT_NEAR(output.pose.pose.position.y,
              local_from_sensor.getOrigin().y(), kTolerance);
  EXPECT_NEAR(output.pose.pose.position.z,
              local_from_sensor.getOrigin().z(), kTolerance);
}

TEST(PoseReferenceTransform, PointCloudConsistency) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const tf2::Transform source_from_base =
      Transform(-8.0, 4.0, 1.0, 0.0, 0.0, -0.9);
  Latch(&transform, config, source_from_base);
  const nav_msgs::Odometry input = Odometry(1.4, source_from_base, config);
  nav_msgs::Odometry output;
  tf2::Transform local_from_base;
  ASSERT_TRUE(transform.TransformOdometry(input, &output, &local_from_base));
  geometry_msgs::Point source_point;
  source_point = input.pose.pose.position;
  const geometry_msgs::Point cloud_point = transform.TransformPoint(source_point);
  EXPECT_NEAR(cloud_point.x, output.pose.pose.position.x, kTolerance);
  EXPECT_NEAR(cloud_point.y, output.pose.pose.position.y, kTolerance);
  EXPECT_NEAR(cloud_point.z, output.pose.pose.position.z, kTolerance);
}

TEST(PoseReferenceTransform, ChildFrameTwistPreservedWhenParentRotates) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const tf2::Transform source_from_base =
      Transform(0.0, 0.0, 0.0, 0.0, 0.0, 1.57079632679489661923);
  Latch(&transform, config, source_from_base);
  nav_msgs::Odometry input = Odometry(1.4, source_from_base, config);
  input.twist.twist.linear.x = 1.0;
  input.twist.twist.angular.y = 2.0;
  input.twist.covariance[0] = 4.0;
  input.twist.covariance[7] = 1.0;
  nav_msgs::Odometry output;
  tf2::Transform local_from_base;
  ASSERT_TRUE(transform.TransformOdometry(input, &output, &local_from_base));
  EXPECT_NEAR(output.twist.twist.linear.x, 1.0, kTolerance);
  EXPECT_NEAR(output.twist.twist.linear.y, 0.0, kTolerance);
  EXPECT_NEAR(output.twist.twist.angular.x, 0.0, kTolerance);
  EXPECT_NEAR(output.twist.twist.angular.y, 2.0, kTolerance);
  EXPECT_NEAR(output.twist.covariance[0], 4.0, kTolerance);
  EXPECT_NEAR(output.twist.covariance[7], 1.0, kTolerance);
}

TEST(PoseReferenceTransform, CustomRobotNamespace) {
  PoseReferenceConfig config = LocalConfig("robot_1");
  config.local_map_frame.clear();
  PoseReferenceTransform transform(config);
  EXPECT_EQ(transform.output_frame(), "robot_1/map");

  PoseReferenceConfig duplicate_separator = LocalConfig("bad//robot");
  duplicate_separator.local_map_frame.clear();
  EXPECT_THROW(PoseReferenceTransform rejected(duplicate_separator),
               std::invalid_argument);
  PoseReferenceConfig leading_slash_frame = LocalConfig("valid_robot");
  leading_slash_frame.local_map_frame = "/valid_robot/map";
  EXPECT_THROW(PoseReferenceTransform rejected(leading_slash_frame),
               std::invalid_argument);
}

TEST(PoseReferenceTransform, ThreeIndependentFrames) {
  std::set<std::string> frames;
  for (const std::string& robot : {"alpha", "beta", "gamma"}) {
    PoseReferenceConfig config = LocalConfig(robot);
    config.local_map_frame.clear();
    PoseReferenceTransform transform(config);
    frames.insert(transform.output_frame());
    EXPECT_NE(transform.output_frame().front(), '/');
  }
  EXPECT_EQ(frames.size(), 3U);
}

TEST(PoseReferenceTransform, OriginLatching) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const tf2::Transform initial =
      Transform(5.0, -2.0, 0.0, 0.0, 0.0, 0.4);
  Latch(&transform, config, initial);
  const tf2::Transform latched = transform.output_from_source();
  const ros::Time source_stamp = transform.origin_source_stamp();

  const tf2::Transform later =
      Transform(7.0, -2.0, 0.0, 0.0, 0.0, 0.4);
  const nav_msgs::Odometry later_odom = Odometry(2.0, later, config);
  ASSERT_TRUE(transform.ObserveOdometry(later_odom, true, 1.0));
  ExpectVectorNear(transform.output_from_source().getOrigin(),
                   latched.getOrigin());
  ExpectRotationNear(transform.output_from_source().getRotation(),
                     latched.getRotation());
  EXPECT_EQ(transform.origin_source_stamp(), source_stamp);
  const tf2::Vector3 local_displacement =
      OutputBase(&transform, later_odom).getOrigin();
  EXPECT_NEAR(local_displacement.x(), 2.0 * std::cos(0.4), kTolerance);
  EXPECT_NEAR(local_displacement.y(), -2.0 * std::sin(0.4), kTolerance);
}

TEST(PoseReferenceTransform, UnstableInitialization) {
  PoseReferenceConfig config = LocalConfig();
  config.local_origin.required_consecutive_samples = 3;
  config.local_origin.maximum_position_spread_m = 0.01;
  PoseReferenceTransform transform(config);
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(1.0, Transform(0, 0, 0, 0, 0, 0), config), true, 0.0));
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(1.1, Transform(0.2, 0, 0, 0, 0, 0), config), true, 0.1));
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(1.2, Transform(0, 0, 0, 0, 0, 0), config), true, 0.2));
  EXPECT_FALSE(transform.transform_ready());
  EXPECT_FALSE(transform.origin_initialized());
}

TEST(PoseReferenceTransform, InitializationTimeout) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(1.0, Transform(0, 0, 0, 0, 0, 0), config), true, 10.0));
  EXPECT_FALSE(transform.CheckInitializationTimeout(24.9));
  EXPECT_TRUE(transform.CheckInitializationTimeout(25.0));
  EXPECT_TRUE(transform.failed());
  EXPECT_EQ(transform.failure_reason(), "local_origin_initialization_timeout");
  EXPECT_FALSE(transform.transform_ready());
}

TEST(PoseReferenceTransform, EstimatorStartupDoesNotConsumeStabilityTimeout) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  EXPECT_DOUBLE_EQ(config.local_origin.initialization_timeout_s, 15.0);
  EXPECT_FALSE(transform.CheckInitializationTimeout(100.0));
  EXPECT_FALSE(transform.origin_initialized());
  EXPECT_FALSE(transform.transform_ready());

  const tf2::Transform pose = Transform(1, 2, 3, 0, 0, 0.2);
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(6.57, pose, config), true, 100.0));
  EXPECT_FALSE(transform.CheckInitializationTimeout(114.0));
  EXPECT_TRUE(transform.ObserveOdometry(
      Odometry(6.77, pose, config), true, 114.0));
  EXPECT_EQ(transform.origin_source_stamp(), Stamp(6.77));
  EXPECT_EQ(transform.origin_epoch(), 1U);
  EXPECT_FALSE(transform.CheckInitializationTimeout(200.0));
}

TEST(PoseReferenceTransform, InvalidInputsDoNotStartStabilityTimeout) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const nav_msgs::Odometry valid =
      Odometry(6.57, Transform(0, 0, 0, 0, 0, 0), config);
  std::array<nav_msgs::Odometry, 4> invalid{{valid, valid, valid, valid}};
  invalid[0].header.frame_id = "wrong_frame";
  invalid[1].child_frame_id = "wrong_child";
  invalid[2].header.stamp = ros::Time(0);
  invalid[3].pose.pose.orientation.w = 0.0;
  for (std::size_t index = 0; index < invalid.size(); ++index) {
    EXPECT_FALSE(transform.ObserveOdometry(invalid[index], true, index));
  }
  EXPECT_FALSE(transform.CheckInitializationTimeout(100.0));
  EXPECT_FALSE(transform.failed());
  EXPECT_FALSE(transform.transform_ready());

  // A valid source starts the same 15-second bound even if the optional
  // stationarity gate is closed; instability cannot postpone the deadline.
  EXPECT_FALSE(transform.ObserveOdometry(valid, false, 100.0));
  EXPECT_FALSE(transform.CheckInitializationTimeout(114.9));
  EXPECT_TRUE(transform.CheckInitializationTimeout(115.0));
  EXPECT_EQ(transform.failure_reason(), "local_origin_initialization_timeout");
}

TEST(PoseReferenceTransform, UnstableInputsCannotRestartStabilityTimeout) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(1.0, Transform(0, 0, 0, 0, 0, 0), config), true, 10.0));
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(1.2, Transform(0, 0, 0, 0, 0, 0.1), config), true, 24.9));
  EXPECT_FALSE(transform.origin_initialized());
  EXPECT_FALSE(transform.CheckInitializationTimeout(24.9));
  EXPECT_TRUE(transform.CheckInitializationTimeout(25.0));
  EXPECT_FALSE(transform.ObserveOdometry(
      Odometry(1.4, Transform(0, 0, 0, 0, 0, 0.1), config), true, 25.1));
  EXPECT_TRUE(transform.failed());
  EXPECT_FALSE(transform.transform_ready());
  EXPECT_EQ(transform.origin_epoch(), 0U);
}

TEST(PoseReferenceTransform, TimestampRegression) {
  const PoseReferenceConfig config = LocalConfig();
  PoseReferenceTransform transform(config);
  const tf2::Transform pose = Transform(1, 2, 3, 0, 0, 0.2);
  Latch(&transform, config, pose, 10.0);
  EXPECT_FALSE(transform.ObserveOdometry(Odometry(9.0, pose, config), true,
                                         1.0));
  EXPECT_TRUE(transform.failed());
  EXPECT_EQ(transform.failure_reason(), "source_timestamp_regression");
  EXPECT_FALSE(transform.transform_ready());
}

TEST(PoseReferenceTransform, GlobalKnownRegression) {
  PoseReferenceConfig config = LocalConfig();
  config.mode = PoseReferenceMode::kGlobalKnown;
  config.global_from_initial_base =
      Transform(12.5, -7.25, 1.3, 0.0, 0.0, 0.73);
  config.base_to_sensor =
      Transform(0.12, -0.03, 0.4877, 0.01, -0.02, 0.04);
  PoseReferenceTransform transform(config);

  const tf2::Transform source_from_base =
      Transform(2.2, -1.1, 0.4, 0.08, -0.06, -0.31);
  nav_msgs::Odometry input = Odometry(4.2, source_from_base, config);
  input.twist.twist.linear.x = 0.4;
  input.twist.twist.linear.y = -0.7;
  input.pose.covariance[1] = 0.125;
  ASSERT_TRUE(transform.ObserveOdometry(input, true, 0.0));
  EXPECT_TRUE(transform.origin_initialized());
  EXPECT_EQ(transform.origin_epoch(), 1U);
  EXPECT_EQ(transform.origin_source_stamp(), input.header.stamp);

  nav_msgs::Odometry output;
  tf2::Transform output_from_base;
  ASSERT_TRUE(transform.TransformOdometry(input, &output, &output_from_base));
  const tf2::Transform source_from_sensor =
      source_from_base * config.base_to_sensor;
  const tf2::Transform old_world_from_local =
      config.global_from_initial_base * config.base_to_sensor;
  const tf2::Transform expected_world_from_sensor =
      old_world_from_local * source_from_sensor;
  const tf2::Transform actual_world_from_sensor =
      TransformFromPose(output.pose.pose);
  ExpectVectorNear(actual_world_from_sensor.getOrigin(),
                   expected_world_from_sensor.getOrigin(), 1e-12);
  ExpectRotationNear(actual_world_from_sensor.getRotation(),
                     expected_world_from_sensor.getRotation(), 1e-12);
  EXPECT_DOUBLE_EQ(output.twist.twist.linear.x, input.twist.twist.linear.x);
  EXPECT_DOUBLE_EQ(output.twist.twist.linear.y, input.twist.twist.linear.y);
  EXPECT_DOUBLE_EQ(output.pose.covariance[1], input.pose.covariance[1]);

  geometry_msgs::Point source_point;
  source_point.x = 2.0;
  source_point.y = -3.0;
  source_point.z = 0.5;
  const geometry_msgs::Point actual_point = transform.TransformPoint(source_point);
  const tf2::Vector3 expected_point =
      old_world_from_local * tf2::Vector3(2.0, -3.0, 0.5);
  EXPECT_NEAR(actual_point.x, expected_point.x(), 1e-12);
  EXPECT_NEAR(actual_point.y, expected_point.y(), 1e-12);
  EXPECT_NEAR(actual_point.z, expected_point.z(), 1e-12);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
