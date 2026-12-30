// ROS 2 side of the ROS 1 test_own_scan_request.cpp: the keyframe node answers the merge node's own-scan request.
// The ROS 1 test includes ros1/include/skid_slam/own_scan_request.hpp, which is built on ROS 1 messages, so
// ownScanRequest() below is that builder field by field on ROS 2 types (replace it with the merge node's own header
// once skidMergeNode has a ROS 2 port). Also checks the ROS 1 time and serialization semantics of ros2/contract.hpp.
#include <gtest/gtest.h>
#include "skid_keyframe/ros2/contract.hpp"
#include "skid_keyframe/ros2/scan_match.hpp"

namespace {

namespace so = skid_keyframe;

// ros1/include/skid_slam/own_scan_request.hpp on ROS 2 types
skid_msgs::msg::CommergeScanRequest ownScanRequest(const skid_msgs::msg::CommergeDescriptor& d, std::uint64_t request_id,
                                                   const std::string& robot, const so::Stamp& now)
{
  skid_msgs::msg::CommergeScanRequest q;
  q.header.stamp = now;
  q.header.frame_id = d.local_map_frame;
  q.request_id = request_id;
  q.target_robot_id = robot;
  q.target_keyframe_id = d.keyframe_id;
  q.target_source_stamp = d.source_stamp;
  q.target_map_frame = d.local_map_frame;
  q.target_sensor_frame = d.sensor_frame;
  q.target_origin_epoch = d.origin_epoch;
  q.target_origin_source_stamp = d.origin_source_stamp;
  q.target_pose_reference_mode = d.pose_reference_mode;
  return q;
}

skid_msgs::msg::CommergeDescriptor descriptor()
{
  skid_msgs::msg::CommergeDescriptor d;  // as official_keyframe_adapter fills it
  d.robot_id = "robot1";
  d.keyframe_id = 212;
  d.pose_reference_mode = "local_origin";
  d.origin_epoch = 1;
  d.origin_source_stamp = so::stamp(3, 100000000);
  d.source_stamp = so::stamp(171, 250000000);
  d.local_map_frame = "robot1/map";
  d.sensor_frame = "robot1/sensor";
  return d;
}

skid_msgs::msg::CommergeScanResponse cached(const skid_msgs::msg::CommergeDescriptor& d)
{
  skid_msgs::msg::CommergeScanResponse c;  // the adapter's cache entry of the same keyframe
  c.robot_id = d.robot_id;
  c.keyframe_id = d.keyframe_id;
  c.origin_epoch = d.origin_epoch;
  c.origin_source_stamp = d.origin_source_stamp;
  c.source_stamp = d.source_stamp;
  c.local_map_frame = d.local_map_frame;
  c.sensor_frame = d.sensor_frame;
  c.available = true;
  return c;
}

}  // namespace

TEST(OwnScanRequest, KeyframeNodeAnswersTheMergeNodesRequest)
{
  const auto d = descriptor();
  const auto q = ownScanRequest(d, 7, "robot1", so::stamp(230, 0));
  EXPECT_EQ(q.target_robot_id, "robot1");
  EXPECT_EQ(q.target_keyframe_id, 212u);
  EXPECT_TRUE(so::scanMatches(cached(d), q, true));
}

TEST(OwnScanRequest, WithoutTheOriginSourceStampTheScanIsUnavailable)
{
  const auto d = descriptor();
  auto q = ownScanRequest(d, 7, "robot1", so::stamp(230, 0));
  q.target_origin_source_stamp = so::Stamp();  // a request that leaves the origin source stamp out
  EXPECT_FALSE(so::scanMatches(cached(d), q, true));
}

TEST(OwnScanRequest, AnotherSessionIsUnavailable)
{
  const auto d = descriptor();
  auto c = cached(d);
  c.origin_epoch = 2;
  EXPECT_FALSE(so::scanMatches(c, ownScanRequest(d, 7, "robot1", so::stamp(230, 0)), true));
}

// ros::Time::toSec() and (a - b).toSec() with ros::Duration's normalization.
TEST(Ros1Semantics, TimeValues)
{
  EXPECT_EQ(so::toSec(so::stamp(171, 250000000)), 171.0 + 1e-9 * 250000000.0);
  EXPECT_EQ(so::durationSec(so::stamp(2, 900000000), so::stamp(1, 100000000)), 1.0 + 1e-9 * 800000000.0);
  EXPECT_EQ(so::durationSec(so::stamp(1, 100000000), so::stamp(2, 900000000)), -2.0 + 1e-9 * 200000000.0);
  EXPECT_TRUE(so::before(so::stamp(1, 999999999), so::stamp(2, 0)));
  EXPECT_FALSE(so::before(so::stamp(2, 0), so::stamp(2, 0)));
  EXPECT_TRUE(so::isZero(so::Stamp()));
}

// ros::serialization::serializationLength() of the adapter's xyz cloud: header (seq 4, stamp 8, frame_id 4 + 15),
// height 4, width 4, fields 4 + 3 x (4 + 1 + 4 + 1 + 4), is_bigendian 1, point_step 4, row_step 4,
// data 4 + 3 x 16, is_dense 1.
TEST(Ros1Semantics, CloudSerializedBytes)
{
  commerge::Cloud c(3, 4);
  c << 1, 2, 3, 0, 4, 5, 6, 0, 7, 8, 9, 0;
  std_msgs::msg::Header h;
  h.frame_id = "robot1/velodyne";
  const auto m = so::encode(c, h);
  ASSERT_EQ(m.point_step, 16u);
  ASSERT_EQ(m.data.size(), 48u);
  EXPECT_EQ(so::serializedBytes(m), 147u);
  const auto back = so::decode(m);
  ASSERT_EQ(back.rows(), 3);
  EXPECT_TRUE(back.leftCols<3>().isApprox(c.leftCols<3>()));
}
