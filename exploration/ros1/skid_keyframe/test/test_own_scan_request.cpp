// The keyframe node answers the merge node's own-scan request: the request is built by skidMergeNode's builder
// (skid_slam/own_scan_request.hpp) from a descriptor as this adapter fills it, and checked by the adapter's match
// (skid_keyframe/scan_match.hpp) against the cached scan of that keyframe. In GBPhKj, LFIdW2, CMh7V0 and aFG0YA every
// guided check failed with points [0, 0]: the request had no origin source stamp, so every own scan was unavailable.
#include <gtest/gtest.h>
#include "skid_keyframe/scan_match.hpp"
#include "skid_slam/own_scan_request.hpp"

namespace {

skid_msgs::CommergeDescriptor descriptor()
{
  skid_msgs::CommergeDescriptor d;  // as official_keyframe_adapter fills it
  d.robot_id = "robot1";
  d.keyframe_id = 212;
  d.pose_reference_mode = "local_origin";
  d.origin_epoch = 1;
  d.origin_source_stamp = ros::Time(3, 100000000);
  d.source_stamp = ros::Time(171, 250000000);
  d.local_map_frame = "robot1/map";
  d.sensor_frame = "robot1/sensor";
  return d;
}

skid_msgs::CommergeScanResponse cached(const skid_msgs::CommergeDescriptor& d)
{
  skid_msgs::CommergeScanResponse c;  // the adapter's cache entry of the same keyframe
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
  const auto q = skid_slam::ros1::ownScanRequest(d, 7, "robot1", ros::Time(230));
  EXPECT_EQ(q.target_robot_id, "robot1");
  EXPECT_EQ(q.target_keyframe_id, 212u);
  EXPECT_TRUE(skid_keyframe::scanMatches(cached(d), q, true));
}

TEST(OwnScanRequest, WithoutTheOriginSourceStampTheScanIsUnavailable)
{
  const auto d = descriptor();
  auto q = skid_slam::ros1::ownScanRequest(d, 7, "robot1", ros::Time(230));
  q.target_origin_source_stamp = ros::Time();  // the request before the fix
  EXPECT_FALSE(skid_keyframe::scanMatches(cached(d), q, true));
}

TEST(OwnScanRequest, AnotherSessionIsUnavailable)
{
  const auto d = descriptor();
  auto c = cached(d);
  c.origin_epoch = 2;
  EXPECT_FALSE(skid_keyframe::scanMatches(c, skid_slam::ros1::ownScanRequest(d, 7, "robot1", ros::Time(230)), true));
}
