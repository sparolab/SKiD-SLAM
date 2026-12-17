// The byte encoding of the inter-robot merge messages (core/src/merge/wire.cpp) round-trips, and rejects cut input.
#include <gtest/gtest.h>

#include "skid_slam/merge/wire.hpp"

namespace w = skid_slam::merge::wire;
using skid_slam::merge::KeyframeMsg;
using skid_slam::merge::ScanRequestMsg;
using skid_slam::merge::ScanResponseMsg;
using skid_slam::merge::TransformMsg;

TEST(MergeWire, RoundTrips)
{
    KeyframeMsg k;
    k.robot = "robot2";
    k.id = 300;
    k.stamp = 12.5;
    k.level_dbm = -61.25;
    k.T_local_sensor(0, 3) = 1.5;
    k.T_local_sensor(2, 1) = -0.25;
    k.local_map_frame = "robot2/map";
    k.payload = {0xAC, 0x02, 7, 8, 9};
    const auto k2 = w::decodeKeyframe(w::encode(k));
    EXPECT_EQ(k2->robot, k.robot);
    EXPECT_EQ(k2->id, k.id);
    EXPECT_EQ(k2->stamp, k.stamp);
    EXPECT_EQ(k2->level_dbm, k.level_dbm);
    EXPECT_EQ(k2->T_local_sensor, k.T_local_sensor);
    EXPECT_EQ(k2->local_map_frame, k.local_map_frame);
    EXPECT_EQ(k2->payload, k.payload);
    EXPECT_EQ(w::payloadKeyframeId(k.payload), 300u);  // ULEB128 0xAC 0x02

    EXPECT_EQ(w::decodeScanRequest(w::encode(ScanRequestMsg{42}))->keyframe, 42u);

    const std::vector<Eigen::Vector3f> pts{{1, 2, 3}, {-4, 5.5f, 0}};
    const auto s = w::decodeScanResponse(w::encode(ScanResponseMsg{7, &pts, nullptr}));
    EXPECT_EQ(s->keyframe, 7u);
    ASSERT_NE(s->points, nullptr);
    EXPECT_EQ(*s->points, pts);
    const auto missing = w::decodeScanResponse(w::encode(ScanResponseMsg{8, nullptr, nullptr}));
    EXPECT_EQ(missing->points, nullptr);

    TransformMsg t;
    t.publisher = "r1";
    t.child = "r0";
    t.T_child_publisher.x = 3;
    t.T_child_publisher.yaw = 0.5f;
    const auto t2 = w::decodeTransform(w::encode(t));
    EXPECT_EQ(t2->publisher, "r1");
    EXPECT_EQ(t2->child, "r0");
    EXPECT_FLOAT_EQ(t2->T_child_publisher.x, 3);
    EXPECT_FLOAT_EQ(t2->T_child_publisher.yaw, 0.5f);
    EXPECT_FALSE(t2->covariance);  // none sent: the bytes as before
    EXPECT_EQ(w::encode(t).size(), 2 + 4 + 4 + 6 * 8u);

    Eigen::Matrix<double, 6, 6> c = Eigen::Matrix<double, 6, 6>::Identity() * 0.01;
    c(0, 5) = c(5, 0) = 1e-4;
    c(2, 3) = c(3, 2) = -2e-5;
    t.covariance = c;
    const auto t3 = w::decodeTransform(w::encode(t));
    ASSERT_TRUE(t3->covariance);
    EXPECT_EQ(*t3->covariance, c);
    EXPECT_EQ(w::encode(t).size(), 2 + 4 + 4 + 6 * 8u + 21 * 8u);
}

TEST(MergeWire, RejectsCutAndWrongKind)
{
    auto b = w::encode(ScanRequestMsg{42});
    EXPECT_THROW(w::decodeKeyframe(b), std::runtime_error);
    b.pop_back();
    EXPECT_THROW(w::decodeScanRequest(b), std::runtime_error);
    EXPECT_THROW(w::payloadKeyframeId({0x80, 0x80}), std::runtime_error);
}
