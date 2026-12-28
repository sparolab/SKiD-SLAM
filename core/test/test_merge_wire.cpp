// The byte encoding of the inter-robot merge messages (core/src/merge/wire.cpp) round-trips, and rejects cut input.
#include <gtest/gtest.h>

#include "skid_slam/merge/robot_merge.hpp"
#include "skid_slam/merge/wire.hpp"

#include <Eigen/Geometry>
#include <limits>
#include <sstream>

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
    EXPECT_FALSE(k2->arrival_dbm);  // SKID_MEET_DIRECT off: absent, and no bytes for it
    const auto bytes_off = w::encode(k).size();
    const auto counted_off = skid_slam::merge::keyframeBytes(k, "anchor_1");
    k.arrival_dbm = -38.6;          // on: the level the sender's arrival rule reads rides along
    const auto k3 = w::decodeKeyframe(w::encode(k));
    ASSERT_TRUE(k3->arrival_dbm);
    EXPECT_EQ(*k3->arrival_dbm, -38.6);
    EXPECT_EQ(k3->level_dbm, k.level_dbm);
    EXPECT_EQ(k3->payload, k.payload);
    EXPECT_EQ(w::encode(k).size(), bytes_off + 8);
    EXPECT_EQ(skid_slam::merge::keyframeBytes(k, "anchor_1"), counted_off + 8);
    k.solid = {0.0f, 1.5f, -2.25f};  // SKID_MATCHER=solid: rides after the arrival level ...
    const auto k4 = w::decodeKeyframe(w::encode(k));
    EXPECT_EQ(k4->solid, k.solid);
    ASSERT_TRUE(k4->arrival_dbm);
    EXPECT_EQ(*k4->arrival_dbm, -38.6);
    k.arrival_dbm.reset();          // ... or without one
    const auto k5 = w::decodeKeyframe(w::encode(k));
    EXPECT_EQ(k5->solid, k.solid);
    EXPECT_FALSE(k5->arrival_dbm);
    EXPECT_EQ(k5->payload, k.payload);
    k.solid.clear();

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

// SKID_SCAN_TIMEOUT_FIX: the owner answers "unavailable" for its own scan only after scan_timeout_s (its 1 s tick,
// skidMergeNode.cpp tick()); the requester counted the scan missing at its own scan_timeout_s (robot_merge.cpp
// timeouts()) and dropped the late answer (receive(): "already answered as missing"). Both loops are simulated with
// every phase of the two 1 s ticks and every link delay up to the relay's hold: with the margin the answer always
// arrives first; without it, most answers come too late.
#include <cmath>
#include "skid_slam/merge/robot_merge.hpp"

namespace {
double nextTick(double t, double phase) { return phase + std::ceil((t - phase) / 1.0 - 1e-12) * 1.0; }
// the first tick (period 1 s, offset phase) at which the elapsed time since `since` is above the limit
double expiry(double since, double limit, double phase)
{
    double t = nextTick(since + limit, phase);
    if (t - since <= limit) t += 1.0;
    return t;
}
}  // namespace

TEST(ScanTimeout, OwnersUnavailableArrivesBeforeTheRequesterGivesUp)
{
    skid_slam::merge::MergeOptions o;
    const double hold = 2.0;                       // the relay's new_topic_hold_s (ideal link: its only delay)
    EXPECT_DOUBLE_EQ(skid_slam::merge::scanAnswerMargin(hold, 1.0), 5.0);
    int late_before = 0, late_after = 0, cases = 0;
    for (double margin : {0.0, skid_slam::merge::scanAnswerMargin(hold, 1.0)}) {
        o.scan_answer_margin_s = margin;
        for (double rp = 0.0; rp < 1.0; rp += 0.125)            // requester tick phase
            for (double op = 0.0; op < 1.0; op += 0.125)        // owner tick phase
                for (double d1 = 0.0; d1 <= hold; d1 += 0.5)    // request delay
                    for (double d2 = 0.0; d2 <= hold; d2 += 0.5) {  // answer delay
                        const double asked = 100.3;
                        const double owner_asks_own = asked + d1;
                        const double answer_arrives = expiry(owner_asks_own, o.scan_timeout_s, op) + d2;
                        const double requester_gives_up = expiry(asked, skid_slam::merge::requesterScanTimeout(o), rp);
                        const bool late = answer_arrives >= requester_gives_up;
                        if (margin == 0.0) late_before += late;
                        else { late_after += late; ++cases; }
                    }
    }
    EXPECT_EQ(late_after, 0) << "with the margin every unavailable answer is received";
    EXPECT_GT(late_before, cases / 2) << "without it most were dropped (all but those the owner's tick phase favours)";
    EXPECT_DOUBLE_EQ(skid_slam::merge::requesterScanTimeout(skid_slam::merge::MergeOptions{}), 15.0)
        << "default = the behaviour before";
}

// SKID_MATE_ARRIVAL_LEVEL: the teammates' arrival message carries the sender's arrival-rule level when the keyframe
// has one, else the measured level (off: as before)
TEST(MergeWire, MateArrivalLevel)
{
    KeyframeMsg k;
    k.level_dbm = -41.4;  // 2FQ3AA: the drone's measured level at P
    EXPECT_EQ(skid_slam::merge::mateArrivalLevel(k), -41.4);
    k.arrival_dbm = -38.6;  // its arrival rule's level (reference antenna height)
    EXPECT_EQ(skid_slam::merge::mateArrivalLevel(k), -38.6);
    const auto k2 = w::decodeKeyframe(w::encode(k));  // as a teammate receives it
    EXPECT_EQ(skid_slam::merge::mateArrivalLevel(*k2), -38.6);
}

TEST(MergeWire, KfPoseBatchRoundTrip)
{
    using namespace skid_slam::merge;
    KfPoseBatchMsg b;
    b.robot = "robot2";
    b.seq = 7;
    Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
    M.topLeftCorner<3, 3>() = (Eigen::AngleAxisd(2.5, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitY())
                               * Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitX())).toRotationMatrix();
    M.topRightCorner<3, 1>() = Eigen::Vector3d(12.5, -3.25, 0.75);
    b.poses = {{3, Eigen::Matrix4d::Identity()}, {41, M}};
    const auto bytes = wire::encode(b);
    EXPECT_EQ(bytes.size(), kfPoseBatchBytes(b));
    const auto d = wire::decodeKfPoseBatch(bytes);
    EXPECT_EQ(d->robot, "robot2");
    EXPECT_EQ(d->seq, 7u);
    ASSERT_EQ(d->poses.size(), 2u);
    EXPECT_EQ(d->poses[1].first, 41u);
    EXPECT_LT((d->poses[1].second - M).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((d->poses[0].second - Eigen::Matrix4d::Identity()).cwiseAbs().maxCoeff(), 1e-12);
    const auto a = wire::decodeKfPoseAck(wire::encode(KfPoseAckMsg{9}));
    EXPECT_EQ(a->seq, 9u);
    EXPECT_EQ(wire::encode(KfPoseAckMsg{9}).size(), kKfPoseAckBytes);
    EXPECT_THROW(wire::decodeKfPoseAck(bytes), std::runtime_error);
    auto cut = bytes;
    cut.pop_back();
    EXPECT_THROW(wire::decodeKfPoseBatch(cut), std::runtime_error);
    EXPECT_FALSE(d->meeting);  // legacy/continuous mode still decodes
    b.meeting = MeetStateMsg{3, 12, 42.5, true};
    const auto with_meeting = wire::encode(b);
    EXPECT_EQ(with_meeting.size(), kfPoseBatchBytes(b));
    const auto d2 = wire::decodeKfPoseBatch(with_meeting);
    ASSERT_TRUE(d2->meeting);
    EXPECT_EQ(d2->meeting->epoch, 3u);
    EXPECT_EQ(d2->meeting->seq, 12u);
    EXPECT_DOUBLE_EQ(d2->meeting->stamp, 42.5);
    EXPECT_TRUE(d2->meeting->gather);
    for (std::size_t n = bytes.size() + 1; n < with_meeting.size(); ++n)
        EXPECT_THROW(wire::decodeKfPoseBatch({with_meeting.begin(), with_meeting.begin() + n}), std::runtime_error);
}

TEST(MergeWire, MeetingHeartbeat)
{
    using namespace skid_slam::merge;
    for (bool gather : {false, true}) {
        auto bytes = wire::encode(MeetStateMsg{4, 18, 100.5, gather});
        EXPECT_EQ(bytes.size(), kMeetStateBytes);
        const auto m = wire::decodeMeetState(bytes);
        EXPECT_EQ(m->epoch, 4u);
        EXPECT_EQ(m->seq, 18u);
        EXPECT_DOUBLE_EQ(m->stamp, 100.5);
        EXPECT_EQ(m->gather, gather);
        for (std::size_t n = 0; n < bytes.size(); ++n)
            EXPECT_THROW(wire::decodeMeetState({bytes.begin(), bytes.begin() + n}), std::runtime_error);
        bytes.back() = 2;
        EXPECT_THROW(wire::decodeMeetState(bytes), std::runtime_error);
    }
    EXPECT_THROW(wire::decodeMeetState(wire::encode(MeetStateMsg{4, 18,
                     std::numeric_limits<double>::quiet_NaN(), true})), std::runtime_error);
}

TEST(IntraMeetingGate, BothGatheredSameEpochWithFreshEvidence)
{
    using namespace skid_slam::merge;
    MeetStateMsg peer{3, 1, 100, true};
    EXPECT_TRUE(intraMeetingPeerAllowed(true, 3, 99, &peer, 101));
    EXPECT_FALSE(intraMeetingPeerAllowed(false, 3, 99, &peer, 101));
    EXPECT_FALSE(intraMeetingPeerAllowed(true, 3, 99, nullptr, 101));
    EXPECT_FALSE(intraMeetingPeerAllowed(true, 4, 99, &peer, 101));
    EXPECT_FALSE(intraMeetingPeerAllowed(true, 3, 101, &peer, 101));
    EXPECT_FALSE(intraMeetingPeerAllowed(true, 3, 99, &peer, 106));
    EXPECT_FALSE(intraMeetingPeerAllowed(true, 3, 99, &peer, 99));
    peer.gather = false;
    EXPECT_FALSE(intraMeetingPeerAllowed(true, 3, 99, &peer, 101));
}

TEST(IntraMeetingGate, OneBatchPerMateAndMeeting)
{
    using skid_slam::merge::intraMeetingBatchAllowed;
    std::uint64_t sent = 3;
    EXPECT_FALSE(intraMeetingBatchAllowed(false, 3, nullptr, true)) << "not in a gather";
    EXPECT_FALSE(intraMeetingBatchAllowed(true, 3, nullptr, false)) << "nothing pending";
    EXPECT_TRUE(intraMeetingBatchAllowed(true, 3, nullptr, true)) << "first batch to this mate";
    EXPECT_FALSE(intraMeetingBatchAllowed(true, 3, &sent, true)) << "already sent in this meeting";
    EXPECT_TRUE(intraMeetingBatchAllowed(true, 4, &sent, true)) << "the next meeting";
    EXPECT_FALSE(intraMeetingBatchAllowed(false, 4, &sent, true)) << "the next meeting, not gathered yet";
}

// scan health: each guided check counts once, with its real points; "checked" with a prior_check of null is no check without points
TEST(ScanHealth, GuidedPoints)
{
    const auto of = [](const std::string& text) {
        Json::Value e;
        std::istringstream(text) >> e;
        return skid_slam::merge::RobotMerge::guidedPoints(e);
    };
    EXPECT_EQ(of(R"({"event":"guided_registration","points":[34584,31487]})"), std::optional<bool>(true));
    EXPECT_EQ(of(R"({"event":"guided_registration","points":[34584,0]})"), std::optional<bool>(false));
    EXPECT_EQ(of(R"({"event":"guided_registration"})"), std::optional<bool>(false));
    EXPECT_EQ(of(R"({"event":"guided","result":"prior_rejected","prior_check":{"points":[0,0]}})"), std::optional<bool>(false));
    EXPECT_FALSE(of(R"({"event":"guided","result":"checked","prior_check":null})").has_value());
    EXPECT_FALSE(of(R"({"event":"guided","result":"checked","prior_check":{"points":[9,9]}})").has_value());
    EXPECT_FALSE(of(R"({"event":"guided","result":"scans_asked"})").has_value());
}
