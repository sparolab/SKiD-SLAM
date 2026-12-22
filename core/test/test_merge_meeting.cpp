// Actual RobotMerge send/receive paths, with only the external registration worker stubbed.
#include <gtest/gtest.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include "skid_slam/merge/wire.hpp"

using namespace skid_slam::merge;
namespace {
class MergeMeeting : public ::testing::Test
{
protected:
    std::string dir;
    std::unique_ptr<RobotMerge> robot;
    std::vector<skid_slam::link::Message> out;

    void SetUp() override
    {
        char path[] = "/tmp/skid-merge-meeting-XXXXXX";
        const auto p = mkdtemp(path);
        ASSERT_NE(p, nullptr);
        dir = p;
        createRobot(true);
    }
    void createRobot(bool meetings)
    {
        MergeOptions o;
        o.out_dir = dir;
        o.intra = true;
        o.intra_at_meetings = meetings;
        o.worker.rssi = false;
        o.worker.python = "/usr/bin/python3";
        o.worker.worker = SKID_TEST_MERGE_WORKER;
        RobotMerge::Outbox box;
        box.send = [this](const std::string& to, const std::string& type, std::uint64_t bytes, double t,
                          std::shared_ptr<const void> payload) {
            skid_slam::link::Message m;
            m.from = "robot1"; m.to = to; m.type = type; m.bytes = bytes; m.sent = t; m.payload = payload;
            out.push_back(m);
        };
        box.broadcast = [send = box.send](const std::string& type, std::uint64_t bytes, double t,
                                          std::shared_ptr<const void> payload) { send("", type, bytes, t, payload); };
        robot = std::make_unique<RobotMerge>(o, std::vector<std::string>{"robot1", "robot2"}, "robot1", box,
            [](std::uint64_t, auto done) { done(nullptr); });
    }
    void TearDown() override
    {
        robot.reset();
        if (!dir.empty()) std::filesystem::remove_all(dir);  // only this fixture's mkdtemp directory
    }
    template<class T> void receive(const std::string& type, const T& value, double at)
    {
        skid_slam::link::Message m;
        m.from = "robot2"; m.to = "robot1"; m.type = type;
        m.payload = std::make_shared<T>(value);
        robot->receive(m, at);
    }
    void peer(std::uint64_t epoch, std::uint64_t seq, double stamp, bool gather, double at)
    { receive("meet_state", MeetStateMsg{epoch, seq, stamp, gather}, at); }
    void correction(double x, double at)
    {
        Eigen::Matrix4d c = Eigen::Matrix4d::Identity(); c(0, 3) = x;
        robot->ownIntraCorrection(at, {{1.0, c}});
    }
    void seed()
    {
        robot->ownKeyframe(1.0, 7, Eigen::Matrix4d::Identity(), {7}, -40);
        correction(1.0, 2.0);
        out.clear();
    }
    std::vector<KfPoseBatchMsg> batches() const
    {
        std::vector<KfPoseBatchMsg> result;
        for (const auto& m : out)
            if (m.type == "kf_pose") result.push_back(*std::static_pointer_cast<const KfPoseBatchMsg>(m.payload));
        return result;
    }
    int count(const std::string& type) const
    { int n = 0; for (const auto& m : out) if (m.type == type) ++n; return n; }
    int events(const std::string& name) const
    {
        std::ifstream f(dir + "/events_robot1.jsonl");
        Json::Value v; std::string line; int n = 0;
        while (std::getline(f, line)) { std::istringstream in(line); in >> v; if (v["event"] == name) ++n; }
        return n;
    }
};

TEST_F(MergeMeeting, WaitsForBothRobotsAndSendsOncePerEpoch)
{
    seed();
    robot->meetState(true, 3, 10);
    peer(3, 1, 10, false, 10);  // original bug: the other robot is still travelling
    EXPECT_TRUE(batches().empty());
    peer(2, 2, 11, true, 11);
    EXPECT_TRUE(batches().empty());
    peer(3, 3, 12, true, 12);
    ASSERT_EQ(batches().size(), 1u);
    EXPECT_EQ(batches()[0].meeting->epoch, 3u);
    receive("kf_pose_ack", KfPoseAckMsg{batches()[0].seq}, 12.1);
    correction(2, 13);
    peer(3, 4, 20, true, 20);
    EXPECT_EQ(batches().size(), 1u);  // even after ACK + cooldown, one batch per meeting
}

TEST_F(MergeMeeting, RejectsOutsideGatherOldEpochLegacyAndWrongOwnerWithoutAck)
{
    KfPoseBatchMsg b;
    b.robot = "robot2"; b.seq = 7; b.poses = {{7, Eigen::Matrix4d::Identity()}};
    b.meeting = MeetStateMsg{3, 1, 10, true};
    receive("kf_pose", b, 10);  // receiver still travelling
    robot->meetState(true, 3, 11);
    b.meeting.reset(); receive("kf_pose", b, 12);  // no meeting evidence
    b.meeting = MeetStateMsg{2, 2, 12, true}; receive("kf_pose", b, 12);
    b.meeting = MeetStateMsg{3, 3, 12, true}; receive("kf_pose", b, 18);  // stale
    b.meeting = MeetStateMsg{3, 4, 19, true}; b.robot = "robot3"; receive("kf_pose", b, 19);
    EXPECT_EQ(count("kf_pose_ack"), 0);
    EXPECT_EQ(events("intra_batch_rejected"), 5);
    EXPECT_EQ(events("intra_batch_applied"), 0);
    // An embedded sender state works even if its separate heartbeat topic arrives later.
    b.robot = "robot2"; receive("kf_pose", b, 19);
    EXPECT_EQ(count("kf_pose_ack"), 1);
    EXPECT_EQ(events("intra_batch_applied"), 1);
    receive("kf_pose", b, 19.1);  // duplicate is ACKed, not reapplied
    EXPECT_EQ(count("kf_pose_ack"), 2);
    robot->meetState(false, 3, 20);
    b.seq = 8; b.meeting = MeetStateMsg{3, 5, 20, true}; receive("kf_pose", b, 20);
    EXPECT_EQ(count("kf_pose_ack"), 2);
}

TEST_F(MergeMeeting, LateGatherCannotOverwriteNewerDeparture)
{
    seed(); robot->meetState(true, 3, 10);
    peer(3, 10, 11, false, 11);
    peer(3, 9, 11, true, 11);  // same timestamp, older sequence
    EXPECT_TRUE(batches().empty());
    KfPoseBatchMsg b;
    b.robot = "robot2"; b.seq = 1; b.meeting = MeetStateMsg{3, 9, 11, true};
    receive("kf_pose", b, 11);
    EXPECT_EQ(count("kf_pose_ack"), 0);
    EXPECT_EQ(events("intra_batch_rejected"), 1);
}

TEST_F(MergeMeeting, RetainsUnackedPosesAndCooldownDoesNotConsumeNextEpoch)
{
    seed(); robot->meetState(true, 3, 10); peer(3, 1, 10, true, 10);
    ASSERT_EQ(batches().size(), 1u);
    robot->meetState(false, 3, 11);  // drop the batch or ACK
    EXPECT_EQ(events("intra_batch_unacked"), 1);
    correction(2, 11.5);  // must supersede the unacked value, not be overwritten by it
    robot->meetState(true, 4, 12); peer(4, 2, 12, true, 12);
    EXPECT_EQ(batches().size(), 1u);  // cooldown, not a consumed per-epoch quota
    peer(4, 3, 16, true, 16);
    ASSERT_EQ(batches().size(), 2u);
    EXPECT_DOUBLE_EQ(batches().back().poses.at(0).second(0, 3), 2);
    EXPECT_EQ(batches().back().meeting->epoch, 4u);
    // A late ACK of the old seq must not clear the new in-flight batch.
    receive("kf_pose_ack", KfPoseAckMsg{batches().front().seq}, 16.1);
    EXPECT_EQ(events("intra_batch_acked"), 0);
    receive("kf_pose_ack", KfPoseAckMsg{batches().back().seq}, 16.2);
    EXPECT_EQ(events("intra_batch_acked"), 1);
    robot->meetState(false, 4, 17); robot->meetState(true, 5, 22); peer(5, 4, 22, true, 22);
    EXPECT_EQ(batches().size(), 2u);  // ACKed poses need no further retry
}

TEST_F(MergeMeeting, LostBatchIsResentAtNextMeetingWithoutNewCorrection)
{
    seed(); robot->meetState(true, 3, 10); peer(3, 1, 10, true, 10);
    robot->meetState(true, 4, 20); peer(4, 2, 20, true, 20);  // direct epoch transition also releases old flight
    ASSERT_EQ(batches().size(), 2u);
    EXPECT_DOUBLE_EQ(batches().back().poses.at(0).second(0, 3), 1);
    EXPECT_GT(batches().back().seq, batches().front().seq);
}

TEST_F(MergeMeeting, HeartbeatsContinueWhenStationaryAndRejectExpiredEvidence)
{
    seed(); robot->meetState(true, 3, 10);
    robot->timeouts(11); robot->timeouts(11.1); robot->timeouts(12);
    EXPECT_EQ(count("meet_state"), 3);
    peer(3, 1, 10, true, 16);  // held in a link queue too long
    EXPECT_TRUE(batches().empty());
    peer(3, 2, 18, true, 17);  // future stamp
    EXPECT_TRUE(batches().empty());
    peer(3, 3, 17, true, 17);
    EXPECT_EQ(batches().size(), 1u);
}

TEST_F(MergeMeeting, ContinuousModeStillWorksWithoutMeetingEvidence)
{
    robot.reset(); createRobot(false); seed();
    robot->timeouts(10);
    EXPECT_EQ(count("meet_state"), 0);
    // A link proof still triggers sending in continuous mode (unrelated ACK, no gather).
    receive("kf_pose_ack", KfPoseAckMsg{999}, 10);
    ASSERT_EQ(batches().size(), 1u);
    EXPECT_FALSE(batches().front().meeting);
    receive("kf_pose_ack", KfPoseAckMsg{999}, 51);
    EXPECT_EQ(batches().size(), 2u);  // timeout resends without waiting for a meeting
    KfPoseBatchMsg legacy;
    legacy.robot = "robot2"; legacy.seq = 1; legacy.poses = {{42, Eigen::Matrix4d::Identity()}};
    receive("kf_pose", legacy, 52);
    EXPECT_EQ(count("kf_pose_ack"), 1);
    EXPECT_EQ(events("intra_batch_applied"), 1);
}
}  // namespace
