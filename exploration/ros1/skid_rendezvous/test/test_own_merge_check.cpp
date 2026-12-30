// The per-robot controller accepts the merge state the per-robot merge node (skidMergeNode) publishes: the state is
// built with the node's own builder (skid_slam/merge_state.hpp) from a keyframe descriptor as the keyframe adapter
// fills it, and fed to the controller's check. A state without the robot's own origin keeps the controller in
// PRE_MERGE_GRADIENT_ONLY with "own_origin_mismatch".
#include <gtest/gtest.h>
#include "skid_rendezvous/own_merge_check.hpp"
#include "skid_slam/merge_state.hpp"

namespace {

using skid_rendezvous::rssi::FrameIdentity;
using skid_rendezvous::rssi::ownMergeHoldsTeam;

const std::set<std::string> kTeam{"robot1", "robot2", "robot3"};

skid_msgs::CommergeDescriptor ownDescriptor()
{
    skid_msgs::CommergeDescriptor d;  // as official_keyframe_adapter fills it
    d.robot_id = "robot1";
    d.pose_reference_mode = "local_origin";
    d.origin_epoch = 3;
    d.origin_source_stamp = ros::Time(12, 345000000);
    d.local_map_frame = "robot1/map";
    return d;
}

FrameIdentity controllerOrigin()
{
    FrameIdentity o;  // the controller's view of its own origin (same origin message as the adapter)
    o.frame_id = "robot1/map";
    o.origin_epoch = 3;
    o.origin_source_stamp_s = ros::Time(12, 345000000).toSec();
    return o;
}

std::map<std::string, Eigen::Matrix4d> mates(bool robot3)
{
    std::map<std::string, Eigen::Matrix4d> f;
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 3) = -24.6;
    f["robot2"] = T;
    if (robot3)
        f["robot3"] = T;
    return f;
}

const std::map<std::string, std::string> kFrames{{"robot1", "robot1/map"}, {"robot2", "robot2/map"},
                                                 {"robot3", "robot3/map"}};

}  // namespace

TEST(OwnMergeCheck, MergeNodeStateHoldsTeam)
{
    const auto d = ownDescriptor();
    const auto s = skid_slam::ros1::mergeState("robot1", 3, mates(true), kFrames, &d, ros::Time(250));
    EXPECT_EQ(ownMergeHoldsTeam(s, "robot1", kTeam, true, controllerOrigin(), "robot1/map"), "");
}

TEST(OwnMergeCheck, WithoutOwnDescriptorTheOriginMismatches)
{
    // empty origin fields in the own row
    const auto s = skid_slam::ros1::mergeState("robot1", 3, mates(true), kFrames, nullptr, ros::Time(250));
    EXPECT_EQ(ownMergeHoldsTeam(s, "robot1", kTeam, true, controllerOrigin(), "robot1/map"), "own_origin_mismatch");
}

TEST(OwnMergeCheck, NewOriginInTheControllerIsAMismatch)
{
    const auto d = ownDescriptor();
    const auto s = skid_slam::ros1::mergeState("robot1", 3, mates(true), kFrames, &d, ros::Time(250));
    auto o = controllerOrigin();
    o.origin_epoch = 4;
    EXPECT_EQ(ownMergeHoldsTeam(s, "robot1", kTeam, true, o, "robot1/map"), "own_origin_mismatch");
}

TEST(OwnMergeCheck, TwoOfThreeIsNotTheTeam)
{
    const auto d = ownDescriptor();
    const auto s = skid_slam::ros1::mergeState("robot1", 3, mates(false), kFrames, &d, ros::Time(250));
    EXPECT_EQ(ownMergeHoldsTeam(s, "robot1", kTeam, true, controllerOrigin(), "robot1/map"),
              "not_all_configured_robots_aligned");
}

TEST(OwnMergeCheck, AnotherRobotsStateIsNotOwn)
{
    const auto d = ownDescriptor();
    const auto s = skid_slam::ros1::mergeState("robot1", 3, mates(true), kFrames, &d, ros::Time(250));
    EXPECT_EQ(ownMergeHoldsTeam(s, "robot2", kTeam, true, controllerOrigin(), "robot2/map"), "anchor_is_not_this_robot");
}
