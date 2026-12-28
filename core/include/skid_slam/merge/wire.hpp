// Byte encoding of the inter-robot merge messages (ROS-free), for transports that carry bytes (the ROS 1 / ROS 2
// nodes put them in std_msgs/UInt8MultiArray; the link relay forwards them without parsing). Little-endian, as
// the worker records. The offline replay passes the structs in memory and does not use this.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "skid_slam/merge/robot_merge.hpp"

namespace skid_slam {
namespace merge {
namespace wire {

std::vector<std::uint8_t> encode(const KeyframeMsg& m);
std::vector<std::uint8_t> encode(const ScanRequestMsg& m);
std::vector<std::uint8_t> encode(const ScanResponseMsg& m);  // points copied (nullptr: not there)
std::vector<std::uint8_t> encode(const TransformMsg& m);
std::vector<std::uint8_t> encode(const KfPoseBatchMsg& m);  // poses as x y z roll pitch yaw (double)
std::vector<std::uint8_t> encode(const KfPoseAckMsg& m);
std::vector<std::uint8_t> encode(const MeetStateMsg& m);

// throw std::runtime_error on a cut or malformed message
std::shared_ptr<KeyframeMsg> decodeKeyframe(const std::vector<std::uint8_t>& b);
std::shared_ptr<ScanRequestMsg> decodeScanRequest(const std::vector<std::uint8_t>& b);
std::shared_ptr<ScanResponseMsg> decodeScanResponse(const std::vector<std::uint8_t>& b);  // points own their storage
std::shared_ptr<TransformMsg> decodeTransform(const std::vector<std::uint8_t>& b);
std::shared_ptr<KfPoseBatchMsg> decodeKfPoseBatch(const std::vector<std::uint8_t>& b);
std::shared_ptr<KfPoseAckMsg> decodeKfPoseAck(const std::vector<std::uint8_t>& b);
std::shared_ptr<MeetStateMsg> decodeMeetState(const std::vector<std::uint8_t>& b);

// SKID_MATCHER=solid: a keyframe's payload without InLiER (id and sensor pose, no tokens), as the worker's parser reads it.
std::vector<std::uint8_t> posePayload(std::uint64_t id, const Eigen::Matrix4d& T_ws);

// The keyframe id at the start of an InLiER++ PROTOCOL v1 payload (unsigned LEB128); throws if cut.
std::uint64_t payloadKeyframeId(const std::vector<std::uint8_t>& payload);

}  // namespace wire
}  // namespace merge
}  // namespace skid_slam
