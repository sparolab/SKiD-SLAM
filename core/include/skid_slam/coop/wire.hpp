// Byte encoding of the cooperative-exploration messages (ROS-free). Carried as std_msgs/UInt8MultiArray on the link
// outbox like the merge messages (M3_PLAN.md, interface contract):
//   /robotN/skid/out/coop_auction  -> /<b>/skid/link/robotN/coop_auction   (AuctionMsg, encodeAuction)
//   /robotN/skid/out/coop_terrain  -> /<b>/skid/link/robotN/coop_terrain   (terrain cells, terrain.hpp encodeTerrain)
// Little endian. decode* throw std::runtime_error on a cut or malformed message.
#pragma once

#include <cstdint>
#include <vector>

#include "skid_slam/coop/cbba.hpp"
#include "skid_slam/coop/meet.hpp"

namespace skid_slam {
namespace coop {

std::vector<std::uint8_t> encodeAuction(const AuctionMsg& m);
AuctionMsg decodeAuction(const std::vector<std::uint8_t>& b);
// planned meetings: /robotN/skid/out/coop_epoch -> /<b>/skid/link/robotN/coop_epoch (MeetMsg, meet.hpp)
std::vector<std::uint8_t> encodeMeet(const MeetMsg& m);
MeetMsg decodeMeet(const std::vector<std::uint8_t>& b);

}  // namespace coop
}  // namespace skid_slam
