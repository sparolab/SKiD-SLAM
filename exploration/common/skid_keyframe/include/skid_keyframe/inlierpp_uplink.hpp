// The robot side of the InLiER++ PROTOCOL v1 is SKiD-SLAM core's core/include/skid_slam/replay/inlierpp_uplink.hpp, so
// that the adapter and the offline replay share one encoder. This header gives it the adapter's namespace.
#pragma once
#include "skid_slam/replay/inlierpp_uplink.hpp"

namespace skid_keyframe {
namespace uplink = skid_slam::replay::uplink;
}  // namespace skid_keyframe
