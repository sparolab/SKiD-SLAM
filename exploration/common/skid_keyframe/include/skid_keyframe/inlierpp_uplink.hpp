// SKiD-SLAM++: the InLiER++ PROTOCOL v1 robot side now comes from SKiD-SLAM core
// (core/include/skid_slam/replay/inlierpp_uplink.hpp, a copy of the source stack's header with only the namespace changed),
// so the adapter and the M2 replay share one encoder. This alias keeps official_keyframe_adapter.cpp verbatim.
#pragma once
#include "skid_slam/replay/inlierpp_uplink.hpp"

namespace skid_keyframe {
namespace uplink = skid_slam::replay::uplink;
}  // namespace skid_keyframe
