// Part C, logging only: one JSON line with this robot's bundle and bids of the current round (no decision reads it).
#pragma once
#include <array>
#include <functional>
#include <string>
#include <vector>

#include "skid_slam/coop/cbba.hpp"

namespace skid_slam {
namespace coop {

// way_m / gain_m3: per own region index; value(i): the robot's own value of region i alone (BundleValue of {i}).
// {"round":r,"pinned":"k","bundle":["k",..],"path":["k",..],"regions":[{"key":"k","region":i,"gain_m3":g,
//  "way_m":w,"value":v,"bid":y,"winner":"robot","bundle_pos":p}, ..]}   (way/value: null when not finite;
// bundle_pos -1: not in this robot's bundle; key "": the own region falls under no key)
std::string bidsJson(const Agent& a, const std::vector<double>& way_m, const std::vector<double>& gain_m3,
                     const std::function<double(int)>& value,
                     const std::vector<std::array<double, 2>>* centres = nullptr);

}  // namespace coop
}  // namespace skid_slam
