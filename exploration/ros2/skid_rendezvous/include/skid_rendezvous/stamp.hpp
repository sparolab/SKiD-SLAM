#pragma once
// ROS 2 only. The ros::Time operations the ROS 1 package uses on message stamps, on builtin_interfaces/Time, with
// ROS 1's arithmetic: seconds as sec + 1e-9 * nsec (ros::Time::toSec), construction from seconds as
// ros::Time::fromSec (floor of the seconds, rounded nanoseconds), comparison by (sec, nsec), zero as sec == nsec == 0.
// Every time comparison in the ported code then falls exactly as in the ROS 1 package. No rclcpp: the policy library
// and its tests stay free of a node or a clock.
#include <builtin_interfaces/msg/time.hpp>

#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace skid_rendezvous {

inline double stampSec(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

inline bool stampIsZero(const builtin_interfaces::msg::Time& t) { return t.sec == 0 && t.nanosec == 0; }

// a < b, as ros::Time::operator<
inline bool stampBefore(const builtin_interfaces::msg::Time& a, const builtin_interfaces::msg::Time& b) {
  return a.sec < b.sec || (a.sec == b.sec && a.nanosec < b.nanosec);
}

// ros::Time::fromSec (ROS 1 throws on a negative or out-of-range value; so does this)
inline builtin_interfaces::msg::Time stampFromSec(double t) {
  const double floor_s = std::floor(t);
  if (!std::isfinite(t) || floor_s < 0. || floor_s > 2147483647.)
    throw std::runtime_error("Time is out of dual 32-bit range");
  std::int64_t sec = static_cast<std::int64_t>(floor_s);
  std::int64_t nsec = std::llround((t - static_cast<double>(sec)) * 1e9);
  sec += nsec / 1000000000;
  nsec %= 1000000000;
  builtin_interfaces::msg::Time out;
  out.sec = static_cast<std::int32_t>(sec);
  out.nanosec = static_cast<std::uint32_t>(nsec);
  return out;
}

inline builtin_interfaces::msg::Time stampOf(std::uint32_t sec, std::uint32_t nsec) {
  builtin_interfaces::msg::Time out;
  out.sec = static_cast<std::int32_t>(sec + nsec / 1000000000u);
  out.nanosec = nsec % 1000000000u;
  return out;
}

}  // namespace skid_rendezvous
