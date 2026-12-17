#pragma once

#include <algorithm>
#include <cmath>

namespace hexplore_energy
{

// A small, dependency-free low-pass filter.  Invalid samples and non-positive
// time steps deliberately leave the filter unchanged; this is important when
// Gazebo is paused or /clock jumps backwards during a reset.
class FirstOrderFilter
{
public:
  explicit FirstOrderFilter(const double time_constant_s = 0.0)
    : time_constant_s_(sanitizeTimeConstant(time_constant_s))
  {
  }

  double update(const double input, const double dt_s)
  {
    if (!std::isfinite(input) || !std::isfinite(dt_s) || dt_s <= 0.0)
    {
      return value_;
    }

    if (!initialized_)
    {
      value_ = input;
      initialized_ = true;
      return value_;
    }

    if (time_constant_s_ <= 0.0)
    {
      value_ = input;
      return value_;
    }

    // -expm1(-x) remains accurate for very small x.
    const double alpha = std::clamp(-std::expm1(-dt_s / time_constant_s_), 0.0, 1.0);
    value_ += alpha * (input - value_);
    if (!std::isfinite(value_))
    {
      reset();
    }
    return value_;
  }

  void reset(const double value = 0.0, const bool initialized = false)
  {
    value_ = std::isfinite(value) ? value : 0.0;
    initialized_ = initialized;
  }

  void setTimeConstant(const double time_constant_s)
  {
    time_constant_s_ = sanitizeTimeConstant(time_constant_s);
  }

  [[nodiscard]] double value() const { return value_; }
  [[nodiscard]] double timeConstant() const { return time_constant_s_; }
  [[nodiscard]] bool initialized() const { return initialized_; }

private:
  static double sanitizeTimeConstant(const double time_constant_s)
  {
    return std::isfinite(time_constant_s) && time_constant_s > 0.0 ? time_constant_s : 0.0;
  }

  double time_constant_s_{0.0};
  double value_{0.0};
  bool initialized_{false};
};

}  // namespace hexplore_energy
