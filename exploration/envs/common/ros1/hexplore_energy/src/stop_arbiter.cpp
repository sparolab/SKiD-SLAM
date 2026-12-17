#include "hexplore_energy/stop_arbiter.hpp"

#include <algorithm>
#include <cmath>

namespace hexplore_energy {

namespace {
constexpr std::int8_t kNoStop = 0;
constexpr std::int8_t kFullStop = 2;
}  // namespace

StopArbiterConfig::StopArbiterConfig() {
  // The upstream stop input is commonly event driven, so it does not expire
  // unless a launch file explicitly supplies a timeout.
  inputs[static_cast<std::size_t>(StopInputSource::Existing)] =
      StopInputPolicy{true, 0.0, StaleStopPolicy::Ignore, false};

  // Once a battery request has been observed, losing that periodic safety
  // signal fails closed. Absence at startup is allowed so bringup ordering
  // cannot deadlock the vehicle.
  inputs[static_cast<std::size_t>(StopInputSource::Battery)] =
      StopInputPolicy{true, 1.0, StaleStopPolicy::FullStop, false};

  // Operator input is optional and disabled until configured by the wrapper.
  inputs[static_cast<std::size_t>(StopInputSource::Operator)] =
      StopInputPolicy{false, 1.0, StaleStopPolicy::Ignore, false};
}

StopArbiter::StopArbiter(const StopArbiterConfig& config) : config_(config) {}

std::size_t StopArbiter::index(StopInputSource source) noexcept {
  return static_cast<std::size_t>(source);
}

std::int8_t StopArbiter::normalizeLevel(int level) noexcept {
  return static_cast<std::int8_t>(std::clamp(level, static_cast<int>(kNoStop),
                                             static_cast<int>(kFullStop)));
}

bool StopArbiter::update(StopInputSource source, int stop_level,
                         double stamp_s) noexcept {
  const auto input_index = index(source);
  if (input_index >= states_.size() || !config_.inputs[input_index].enabled ||
      !std::isfinite(stamp_s)) {
    return false;
  }

  states_[input_index] = InputState{true, normalizeLevel(stop_level), stamp_s};
  return true;
}

void StopArbiter::clear(StopInputSource source) noexcept {
  const auto input_index = index(source);
  if (input_index < states_.size()) {
    states_[input_index] = InputState{};
  }
}

void StopArbiter::reset() noexcept {
  for (auto& state : states_) {
    state = InputState{};
  }
}

StopArbiterResult StopArbiter::evaluate(double now_s) const noexcept {
  StopArbiterResult result;
  const bool valid_now = std::isfinite(now_s);

  for (std::size_t i = 0; i < states_.size(); ++i) {
    const auto& policy = config_.inputs[i];
    const auto& state = states_[i];
    auto& status = result.inputs[i];
    status.received = state.received;
    status.requested_level = state.level;

    if (!policy.enabled) {
      continue;
    }

    if (!state.received) {
      status.contributed_level =
          policy.fail_safe_when_missing ? kFullStop : kNoStop;
    } else {
      const double age_s = now_s - state.stamp_s;
      const bool stamp_from_future =
          !valid_now || !std::isfinite(state.stamp_s) ||
          age_s < -std::abs(config_.future_stamp_tolerance_s);
      const bool timed_out =
          policy.timeout_s > 0.0 && age_s > policy.timeout_s;
      status.stale = stamp_from_future || timed_out;
      status.valid = !status.stale;

      if (status.valid) {
        status.contributed_level = state.level;
      } else {
        result.any_stale = true;
        switch (policy.stale_policy) {
          case StaleStopPolicy::Ignore:
            status.contributed_level = kNoStop;
            break;
          case StaleStopPolicy::HoldLast:
            status.contributed_level = state.level;
            break;
          case StaleStopPolicy::FullStop:
            status.contributed_level = kFullStop;
            break;
        }
      }
    }

    result.final_stop =
        std::max(result.final_stop, status.contributed_level);
  }

  return result;
}

}  // namespace hexplore_energy
