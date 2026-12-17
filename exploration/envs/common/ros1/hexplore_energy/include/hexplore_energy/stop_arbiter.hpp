#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace hexplore_energy {

// Keep these values aligned with the upstream AEDE pathFollower semantics:
// 0 permits motion, 1 suppresses linear motion, and 2 suppresses both linear
// and angular motion.
enum class StopInputSource : std::size_t {
  Existing = 0,
  Battery = 1,
  Operator = 2,
  Count = 3,
};

enum class StaleStopPolicy {
  Ignore,
  HoldLast,
  FullStop,
};

struct StopInputPolicy {
  bool enabled{true};

  // A non-positive timeout disables age-based expiration. This is useful for
  // latched/event-driven upstream stop requests.
  double timeout_s{0.0};
  StaleStopPolicy stale_policy{StaleStopPolicy::Ignore};

  // Missing optional inputs normally make no contribution. Set this only for
  // an input whose absence must fail safe at startup.
  bool fail_safe_when_missing{false};
};

struct StopArbiterConfig {
  StopArbiterConfig();

  std::array<StopInputPolicy,
             static_cast<std::size_t>(StopInputSource::Count)>
      inputs;
  double future_stamp_tolerance_s{1.0e-6};
};

struct StopInputStatus {
  bool received{false};
  bool valid{false};
  bool stale{false};
  std::int8_t requested_level{0};
  std::int8_t contributed_level{0};
};

struct StopArbiterResult {
  std::int8_t final_stop{0};
  bool any_stale{false};
  std::array<StopInputStatus,
             static_cast<std::size_t>(StopInputSource::Count)>
      inputs;
};

// ROS-independent arbitration core. Callers provide timestamps from one
// consistent clock (ROS simulation time in the node wrapper).
class StopArbiter {
 public:
  explicit StopArbiter(const StopArbiterConfig& config = StopArbiterConfig{});

  // Returns false for a non-finite timestamp or when the source is disabled.
  // Stop levels are saturated to the pathFollower range [0, 2].
  bool update(StopInputSource source, int stop_level, double stamp_s) noexcept;
  void clear(StopInputSource source) noexcept;
  void reset() noexcept;

  [[nodiscard]] StopArbiterResult evaluate(double now_s) const noexcept;
  [[nodiscard]] const StopArbiterConfig& config() const noexcept {
    return config_;
  }

 private:
  struct InputState {
    bool received{false};
    std::int8_t level{0};
    double stamp_s{0.0};
  };

  static std::size_t index(StopInputSource source) noexcept;
  static std::int8_t normalizeLevel(int level) noexcept;

  StopArbiterConfig config_;
  std::array<InputState,
             static_cast<std::size_t>(StopInputSource::Count)>
      states_{};
};

}  // namespace hexplore_energy
