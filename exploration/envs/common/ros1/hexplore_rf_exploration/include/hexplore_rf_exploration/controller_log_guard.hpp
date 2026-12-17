#pragma once

#include <ostream>

namespace hexplore_rf_exploration {
namespace controller_log {

constexpr std::streamoff kSizeStopBytes = 128 * 1024 * 1024;

// Called after the existing write and flush. The opt-in disables only the size
// stop; an actual stream failure remains terminal regardless of this switch.
inline bool stopRequired(std::ostream& stream, bool size_stop_enabled = true) {
  if (!stream) return true;
  return size_stop_enabled && stream.tellp() > std::streampos(kSizeStopBytes);
}

enum class Action { Continue, SuspendDiagnosticFile, StopController };

// Unbudgeted runs still bound verbose diagnostic files to protect storage, but
// recording is not a motion authority. A full/broken file disables only that
// sink; events and the current compact status continue on their ROS topics.
inline Action action(std::ostream& stream, bool size_stop_enabled, bool run_until_merged) {
  const bool limited = stopRequired(stream, run_until_merged || size_stop_enabled);
  if (!limited) return Action::Continue;
  return run_until_merged ? Action::SuspendDiagnosticFile : Action::StopController;
}

}  // namespace controller_log
}  // namespace hexplore_rf_exploration
