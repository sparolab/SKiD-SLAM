#pragma once

// Pure C++ contract/math used by the live TARE selector and its replay tests.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace rssi_viewpoint
{
constexpr double kLambda = 0.5;
constexpr double kValiditySeconds = 10.0;
struct Cue
{
  bool usable = false;
  std::string source_mode = "moving_peer";
  std::string source_id;
  std::string frame;
  std::string origin_epoch;
  double origin_stamp = 0;
  double source_stamp = 0;
  double publish_stamp = 0;
  double own_pose_stamp = 0;
  double peer_pose_stamp = 0;
  double gx = 0;
  double gy = 0;
  double signal_confidence = 1.0;
};
// Diagnostics and scoring share one fail-closed contract. The pose freshness
// bound remains independent of the original RF source's ten-second lifetime.
inline const char* CueRejectionReason(const Cue& cue, const std::string& frame, double now)
{
  if (!cue.usable) return "cue_unavailable";
  const bool fixed = cue.source_mode == "fixed_anchor";
  if ((!fixed && cue.source_mode != "moving_peer") || (fixed && cue.source_id.empty()))
    return "invalid_RF_source";
  if (frame.empty() || cue.frame.empty()) return "invalid_frame";
  if (cue.frame != frame) return "frame_mismatch";
  if (cue.origin_epoch.empty()) return "invalid_metadata";
  if (!std::isfinite(now) || !std::isfinite(cue.source_stamp) || !std::isfinite(cue.publish_stamp) ||
      !std::isfinite(cue.origin_stamp) ||
      !std::isfinite(cue.own_pose_stamp) ||
      (!fixed && (!std::isfinite(cue.peer_pose_stamp) || cue.peer_pose_stamp <= 0)) ||
      cue.own_pose_stamp <= 0 ||
      cue.source_stamp <= 0 || cue.origin_stamp <= 0)
    return "invalid_time";
  if (!std::isfinite(cue.gx) || !std::isfinite(cue.gy) ||
      !std::isfinite(std::hypot(cue.gx, cue.gy)) || std::hypot(cue.gx, cue.gy) <= 1e-12)
    return "invalid_vector";
  if (cue.publish_stamp > now || cue.source_stamp > now ||
      cue.own_pose_stamp > now || (!fixed && cue.peer_pose_stamp > now))
    return "future_timestamp";
  if (cue.source_stamp < cue.origin_stamp || cue.publish_stamp < cue.source_stamp ||
      cue.own_pose_stamp > cue.publish_stamp || (!fixed && cue.peer_pose_stamp > cue.publish_stamp) ||
      cue.own_pose_stamp < cue.origin_stamp)
    return "noncausal_timestamp";
  if (now - cue.own_pose_stamp > .5) return "own_pose_stale";
  if (!fixed && now - cue.peer_pose_stamp > .5) return "peer_pose_stale";
  if (now - cue.source_stamp >= kValiditySeconds) return "rf_source_expired";
  return "none";
}
inline double AgeDecay(const Cue& cue, const std::string& frame, double now)
{
  if (std::strcmp(CueRejectionReason(cue, frame, now), "none") != 0) return 0;
  return std::max(0.0, 1.0 - (now - cue.source_stamp) / kValiditySeconds);
}
inline double Cosine(double gx, double gy, double dx, double dy)
{
  const double gradient_norm = std::hypot(gx, gy), displacement_norm = std::hypot(dx, dy);
  if (!std::isfinite(gradient_norm) || !std::isfinite(displacement_norm) ||
      gradient_norm <= 1e-12 || displacement_norm <= 1e-12) return 0;
  return std::max(-1.0, std::min(1.0, (gx / gradient_norm) * (dx / displacement_norm) +
                                      (gy / gradient_norm) * (dy / displacement_norm)));
}
inline double Score(int marginal, double cosine, double age_decay, double lambda = kLambda)
{
  return marginal * (1.0 + lambda * age_decay * cosine);
}
}  // namespace rssi_viewpoint
