#pragma once

#include "hexplore_rf_exploration/rssi_gradient.hpp"

namespace hexplore_rf_exploration {
namespace rssi {

// Seek, Don't Avoid Eqs. 1--4/9--10 adapted to dBm and a stationary transmitter.
// These are interpolation/support settings, NOT a propagation or range model.
struct GridConfig {
  // Development-only raw signal cue, separate from IDENTIFIABLE and covariance.
  // No calibrated confidence or peer-bearing claim. Requires the caller's same
  // live/causal pose-context guard; moving peers use allow_moving_peer_cue=true.
  bool raw_gradient_guidance = false;
  double cell_m = .5;
  double update_radius_m = 2.5;
  double kernel_sigma_m = .8;
  double minimum_support = .05;
  // The paper leaves its local window W unspecified. This circle is explicit.
  double aggregation_radius_m = 2.5;
  double maximum_gls_disagreement_rad = .7853981633974483;
  std::size_t maximum_cells = 4096;
};

// Recommended online entry point: guarded MUST be the current result of
// DirectedRssiHistory::estimate, which checks every peer odometry sample and
// current pose freshness. A failed guard is never promoted by interpolation.
// Grid uses its spatially thinned, local, same-context history only. Rebuilding
// from that history avoids retaining cells across transmitter/origin resets.
// Optional center is the receiver's current position in guarded's own frame.
// Default center is its last admitted RF sample position (explicit in metadata).
// Returns a normal DirectionResult with a distinct grid schema and grid_cells
// in diagnostics. All finite grid cells remain displayable when INSUFFICIENT;
// live-invalid inputs are never published as usable grids. For Raw mode the
// history owner disables only enforce_source_age_limit before estimation;
// current pose freshness, causal association and context checks still apply.
// Old RF timestamps/IDs are retained, not refreshed by recomputation. In opt-in
// moving-peer mode, motion is not attributed solely to the receiver. The raw
// flag exposes diagnostics.raw_gradient_cue without promoting the
// statistical validity fields.
DirectionResult inferGridDirection(
    const DirectionResult& guarded, const GridConfig& grid = GridConfig{},
    std::optional<Eigen::Vector2d> current_own_xy = std::nullopt);

// Offline convenience: validates immutable identities, frames, stationarity at
// RF samples, and timestamps using inferDirection. Inter-RF stationarity still
// requires the online DirectedRssiHistory overload above or an external audit.
// Raw mode disables RF source-age expiry here, matching the online history owner.
DirectionResult inferGridDirection(
    const std::vector<GradientSample>& samples,
    std::optional<double> now = std::nullopt,
    const GridConfig& grid = GridConfig{},
    const GradientConfig& validity = GradientConfig{});

Json::Value gridConfigValue(const GridConfig& config);

} // namespace rssi
} // namespace hexplore_rf_exploration
