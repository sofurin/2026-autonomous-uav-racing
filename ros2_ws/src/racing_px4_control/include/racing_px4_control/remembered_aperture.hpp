#pragma once
#include "racing_px4_control/aperture_region_crossing.hpp"
namespace racing_px4_control {
// Additional bounds at the gate center, in the SAME physical control frame.
// The caller must establish the common calibration/world/mission scope.
// These are total bounds through valid_until_s, not fit residuals or rates.
struct RelativeApertureErrorBounds {
  double center_m{-1.}, normal_rad{-1.}, in_plane_rad{-1.}, valid_until_s{-1.};
};
struct RememberedApertureResult {
  std::optional<PlannerObservation> geometry;
  std::string reason;
  double full_source_time_s{0.}, partial_source_time_s{0.};
};
// Retains the complete source's geometry and source time, adds explicit
// temporal error, and uses the partial polygon ONLY as an extra selection
// restriction. No unobserved side or unknown partial angle enlarges the hole.
RememberedApertureResult prepare_remembered_aperture(
  const PlannerObservation& full, const PlannerObservation& partial,
  const RelativeApertureErrorBounds&, double now_s, const PlannerCrossingPolicy&);
// Separate same-image route: transport must bind preserved full evidence to
// the exact current image. Never count the two sources as independent frames.
RememberedApertureResult prepare_same_image_aperture(
  const PlannerObservation& full, const PlannerObservation& partial,
  const RelativeApertureErrorBounds&, double now_s, const PlannerCrossingPolicy&);
}
