#pragma once
#include <racing_planning/global_spline_continuous_witness.hpp>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace racing_px4_control {
// All geometry is in the PX4 controller's local frame. This is an observation,
// not an execution command; the controller separately checks identity/alignment.
struct ApproachAnchor {
  double source_time_s{0.};
  std::array<double,3> target{}, normal{};
};
// Version 1 declares margins already embedded in the supplied nominal polygon.
// Assumed body dimensions remain subject to geometry_verified; this is no certificate.
struct NominalApertureBudget {
  std::uint8_t version{0};
  double body_width_m{0.}, body_height_m{0.}, tracking_error_m{0.}, safety_margin_m{0.};
};
struct PlannerObservation {
  std::uint32_t epoch{0};
  std::uint64_t track_id{0};
  double source_time_s{0.};
  bool complete_frame{false}, error_region_checked{false}, error_region_nonempty{false};
  double center_error_m{-1.}, normal_error_rad{-1.}, in_plane_error_rad{-1.};
  std::array<double,3> target{}, normal{};
  std::vector<std::array<double,3>> polygon;
  // A full observation's geometry anchor is distinct from its proposed crossing point.
  std::optional<std::array<double,3>> measured_center;
  // Source-matched measured rectangle and camera model; view planning, not clearance proof.
  std::optional<double> minimum_view_standoff_m;
  // Full-view association retained only for a bounded partial-view approach.
  std::optional<ApproachAnchor> approach_anchor;
  NominalApertureBudget nominal_budget;
  std::uint8_t opening_region_version{0};
  std::vector<std::array<double,3>> opening_polygon;
  // Optional center-point selection restriction in the aperture plane. This
  // can only narrow the independently checked physical/body clearance region.
  std::vector<std::array<double,3>> selection_polygon;
  // Explicit temporal error coverage for a derived aperture. The original
  // complete source timestamp remains source_time_s; partials cannot refresh it.
  std::optional<double> geometry_valid_until_s;
};
bool valid_partial_approach_observation(const PlannerObservation& observation, double now_s);
struct PlannerCrossingPolicy {
  bool geometry_verified{false};
  // Independent region route: mutually exclusive with the legacy reference trial.
  // Requires an admitted geometry/error budget; nominal shadow regions alone cannot authorize it.
  bool independent_aperture{false};
  double aperture_slab_half_depth_m{.25};
  // Opt-in modeled opening + 3D body path check. Error/thickness must be explicit.
  bool aperture_body_envelope{false};
  std::array<double,3> body_dimensions_m{.4,.4,.2};
  std::array<double,3> body_center_offset_m{0.,0.,0.}; // FRD relative to controlled point
  double body_attitude_error_rad{-1.};
  double gate_half_thickness_m{-1.};
  // Experimental execution under the existing controller's GateAlign admission.
  // This does not certify an unknown opening or change shadow authorization.
  bool allow_controller_aligned_trial{false};
  std::uint32_t maximum_gate_count{3};
  double maximum_age_s{.2};
  double maximum_speed_m_s{.65};
  double maximum_acceleration_m_s2{.6};
  double maximum_duration_s{12.};
  double post_distance_m{.5};
  // Total execution tracking tolerance; independent aperture erosion tops up
  // the producer's explicitly declared embedded tracking margin to this value.
  // Legacy controller-aligned trial behavior is unchanged.
  double tracking_allowance_m{.08};
  double tracking_full_speed_fraction{.375};
  double tracking_hold_fraction{.75};
  // Opt-in controller-aligned experiment. Feedback is separate from the
  // nominal spline; reserve 20% speed and 10% acceleration for it.
  bool cross_track_feedback{false};
  double cross_track_gain_s_inv{2.0};
};
inline bool explicit_planner_route(const PlannerCrossingPolicy& p) {
  return p.allow_controller_aligned_trial || p.independent_aperture;
}
inline double planner_feedback_speed_reserve(const PlannerCrossingPolicy& p) {
  return p.cross_track_feedback ? .20*p.maximum_speed_m_s : 0.;
}
inline double planner_feedback_acceleration_reserve(const PlannerCrossingPolicy& p) {
  return p.cross_track_feedback ? .10*p.maximum_acceleration_m_s2 : 0.;
}
bool valid_planner_policy(const PlannerCrossingPolicy & policy);
struct ControllerCrossingEnvelope {
  std::array<double,3> center{}, direction{}, terminal{};
};
struct ApertureCrossingSelection {
  std::array<double,3> plane_center{}, point{}, normal{}, terminal{};
  double body_clearance_m{0.}; // Whole-body slab must clear before abandoning this path.
};
struct PlannerCrossingResult {
  std::optional<racing_planning::GlobalSplineContinuousWitness> witness;
  std::string reason;
  std::optional<ApertureCrossingSelection> crossing;
};
PlannerCrossingResult build_planner_crossing(
  const PlannerObservation & observation,
  const racing_planning::TrajectoryState & start, double yaw,
  std::uint32_t epoch, double now_s, const PlannerCrossingPolicy & policy,
  const ControllerCrossingEnvelope * controller_reference = nullptr,
  bool continuation = false);
}
