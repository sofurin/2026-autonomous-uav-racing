#pragma once

#include <racing_planning/gate_track_manager.hpp>
#include <array>
#include <cstdint>
#include <limits>
#include <vector>

namespace racing_planning_ros {

// Nominal geometry diagnostic ONLY. No GateTrack identity, confirmation,
// polygon, reduced uncertainty or trajectory authority is returned.
enum class PartialFullProbeStatus : uint8_t {
  NoFreshPartial, NoCompatibleFull, UniqueNominalMatch, Ambiguous, ShapeConflict, InvalidInput
};
struct PartialFullProbeResult {
  PartialFullProbeStatus status=PartialFullProbeStatus::NoFreshPartial;
  size_t compatible_rectangles=0, nearby_shape_conflicts=0;
  size_t observation_index=std::numeric_limits<size_t>::max();
  double center_distance_m=0., signed_normal_angle_rad=0.;
};

// Inputs share one already validated world/calibration/mission scope. The ROS
// bridge checks that provenance before calling this nominal-only comparison.
PartialFullProbeResult probe_partial_full_geometry(
    const std::array<double,3> & partial_center,
    const std::array<double,3> & partial_normal,
    const std::vector<racing_planning::GateObservation> & observations);

} // namespace racing_planning_ros
