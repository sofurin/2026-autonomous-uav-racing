#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace racing_planning_ros {

// One or two convex, already body/model-eroded polygons in a COMMON 2-D plane.
// The caller owns identity, plane alignment, provenance, age and error coverage.
// Additional isotropic bounds are applied independently; no correlation is
// inferred. This sufficient diagnostic cannot certify a swept flight path, and
// an empty result does not prove physical impossibility.
struct ConditionalPlaneRegion {
  std::vector<std::array<double,2>> vertices;
  double additional_error_m = -1.;
};
enum class ConditionalRegionStatus : uint8_t { InvalidInput, Empty, Nonempty };
struct ConditionalRegionOverlap {
  ConditionalRegionStatus status = ConditionalRegionStatus::InvalidInput;
  std::vector<std::array<double,2>> vertices;
  double area_m2 = 0.;
};

// Bounded to two polygons, each 3..32 vertices. Both windings are accepted.
// Degenerate intersections are empty; invalid/empty results contain no geometry.
ConditionalRegionOverlap intersect_conditional_regions(
    const std::vector<ConditionalPlaneRegion> & regions);

} // namespace racing_planning_ros
