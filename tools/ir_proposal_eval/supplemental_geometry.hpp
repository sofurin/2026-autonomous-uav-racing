#pragma once
#include "racing_perception_cpp/types.hpp"
#include <cmath>
#include <stdexcept>
#include <vector>

// Offline evidence labels only. Nearby centers do not establish identity, and
// a novel fit is not passage approval. The original full-frame output is kept.
namespace supplemental_geometry {
enum class Status { Duplicate, ShapeConflict, NovelUnverified };
struct Result {
  Status status = Status::NovelUnverified;
  std::vector<std::size_t> baseline_indices;
};
inline const char* to_string(Status status) {
  switch (status) {
    case Status::Duplicate: return "duplicate";
    case Status::ShapeConflict: return "shape_conflict";
    case Status::NovelUnverified: return "novel_unverified";
  }
  throw std::invalid_argument("unsupported supplemental status");
}
inline void validate(const racing_perception_cpp::Obstacle& o) {
  using Kind = racing_perception_cpp::ObstacleKind;
  if (!o.center.allFinite() || (o.kind != Kind::SquareFrame && o.kind != Kind::CircularRing))
    throw std::invalid_argument("association requires a finite center and supported shape");
}
inline Result classify(const racing_perception_cpp::Obstacle& candidate,
                       const std::vector<racing_perception_cpp::Obstacle>& baseline,
                       double radius_m) {
  if (!std::isfinite(radius_m) || radius_m <= 0.0)
    throw std::invalid_argument("association radius must be finite and positive");
  validate(candidate);
  Result result;
  bool conflict = false;
  for (std::size_t i = 0; i < baseline.size(); ++i) {
    validate(baseline[i]);
    const auto delta = (candidate.center - baseline[i].center).eval();
    if (std::hypot(delta.x(),delta.y(),delta.z()) > radius_m) continue;
    result.baseline_indices.push_back(i);
    conflict = conflict || candidate.kind != baseline[i].kind;
  }
  if (conflict) result.status = Status::ShapeConflict;
  else if (!result.baseline_indices.empty()) result.status = Status::Duplicate;
  return result;
}
}  // namespace supplemental_geometry
