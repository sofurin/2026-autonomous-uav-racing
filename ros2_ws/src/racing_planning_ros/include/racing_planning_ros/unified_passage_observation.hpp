#pragma once
#include "racing_planning_ros/unified_passage_store.hpp"
#include "racing_planning_ros/partial_passage_continuity.hpp"
namespace racing_planning_ros {
enum class PassageObservationStatus { Accepted, Ambiguous, InvalidInput };
struct PassageObservationResult {
  PassageObservationStatus status=PassageObservationStatus::InvalidInput;
  std::vector<PassageEvidence> observations;
};
// Called once for a joined source image. Independent products of that image
// become one evidence item before the shared store counts a confirmation.
PassageObservationResult merge_passage_observations(
    const racing_interfaces::msg::PartialPassageAssessment & assessment,
    const GateObservationBatchConversionResult & full,
    const SealedOpenVinsEventState & state);
} // namespace racing_planning_ros
