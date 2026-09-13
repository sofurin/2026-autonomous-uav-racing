#pragma once
#include <racing_interfaces/msg/partial_passage_assessment_batch.hpp>
#include "racing_planning_ros/unified_passage_store.hpp"
#include "racing_planning_ros/partial_passage_continuity.hpp"
namespace racing_planning_ros {
enum class PassageObservationStatus { Accepted, Ambiguous, InvalidInput };
struct PassageObservationResult {
  PassageObservationStatus status=PassageObservationStatus::InvalidInput;
  std::vector<PassageEvidence> observations;
};
// Bind an independently numbered producer to the sealed camera event only
// after exact source header equality. The input message remains unchanged.
std::optional<VerifiedRigidTransformAtBatch> full_passage_event_transform(
    const racing_interfaces::msg::GateDetectionArray & full,
    const SealedOpenVinsEventState & state);
// Called once for a joined source image. Independent products of that image
// become one evidence item before the shared store counts a confirmation.
// Counters are producer-local: the full product retains its own counter and
// matches the partial state by exact camera event time and coordinate frame.
PassageObservationResult merge_passage_observations(
    const racing_interfaces::msg::PartialPassageAssessment & assessment,
    const GateObservationBatchConversionResult & full,
    const SealedOpenVinsEventState & state);
PassageObservationResult merge_passage_observations(
    const racing_interfaces::msg::PartialPassageAssessmentBatch & assessment,
    const GateObservationBatchConversionResult & full,
    const SealedOpenVinsEventState & state);
} // namespace racing_planning_ros
