#include "racing_planning/terminal_stop_candidate.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace racing_planning
{
namespace
{

EvidenceStamp stamp(
  const std::uint64_t source_instance_id,
  const std::uint64_t revision,
  const double valid_until_s = 10.0)
{
  return EvidenceStamp{
    7U, 3U, {source_instance_id, revision}, 1.0, valid_until_s};
}

GeometryCoverageInterval coverage(const EvidenceStamp & evidence_stamp)
{
  return {
    evidence_stamp.monotonic_time_epoch,
    evidence_stamp.valid_from_s,
    evidence_stamp.valid_until_s,
    GeometryTemporalModel::FixedWorldForEntireIntervalV1};
}

TurnaroundPlanningEvidence evidence_with_preview()
{
  TurnaroundPlanningEvidence evidence{};
  evidence.vehicle.vehicle_instance_id = 41U;
  evidence.vehicle.state.position = {-0.8, 0.0, -1.0};
  evidence.vehicle.state.velocity = {0.4, 0.0, 0.0};
  evidence.vehicle.state.acceleration = {0.1, 0.0, 0.0};
  evidence.vehicle.position_uncertainty_m = 0.03;
  evidence.vehicle.speed_uncertainty_m_s = 0.05;
  evidence.vehicle.acceleration_uncertainty_m_s2 = 0.10;
  evidence.vehicle.yaw_rad = 0.25;
  evidence.vehicle.yaw_rate_rad_s = 0.02;
  evidence.vehicle.yaw_uncertainty_rad = 0.03;
  evidence.vehicle.yaw_rate_uncertainty_rad_s = 0.01;
  evidence.vehicle.sample_time_s = 1.95;
  evidence.vehicle.stamp = stamp(101U, 11U);

  auto & passage = evidence.terminal_passage;
  passage.guaranteed_inner.center_m = {0.0, 0.0, -1.0};
  passage.guaranteed_inner.outbound_unit_normal = {1.0, 0.0, 0.0};
  passage.guaranteed_inner.aperture_unit_axis_u = {0.0, 1.0, 0.0};
  passage.guaranteed_inner.aperture_unit_axis_v = {0.0, 0.0, 1.0};
  passage.guaranteed_inner.normal_min_offset_m = -0.05;
  passage.guaranteed_inner.normal_max_offset_m = 0.05;
  passage.guaranteed_inner.axis_u_min_offset_m = -0.5;
  passage.guaranteed_inner.axis_u_max_offset_m = 0.5;
  passage.guaranteed_inner.axis_v_min_offset_m = -0.5;
  passage.guaranteed_inner.axis_v_max_offset_m = 0.5;
  passage.separator.maximum_center_position_error_m = 0.04;
  passage.separator.maximum_outbound_normal_error_rad = 0.04;
  passage.locked_passage_id = 901U;
  passage.stamp = stamp(102U, 12U);
  passage.geometry_coverage = coverage(passage.stamp);

  NextLegPreviewEvidence preview{};
  preview.passage_center_m = {0.0, 1.6, -1.0};
  preview.approach_heading_rad = 3.0;
  preview.center_uncertainty_m = 0.05;
  preview.heading_uncertainty_rad = 0.06;
  preview.parent_locked_passage_id = passage.locked_passage_id;
  preview.parent_terminal_passage_source_instance_id =
    passage.stamp.source.source_instance_id;
  preview.parent_terminal_passage_revision = passage.stamp.source.revision;
  preview.unique_hypothesis_id = 501U;
  preview.stamp = stamp(103U, 13U, 9.0);
  preview.geometry_coverage = coverage(preview.stamp);
  evidence.next_leg = preview;

  evidence.free_space.corridors = {{
    {{{1.0, 0.0, 0.0}}, 2.0},
    {{{-1.0, 0.0, 0.0}}, 2.0},
    {{{0.0, 1.0, 0.0}}, 2.0},
    {{{0.0, -1.0, 0.0}}, 2.0},
    {{{0.0, 0.0, 1.0}}, 0.0},
    {{{0.0, 0.0, -1.0}}, 2.0}}};
  evidence.free_space.parent_locked_passage_id = passage.locked_passage_id;
  evidence.free_space.parent_terminal_passage_source_instance_id =
    passage.stamp.source.source_instance_id;
  evidence.free_space.parent_terminal_passage_revision =
    passage.stamp.source.revision;
  evidence.free_space.boundary_uncertainty_m = 0.05;
  evidence.free_space.stamp = stamp(104U, 14U);
  evidence.free_space.geometry_coverage = coverage(evidence.free_space.stamp);

  auto & envelope = evidence.motion_envelope;
  envelope.vehicle_instance_id = 41U;
  envelope.closed_loop_configuration_id = 42U;
  envelope.operating_mode_id = 43U;
  envelope.maximum_certified_trajectory_duration_s = 8.0;
  envelope.maximum_certified_speed_m_s = 8.0;
  envelope.maximum_certified_acceleration_m_s2 = 8.0;
  envelope.maximum_certified_jerk_m_s3 = 30.0;
  envelope.maximum_certified_yaw_rate_rad_s = 4.0;
  envelope.maximum_certified_yaw_acceleration_rad_s2 = 10.0;
  envelope.airframe_bounding_radius_m = 0.22;
  envelope.maximum_position_tracking_error_m = 0.08;
  envelope.maximum_speed_tracking_error_m_s = 0.10;
  envelope.maximum_acceleration_tracking_error_m_s2 = 0.20;
  envelope.maximum_yaw_tracking_error_rad = 0.08;
  envelope.maximum_yaw_rate_tracking_error_rad_s = 0.10;
  envelope.guaranteed_braking_model =
    GuaranteedBrakingModel::ScalarSpeedPathLengthBoundV1;
  envelope.maximum_actuation_delay_s = 0.08;
  envelope.maximum_brake_build_up_s = 0.10;
  envelope.maximum_forward_acceleration_before_braking_m_s2 = 1.0;
  envelope.guaranteed_braking_deceleration_m_s2 = 1.5;
  envelope.stamp = stamp(105U, 15U);
  return evidence;
}

EvidenceValidationContext context_for(
  const TurnaroundPlanningEvidence & evidence)
{
  EvidenceValidationContext context{};
  context.world_frame_epoch = 7U;
  context.monotonic_time_epoch = 3U;
  context.current_vehicle = evidence.vehicle.stamp.source;
  context.current_terminal_passage = evidence.terminal_passage.stamp.source;
  context.current_free_space = evidence.free_space.stamp.source;
  context.current_motion_envelope = evidence.motion_envelope.stamp.source;
  if (evidence.next_leg.has_value()) {
    context.current_next_leg = NextLegEvidenceIdentity{
      evidence.next_leg->stamp.source,
      evidence.next_leg->unique_hypothesis_id};
  }
  context.active_vehicle_instance_id = evidence.vehicle.vehicle_instance_id;
  context.active_closed_loop_configuration_id =
    evidence.motion_envelope.closed_loop_configuration_id;
  context.active_operating_mode_id =
    evidence.motion_envelope.operating_mode_id;
  context.now_s = 2.0;
  return context;
}

AdmittedBaseTurnaroundEvidence admit_base(
  const TurnaroundPlanningEvidence & evidence)
{
  const auto checked = TurnaroundEvidenceValidator{}.check(
    evidence, context_for(evidence));
  if (!checked.admitted_base.has_value()) {
    throw std::runtime_error("test base evidence admission failed");
  }
  return *checked.admitted_base;
}

void expect_same_trajectory(
  const CanonicalPiecewiseTrajectory & left,
  const CanonicalPiecewiseTrajectory & right)
{
  ASSERT_EQ(left.piece_count(), right.piece_count());
  EXPECT_DOUBLE_EQ(left.duration_s(), right.duration_s());
  for (std::size_t index = 0U; index < left.piece_count(); ++index) {
    const auto & left_piece = left.piece(index);
    const auto & right_piece = right.piece(index);
    EXPECT_DOUBLE_EQ(left_piece.start_time_s, right_piece.start_time_s);
    EXPECT_DOUBLE_EQ(left_piece.end_time_s, right_piece.end_time_s);
    EXPECT_DOUBLE_EQ(left_piece.duration_s, right_piece.duration_s);
    EXPECT_EQ(
      left_piece.position_bernstein_m,
      right_piece.position_bernstein_m);
    EXPECT_EQ(left_piece.yaw_bernstein_rad, right_piece.yaw_bernstein_rad);
  }
}

static_assert(
  !std::is_default_constructible_v<UncertifiedTerminalStopCandidate>);
static_assert(
  !std::is_constructible_v<
    UncertifiedTerminalStopCandidate,
    BaseTurnaroundPlanningEvidence,
    CanonicalPiecewiseTrajectory>);
static_assert(
  !std::is_constructible_v<
    UncertifiedTerminalStopCandidate,
    AdmittedDirectionalTurnaroundEvidence,
    CanonicalPiecewiseTrajectory>);

TEST(TerminalStopCandidate, BuildsPreviewFreeZeroTerminalStateCandidate)
{
  const auto raw = evidence_with_preview();
  const auto admitted = admit_base(raw);
  const TerminalStopCandidateRequest request{0.6, 3.0};
  ASSERT_GT(
    request.nominal_outbound_stop_distance_m,
    raw.terminal_passage.guaranteed_inner.normal_max_offset_m);

  const auto result = build_uncertified_terminal_stop_candidate(
    admitted, request);

  ASSERT_EQ(
    result.status,
    TerminalStopCandidateBuildStatus::UncertifiedCandidateBuilt);
  ASSERT_TRUE(result.candidate.has_value());
  const auto & candidate = *result.candidate;
  const auto & trajectory = candidate.trajectory();
  ASSERT_EQ(trajectory.piece_count(), 1U);
  EXPECT_DOUBLE_EQ(trajectory.duration_s(), request.duration_s);
  EXPECT_EQ(
    trajectory.start_knot().translation.position,
    raw.vehicle.state.position);
  EXPECT_EQ(
    trajectory.start_knot().translation.velocity,
    raw.vehicle.state.velocity);
  EXPECT_EQ(
    trajectory.start_knot().translation.acceleration,
    raw.vehicle.state.acceleration);
  EXPECT_DOUBLE_EQ(
    trajectory.start_knot().yaw.unwrapped_yaw_rad,
    raw.vehicle.yaw_rad);
  EXPECT_DOUBLE_EQ(
    trajectory.start_knot().yaw.yaw_rate_rad_s,
    raw.vehicle.yaw_rate_rad_s);
  EXPECT_DOUBLE_EQ(
    trajectory.start_knot().yaw.yaw_acceleration_rad_s2, 0.0);
  const auto realized_start = trajectory.realized_start_knot();
  const auto start_sample = trajectory.sample_at(0.0);
  ASSERT_TRUE(start_sample.has_value());
  EXPECT_EQ(
    realized_start.translation.position,
    start_sample->translation.position);
  EXPECT_EQ(
    realized_start.translation.velocity,
    start_sample->translation.velocity);
  EXPECT_EQ(
    realized_start.translation.acceleration,
    start_sample->translation.acceleration);
  EXPECT_NE(
    realized_start.translation.velocity,
    raw.vehicle.state.velocity);

  const std::array<double, 3> expected_terminal{{0.6, 0.0, -1.0}};
  EXPECT_EQ(
    trajectory.terminal_knot().translation.position,
    expected_terminal);
  EXPECT_EQ(
    trajectory.terminal_knot().translation.velocity,
    (std::array<double, 3>{}));
  EXPECT_EQ(
    trajectory.terminal_knot().translation.acceleration,
    (std::array<double, 3>{}));
  EXPECT_DOUBLE_EQ(
    trajectory.terminal_knot().yaw.unwrapped_yaw_rad,
    raw.vehicle.yaw_rad);
  EXPECT_DOUBLE_EQ(trajectory.terminal_knot().yaw.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(
    trajectory.terminal_knot().yaw.yaw_acceleration_rad_s2, 0.0);
  const auto terminal_sample = trajectory.sample_at(trajectory.duration_s());
  ASSERT_TRUE(terminal_sample.has_value());
  EXPECT_EQ(
    terminal_sample->translation.velocity,
    (std::array<double, 3>{}));
  EXPECT_EQ(
    terminal_sample->translation.acceleration,
    (std::array<double, 3>{}));
  EXPECT_DOUBLE_EQ(terminal_sample->yaw.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(terminal_sample->yaw.yaw_acceleration_rad_s2, 0.0);
  EXPECT_EQ(
    candidate.admitted_base().binding().locked_passage_id,
    admitted.binding().locked_passage_id);
}

TEST(TerminalStopCandidate, IsIndependentOfUnusedNextLegPreview)
{
  auto without_preview = evidence_with_preview();
  without_preview.next_leg.reset();
  auto different_preview = evidence_with_preview();
  different_preview.next_leg->passage_center_m = {1.0, -1.0, -0.5};
  different_preview.next_leg->approach_heading_rad = -2.0;
  const TerminalStopCandidateRequest request{0.6, 3.0};

  const auto first = build_uncertified_terminal_stop_candidate(
    admit_base(without_preview), request);
  const auto second = build_uncertified_terminal_stop_candidate(
    admit_base(different_preview), request);

  ASSERT_TRUE(first.candidate.has_value());
  ASSERT_TRUE(second.candidate.has_value());
  expect_same_trajectory(
    first.candidate->trajectory(), second.candidate->trajectory());
}

TEST(TerminalStopCandidate, OwnsTheExactAdmittedBaseSnapshot)
{
  auto raw = evidence_with_preview();
  const auto admitted = admit_base(raw);
  const auto result = build_uncertified_terminal_stop_candidate(
    admitted, {0.6, 3.0});
  ASSERT_TRUE(result.candidate.has_value());

  raw.free_space.corridors[0][0].maximum_projection_m = -100.0;
  raw.terminal_passage.locked_passage_id = 999U;

  EXPECT_DOUBLE_EQ(
    result.candidate->admitted_base().evidence().free_space
    .corridors[0][0].maximum_projection_m,
    2.0);
  EXPECT_EQ(
    result.candidate->admitted_base().evidence()
    .terminal_passage.locked_passage_id,
    901U);
}

TEST(TerminalStopCandidate, EnforcesTheAdmittedDurationDomain)
{
  const auto admitted = admit_base(evidence_with_preview());
  const double maximum_duration = admitted.evidence().motion_envelope
    .maximum_certified_trajectory_duration_s;

  const auto at_limit = build_uncertified_terminal_stop_candidate(
    admitted, {0.6, maximum_duration});
  EXPECT_EQ(
    at_limit.status,
    TerminalStopCandidateBuildStatus::UncertifiedCandidateBuilt);
  EXPECT_TRUE(at_limit.candidate.has_value());

  const auto above_limit = build_uncertified_terminal_stop_candidate(
    admitted,
    {0.6, std::nextafter(
        maximum_duration, std::numeric_limits<double>::infinity())});
  EXPECT_EQ(
    above_limit.status,
    TerminalStopCandidateBuildStatus::RequestedDurationOutsideAdmittedDomain);
  EXPECT_FALSE(above_limit.candidate.has_value());
}

TEST(TerminalStopCandidate, RejectsInvalidRequestsWithoutACandidate)
{
  const auto admitted = admit_base(evidence_with_preview());
  const std::array<TerminalStopCandidateRequest, 8> invalid{{
    {0.0, 3.0},
    {-0.1, 3.0},
    {std::numeric_limits<double>::quiet_NaN(), 3.0},
    {std::numeric_limits<double>::infinity(), 3.0},
    {0.6, 0.0},
    {0.6, std::nextafter(kMinimumQuinticDurationS, 0.0)},
    {0.6, std::numeric_limits<double>::quiet_NaN()},
    {0.6, std::numeric_limits<double>::infinity()}}};

  for (const auto & request : invalid) {
    const auto result = build_uncertified_terminal_stop_candidate(
      admitted, request);
    EXPECT_EQ(
      result.status, TerminalStopCandidateBuildStatus::InvalidRequest);
    EXPECT_FALSE(result.candidate.has_value());
  }
}

TEST(TerminalStopCandidate, RejectsANominalEndpointThatCollapsesInBinary64)
{
  auto raw = evidence_with_preview();
  raw.terminal_passage.guaranteed_inner.center_m[0] = 1.0;
  const auto admitted = admit_base(raw);

  const auto result = build_uncertified_terminal_stop_candidate(
    admitted, {std::numeric_limits<double>::denorm_min(), 3.0});

  EXPECT_EQ(
    result.status,
    TerminalStopCandidateBuildStatus::NominalEndpointNumericallyUnrepresentable);
  EXPECT_FALSE(result.candidate.has_value());
}

TEST(TerminalStopCandidate, KeepsCanonicalFailureDistinctFromInfeasibility)
{
  const auto admitted = admit_base(evidence_with_preview());

  const auto result = build_uncertified_terminal_stop_candidate(
    admitted, {std::numeric_limits<double>::max(), 1.0});

  EXPECT_EQ(
    result.status,
    TerminalStopCandidateBuildStatus::CanonicalConstructionFailed);
  EXPECT_FALSE(result.candidate.has_value());
}

TEST(TerminalStopCandidate, PreservesCanonicalPiWithoutWrapping)
{
  auto raw = evidence_with_preview();
  raw.vehicle.yaw_rad = 3.14159265358979323846;
  const auto admitted = admit_base(raw);

  const auto result = build_uncertified_terminal_stop_candidate(
    admitted, {0.6, 3.0});

  ASSERT_TRUE(result.candidate.has_value());
  EXPECT_DOUBLE_EQ(
    result.candidate->trajectory().start_knot().yaw.unwrapped_yaw_rad,
    raw.vehicle.yaw_rad);
  EXPECT_DOUBLE_EQ(
    result.candidate->trajectory().terminal_knot().yaw.unwrapped_yaw_rad,
    raw.vehicle.yaw_rad);
}

}  // namespace
}  // namespace racing_planning
