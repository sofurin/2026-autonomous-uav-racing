#include "racing_planning/turnaround_evidence.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace racing_planning
{
namespace
{

static_assert(!std::is_default_constructible_v<AdmittedBaseTurnaroundEvidence>);
static_assert(!std::is_default_constructible_v<AdmittedDirectionalTurnaroundEvidence>);
static_assert(
  !std::is_constructible_v<
    AdmittedBaseTurnaroundEvidence,
    BaseTurnaroundPlanningEvidence,
    PlanningEvidenceBinding>);
static_assert(
  !std::is_constructible_v<
    AdmittedDirectionalTurnaroundEvidence,
    BaseTurnaroundPlanningEvidence,
    NextLegPreviewEvidence,
    CandidateEvidenceBindings>);

EvidenceStamp stamp(
  const std::uint64_t source_instance_id,
  const std::uint64_t revision,
  const double valid_until_s = 10.0)
{
  return EvidenceStamp{
    7U, 3U, {source_instance_id, revision}, 1.0, valid_until_s};
}

GeometryCoverageInterval full_geometry_coverage(const EvidenceStamp & evidence_stamp)
{
  return GeometryCoverageInterval{
    evidence_stamp.monotonic_time_epoch,
    evidence_stamp.valid_from_s,
    evidence_stamp.valid_until_s,
    GeometryTemporalModel::FixedWorldForEntireIntervalV1};
}

TurnaroundPlanningEvidence valid_evidence()
{
  TurnaroundPlanningEvidence evidence{};
  evidence.vehicle.vehicle_instance_id = 41U;
  evidence.vehicle.state.position = {-0.8, 0.0, -1.0};
  evidence.vehicle.state.velocity = {0.4, 0.0, 0.0};
  evidence.vehicle.position_uncertainty_m = 0.03;
  evidence.vehicle.acceleration_uncertainty_m_s2 = 0.10;
  evidence.vehicle.yaw_rad = 0.0;
  evidence.vehicle.yaw_rate_rad_s = 0.02;
  evidence.vehicle.yaw_uncertainty_rad = 0.03;
  evidence.vehicle.yaw_rate_uncertainty_rad_s = 0.01;
  evidence.vehicle.speed_uncertainty_m_s = 0.05;
  evidence.vehicle.sample_time_s = 1.95;
  evidence.vehicle.stamp = stamp(101U, 11U);
  evidence.terminal_passage.guaranteed_inner.center_m = {0.0, 0.0, -1.0};
  evidence.terminal_passage.guaranteed_inner.outbound_unit_normal = {1.0, 0.0, 0.0};
  evidence.terminal_passage.guaranteed_inner.aperture_unit_axis_u = {0.0, 1.0, 0.0};
  evidence.terminal_passage.guaranteed_inner.aperture_unit_axis_v = {0.0, 0.0, 1.0};
  evidence.terminal_passage.guaranteed_inner.normal_min_offset_m = -0.05;
  evidence.terminal_passage.guaranteed_inner.normal_max_offset_m = 0.05;
  evidence.terminal_passage.guaranteed_inner.axis_u_min_offset_m = -0.5;
  evidence.terminal_passage.guaranteed_inner.axis_u_max_offset_m = 0.5;
  evidence.terminal_passage.guaranteed_inner.axis_v_min_offset_m = -0.5;
  evidence.terminal_passage.guaranteed_inner.axis_v_max_offset_m = 0.5;
  evidence.terminal_passage.separator.maximum_center_position_error_m = 0.04;
  evidence.terminal_passage.separator.maximum_outbound_normal_error_rad = 0.04;
  evidence.terminal_passage.locked_passage_id = 101U;
  evidence.terminal_passage.stamp = stamp(102U, 12U);
  evidence.terminal_passage.geometry_coverage =
    full_geometry_coverage(evidence.terminal_passage.stamp);
  NextLegPreviewEvidence preview{};
  preview.passage_center_m = {0.0, 1.6, -1.0};
  preview.approach_heading_rad = 3.14159265358979323846;
  preview.center_uncertainty_m = 0.05;
  preview.heading_uncertainty_rad = 0.06;
  preview.parent_locked_passage_id = 101U;
  preview.parent_terminal_passage_source_instance_id = 102U;
  preview.parent_terminal_passage_revision = 12U;
  preview.unique_hypothesis_id = 501U;
  preview.stamp = stamp(103U, 13U, 9.0);
  preview.geometry_coverage = full_geometry_coverage(preview.stamp);
  evidence.next_leg = preview;
  evidence.free_space.corridors = {{
    {{{1.0, 0.0, 0.0}}, 2.0},
    {{{-1.0, 0.0, 0.0}}, 2.0},
    {{{0.0, 1.0, 0.0}}, 2.0},
    {{{0.0, -1.0, 0.0}}, 2.0},
    {{{0.0, 0.0, 1.0}}, 0.0},
    {{{0.0, 0.0, -1.0}}, 2.0}}};
  evidence.free_space.parent_locked_passage_id = 101U;
  evidence.free_space.parent_terminal_passage_source_instance_id = 102U;
  evidence.free_space.parent_terminal_passage_revision = 12U;
  evidence.free_space.boundary_uncertainty_m = 0.05;
  evidence.free_space.stamp = stamp(104U, 14U);
  evidence.free_space.geometry_coverage =
    full_geometry_coverage(evidence.free_space.stamp);
  evidence.motion_envelope.vehicle_instance_id = 41U;
  evidence.motion_envelope.closed_loop_configuration_id = 42U;
  evidence.motion_envelope.operating_mode_id = 43U;
  evidence.motion_envelope.maximum_certified_trajectory_duration_s = 8.0;
  evidence.motion_envelope.maximum_certified_speed_m_s = 8.0;
  evidence.motion_envelope.maximum_certified_acceleration_m_s2 = 8.0;
  evidence.motion_envelope.maximum_certified_jerk_m_s3 = 30.0;
  evidence.motion_envelope.maximum_certified_yaw_rate_rad_s = 4.0;
  evidence.motion_envelope.maximum_certified_yaw_acceleration_rad_s2 = 10.0;
  evidence.motion_envelope.airframe_bounding_radius_m = 0.22;
  evidence.motion_envelope.maximum_position_tracking_error_m = 0.08;
  evidence.motion_envelope.maximum_speed_tracking_error_m_s = 0.10;
  evidence.motion_envelope.maximum_acceleration_tracking_error_m_s2 = 0.20;
  evidence.motion_envelope.maximum_yaw_tracking_error_rad = 0.08;
  evidence.motion_envelope.maximum_yaw_rate_tracking_error_rad_s = 0.10;
  evidence.motion_envelope.guaranteed_braking_model =
    GuaranteedBrakingModel::ScalarSpeedPathLengthBoundV1;
  evidence.motion_envelope.maximum_actuation_delay_s = 0.08;
  evidence.motion_envelope.maximum_brake_build_up_s = 0.10;
  evidence.motion_envelope.maximum_forward_acceleration_before_braking_m_s2 = 1.0;
  evidence.motion_envelope.guaranteed_braking_deceleration_m_s2 = 1.5;
  evidence.motion_envelope.stamp = stamp(105U, 15U);
  return evidence;
}

EvidenceValidationContext current_context()
{
  EvidenceValidationContext context{};
  context.world_frame_epoch = 7U;
  context.monotonic_time_epoch = 3U;
  context.current_vehicle = {101U, 11U};
  context.current_terminal_passage = {102U, 12U};
  context.current_free_space = {104U, 14U};
  context.current_motion_envelope = {105U, 15U};
  context.current_next_leg = NextLegEvidenceIdentity{{103U, 13U}, 501U};
  context.active_vehicle_instance_id = 41U;
  context.active_closed_loop_configuration_id = 42U;
  context.active_operating_mode_id = 43U;
  context.now_s = 2.0;
  return context;
}

void expect_same_stamp(const EvidenceStamp & left, const EvidenceStamp & right)
{
  EXPECT_EQ(left.world_frame_epoch, right.world_frame_epoch);
  EXPECT_EQ(left.monotonic_time_epoch, right.monotonic_time_epoch);
  EXPECT_EQ(left.source.source_instance_id, right.source.source_instance_id);
  EXPECT_EQ(left.source.revision, right.source.revision);
  EXPECT_DOUBLE_EQ(left.valid_from_s, right.valid_from_s);
  EXPECT_DOUBLE_EQ(left.valid_until_s, right.valid_until_s);
}

void expect_same_geometry_coverage(
  const GeometryCoverageInterval & left,
  const GeometryCoverageInterval & right)
{
  EXPECT_EQ(left.monotonic_time_epoch, right.monotonic_time_epoch);
  EXPECT_DOUBLE_EQ(left.guaranteed_from_s, right.guaranteed_from_s);
  EXPECT_DOUBLE_EQ(left.guaranteed_until_s, right.guaranteed_until_s);
  EXPECT_EQ(left.model, right.model);
}

void expect_same_base_binding(
  const PlanningEvidenceBinding & left,
  const PlanningEvidenceBinding & right)
{
  expect_same_stamp(left.initial_vehicle_state_stamp, right.initial_vehicle_state_stamp);
  expect_same_stamp(left.terminal_passage_stamp, right.terminal_passage_stamp);
  expect_same_geometry_coverage(
    left.terminal_passage_geometry_coverage,
    right.terminal_passage_geometry_coverage);
  expect_same_stamp(left.free_space_stamp, right.free_space_stamp);
  expect_same_geometry_coverage(
    left.free_space_geometry_coverage, right.free_space_geometry_coverage);
  expect_same_stamp(left.motion_envelope_stamp, right.motion_envelope_stamp);
  EXPECT_EQ(left.locked_passage_id, right.locked_passage_id);
  EXPECT_EQ(left.vehicle_instance_id, right.vehicle_instance_id);
  EXPECT_EQ(
    left.closed_loop_configuration_id, right.closed_loop_configuration_id);
  EXPECT_EQ(left.operating_mode_id, right.operating_mode_id);
}

TEST(TurnaroundEvidenceValidator, BindsEveryCurrentDirectionalInput)
{
  const TurnaroundEvidenceValidator validator{};

  const auto result = validator.check(valid_evidence(), current_context());

  ASSERT_EQ(result.status, EvidenceCheckStatus::ReadyForDirectionalCandidate);
  EXPECT_EQ(result.reason, EvidenceCheckReason::None);
  EXPECT_EQ(
    result.bindings.base.initial_vehicle_state_stamp.world_frame_epoch, 7U);
  EXPECT_EQ(
    result.bindings.base.initial_vehicle_state_stamp.monotonic_time_epoch, 3U);
  EXPECT_EQ(
    result.bindings.base.initial_vehicle_state_stamp.source.revision, 11U);
  EXPECT_EQ(result.bindings.base.terminal_passage_stamp.source.revision, 12U);
  EXPECT_EQ(result.bindings.base.free_space_stamp.source.revision, 14U);
  EXPECT_EQ(result.bindings.base.motion_envelope_stamp.source.revision, 15U);
  EXPECT_EQ(result.bindings.base.locked_passage_id, 101U);
  EXPECT_EQ(result.bindings.base.vehicle_instance_id, 41U);
  EXPECT_EQ(result.bindings.base.closed_loop_configuration_id, 42U);
  EXPECT_EQ(result.bindings.base.operating_mode_id, 43U);
  ASSERT_TRUE(result.bindings.next_leg.has_value());
  ASSERT_TRUE(result.admitted_base.has_value());
  ASSERT_TRUE(result.admitted_directional.has_value());
  EXPECT_EQ(
    result.admitted_base->evidence().terminal_passage.locked_passage_id,
    101U);
  EXPECT_EQ(
    result.admitted_directional->next_leg_evidence().unique_hypothesis_id,
    501U);
  EXPECT_EQ(
    result.admitted_directional->base_evidence().terminal_passage.
    locked_passage_id,
    101U);
  EXPECT_EQ(result.bindings.next_leg->next_leg_stamp.source.revision, 13U);
  EXPECT_EQ(
    result.bindings.next_leg->next_leg_geometry_coverage.model,
    GeometryTemporalModel::FixedWorldForEntireIntervalV1);
  EXPECT_EQ(result.bindings.next_leg->next_leg_hypothesis_id, 501U);
  EXPECT_DOUBLE_EQ(result.bindings.next_leg->next_leg_stamp.valid_until_s, 9.0);
}

TEST(TurnaroundEvidenceValidator, BindingDistinguishesLockedPassageIdentity)
{
  const TurnaroundEvidenceValidator validator{};
  auto first = valid_evidence();
  auto second = valid_evidence();
  second.terminal_passage.locked_passage_id = 202U;
  second.terminal_passage.stamp.source.revision = 22U;
  second.next_leg->parent_locked_passage_id = 202U;
  second.next_leg->parent_terminal_passage_revision = 22U;
  second.free_space.parent_locked_passage_id = 202U;
  second.free_space.parent_terminal_passage_revision = 22U;
  auto second_context = current_context();
  second_context.current_terminal_passage.revision = 22U;

  const auto first_result = validator.check(first, current_context());
  const auto second_result = validator.check(second, second_context);

  EXPECT_EQ(first_result.bindings.base.locked_passage_id, 101U);
  EXPECT_EQ(second_result.bindings.base.locked_passage_id, 202U);
  EXPECT_NE(
    first_result.bindings.base.locked_passage_id,
    second_result.bindings.base.locked_passage_id);
}

TEST(TurnaroundEvidenceValidator, MissingNextLegKeepsOnlyBaseStopEvidence)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg.reset();

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegMissing);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
  EXPECT_TRUE(result.admitted_base.has_value());
  EXPECT_FALSE(result.admitted_directional.has_value());
  EXPECT_DOUBLE_EQ(
    result.bindings.base.initial_vehicle_state_stamp.valid_until_s, 10.0);
}

TEST(TurnaroundEvidenceValidator, StaleOrWrongFramePreviewCannotShapeATurn)
{
  const TurnaroundEvidenceValidator validator{};
  auto stale = valid_evidence();
  stale.next_leg->stamp.valid_until_s = current_context().now_s;
  auto wrong_frame = valid_evidence();
  wrong_frame.next_leg->stamp.world_frame_epoch = 8U;

  const auto stale_result = validator.check(stale, current_context());
  const auto frame_result = validator.check(wrong_frame, current_context());

  EXPECT_EQ(stale_result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(stale_result.reason, EvidenceCheckReason::NextLegStale);
  EXPECT_FALSE(stale_result.bindings.next_leg.has_value());
  EXPECT_EQ(frame_result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(frame_result.reason, EvidenceCheckReason::NextLegFrameMismatch);
  EXPECT_FALSE(frame_result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, WrongClockPreviewCannotShapeATurn)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg->stamp.monotonic_time_epoch = 4U;
  evidence.next_leg->geometry_coverage.monotonic_time_epoch = 4U;

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegClockMismatch);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, PreviewMustMatchItsTerminalPassageParent)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg->parent_locked_passage_id = 202U;

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegParentMismatch);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, PreviewMustMatchTrustedCurrentRevision)
{
  const TurnaroundEvidenceValidator validator{};
  auto context = current_context();
  context.current_next_leg->source.revision = 15U;

  const auto result = validator.check(valid_evidence(), context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegRevisionMismatch);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, RejectsMalformedTrustedPreviewIdentity)
{
  const TurnaroundEvidenceValidator validator{};
  auto context = current_context();
  context.current_next_leg->hypothesis_id = 0U;

  const auto result = validator.check(valid_evidence(), context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegRevisionMismatch);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, UnusedMalformedPreviewRegistryCannotPoisonBase)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg.reset();
  const auto baseline = validator.check(evidence, current_context());
  auto malformed_context = current_context();
  malformed_context.current_next_leg->source.source_instance_id = 0U;

  const auto result = validator.check(evidence, malformed_context);

  ASSERT_EQ(baseline.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegMissing);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
  expect_same_base_binding(result.bindings.base, baseline.bindings.base);
}

TEST(TurnaroundEvidenceValidator, RemainingValidityRoundsFailClosed)
{
  auto config = EvidenceValidationConfig{};
  config.minimum_environment_remaining_validity_s = 0.9;
  config.minimum_directional_remaining_validity_s = 0.9;
  const TurnaroundEvidenceValidator validator{config};
  auto evidence = valid_evidence();
  evidence.vehicle.stamp.valid_until_s = 1.0;
  evidence.terminal_passage.stamp.valid_until_s = 1.0;
  evidence.free_space.stamp.valid_until_s = 1.0;
  evidence.next_leg->stamp.valid_until_s = 1.0;
  evidence.vehicle.stamp.valid_from_s = 0.0;
  evidence.terminal_passage.stamp.valid_from_s = 0.0;
  evidence.free_space.stamp.valid_from_s = 0.0;
  evidence.next_leg->stamp.valid_from_s = 0.0;
  evidence.terminal_passage.geometry_coverage =
    full_geometry_coverage(evidence.terminal_passage.stamp);
  evidence.free_space.geometry_coverage =
    full_geometry_coverage(evidence.free_space.stamp);
  evidence.next_leg->geometry_coverage =
    full_geometry_coverage(evidence.next_leg->stamp);
  auto context = current_context();
  context.now_s = 0.1;
  evidence.vehicle.sample_time_s = 0.1;

  const auto result = validator.check(evidence, context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::StaleOrMismatchedBase);
  EXPECT_EQ(result.reason, EvidenceCheckReason::BaseEvidenceStale);
}

TEST(TurnaroundEvidenceValidator, ExpiryIsHalfOpenForBaseEvidence)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.free_space.stamp.valid_until_s = current_context().now_s;

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::StaleOrMismatchedBase);
  EXPECT_EQ(result.reason, EvidenceCheckReason::BaseEvidenceStale);
}

TEST(TurnaroundEvidenceValidator, VehicleExpiryDoesNotBecomeAnEnvironmentLease)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  const auto context = current_context();
  evidence.vehicle.sample_time_s = context.now_s;
  evidence.vehicle.stamp.valid_until_s = std::nextafter(
    context.now_s, std::numeric_limits<double>::infinity());

  const auto result = validator.check(evidence, context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForDirectionalCandidate);
  EXPECT_EQ(result.reason, EvidenceCheckReason::None);
  EXPECT_DOUBLE_EQ(
    result.bindings.base.initial_vehicle_state_stamp.valid_until_s,
    evidence.vehicle.stamp.valid_until_s);
}

TEST(TurnaroundEvidenceValidator, RejectsBaseFrameAndClockMixing)
{
  const TurnaroundEvidenceValidator validator{};
  auto wrong_frame = valid_evidence();
  wrong_frame.terminal_passage.stamp.world_frame_epoch = 8U;
  auto wrong_clock = valid_evidence();
  wrong_clock.free_space.stamp.monotonic_time_epoch = 4U;
  wrong_clock.free_space.geometry_coverage.monotonic_time_epoch = 4U;

  EXPECT_EQ(
    validator.check(wrong_frame, current_context()).reason,
    EvidenceCheckReason::BaseFrameMismatch);
  EXPECT_EQ(
    validator.check(wrong_clock, current_context()).reason,
    EvidenceCheckReason::BaseClockMismatch);
}

TEST(TurnaroundEvidenceValidator, RejectsEvidenceOutsideTrustedCurrentEpochs)
{
  const TurnaroundEvidenceValidator validator{};
  auto wrong_frame_context = current_context();
  wrong_frame_context.world_frame_epoch = 8U;
  auto wrong_clock_context = current_context();
  wrong_clock_context.monotonic_time_epoch = 4U;

  EXPECT_EQ(
    validator.check(valid_evidence(), wrong_frame_context).reason,
    EvidenceCheckReason::BaseFrameMismatch);
  EXPECT_EQ(
    validator.check(valid_evidence(), wrong_clock_context).reason,
    EvidenceCheckReason::BaseClockMismatch);
}

TEST(TurnaroundEvidenceValidator, RejectsSupersededBaseRevision)
{
  const TurnaroundEvidenceValidator validator{};
  auto context = current_context();
  context.current_free_space.revision = 15U;

  const auto result = validator.check(valid_evidence(), context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::StaleOrMismatchedBase);
  EXPECT_EQ(result.reason, EvidenceCheckReason::BaseRevisionMismatch);
}

TEST(TurnaroundEvidenceValidator, CorridorMustMatchItsTerminalPassageParent)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.free_space.parent_locked_passage_id = 202U;

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::StaleOrMismatchedBase);
  EXPECT_EQ(result.reason, EvidenceCheckReason::BaseAssociationMismatch);
}

TEST(TurnaroundEvidenceValidator, ParentAssociationIncludesSourceInstance)
{
  const TurnaroundEvidenceValidator validator{};
  auto wrong_corridor_parent = valid_evidence();
  wrong_corridor_parent.free_space.parent_terminal_passage_source_instance_id =
    999U;
  auto wrong_preview_parent = valid_evidence();
  wrong_preview_parent.next_leg->parent_terminal_passage_source_instance_id =
    999U;

  EXPECT_EQ(
    validator.check(wrong_corridor_parent, current_context()).reason,
    EvidenceCheckReason::BaseAssociationMismatch);
  const auto preview_result =
    validator.check(wrong_preview_parent, current_context());
  EXPECT_EQ(
    preview_result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(preview_result.reason, EvidenceCheckReason::NextLegParentMismatch);
  EXPECT_FALSE(preview_result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, RejectsOldVehicleStateAndShortLifetime)
{
  EvidenceValidationConfig config{};
  config.maximum_vehicle_state_age_s = 0.20;
  config.minimum_environment_remaining_validity_s = 0.25;
  const TurnaroundEvidenceValidator validator{config};
  auto old_state = valid_evidence();
  old_state.vehicle.sample_time_s = 1.70;
  auto short_lived = valid_evidence();
  short_lived.free_space.stamp.valid_until_s = 2.20;

  EXPECT_EQ(
    validator.check(old_state, current_context()).reason,
    EvidenceCheckReason::VehicleStateStale);
  EXPECT_EQ(
    validator.check(short_lived, current_context()).reason,
    EvidenceCheckReason::BaseEvidenceStale);
}

TEST(TurnaroundEvidenceValidator, InvalidPreviewDegradesWithoutPoisoningBase)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg->unique_hypothesis_id = 0U;
  auto ambiguous_heading = valid_evidence();
  ambiguous_heading.next_leg->heading_uncertainty_rad =
    1.57079632679489661923;

  const auto result = validator.check(evidence, current_context());
  const auto ambiguous_result = validator.check(
    ambiguous_heading, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegInvalid);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
  EXPECT_EQ(
    ambiguous_result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(ambiguous_result.reason, EvidenceCheckReason::NextLegInvalid);
  EXPECT_FALSE(ambiguous_result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, RejectsMalformedBaseAndResourceOverflow)
{
  const TurnaroundEvidenceValidator validator{};
  auto malformed = valid_evidence();
  malformed.vehicle.stamp.source.revision = 0U;
  malformed.vehicle.state.position[0] =
    std::numeric_limits<double>::quiet_NaN();

  const auto malformed_result = validator.check(malformed, current_context());
  EXPECT_EQ(malformed_result.status, EvidenceCheckStatus::InvalidInput);
  EXPECT_FALSE(malformed_result.admitted_base.has_value());
  EXPECT_FALSE(malformed_result.admitted_directional.has_value());

  EvidenceValidationConfig small_budget{};
  small_budget.maximum_total_half_spaces = 3U;
  const TurnaroundEvidenceValidator limited{small_budget};
  const auto limited_result = limited.check(valid_evidence(), current_context());
  EXPECT_EQ(limited_result.status, EvidenceCheckStatus::ResourceLimit);
  EXPECT_EQ(limited_result.reason, EvidenceCheckReason::BudgetExceeded);
  EXPECT_FALSE(limited_result.admitted_base.has_value());
}

TEST(TurnaroundEvidenceValidator, RejectsInvalidVehicleUncertaintyAndYawRate)
{
  const TurnaroundEvidenceValidator validator{};
  auto negative_uncertainty = valid_evidence();
  negative_uncertainty.vehicle.position_uncertainty_m = -0.01;
  auto nonfinite_yaw_rate = valid_evidence();
  nonfinite_yaw_rate.vehicle.yaw_rate_rad_s =
    std::numeric_limits<double>::quiet_NaN();
  auto negative_gate_uncertainty = valid_evidence();
  negative_gate_uncertainty.terminal_passage.separator.maximum_center_position_error_m =
    -0.01;

  EXPECT_EQ(
    validator.check(negative_uncertainty, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(nonfinite_yaw_rate, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(negative_gate_uncertainty, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
}

TEST(TurnaroundEvidenceValidator, RejectsMissingOrMalformedPlanarPassageGeometry)
{
  const TurnaroundEvidenceValidator validator{};
  auto zero_normal = valid_evidence();
  zero_normal.terminal_passage.guaranteed_inner.outbound_unit_normal = {};
  auto reversed_normal_interval = valid_evidence();
  reversed_normal_interval.terminal_passage.guaranteed_inner.normal_min_offset_m = 0.1;
  auto left_handed = valid_evidence();
  left_handed.terminal_passage.guaranteed_inner.aperture_unit_axis_v = {0.0, 0.0, -1.0};
  auto sign_ambiguous_normal = valid_evidence();
  sign_ambiguous_normal.terminal_passage.separator.maximum_outbound_normal_error_rad =
    1.57079632679489661923;

  EXPECT_EQ(
    validator.check(zero_normal, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(reversed_normal_interval, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(left_handed, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(sign_ambiguous_normal, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
}

TEST(TurnaroundEvidenceValidator, RequiresCurrentGuaranteedMotionEnvelope)
{
  const TurnaroundEvidenceValidator validator{};
  auto unspecified_braking_model = valid_evidence();
  unspecified_braking_model.motion_envelope.guaranteed_braking_model =
    GuaranteedBrakingModel::Invalid;
  auto unknown_braking_model = valid_evidence();
  unknown_braking_model.motion_envelope.guaranteed_braking_model =
    static_cast<GuaranteedBrakingModel>(255U);
  auto no_braking = valid_evidence();
  no_braking.motion_envelope.guaranteed_braking_deceleration_m_s2 = 0.0;
  auto nonfinite_tracking = valid_evidence();
  nonfinite_tracking.motion_envelope.maximum_position_tracking_error_m =
    std::numeric_limits<double>::quiet_NaN();
  auto superseded_context = current_context();
  superseded_context.current_motion_envelope.revision = 16U;

  EXPECT_EQ(
    validator.check(unspecified_braking_model, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(unknown_braking_model, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(no_braking, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(nonfinite_tracking, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  const auto superseded = validator.check(valid_evidence(), superseded_context);
  EXPECT_EQ(superseded.status, EvidenceCheckStatus::StaleOrMismatchedBase);
  EXPECT_EQ(superseded.reason, EvidenceCheckReason::BaseRevisionMismatch);
}

TEST(TurnaroundEvidenceValidator, PlanningBindingRetainsEverySourceStamp)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.vehicle.stamp.valid_until_s = 8.0;
  evidence.terminal_passage.stamp.valid_until_s = 9.0;
  evidence.free_space.stamp.valid_until_s = 7.0;
  evidence.motion_envelope.stamp.valid_until_s = 6.0;
  evidence.next_leg.reset();

  const auto result = validator.check(evidence, current_context());

  ASSERT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_DOUBLE_EQ(
    result.bindings.base.initial_vehicle_state_stamp.valid_until_s, 8.0);
  EXPECT_DOUBLE_EQ(
    result.bindings.base.terminal_passage_stamp.valid_until_s, 9.0);
  EXPECT_DOUBLE_EQ(result.bindings.base.free_space_stamp.valid_until_s, 7.0);
  EXPECT_DOUBLE_EQ(
    result.bindings.base.motion_envelope_stamp.valid_until_s, 6.0);
}

TEST(TurnaroundEvidenceValidator, RejectsDegenerateGuaranteedPassagePrism)
{
  const TurnaroundEvidenceValidator validator{};
  auto zero_width = valid_evidence();
  zero_width.terminal_passage.guaranteed_inner.axis_u_min_offset_m = 0.0;
  auto nonorthogonal = valid_evidence();
  nonorthogonal.terminal_passage.guaranteed_inner.aperture_unit_axis_v = {0.0, 1.0, 0.0};
  nonorthogonal.terminal_passage.guaranteed_inner.aperture_unit_axis_u = {0.0, 1.0, 0.0};
  auto huge = valid_evidence();
  huge.terminal_passage.guaranteed_inner.axis_v_max_offset_m =
    std::numeric_limits<double>::max();
  auto unrepresentable_center = valid_evidence();
  unrepresentable_center.terminal_passage.guaranteed_inner.center_m[0] =
    std::numeric_limits<double>::max();
  auto subnormal_thickness = valid_evidence();
  subnormal_thickness.terminal_passage.guaranteed_inner.normal_min_offset_m =
    -std::numeric_limits<double>::denorm_min();
  subnormal_thickness.terminal_passage.guaranteed_inner.normal_max_offset_m =
    std::numeric_limits<double>::denorm_min();

  EXPECT_EQ(
    validator.check(zero_width, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(nonorthogonal, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(huge, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(unrepresentable_center, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(subnormal_thickness, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
}

TEST(TurnaroundEvidenceValidator, AdmitsShapeAdaptersThroughOnePlanarProofProduct)
{
  const TurnaroundEvidenceValidator validator{};
  auto inscribed_round_adapter_output = valid_evidence();
  inscribed_round_adapter_output.terminal_passage.guaranteed_inner.
  axis_u_min_offset_m = -0.42;
  inscribed_round_adapter_output.terminal_passage.guaranteed_inner.
  axis_u_max_offset_m = 0.42;
  inscribed_round_adapter_output.terminal_passage.guaranteed_inner.
  axis_v_min_offset_m = -0.42;
  inscribed_round_adapter_output.terminal_passage.guaranteed_inner.
  axis_v_max_offset_m = 0.42;
  auto eroded_rectangular_adapter_output = valid_evidence();
  eroded_rectangular_adapter_output.terminal_passage.guaranteed_inner.
  axis_u_min_offset_m = -0.65;
  eroded_rectangular_adapter_output.terminal_passage.guaranteed_inner.
  axis_u_max_offset_m = 0.55;
  eroded_rectangular_adapter_output.terminal_passage.guaranteed_inner.
  axis_v_min_offset_m = -0.35;
  eroded_rectangular_adapter_output.terminal_passage.guaranteed_inner.
  axis_v_max_offset_m = 0.45;
  auto conservative_irregular_adapter_output = valid_evidence();
  conservative_irregular_adapter_output.terminal_passage.guaranteed_inner.
  axis_u_min_offset_m = -0.28;
  conservative_irregular_adapter_output.terminal_passage.guaranteed_inner.
  axis_u_max_offset_m = 0.31;
  conservative_irregular_adapter_output.terminal_passage.guaranteed_inner.
  axis_v_min_offset_m = -0.22;
  conservative_irregular_adapter_output.terminal_passage.guaranteed_inner.
  axis_v_max_offset_m = 0.26;

  EXPECT_EQ(
    validator.check(inscribed_round_adapter_output, current_context()).status,
    EvidenceCheckStatus::ReadyForDirectionalCandidate);
  EXPECT_EQ(
    validator.check(eroded_rectangular_adapter_output, current_context()).status,
    EvidenceCheckStatus::ReadyForDirectionalCandidate);
  EXPECT_EQ(
    validator.check(conservative_irregular_adapter_output, current_context()).status,
    EvidenceCheckStatus::ReadyForDirectionalCandidate);
}

TEST(TurnaroundEvidenceValidator, RelativePassagePrismIsTranslationInvariant)
{
  const TurnaroundEvidenceValidator validator{};
  auto translated = valid_evidence();
  translated.terminal_passage.guaranteed_inner.center_m = {500.0, -500.0, 250.0};

  const auto result = validator.check(translated, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForDirectionalCandidate);
  EXPECT_EQ(result.reason, EvidenceCheckReason::None);
}

TEST(TurnaroundEvidenceValidator, RejectsCandidateInputsOutsideCoordinateDomain)
{
  const TurnaroundEvidenceValidator validator{};
  auto vehicle_overflow = valid_evidence();
  vehicle_overflow.vehicle.state.position[0] =
    -std::numeric_limits<double>::max();
  auto preview_overflow = valid_evidence();
  preview_overflow.next_leg->passage_center_m[0] =
    std::numeric_limits<double>::max();
  auto separator_uncertainty_overflow = valid_evidence();
  separator_uncertainty_overflow.terminal_passage.guaranteed_inner.center_m[0] = 999.9;
  separator_uncertainty_overflow.terminal_passage.separator.maximum_center_position_error_m =
    0.2;

  EXPECT_EQ(
    validator.check(vehicle_overflow, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  const auto preview_result = validator.check(
    preview_overflow, current_context());
  EXPECT_EQ(
    preview_result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(preview_result.reason, EvidenceCheckReason::NextLegInvalid);
  EXPECT_FALSE(preview_result.bindings.next_leg.has_value());
  EXPECT_EQ(
    validator.check(separator_uncertainty_overflow, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
}

TEST(TurnaroundEvidenceValidator, RejectsNoncanonicalVehicleAnglesAndErosionRadius)
{
  const TurnaroundEvidenceValidator validator{};
  constexpr double kPi = 3.14159265358979323846;
  auto vehicle_yaw = valid_evidence();
  vehicle_yaw.vehicle.yaw_rad = std::numeric_limits<double>::max();
  auto vehicle_yaw_uncertainty = valid_evidence();
  vehicle_yaw_uncertainty.vehicle.yaw_uncertainty_rad =
    std::nextafter(kPi, std::numeric_limits<double>::infinity());
  auto boundary_uncertainty = valid_evidence();
  boundary_uncertainty.free_space.boundary_uncertainty_m =
    std::numeric_limits<double>::max();

  EXPECT_EQ(
    validator.check(vehicle_yaw, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(vehicle_yaw_uncertainty, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(boundary_uncertainty, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
}

TEST(TurnaroundEvidenceValidator, NoncanonicalPreviewHeadingDegradesToBaseStop)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg->approach_heading_rad =
    std::numeric_limits<double>::max();

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegInvalid);
  EXPECT_FALSE(result.bindings.next_leg.has_value());
}

TEST(TurnaroundEvidenceValidator, AcceptedSkewFrameKeepsActualBinaryBasis)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.terminal_passage.guaranteed_inner.aperture_unit_axis_u = {0.0, 1.0, 5.0e-10};

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForDirectionalCandidate);
  EXPECT_EQ(result.reason, EvidenceCheckReason::None);
}

TEST(TurnaroundEvidenceValidator, RequiresApplicableClosedLoopCertificate)
{
  const TurnaroundEvidenceValidator validator{};
  auto wrong_configuration = current_context();
  wrong_configuration.active_closed_loop_configuration_id = 91U;
  auto wrong_vehicle = valid_evidence();
  wrong_vehicle.vehicle.vehicle_instance_id = 99U;
  auto unbounded_domain = valid_evidence();
  unbounded_domain.motion_envelope.maximum_certified_speed_m_s =
    std::numeric_limits<double>::max();
  auto overtrusted_braking = valid_evidence();
  overtrusted_braking.motion_envelope.maximum_certified_acceleration_m_s2 =
    30.0;
  overtrusted_braking.motion_envelope.guaranteed_braking_deceleration_m_s2 =
    21.0;
  auto subnormal_speed_overrun = valid_evidence();
  subnormal_speed_overrun.vehicle.state.velocity = {
    std::numeric_limits<double>::denorm_min(), 0.0, 0.0};
  subnormal_speed_overrun.vehicle.speed_uncertainty_m_s = 8.0;
  auto subnormal_delay_overrun = valid_evidence();
  subnormal_delay_overrun.motion_envelope.maximum_actuation_delay_s = 8.0;
  subnormal_delay_overrun.motion_envelope.maximum_brake_build_up_s =
    std::numeric_limits<double>::denorm_min();
  auto tracking_speed_overrun = valid_evidence();
  tracking_speed_overrun.vehicle.state.velocity = {7.9, 0.0, 0.0};
  tracking_speed_overrun.vehicle.speed_uncertainty_m_s = 0.05;
  auto tracking_acceleration_overrun = valid_evidence();
  tracking_acceleration_overrun.vehicle.state.acceleration = {7.9, 0.0, 0.0};
  tracking_acceleration_overrun.vehicle.acceleration_uncertainty_m_s2 = 0.05;
  auto tracking_yaw_rate_overrun = valid_evidence();
  tracking_yaw_rate_overrun.vehicle.yaw_rate_rad_s = 3.95;
  tracking_yaw_rate_overrun.vehicle.yaw_rate_uncertainty_rad_s = 0.01;

  EXPECT_EQ(
    validator.check(valid_evidence(), wrong_configuration).reason,
    EvidenceCheckReason::BaseAssociationMismatch);
  EXPECT_EQ(
    validator.check(wrong_vehicle, current_context()).reason,
    EvidenceCheckReason::BaseAssociationMismatch);
  EXPECT_EQ(
    validator.check(unbounded_domain, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(overtrusted_braking, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(subnormal_speed_overrun, current_context()).reason,
    EvidenceCheckReason::BaseAssociationMismatch);
  EXPECT_EQ(
    validator.check(subnormal_delay_overrun, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(tracking_speed_overrun, current_context()).reason,
    EvidenceCheckReason::BaseAssociationMismatch);
  EXPECT_EQ(
    validator.check(tracking_acceleration_overrun, current_context()).reason,
    EvidenceCheckReason::BaseAssociationMismatch);
  EXPECT_EQ(
    validator.check(tracking_yaw_rate_overrun, current_context()).reason,
    EvidenceCheckReason::BaseAssociationMismatch);
}

TEST(TurnaroundEvidenceValidator, RejectsOverflowingValidityArithmetic)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  const double maximum = std::numeric_limits<double>::max();
  evidence.vehicle.stamp.valid_from_s = -maximum;
  evidence.vehicle.stamp.valid_until_s = maximum;
  evidence.terminal_passage.stamp.valid_from_s = -maximum;
  evidence.terminal_passage.stamp.valid_until_s = maximum;
  evidence.next_leg->stamp.valid_from_s = -maximum;
  evidence.next_leg->stamp.valid_until_s = maximum;
  evidence.free_space.stamp.valid_from_s = -maximum;
  evidence.free_space.stamp.valid_until_s = maximum;
  evidence.vehicle.sample_time_s = -maximum;
  auto context = current_context();
  context.now_s = -maximum;

  const auto result = validator.check(evidence, context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(result.reason, EvidenceCheckReason::InvalidEvidence);
}

TEST(TurnaroundEvidenceValidator, RequiresGeometryCoverageForEntireEvidenceInterval)
{
  const TurnaroundEvidenceValidator validator{};
  auto missing_passage_coverage = valid_evidence();
  missing_passage_coverage.terminal_passage.geometry_coverage = {};
  auto short_corridor_coverage = valid_evidence();
  short_corridor_coverage.free_space.geometry_coverage.guaranteed_until_s =
    std::nextafter(
    short_corridor_coverage.free_space.stamp.valid_until_s,
    -std::numeric_limits<double>::infinity());
  auto wrong_preview_epoch = valid_evidence();
  ++wrong_preview_epoch.next_leg->geometry_coverage.monotonic_time_epoch;

  EXPECT_EQ(
    validator.check(missing_passage_coverage, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(
    validator.check(short_corridor_coverage, current_context()).status,
    EvidenceCheckStatus::InvalidInput);
  const auto preview_result = validator.check(
    wrong_preview_epoch, current_context());
  EXPECT_EQ(
    preview_result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(preview_result.reason, EvidenceCheckReason::NextLegInvalid);
}

TEST(TurnaroundEvidenceValidator, RejectsUnsafeValidationConfiguration)
{
  auto config = EvidenceValidationConfig{};
  config.maximum_vehicle_state_age_s = -1.0;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);

  config = EvidenceValidationConfig{};
  config.maximum_total_half_spaces = 1025U;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);

  config = EvidenceValidationConfig{};
  config.maximum_evidence_validity_span_s = 86401.0;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);

  config = EvidenceValidationConfig{};
  config.maximum_evidence_validity_span_s = 0.10;
  config.minimum_environment_remaining_validity_s = 0.20;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);

  config = EvidenceValidationConfig{};
  config.maximum_trusted_braking_deceleration_m_s2 = 0.0;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);

  config = EvidenceValidationConfig{};
  config.minimum_passage_extent_m =
    config.maximum_passage_extent_m;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);

  config = EvidenceValidationConfig{};
  config.minimum_passage_extent_m = 1.0e-12;
  config.maximum_absolute_world_coordinate_m = 1.0e9;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);
}

}  // namespace
}  // namespace racing_planning
