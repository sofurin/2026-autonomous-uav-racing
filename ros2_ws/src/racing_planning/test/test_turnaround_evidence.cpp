#include "racing_planning/turnaround_evidence.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace racing_planning
{
namespace
{

EvidenceStamp stamp(const std::uint64_t revision, const double valid_until_s = 10.0)
{
  return EvidenceStamp{7U, 3U, revision, 1.0, valid_until_s};
}

TurnaroundPlanningEvidence valid_evidence()
{
  TurnaroundPlanningEvidence evidence{};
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
  evidence.vehicle.stamp = stamp(11U);
  evidence.terminal_gate.center_m = {0.0, 0.0, -1.0};
  evidence.terminal_gate.outbound_heading_rad = 0.0;
  evidence.terminal_gate.center_uncertainty_m = 0.04;
  evidence.terminal_gate.heading_uncertainty_rad = 0.05;
  evidence.terminal_gate.locked_gate_id = 101U;
  evidence.terminal_gate.stamp = stamp(12U);
  NextLegPreviewEvidence preview{};
  preview.gate_center_m = {0.0, 1.6, -1.0};
  preview.approach_heading_rad = 3.14159265358979323846;
  preview.center_uncertainty_m = 0.05;
  preview.heading_uncertainty_rad = 0.06;
  preview.parent_locked_gate_id = 101U;
  preview.parent_terminal_gate_revision = 12U;
  preview.unique_hypothesis_id = 501U;
  preview.stamp = stamp(13U, 9.0);
  evidence.next_leg = preview;
  evidence.free_space.corridors = {{
    {{{1.0, 0.0, 0.0}}, 2.0},
    {{{-1.0, 0.0, 0.0}}, 2.0},
    {{{0.0, 1.0, 0.0}}, 2.0},
    {{{0.0, -1.0, 0.0}}, 2.0},
    {{{0.0, 0.0, 1.0}}, 0.0},
    {{{0.0, 0.0, -1.0}}, 2.0}}};
  evidence.free_space.parent_locked_gate_id = 101U;
  evidence.free_space.parent_terminal_gate_revision = 12U;
  evidence.free_space.boundary_uncertainty_m = 0.05;
  evidence.free_space.stamp = stamp(14U);
  return evidence;
}

EvidenceValidationContext current_context()
{
  EvidenceValidationContext context{};
  context.world_frame_epoch = 7U;
  context.monotonic_time_epoch = 3U;
  context.current_vehicle_revision = 11U;
  context.current_terminal_gate_revision = 12U;
  context.current_free_space_revision = 14U;
  context.current_next_leg_revision = 13U;
  context.current_next_leg_hypothesis_id = 501U;
  context.now_s = 2.0;
  return context;
}

TEST(TurnaroundEvidenceValidator, BindsEveryCurrentDirectionalInput)
{
  const TurnaroundEvidenceValidator validator{};

  const auto result = validator.check(valid_evidence(), current_context());

  ASSERT_EQ(result.status, EvidenceCheckStatus::ReadyForDirectionalCandidate);
  EXPECT_EQ(result.reason, EvidenceCheckReason::None);
  EXPECT_EQ(result.binding.world_frame_epoch, 7U);
  EXPECT_EQ(result.binding.monotonic_time_epoch, 3U);
  EXPECT_EQ(result.binding.vehicle_revision, 11U);
  EXPECT_EQ(result.binding.terminal_gate_revision, 12U);
  EXPECT_EQ(result.binding.free_space_revision, 14U);
  EXPECT_EQ(result.binding.locked_gate_id, 101U);
  ASSERT_TRUE(result.binding.next_leg_revision.has_value());
  EXPECT_EQ(*result.binding.next_leg_revision, 13U);
  ASSERT_TRUE(result.binding.next_leg_hypothesis_id.has_value());
  EXPECT_EQ(*result.binding.next_leg_hypothesis_id, 501U);
  EXPECT_DOUBLE_EQ(result.binding.source_valid_until_s, 9.0);
}

TEST(TurnaroundEvidenceValidator, BindingDistinguishesLockedGateIdentity)
{
  const TurnaroundEvidenceValidator validator{};
  auto first = valid_evidence();
  auto second = valid_evidence();
  second.terminal_gate.locked_gate_id = 202U;
  second.terminal_gate.center_m = {1.0, 2.0, 3.0};
  second.terminal_gate.stamp.revision = 22U;
  second.next_leg->parent_locked_gate_id = 202U;
  second.next_leg->parent_terminal_gate_revision = 22U;
  second.free_space.parent_locked_gate_id = 202U;
  second.free_space.parent_terminal_gate_revision = 22U;
  auto second_context = current_context();
  second_context.current_terminal_gate_revision = 22U;

  const auto first_result = validator.check(first, current_context());
  const auto second_result = validator.check(second, second_context);

  EXPECT_EQ(first_result.binding.locked_gate_id, 101U);
  EXPECT_EQ(second_result.binding.locked_gate_id, 202U);
  EXPECT_NE(
    first_result.binding.locked_gate_id,
    second_result.binding.locked_gate_id);
}

TEST(TurnaroundEvidenceValidator, MissingNextLegKeepsOnlyBaseStopEvidence)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg.reset();

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegMissing);
  EXPECT_FALSE(result.binding.next_leg_revision.has_value());
  EXPECT_FALSE(result.binding.next_leg_hypothesis_id.has_value());
  EXPECT_DOUBLE_EQ(result.binding.source_valid_until_s, 10.0);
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
  EXPECT_FALSE(stale_result.binding.next_leg_revision.has_value());
  EXPECT_EQ(frame_result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(frame_result.reason, EvidenceCheckReason::NextLegFrameMismatch);
  EXPECT_FALSE(frame_result.binding.next_leg_revision.has_value());
}

TEST(TurnaroundEvidenceValidator, WrongClockPreviewCannotShapeATurn)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg->stamp.monotonic_time_epoch = 4U;

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegClockMismatch);
  EXPECT_FALSE(result.binding.next_leg_revision.has_value());
  EXPECT_FALSE(result.binding.next_leg_hypothesis_id.has_value());
}

TEST(TurnaroundEvidenceValidator, PreviewMustMatchItsTerminalGateParent)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.next_leg->parent_locked_gate_id = 202U;

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegParentMismatch);
  EXPECT_FALSE(result.binding.next_leg_revision.has_value());
}

TEST(TurnaroundEvidenceValidator, PreviewMustMatchTrustedCurrentRevision)
{
  const TurnaroundEvidenceValidator validator{};
  auto context = current_context();
  context.current_next_leg_revision = 15U;

  const auto result = validator.check(valid_evidence(), context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegRevisionMismatch);
  EXPECT_FALSE(result.binding.next_leg_revision.has_value());
}

TEST(TurnaroundEvidenceValidator, RejectsMalformedTrustedPreviewIdentity)
{
  const TurnaroundEvidenceValidator validator{};
  auto context = current_context();
  context.current_next_leg_hypothesis_id.reset();

  const auto result = validator.check(valid_evidence(), context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::InvalidInput);
  EXPECT_EQ(result.reason, EvidenceCheckReason::InvalidEvidence);
}

TEST(TurnaroundEvidenceValidator, RemainingValidityRoundsFailClosed)
{
  auto config = EvidenceValidationConfig{};
  config.minimum_base_remaining_validity_s = 0.9;
  config.minimum_directional_remaining_validity_s = 0.9;
  const TurnaroundEvidenceValidator validator{config};
  auto evidence = valid_evidence();
  evidence.vehicle.stamp.valid_until_s = 1.0;
  evidence.terminal_gate.stamp.valid_until_s = 1.0;
  evidence.free_space.stamp.valid_until_s = 1.0;
  evidence.next_leg->stamp.valid_until_s = 1.0;
  evidence.vehicle.stamp.valid_from_s = 0.0;
  evidence.terminal_gate.stamp.valid_from_s = 0.0;
  evidence.free_space.stamp.valid_from_s = 0.0;
  evidence.next_leg->stamp.valid_from_s = 0.0;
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

TEST(TurnaroundEvidenceValidator, RejectsBaseFrameAndClockMixing)
{
  const TurnaroundEvidenceValidator validator{};
  auto wrong_frame = valid_evidence();
  wrong_frame.terminal_gate.stamp.world_frame_epoch = 8U;
  auto wrong_clock = valid_evidence();
  wrong_clock.free_space.stamp.monotonic_time_epoch = 4U;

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
  context.current_free_space_revision = 15U;

  const auto result = validator.check(valid_evidence(), context);

  EXPECT_EQ(result.status, EvidenceCheckStatus::StaleOrMismatchedBase);
  EXPECT_EQ(result.reason, EvidenceCheckReason::BaseRevisionMismatch);
}

TEST(TurnaroundEvidenceValidator, CorridorMustMatchItsTerminalGateParent)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  evidence.free_space.parent_locked_gate_id = 202U;

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::StaleOrMismatchedBase);
  EXPECT_EQ(result.reason, EvidenceCheckReason::BaseAssociationMismatch);
}

TEST(TurnaroundEvidenceValidator, RejectsOldVehicleStateAndShortLifetime)
{
  EvidenceValidationConfig config{};
  config.maximum_vehicle_state_age_s = 0.20;
  config.minimum_base_remaining_validity_s = 0.25;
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

  const auto result = validator.check(evidence, current_context());

  EXPECT_EQ(result.status, EvidenceCheckStatus::ReadyForStopCandidateOnly);
  EXPECT_EQ(result.reason, EvidenceCheckReason::NextLegInvalid);
  EXPECT_FALSE(result.binding.next_leg_revision.has_value());
}

TEST(TurnaroundEvidenceValidator, RejectsMalformedBaseAndResourceOverflow)
{
  const TurnaroundEvidenceValidator validator{};
  auto malformed = valid_evidence();
  malformed.vehicle.stamp.revision = 0U;
  malformed.vehicle.state.position[0] =
    std::numeric_limits<double>::quiet_NaN();

  EXPECT_EQ(
    validator.check(malformed, current_context()).status,
    EvidenceCheckStatus::InvalidInput);

  EvidenceValidationConfig small_budget{};
  small_budget.maximum_total_half_spaces = 3U;
  const TurnaroundEvidenceValidator limited{small_budget};
  const auto limited_result = limited.check(valid_evidence(), current_context());
  EXPECT_EQ(limited_result.status, EvidenceCheckStatus::ResourceLimit);
  EXPECT_EQ(limited_result.reason, EvidenceCheckReason::BudgetExceeded);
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
  negative_gate_uncertainty.terminal_gate.center_uncertainty_m = -0.01;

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

TEST(TurnaroundEvidenceValidator, RejectsOverflowingValidityArithmetic)
{
  const TurnaroundEvidenceValidator validator{};
  auto evidence = valid_evidence();
  const double maximum = std::numeric_limits<double>::max();
  evidence.vehicle.stamp.valid_from_s = -maximum;
  evidence.vehicle.stamp.valid_until_s = maximum;
  evidence.terminal_gate.stamp.valid_from_s = -maximum;
  evidence.terminal_gate.stamp.valid_until_s = maximum;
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
  config.minimum_base_remaining_validity_s = 0.20;
  EXPECT_THROW(TurnaroundEvidenceValidator{config}, std::invalid_argument);
}

}  // namespace
}  // namespace racing_planning
