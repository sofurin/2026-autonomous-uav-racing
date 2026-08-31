#include "racing_planning/canonical_content_id.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace racing_planning
{
namespace
{

static_assert(!std::is_default_constructible_v<GlobalTrajectoryContentId>);
static_assert(
  !std::is_default_constructible_v<
    GlobalSplineContinuousWitnessContentId>);
static_assert(!std::is_default_constructible_v<BaseEvidenceSnapshotContentId>);
static_assert(
  !std::is_default_constructible_v<
    DirectionalEvidenceSnapshotContentId>);
static_assert(
  !std::is_constructible_v<
    GlobalTrajectoryContentId, std::array<std::uint8_t, 32>>);
static_assert(
  !std::is_convertible_v<
    GlobalTrajectoryContentId, GlobalSplineContinuousWitnessContentId>);
static_assert(
  !std::is_convertible_v<
    BaseEvidenceSnapshotContentId, DirectionalEvidenceSnapshotContentId>);
static_assert(!std::is_trivially_copyable_v<GlobalTrajectoryContentId>);
static_assert(
  !std::is_trivially_copyable_v<
    GlobalSplineContinuousWitnessContentId>);
static_assert(!std::is_trivially_copyable_v<BaseEvidenceSnapshotContentId>);
static_assert(
  !std::is_trivially_copyable_v<DirectionalEvidenceSnapshotContentId>);

using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;

GlobalQuinticBsplineTrajectory trajectory_with_middle_x(const double middle_x)
{
  const std::vector<Point> translation{
    {0.0, 0.0, 0.0},
    {0.2, 0.0, 0.0},
    {middle_x, 0.1, 0.0},
    {0.6, 0.1, 0.0},
    {0.8, 0.0, 0.0},
    {1.0, 0.0, 0.0}};
  const std::vector<double> yaw{0.0, 0.02, 0.04, 0.06, 0.08, 0.1};
  auto built = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, translation, yaw);
  EXPECT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  EXPECT_TRUE(built.trajectory.has_value());
  return std::move(*built.trajectory);
}

GlobalQuinticBsplineTrajectory portable_golden_trajectory()
{
  // Every arithmetic result for this one-span trajectory is dyadic, so its
  // exposed binary64 fields are identical under each supported long-double
  // representation profile. Only the encoded profile string changes.
  const std::vector<Point> translation{
    {0.0, 0.0, 0.0},
    {0.25, 0.0, 0.0},
    {0.5, 0.125, 0.0},
    {0.75, 0.125, 0.0},
    {1.0, 0.0, 0.0},
    {1.25, 0.0, 0.0}};
  const std::vector<double> yaw{
    0.0, 0.03125, 0.0625, 0.09375, 0.125, 0.15625};
  auto built = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, translation, yaw);
  EXPECT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  EXPECT_TRUE(built.trajectory.has_value());
  return std::move(*built.trajectory);
}

std::vector<ConvexHalfSpace> box(
  const double lower, const double upper)
{
  return {
    {{1.0, 0.0, 0.0}, upper},
    {{-1.0, 0.0, 0.0}, -lower},
    {{0.0, 1.0, 0.0}, upper},
    {{0.0, -1.0, 0.0}, -lower},
    {{0.0, 0.0, 1.0}, upper},
    {{0.0, 0.0, -1.0}, -lower}};
}

GlobalSplineContinuousRequirements permissive_requirements()
{
  GlobalSplineContinuousRequirements requirements{};
  requirements.maximum_trajectory_duration_s = 10.0;
  requirements.maximum_translational_speed_m_s = 100.0;
  requirements.maximum_translational_acceleration_m_s2 = 100.0;
  requirements.maximum_stored_acceleration_field_rate_m_s3 = 100.0;
  requirements.maximum_ideal_position_jerk_m_s3 = 100.0;
  requirements.maximum_yaw_rate_rad_s = 100.0;
  requirements.maximum_yaw_acceleration_rad_s2 = 100.0;
  requirements.maximum_velocity_consistency_error_m_s = 1.0;
  requirements.maximum_acceleration_consistency_error_m_s2 = 1.0;
  requirements.maximum_yaw_rate_consistency_error_rad_s = 1.0;
  requirements.maximum_yaw_acceleration_consistency_error_rad_s2 = 1.0;
  requirements.corridor_clearance_m = 0.0;
  return requirements;
}

GlobalSplineContinuousWitness continuous_witness(
  const std::vector<std::vector<ConvexHalfSpace>> & corridors)
{
  const auto trajectory = trajectory_with_middle_x(0.4);
  const auto result = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), corridors,
    permissive_requirements(), {32U, 16U, 256U, 512U, 8192U});
  EXPECT_EQ(
    result.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
  EXPECT_TRUE(result.witness.has_value());
  return *result.witness;
}

GlobalSplineContinuousWitness portable_golden_witness()
{
  const auto trajectory = portable_golden_trajectory();
  const auto result = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {box(-2.0, 2.0)},
    permissive_requirements(), {32U, 16U, 256U, 512U, 8192U});
  EXPECT_EQ(
    result.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
  EXPECT_TRUE(result.witness.has_value());
  return *result.witness;
}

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
  evidence.vehicle.state.acceleration = {0.1, 0.0, 0.0};
  evidence.vehicle.position_uncertainty_m = 0.03;
  evidence.vehicle.speed_uncertainty_m_s = 0.05;
  evidence.vehicle.acceleration_uncertainty_m_s2 = 0.10;
  evidence.vehicle.yaw_rad = 0.0;
  evidence.vehicle.yaw_rate_rad_s = 0.02;
  evidence.vehicle.yaw_uncertainty_rad = 0.03;
  evidence.vehicle.yaw_rate_uncertainty_rad_s = 0.01;
  evidence.vehicle.sample_time_s = 1.95;
  evidence.vehicle.stamp = stamp(101U, 11U);

  auto & terminal = evidence.terminal_passage;
  terminal.guaranteed_inner.center_m = {0.0, 0.0, -1.0};
  terminal.guaranteed_inner.outbound_unit_normal = {1.0, 0.0, 0.0};
  terminal.guaranteed_inner.aperture_unit_axis_u = {0.0, 1.0, 0.0};
  terminal.guaranteed_inner.aperture_unit_axis_v = {0.0, 0.0, 1.0};
  terminal.guaranteed_inner.normal_min_offset_m = -0.05;
  terminal.guaranteed_inner.normal_max_offset_m = 0.05;
  terminal.guaranteed_inner.axis_u_min_offset_m = -0.5;
  terminal.guaranteed_inner.axis_u_max_offset_m = 0.5;
  terminal.guaranteed_inner.axis_v_min_offset_m = -0.5;
  terminal.guaranteed_inner.axis_v_max_offset_m = 0.5;
  terminal.separator.maximum_center_position_error_m = 0.04;
  terminal.separator.maximum_outbound_normal_error_rad = 0.04;
  terminal.locked_passage_id = 101U;
  terminal.stamp = stamp(102U, 12U);
  terminal.geometry_coverage = coverage(terminal.stamp);

  NextLegPreviewEvidence preview{};
  preview.passage_center_m = {0.0, 1.6, -1.0};
  preview.approach_heading_rad = 3.0;
  preview.center_uncertainty_m = 0.05;
  preview.heading_uncertainty_rad = 0.06;
  preview.parent_locked_passage_id = 101U;
  preview.parent_terminal_passage_source_instance_id = 102U;
  preview.parent_terminal_passage_revision = 12U;
  preview.unique_hypothesis_id = 501U;
  preview.stamp = stamp(103U, 13U, 9.0);
  preview.geometry_coverage = coverage(preview.stamp);
  evidence.next_leg = preview;

  evidence.free_space.corridors = {box(-2.0, 2.0)};
  evidence.free_space.parent_locked_passage_id = 101U;
  evidence.free_space.parent_terminal_passage_source_instance_id = 102U;
  evidence.free_space.parent_terminal_passage_revision = 12U;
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

EvidenceCheck admit(const TurnaroundPlanningEvidence & evidence)
{
  return TurnaroundEvidenceValidator{}.check(evidence, current_context());
}

TEST(CanonicalContentId, GlobalTrajectoryIsDeterministicAndBindsOneUlp)
{
  const auto first_trajectory = trajectory_with_middle_x(0.4);
  const auto same_trajectory = trajectory_with_middle_x(0.4);
  const auto changed_trajectory = trajectory_with_middle_x(
    std::nextafter(
      0.4, std::numeric_limits<double>::infinity()));

  const auto first = compute_global_trajectory_content_id(first_trajectory);
  const auto same = compute_global_trajectory_content_id(same_trajectory);
  const auto changed = compute_global_trajectory_content_id(changed_trajectory);

  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(same.has_value());
  ASSERT_TRUE(changed.has_value());
  EXPECT_EQ(*first, *same);
  EXPECT_NE(*first, *changed);
  EXPECT_EQ(first->hex().size(), 64U);
  EXPECT_EQ(first->hex(), same->hex());
}

TEST(CanonicalContentId, GlobalTrajectoryGoldenBindsEverySupportedProfile)
{
  const auto trajectory = portable_golden_trajectory();
  const auto id = compute_global_trajectory_content_id(trajectory);

  ASSERT_TRUE(id.has_value());
  // Independently reproduced with Python hashlib over the documented v1
  // canonical byte order and exact dyadic public trajectory fields.
  constexpr std::string_view x87_profile{
    "racing-planning-global-quintic-bspline-f64-x87ext80-feval0-rne-"
    "gradual-nofastmath-cached-pva-deboor-v1"};
  constexpr std::string_view binary128_profile{
    "racing-planning-global-quintic-bspline-f64-binary128-feval0-rne-"
    "gradual-nofastmath-cached-pva-deboor-v1"};
  constexpr std::string_view binary64_profile{
    "racing-planning-global-quintic-bspline-f64-binary64-feval0-rne-"
    "gradual-nofastmath-cached-pva-deboor-v1"};
  if (trajectory.representation_profile_id() == x87_profile) {
    EXPECT_EQ(
      id->hex(),
      "0ca6567d7e774e4798e2e32c6801877e3bbbfbfdaf7aa419667df42fe7441d7f");
  } else if (trajectory.representation_profile_id() == binary128_profile) {
    EXPECT_EQ(
      id->hex(),
      "dec87a69cb53c2c81177cb7228c1ca091581495762bd8925818574737e12ab94");
  } else if (trajectory.representation_profile_id() == binary64_profile) {
    EXPECT_EQ(
      id->hex(),
      "cd6cef2436b2d26367308e4465f32644c04f9f3fb489d01cf4dc3bbfae5f3e05");
  } else {
    FAIL() << "unrecognized supported representation profile";
  }
}

TEST(CanonicalContentId, GlobalTrajectoryPreservesSignedZeroIdentity)
{
  auto positive_controls =
    trajectory_with_middle_x(0.4).translation_control_points_m();
  auto negative_controls = positive_controls;
  ASSERT_FALSE(std::signbit(positive_controls[2][2]));
  negative_controls[2][2] = -0.0;
  const std::vector<double> yaw{0.0, 0.02, 0.04, 0.06, 0.08, 0.1};
  auto positive = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, positive_controls, yaw);
  auto negative = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, negative_controls, yaw);
  ASSERT_TRUE(positive.trajectory.has_value());
  ASSERT_TRUE(negative.trajectory.has_value());

  const auto positive_id =
    compute_global_trajectory_content_id(*positive.trajectory);
  const auto negative_id =
    compute_global_trajectory_content_id(*negative.trajectory);

  ASSERT_TRUE(positive_id.has_value());
  ASSERT_TRUE(negative_id.has_value());
  EXPECT_NE(*positive_id, *negative_id);
}

TEST(CanonicalContentId, WitnessBindsCorridorOrder)
{
  const auto narrow = box(-1.0, 1.5);
  const auto wide = box(-2.0, 2.0);
  const auto forward = continuous_witness({narrow, wide});
  const auto reversed = continuous_witness({wide, narrow});

  const auto forward_id =
    compute_global_spline_continuous_witness_content_id(forward);
  const auto reversed_id =
    compute_global_spline_continuous_witness_content_id(reversed);

  ASSERT_TRUE(forward_id.has_value());
  ASSERT_TRUE(reversed_id.has_value());
  EXPECT_NE(*forward_id, *reversed_id);
}

TEST(CanonicalContentId, WitnessGoldenBindsEverySupportedTrajectoryProfile)
{
  const auto witness = portable_golden_witness();
  const auto id = compute_global_spline_continuous_witness_content_id(witness);

  ASSERT_TRUE(id.has_value());
  const auto profile = witness.trajectory().representation_profile_id();
  if (profile.find("-x87ext80-") != std::string_view::npos) {
    EXPECT_EQ(
      id->hex(),
      "98565285a6ab3d0d429a78d68ecd84ecf565e44cee5dffb2440fe6695b034f3c");
  } else if (profile.find("-binary128-") != std::string_view::npos) {
    EXPECT_EQ(
      id->hex(),
      "9910f13d733f21d9c90d990db86b96107a85278dc76de86f3b2759250b36efde");
  } else if (profile.find("-binary64-") != std::string_view::npos) {
    EXPECT_EQ(
      id->hex(),
      "725580bb85042170433ca522717e14d7f4e81a65c61e5ea52e4dd29c70f02e31");
  } else {
    FAIL() << "unrecognized supported representation profile";
  }
}

TEST(CanonicalContentId, BaseBindsRawEvidenceAndCorridorOrder)
{
  const auto first = admit(valid_evidence());
  auto changed_evidence = valid_evidence();
  std::reverse(
    changed_evidence.free_space.corridors.front().begin(),
    changed_evidence.free_space.corridors.front().end());
  const auto changed = admit(changed_evidence);

  ASSERT_TRUE(first.admitted_base.has_value());
  ASSERT_TRUE(changed.admitted_base.has_value());
  const auto first_id =
    compute_base_evidence_snapshot_content_id(*first.admitted_base);
  const auto changed_id =
    compute_base_evidence_snapshot_content_id(*changed.admitted_base);

  ASSERT_TRUE(first_id.has_value());
  ASSERT_TRUE(changed_id.has_value());
  EXPECT_NE(*first_id, *changed_id);
}

TEST(CanonicalContentId, BaseBindsStampRevisionMotionBitsAndBrakingModel)
{
  const auto original = admit(valid_evidence());
  auto changed_stamp_evidence = valid_evidence();
  changed_stamp_evidence.motion_envelope.stamp.source.revision = 16U;
  auto changed_stamp_context = current_context();
  changed_stamp_context.current_motion_envelope.revision = 16U;
  const auto changed_stamp = TurnaroundEvidenceValidator{}.check(
    changed_stamp_evidence, changed_stamp_context);
  auto changed_envelope_evidence = valid_evidence();
  changed_envelope_evidence.motion_envelope.maximum_certified_speed_m_s =
    std::nextafter(8.0, std::numeric_limits<double>::infinity());
  const auto changed_envelope = admit(changed_envelope_evidence);
  ASSERT_TRUE(original.admitted_base.has_value());
  auto changed_braking_model = *original.admitted_base;
  auto & mutable_changed_braking_model =
    const_cast<BaseTurnaroundPlanningEvidence &>(
    changed_braking_model.evidence());
  mutable_changed_braking_model.motion_envelope.guaranteed_braking_model =
    GuaranteedBrakingModel::Invalid;

  ASSERT_TRUE(changed_stamp.admitted_base.has_value());
  ASSERT_TRUE(changed_envelope.admitted_base.has_value());
  const auto original_id =
    compute_base_evidence_snapshot_content_id(*original.admitted_base);
  const auto changed_stamp_id =
    compute_base_evidence_snapshot_content_id(*changed_stamp.admitted_base);
  const auto changed_envelope_id =
    compute_base_evidence_snapshot_content_id(*changed_envelope.admitted_base);
  const auto changed_braking_model_id =
    compute_base_evidence_snapshot_content_id(changed_braking_model);

  ASSERT_TRUE(original_id.has_value());
  ASSERT_TRUE(changed_stamp_id.has_value());
  ASSERT_TRUE(changed_envelope_id.has_value());
  ASSERT_TRUE(changed_braking_model_id.has_value());
  EXPECT_NE(*original_id, *changed_stamp_id);
  EXPECT_NE(*original_id, *changed_envelope_id);
  EXPECT_NE(*original_id, *changed_braking_model_id);
}

TEST(CanonicalContentId, NonFiniteOwnedSnapshotFailsClosed)
{
  const auto checked = admit(valid_evidence());
  ASSERT_TRUE(checked.admitted_base.has_value());
  auto corrupted = *checked.admitted_base;
  auto & mutable_evidence = const_cast<BaseTurnaroundPlanningEvidence &>(
    corrupted.evidence());
  mutable_evidence.motion_envelope.maximum_certified_speed_m_s =
    std::numeric_limits<double>::infinity();

  EXPECT_FALSE(
    compute_base_evidence_snapshot_content_id(corrupted).has_value());
}

TEST(CanonicalContentId, PreviewOnlyAffectsDirectionalSnapshot)
{
  const auto first = admit(valid_evidence());
  auto changed_evidence = valid_evidence();
  changed_evidence.next_leg->passage_center_m[1] = std::nextafter(
    changed_evidence.next_leg->passage_center_m[1],
    std::numeric_limits<double>::infinity());
  const auto changed = admit(changed_evidence);

  ASSERT_TRUE(first.admitted_base.has_value());
  ASSERT_TRUE(first.admitted_directional.has_value());
  ASSERT_TRUE(changed.admitted_base.has_value());
  ASSERT_TRUE(changed.admitted_directional.has_value());
  const auto first_base =
    compute_base_evidence_snapshot_content_id(*first.admitted_base);
  const auto changed_base =
    compute_base_evidence_snapshot_content_id(*changed.admitted_base);
  const auto first_directional =
    compute_directional_evidence_snapshot_content_id(
    *first.admitted_directional);
  const auto changed_directional =
    compute_directional_evidence_snapshot_content_id(
    *changed.admitted_directional);

  ASSERT_TRUE(first_base.has_value());
  ASSERT_TRUE(changed_base.has_value());
  ASSERT_TRUE(first_directional.has_value());
  ASSERT_TRUE(changed_directional.has_value());
  EXPECT_EQ(*first_base, *changed_base);
  EXPECT_NE(*first_directional, *changed_directional);
}

TEST(CanonicalContentId, EvidenceGoldensBindBothSnapshotSchemas)
{
  // Independently reproduced with a Python big-endian encoder that first
  // reproduced the two prior evidence-v1 goldens byte-for-byte.
  const auto checked = admit(valid_evidence());
  ASSERT_TRUE(checked.admitted_base.has_value());
  ASSERT_TRUE(checked.admitted_directional.has_value());

  const auto base =
    compute_base_evidence_snapshot_content_id(*checked.admitted_base);
  const auto directional = compute_directional_evidence_snapshot_content_id(
    *checked.admitted_directional);

  ASSERT_TRUE(base.has_value());
  ASSERT_TRUE(directional.has_value());
  EXPECT_EQ(
    base->hex(),
    "6332305a1f90e2287960ba18ea05c1f82c55b41d8e773b22ad92b18e1b754f77");
  EXPECT_EQ(
    directional->hex(),
    "f1ac65423f8910f8d98ee362e276b081136ccb1a2b56334733900c1afc290821");
}

}  // namespace
}  // namespace racing_planning
