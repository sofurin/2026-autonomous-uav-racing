#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "racing_planning/global_spline_continuous_witness.hpp"

namespace racing_planning
{
namespace
{

using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;

GlobalQuinticBsplineTrajectory linear_trajectory(
  const std::array<double, 3> velocity = {1.0, 1.0, 1.0})
{
  std::vector<Point> translation{};
  std::vector<double> yaw{};
  for (std::size_t index = 0U; index < 6U; ++index) {
    const double fraction = static_cast<double>(index) / 5.0;
    translation.push_back(
        {
          velocity[0] * fraction,
          velocity[1] * fraction,
          velocity[2] * fraction});
    yaw.push_back(0.5 * fraction);
  }
  auto built = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, translation, yaw);
  EXPECT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  EXPECT_TRUE(built.trajectory.has_value());
  return std::move(*built.trajectory);
}

GlobalQuinticBsplineTrajectory curved_trajectory()
{
  const std::vector<double> breaks{0.0, 0.7, 1.8, 2.7};
  const std::vector<Point> translation{
    {0.1, -0.2, 0.3}, {0.4, 0.5, -0.1}, {0.8, -0.3, 0.4},
    {1.2, 0.7, 0.2}, {1.7, -0.6, 0.8}, {2.0, 0.1, 0.5},
    {2.4, 0.4, 0.9}, {2.8, -0.1, 1.0}};
  const std::vector<double> yaw{
    3.0, 3.1, 3.2, 3.25, 3.3, 3.4,
    3.5, 3.55, 3.6, 3.7, 3.8, 3.9};
  auto built = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);
  EXPECT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  EXPECT_TRUE(built.trajectory.has_value());
  return std::move(*built.trajectory);
}

GlobalSplineContinuousRequirements permissive_requirements()
{
  GlobalSplineContinuousRequirements limits{};
  limits.maximum_trajectory_duration_s = 60.0;
  limits.maximum_translational_speed_m_s = 100.0;
  limits.maximum_translational_acceleration_m_s2 = 100.0;
  limits.maximum_stored_acceleration_field_rate_m_s3 = 100.0;
  limits.maximum_ideal_position_jerk_m_s3 = 100.0;
  limits.maximum_yaw_rate_rad_s = 100.0;
  limits.maximum_yaw_acceleration_rad_s2 = 100.0;
  limits.maximum_velocity_consistency_error_m_s = 1.0;
  limits.maximum_acceleration_consistency_error_m_s2 = 1.0;
  limits.maximum_yaw_rate_consistency_error_rad_s = 1.0;
  limits.maximum_yaw_acceleration_consistency_error_rad_s2 = 1.0;
  limits.corridor_clearance_m = 0.0;
  return limits;
}

GlobalSplineContinuousWorkLimits permissive_work_limits()
{
  return {32U, 16U, 256U, 512U, 8192U};
}

std::vector<ConvexHalfSpace> box(
  const double lower, const double upper, const double scale = 1.0)
{
  return {
    {{scale, 0.0, 0.0}, scale * upper},
    {{-scale, 0.0, 0.0}, -scale * lower},
    {{0.0, scale, 0.0}, scale * upper},
    {{0.0, -scale, 0.0}, -scale * lower},
    {{0.0, 0.0, scale}, scale * upper},
    {{0.0, 0.0, -scale}, -scale * lower}};
}

TEST(GlobalSplineContinuousWitness, AcceptsAndDeepCopiesTheGlobalSpline)
{
  auto trajectory = linear_trajectory();
  auto corridor_union = std::vector<std::vector<ConvexHalfSpace>>{
    box(-1.0, 2.0)};
  auto requirements = permissive_requirements();
  auto work_limits = permissive_work_limits();
  const auto result = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), corridor_union, requirements,
    work_limits);

  ASSERT_EQ(
    result.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
  ASSERT_TRUE(result.witness.has_value());
  EXPECT_EQ(result.spans_checked, 1U);
  EXPECT_EQ(result.witness->corridor_union().size(), 1U);
  EXPECT_EQ(
    result.witness->assigned_corridor_indices(),
    std::vector<std::size_t>{0U});
  EXPECT_EQ(
    result.witness->certifier_profile_id(),
    "racing-planning-global-spline-returned-range-f64-feval0-rne-gradual-"
    "nofastmath-nofpcontract-sqrt-rn-nextup-axisbox-p3-y2-v1");
  EXPECT_EQ(
    result.witness->certifier_profile_id(),
    global_spline_continuous_certifier_profile_id());
  EXPECT_EQ(
    result.witness->required_start().translation.position,
    trajectory.realized_start_knot().translation.position);
  EXPECT_EQ(
    result.witness->required_terminal().translation.position,
    trajectory.realized_terminal_knot().translation.position);
  EXPECT_DOUBLE_EQ(
    result.witness->requirements().maximum_translational_speed_m_s, 100.0);
  EXPECT_EQ(result.witness->work_limits().maximum_span_count, 32U);
  EXPECT_GE(
    result.witness->bounds().maximum_returned_velocity_field_norm_m_s,
    std::sqrt(3.0));
  EXPECT_GE(
    result.witness->bounds().maximum_ideal_velocity_field_norm_m_s,
    std::sqrt(3.0));
  EXPECT_GE(
    result.witness->bounds().maximum_returned_yaw_rate_field_abs_rad_s,
    0.5);

  const auto saved_controls =
    result.witness->trajectory().translation_control_points_m();
  trajectory = linear_trajectory({0.0, 0.0, 0.0});
  EXPECT_EQ(
    result.witness->trajectory().translation_control_points_m(),
    saved_controls);

  corridor_union.front().front().maximum_projection_m = -100.0;
  requirements.maximum_translational_speed_m_s = 0.5;
  work_limits.maximum_span_count = 1U;
  EXPECT_DOUBLE_EQ(
    result.witness->corridor_union().front().front().maximum_projection_m,
    2.0);
  EXPECT_DOUBLE_EQ(
    result.witness->requirements().maximum_translational_speed_m_s, 100.0);
  EXPECT_EQ(result.witness->work_limits().maximum_span_count, 32U);
}

TEST(GlobalSplineContinuousWitness, BindsExactSamplerRealizedBoundaries)
{
  const auto trajectory = linear_trajectory();
  auto wrong_start = trajectory.realized_start_knot();
  wrong_start.translation.velocity[0] = std::nextafter(
    wrong_start.translation.velocity[0],
    std::numeric_limits<double>::infinity());

  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, wrong_start, trajectory.realized_terminal_knot(),
      {box(-1.0, 2.0)}, permissive_requirements(),
      permissive_work_limits()).status,
    GlobalSplineContinuousStatus::BoundaryMismatch);

  wrong_start = trajectory.realized_start_knot();
  wrong_start.translation.position[0] = -0.0;
  ASSERT_FALSE(
    std::signbit(
      trajectory.realized_start_knot().translation.position[0]));
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, wrong_start, trajectory.realized_terminal_knot(),
      {box(-1.0, 2.0)}, permissive_requirements(),
      permissive_work_limits()).status,
    GlobalSplineContinuousStatus::BoundaryMismatch);
}

TEST(GlobalSplineContinuousWitness, ChecksActualAndIdealDiagonalDynamics)
{
  const auto trajectory = linear_trajectory();
  const auto baseline = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {box(-1.0, 2.0)},
    permissive_requirements(), permissive_work_limits());
  ASSERT_EQ(
    baseline.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);

  auto exact = permissive_requirements();
  exact.maximum_translational_speed_m_s = std::max(
    baseline.witness->bounds().maximum_returned_velocity_field_norm_m_s,
    baseline.witness->bounds().maximum_ideal_velocity_field_norm_m_s);
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)}, exact,
      permissive_work_limits()).status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);

  exact.maximum_translational_speed_m_s = std::nextafter(
    exact.maximum_translational_speed_m_s, 0.0);
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)}, exact,
      permissive_work_limits()).status,
    GlobalSplineContinuousStatus::DynamicsLimitsNotProven);

  auto component_only = permissive_requirements();
  component_only.maximum_translational_speed_m_s = 1.7;
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)},
      component_only, permissive_work_limits()).status,
    GlobalSplineContinuousStatus::DynamicsLimitsNotProven);
}

TEST(GlobalSplineContinuousWitness, HonorsEveryDynamicsLimitAtPreviousDouble)
{
  const auto trajectory = curved_trajectory();
  auto wide = permissive_requirements();
  wide.maximum_translational_speed_m_s = 1.0e12;
  wide.maximum_translational_acceleration_m_s2 = 1.0e12;
  wide.maximum_stored_acceleration_field_rate_m_s3 = 1.0e12;
  wide.maximum_ideal_position_jerk_m_s3 = 1.0e12;
  wide.maximum_yaw_rate_rad_s = 1.0e12;
  wide.maximum_yaw_acceleration_rad_s2 = 1.0e12;
  const auto baseline = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {box(-10.0, 10.0)}, wide,
    permissive_work_limits());
  ASSERT_EQ(
    baseline.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
  ASSERT_TRUE(baseline.witness.has_value());
  const auto & bounds = baseline.witness->bounds();

  using LimitMember = double GlobalSplineContinuousRequirements::*;
  const std::array<std::pair<LimitMember, double>, 6> cases{{
    {
      &GlobalSplineContinuousRequirements::maximum_translational_speed_m_s,
      std::max(
        bounds.maximum_returned_velocity_field_norm_m_s,
        bounds.maximum_ideal_velocity_field_norm_m_s)},
    {
      &GlobalSplineContinuousRequirements::
      maximum_translational_acceleration_m_s2,
      std::max(
        bounds.maximum_returned_acceleration_field_norm_m_s2,
        bounds.maximum_ideal_acceleration_field_norm_m_s2)},
    {
      &GlobalSplineContinuousRequirements::
      maximum_stored_acceleration_field_rate_m_s3,
      bounds.maximum_stored_acceleration_field_rate_norm_m_s3},
    {
      &GlobalSplineContinuousRequirements::maximum_ideal_position_jerk_m_s3,
      bounds.maximum_ideal_position_jerk_norm_m_s3},
    {
      &GlobalSplineContinuousRequirements::maximum_yaw_rate_rad_s,
      std::max(
        bounds.maximum_returned_yaw_rate_field_abs_rad_s,
        bounds.maximum_ideal_yaw_rate_field_abs_rad_s)},
    {
      &GlobalSplineContinuousRequirements::maximum_yaw_acceleration_rad_s2,
      std::max(
        bounds.maximum_returned_yaw_acceleration_field_abs_rad_s2,
        bounds.maximum_ideal_yaw_acceleration_field_abs_rad_s2)}}};

  for (const auto & [member, bound] : cases) {
    ASSERT_GT(bound, 0.0);
    auto exact = wide;
    exact.*member = bound;
    EXPECT_EQ(
      check_global_spline_continuous_witness(
        trajectory, trajectory.realized_start_knot(),
        trajectory.realized_terminal_knot(), {box(-10.0, 10.0)}, exact,
        permissive_work_limits()).status,
      GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);

    exact.*member = std::nextafter(bound, 0.0);
    EXPECT_EQ(
      check_global_spline_continuous_witness(
        trajectory, trajectory.realized_start_knot(),
        trajectory.realized_terminal_knot(), {box(-10.0, 10.0)}, exact,
        permissive_work_limits()).status,
      GlobalSplineContinuousStatus::DynamicsLimitsNotProven);
  }
}

TEST(GlobalSplineContinuousWitness, HandlesClearanceAndNonUnitNormals)
{
  const auto trajectory = linear_trajectory({1.0, 0.0, 0.0});
  auto limits = permissive_requirements();
  limits.corridor_clearance_m = 0.1;

  for (const double scale : {0.125, 1.0, 1024.0}) {
    EXPECT_EQ(
      check_global_spline_continuous_witness(
        trajectory, trajectory.realized_start_knot(),
        trajectory.realized_terminal_knot(), {box(-0.2, 1.2, scale)},
        limits, permissive_work_limits()).status,
      GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
    EXPECT_EQ(
      check_global_spline_continuous_witness(
        trajectory, trajectory.realized_start_knot(),
        trajectory.realized_terminal_knot(), {box(-0.05, 1.05, scale)},
        limits, permissive_work_limits()).status,
      GlobalSplineContinuousStatus::CorridorContainmentNotProven);
  }
}

TEST(GlobalSplineContinuousWitness, HandlesScaledMixedSignNormals)
{
  const auto trajectory = linear_trajectory();
  auto requirements = permissive_requirements();
  requirements.corridor_clearance_m = 0.1;

  for (const double scale : {0.0009765625, 1.0, 1024.0}) {
    const std::array<double, 3> normal{
      2.0 * scale, -3.0 * scale, 4.0 * scale};
    const std::vector<ConvexHalfSpace> accepted{{normal, 7.0 * scale}};
    const std::vector<ConvexHalfSpace> rejected{{normal, 6.5 * scale}};

    EXPECT_EQ(
      check_global_spline_continuous_witness(
        trajectory, trajectory.realized_start_knot(),
        trajectory.realized_terminal_knot(), {accepted}, requirements,
        permissive_work_limits()).status,
      GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
    EXPECT_EQ(
      check_global_spline_continuous_witness(
        trajectory, trajectory.realized_start_knot(),
        trajectory.realized_terminal_knot(), {rejected}, requirements,
        permissive_work_limits()).status,
      GlobalSplineContinuousStatus::CorridorContainmentNotProven);
  }
}

TEST(GlobalSplineContinuousWitness, UsesOutwardCorridorBoundAtExactWall)
{
  const auto trajectory = linear_trajectory({1.0, 0.0, 0.0});
  std::vector<ConvexHalfSpace> corridor{{{1.0, 0.0, 0.0}, 1.0}};

  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {corridor},
      permissive_requirements(), permissive_work_limits()).status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);

  corridor.front().maximum_projection_m = std::nextafter(1.0, 0.0);
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {corridor},
      permissive_requirements(), permissive_work_limits()).status,
    GlobalSplineContinuousStatus::CorridorContainmentNotProven);
}

TEST(GlobalSplineContinuousWitness, UsesAxisBoxForSuccessfulSamplerCorridor)
{
  const std::vector<Point> translation{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
  const std::vector<double> yaw(6U, 0.0);
  const auto built = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, translation, yaw);
  ASSERT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  ASSERT_TRUE(built.trajectory.has_value());
  auto requirements = permissive_requirements();
  requirements.maximum_translational_speed_m_s = 1.0e6;
  requirements.maximum_translational_acceleration_m_s2 = 1.0e6;
  requirements.maximum_stored_acceleration_field_rate_m_s3 = 1.0e6;
  requirements.maximum_ideal_position_jerk_m_s3 = 1.0e6;
  const std::vector<ConvexHalfSpace> diagonal{{{1.0, 1.0, 0.0}, 1.0}};

  EXPECT_EQ(
    check_global_spline_continuous_witness(
      *built.trajectory, built.trajectory->realized_start_knot(),
      built.trajectory->realized_terminal_knot(), {diagonal}, requirements,
      permissive_work_limits()).status,
    GlobalSplineContinuousStatus::CorridorContainmentNotProven);
}

TEST(GlobalSplineContinuousWitness, RejectsUnsupportedRoundingMode)
{
  const auto trajectory = linear_trajectory();
  const int original_rounding = std::fegetround();
  ASSERT_NE(original_rounding, -1);
  ASSERT_EQ(std::fesetround(FE_DOWNWARD), 0);
  const auto result = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {box(-1.0, 2.0)},
    permissive_requirements(), permissive_work_limits());
  ASSERT_EQ(std::fesetround(original_rounding), 0);
  EXPECT_EQ(
    result.status,
    GlobalSplineContinuousStatus::UnsupportedNumericEnvironment);
}

TEST(GlobalSplineContinuousWitness, EnforcesWorkBudgetsAndMaximumSpanCount)
{
  std::vector<double> breaks(33U, 0.0);
  for (std::size_t index = 0U; index < breaks.size(); ++index) {
    breaks[index] = 0.1 * static_cast<double>(index);
  }
  const std::vector<Point> translation(37U, Point{});
  const std::vector<double> yaw(99U, 0.0);
  const auto built = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);
  ASSERT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  ASSERT_TRUE(built.trajectory.has_value());

  const auto accepted = check_global_spline_continuous_witness(
    *built.trajectory, built.trajectory->realized_start_knot(),
    built.trajectory->realized_terminal_knot(), {box(-1.0, 1.0)},
    permissive_requirements(), permissive_work_limits());
  EXPECT_EQ(
    accepted.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
  EXPECT_EQ(accepted.spans_checked, 32U);

  auto exhausted = permissive_work_limits();
  exhausted.maximum_span_corridor_checks = 31U;
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      *built.trajectory, built.trajectory->realized_start_knot(),
      built.trajectory->realized_terminal_knot(), {box(-1.0, 1.0)},
      permissive_requirements(), exhausted).status,
    GlobalSplineContinuousStatus::WorkBudgetExceeded);

  auto one_span_only = permissive_work_limits();
  one_span_only.maximum_span_count = 1U;
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      *built.trajectory, built.trajectory->realized_start_knot(),
      built.trajectory->realized_terminal_knot(), {box(-1.0, 1.0)},
      permissive_requirements(), one_span_only).status,
    GlobalSplineContinuousStatus::ResourceLimit);
}

TEST(GlobalSplineContinuousWitness, BoundsNonzeroMaximumSpanProfileAcrossJoins)
{
  std::vector<double> breaks{0.0};
  for (std::size_t span = 0U;
    span < kGlobalSplineContinuousHardMaximumSpanCount; ++span)
  {
    breaks.push_back(
      breaks.back() + ((span % 2U == 0U) ? 0.04 : 1.28));
  }

  std::vector<Point> translation{};
  translation.reserve(37U);
  for (std::size_t index = 0U; index < 37U; ++index) {
    const auto signed_index = static_cast<int>(index);
    translation.push_back(
        {
          0.05 * static_cast<double>(index),
          0.01 * static_cast<double>((signed_index % 5) - 2),
          0.005 * static_cast<double>((signed_index % 7) - 3)});
  }
  std::vector<double> yaw{};
  yaw.reserve(99U);
  for (std::size_t index = 0U; index < 99U; ++index) {
    const auto signed_index = static_cast<int>(index);
    yaw.push_back(
      0.002 * static_cast<double>(index) +
      0.0005 * static_cast<double>((signed_index % 4) - 1));
  }

  const auto built = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);
  ASSERT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  ASSERT_TRUE(built.trajectory.has_value());
  const auto & trajectory = *built.trajectory;
  auto requirements = permissive_requirements();
  requirements.maximum_translational_speed_m_s = 1.0e12;
  requirements.maximum_translational_acceleration_m_s2 = 1.0e12;
  requirements.maximum_stored_acceleration_field_rate_m_s3 = 1.0e12;
  requirements.maximum_ideal_position_jerk_m_s3 = 1.0e12;
  requirements.maximum_yaw_rate_rad_s = 1.0e12;
  requirements.maximum_yaw_acceleration_rad_s2 = 1.0e12;
  const auto result = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {box(-10.0, 10.0)}, requirements,
    permissive_work_limits());
  ASSERT_EQ(
    result.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
  ASSERT_TRUE(result.witness.has_value());
  EXPECT_EQ(
    result.spans_checked,
    kGlobalSplineContinuousHardMaximumSpanCount);

  const auto norm = [](const std::array<double, 3> & value) {
      return std::sqrt(
        value[0] * value[0] + value[1] * value[1] +
        value[2] * value[2]);
    };
  const auto & bounds = result.witness->bounds();
  for (std::size_t index = 0U; index <= trajectory.piece_count(); ++index) {
    const double join = trajectory.break_time_s(index);
    std::vector<double> sample_times{join};
    if (join > 0.0) {
      sample_times.push_back(std::nextafter(join, 0.0));
    }
    if (join < trajectory.duration_s()) {
      sample_times.push_back(
        std::nextafter(
          join, std::numeric_limits<double>::infinity()));
    }
    for (const double sample_time : sample_times) {
      const auto sample = trajectory.sample_at(sample_time);
      ASSERT_TRUE(sample.has_value());
      EXPECT_LE(
        norm(sample->translation.velocity),
        bounds.maximum_returned_velocity_field_norm_m_s);
      EXPECT_LE(
        norm(sample->translation.acceleration),
        bounds.maximum_returned_acceleration_field_norm_m_s2);
      EXPECT_LE(
        std::abs(sample->yaw.yaw_rate_rad_s),
        bounds.maximum_returned_yaw_rate_field_abs_rad_s);
      EXPECT_LE(
        std::abs(sample->yaw.yaw_acceleration_rad_s2),
        bounds.maximum_returned_yaw_acceleration_field_abs_rad_s2);
    }
  }

  const auto terminal = trajectory.sample_at(trajectory.duration_s());
  ASSERT_TRUE(terminal.has_value());
  EXPECT_GT(terminal->translation.position[0], 0.0);
  EXPECT_NE(terminal->yaw.unwrapped_yaw_rad, 0.0);
}

TEST(GlobalSplineContinuousWitness, SeparatesDurationFromDynamicsProofFailure)
{
  const auto trajectory = linear_trajectory({1.0, 0.0, 0.0});
  auto requirements = permissive_requirements();
  requirements.maximum_trajectory_duration_s = 1.0;

  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)}, requirements,
      permissive_work_limits()).status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);

  requirements.maximum_trajectory_duration_s = std::nextafter(1.0, 0.0);

  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)}, requirements,
      permissive_work_limits()).status,
    GlobalSplineContinuousStatus::DurationLimitNotProven);
}

TEST(GlobalSplineContinuousWitness, SeparatesInvalidAndNumericalFailures)
{
  const auto trajectory = linear_trajectory({1.0, 0.0, 0.0});
  auto invalid_limits = permissive_requirements();
  invalid_limits.maximum_stored_acceleration_field_rate_m_s3 = 0.0;
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)},
      invalid_limits, permissive_work_limits()).status,
    GlobalSplineContinuousStatus::InvalidInput);

  auto invalid_work_limits = permissive_work_limits();
  invalid_work_limits.maximum_span_count = 33U;
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)},
      permissive_requirements(), invalid_work_limits).status,
    GlobalSplineContinuousStatus::InvalidInput);

  const std::vector<ConvexHalfSpace> overflowing{{
    {std::numeric_limits<double>::max(), 0.0, 0.0},
    std::numeric_limits<double>::max()}};
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {overflowing},
      permissive_requirements(), permissive_work_limits()).status,
    GlobalSplineContinuousStatus::NumericalEnclosureFailure);
}

TEST(GlobalSplineContinuousWitness, RecordsStoredControlInclusionResiduals)
{
  const auto trajectory = curved_trajectory();

  auto requirements = permissive_requirements();
  requirements.maximum_translational_speed_m_s = 1.0e12;
  requirements.maximum_translational_acceleration_m_s2 = 1.0e12;
  requirements.maximum_stored_acceleration_field_rate_m_s3 = 1.0e12;
  requirements.maximum_ideal_position_jerk_m_s3 = 1.0e12;
  requirements.maximum_yaw_rate_rad_s = 1.0e12;
  requirements.maximum_yaw_acceleration_rad_s2 = 1.0e12;
  const auto result = check_global_spline_continuous_witness(
    trajectory, trajectory.realized_start_knot(),
    trajectory.realized_terminal_knot(), {box(-10.0, 10.0)},
    requirements, permissive_work_limits());
  ASSERT_EQ(
    result.status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);
  ASSERT_TRUE(result.witness.has_value());
  EXPECT_TRUE(
    std::isfinite(
      result.witness->bounds().maximum_velocity_consistency_error_m_s));
  EXPECT_TRUE(
    std::isfinite(
      result.witness->bounds().maximum_acceleration_consistency_error_m_s2));
  EXPECT_TRUE(
    std::isfinite(
      result.witness->bounds().maximum_yaw_rate_consistency_error_rad_s));
  EXPECT_TRUE(
    std::isfinite(
      result.witness->bounds().
      maximum_yaw_acceleration_consistency_error_rad_s2));
  EXPECT_TRUE(
    std::isfinite(
      result.witness->bounds().
      maximum_stored_acceleration_field_rate_norm_m_s3));

  requirements.maximum_velocity_consistency_error_m_s =
    result.witness->bounds().maximum_velocity_consistency_error_m_s;
  requirements.maximum_acceleration_consistency_error_m_s2 =
    result.witness->bounds().maximum_acceleration_consistency_error_m_s2;
  requirements.maximum_yaw_rate_consistency_error_rad_s =
    result.witness->bounds().maximum_yaw_rate_consistency_error_rad_s;
  requirements.maximum_yaw_acceleration_consistency_error_rad_s2 =
    result.witness->bounds().
    maximum_yaw_acceleration_consistency_error_rad_s2;
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-10.0, 10.0)},
      requirements, permissive_work_limits()).status,
    GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt);

  requirements.maximum_velocity_consistency_error_m_s = std::nextafter(
    requirements.maximum_velocity_consistency_error_m_s, 0.0);
  EXPECT_EQ(
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-10.0, 10.0)},
      requirements, permissive_work_limits()).status,
    GlobalSplineContinuousStatus::KinematicConsistencyNotProven);
}

TEST(GlobalSplineContinuousWitness, FailureStatusesNeverConstructAWitness)
{
  const auto trajectory = linear_trajectory({1.0, 0.0, 0.0});
  auto invalid = permissive_requirements();
  invalid.maximum_ideal_position_jerk_m_s3 = 0.0;
  auto wrong_start = trajectory.realized_start_knot();
  wrong_start.translation.position[0] = std::nextafter(
    wrong_start.translation.position[0],
    std::numeric_limits<double>::infinity());
  auto short_duration = permissive_requirements();
  short_duration.maximum_trajectory_duration_s = 0.5;
  auto slow = permissive_requirements();
  slow.maximum_translational_speed_m_s = 0.5;

  const std::array<GlobalSplineContinuousResult, 5> failures{{
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)}, invalid,
      permissive_work_limits()),
    check_global_spline_continuous_witness(
      trajectory, wrong_start, trajectory.realized_terminal_knot(),
      {box(-1.0, 2.0)}, permissive_requirements(),
      permissive_work_limits()),
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)},
      short_duration, permissive_work_limits()),
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(), {box(-1.0, 2.0)}, slow,
      permissive_work_limits()),
    check_global_spline_continuous_witness(
      trajectory, trajectory.realized_start_knot(),
      trajectory.realized_terminal_knot(),
      {{{{1.0, 0.0, 0.0}, 0.5}}}, permissive_requirements(),
      permissive_work_limits())}};
  const std::array<GlobalSplineContinuousStatus, 5> statuses{{
    GlobalSplineContinuousStatus::InvalidInput,
    GlobalSplineContinuousStatus::BoundaryMismatch,
    GlobalSplineContinuousStatus::DurationLimitNotProven,
    GlobalSplineContinuousStatus::DynamicsLimitsNotProven,
    GlobalSplineContinuousStatus::CorridorContainmentNotProven}};

  for (std::size_t index = 0U; index < failures.size(); ++index) {
    EXPECT_EQ(failures[index].status, statuses[index]);
    EXPECT_FALSE(failures[index].witness.has_value());
  }
}

}  // namespace
}  // namespace racing_planning
