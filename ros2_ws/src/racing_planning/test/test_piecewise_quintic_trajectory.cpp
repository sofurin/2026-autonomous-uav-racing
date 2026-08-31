#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "racing_planning/piecewise_quintic_trajectory.hpp"

namespace racing_planning
{
namespace
{

TEST(CanonicalPiecewiseTrajectory, ChecksResourceLimitsBeforeCopyingKnots)
{
  using BoundedCreateSignature = CanonicalTrajectoryBuildResult (*)(
    const std::vector<QuinticKnot> &,
    const std::vector<double> &,
    CanonicalTrajectoryBuildLimits);
  const auto bounded_create = static_cast<BoundedCreateSignature>(
    &CanonicalPiecewiseTrajectory::create);

  EXPECT_NE(bounded_create, nullptr);
}

QuinticKnot make_knot(
  const double x, const double velocity_x, const double acceleration_x,
  const double unwrapped_yaw_rad, const double yaw_rate_rad_s,
  const double yaw_acceleration_rad_s2)
{
  return {
    {{x, 0.0, -1.0}, {velocity_x, 0.0, 0.0},
      {acceleration_x, 0.0, 0.0}},
    {unwrapped_yaw_rad, yaw_rate_rad_s, yaw_acceleration_rad_s2}};
}

double evaluate_bernstein(
  std::array<double, 6> controls, const std::size_t count,
  const double normalized_time)
{
  for (std::size_t remaining = count; remaining > 1U; --remaining) {
    for (std::size_t index = 0U; index + 1U < remaining; ++index) {
      controls[index] =
        (1.0 - normalized_time) * controls[index] +
        normalized_time * controls[index + 1U];
    }
  }
  return controls[0];
}

std::array<double, 6> derivative_controls(
  std::array<double, 6> controls, const std::size_t derivative_order,
  const double duration_s)
{
  std::size_t count = controls.size();
  double scale = 1.0;
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    for (std::size_t index = 0U; index + 1U < count; ++index) {
      controls[index] = controls[index + 1U] - controls[index];
    }
    --count;
    scale *= static_cast<double>(5U - order) / duration_s;
  }
  for (std::size_t index = 0U; index < count; ++index) {
    controls[index] *= scale;
  }
  return controls;
}

TEST(CanonicalPiecewiseTrajectory, UsesSharedPvaAndYawKnotsAcrossPieces)
{
  const std::vector<QuinticKnot> knots{
    make_knot(0.0, 0.2, 0.1, 3.0, 0.3, 0.1),
    make_knot(1.0, 0.6, -0.2, 3.4, 0.2, -0.1),
    make_knot(2.5, 0.3, 0.0, 3.8, 0.0, 0.0)};
  auto result = CanonicalPiecewiseTrajectory::create(knots, {1.0, 1.5});

  ASSERT_EQ(result.status, CanonicalTrajectoryBuildStatus::Ready);
  ASSERT_TRUE(result.trajectory.has_value());
  const auto & trajectory = *result.trajectory;
  ASSERT_EQ(trajectory.piece_count(), 2U);
  EXPECT_DOUBLE_EQ(trajectory.duration_s(), 2.5);
  EXPECT_EQ(trajectory.start_knot().translation.position, knots.front().translation.position);
  EXPECT_EQ(
    trajectory.terminal_knot().translation.position,
    knots.back().translation.position);

  const auto & left = trajectory.piece(0U);
  const auto & right = trajectory.piece(1U);
  EXPECT_DOUBLE_EQ(left.start_time_s, 0.0);
  EXPECT_DOUBLE_EQ(right.start_time_s, 1.0);
  EXPECT_DOUBLE_EQ(left.position_bernstein_m[0][5], right.position_bernstein_m[0][0]);
  EXPECT_DOUBLE_EQ(left.yaw_bernstein_rad[5], right.yaw_bernstein_rad[0]);

  const auto left_velocity = derivative_controls(
    left.position_bernstein_m[0], 1U, left.duration_s);
  const auto right_velocity = derivative_controls(
    right.position_bernstein_m[0], 1U, right.duration_s);
  const auto left_acceleration = derivative_controls(
    left.position_bernstein_m[0], 2U, left.duration_s);
  const auto right_acceleration = derivative_controls(
    right.position_bernstein_m[0], 2U, right.duration_s);
  const auto left_yaw_rate = derivative_controls(
    left.yaw_bernstein_rad, 1U, left.duration_s);
  const auto right_yaw_rate = derivative_controls(
    right.yaw_bernstein_rad, 1U, right.duration_s);
  const auto left_yaw_acceleration = derivative_controls(
    left.yaw_bernstein_rad, 2U, left.duration_s);
  const auto right_yaw_acceleration = derivative_controls(
    right.yaw_bernstein_rad, 2U, right.duration_s);

  EXPECT_NEAR(left_velocity[4], knots[1].translation.velocity[0], 1e-12);
  EXPECT_NEAR(right_velocity[0], knots[1].translation.velocity[0], 1e-12);
  EXPECT_NEAR(left_velocity[4], right_velocity[0], 1e-12);
  EXPECT_NEAR(left_acceleration[3], knots[1].translation.acceleration[0], 1e-12);
  EXPECT_NEAR(right_acceleration[0], knots[1].translation.acceleration[0], 1e-12);
  EXPECT_NEAR(left_acceleration[3], right_acceleration[0], 1e-12);
  EXPECT_NEAR(left_yaw_rate[4], right_yaw_rate[0], 1e-12);
  EXPECT_NEAR(left_yaw_acceleration[3], right_yaw_acceleration[0], 1e-12);

  const auto at_join = trajectory.sample_at(1.0);
  ASSERT_TRUE(at_join.has_value());
  EXPECT_NEAR(at_join->translation.position[0], knots[1].translation.position[0], 1e-12);
  EXPECT_NEAR(at_join->translation.velocity[0], knots[1].translation.velocity[0], 1e-12);
  EXPECT_NEAR(at_join->translation.acceleration[0], knots[1].translation.acceleration[0], 1e-12);
  EXPECT_NEAR(at_join->yaw.unwrapped_yaw_rad, knots[1].yaw.unwrapped_yaw_rad, 1e-12);
  EXPECT_GT(at_join->yaw.unwrapped_yaw_rad, std::acos(-1.0));
}

TEST(CanonicalPiecewiseTrajectory, SamplesTheExposedCanonicalCoefficients)
{
  const std::vector<QuinticKnot> knots{
    make_knot(-0.5, 0.4, 0.2, -3.0, -0.2, 0.1),
    make_knot(1.5, -0.1, -0.3, -3.5, -0.4, 0.0)};
  auto result = CanonicalPiecewiseTrajectory::create(knots, {1.7});
  ASSERT_EQ(result.status, CanonicalTrajectoryBuildStatus::Ready);
  ASSERT_TRUE(result.trajectory.has_value());
  const auto & trajectory = *result.trajectory;
  const auto & piece = trajectory.piece(0U);
  const auto velocity_controls = derivative_controls(
    piece.position_bernstein_m[0], 1U, piece.duration_s);
  const auto acceleration_controls = derivative_controls(
    piece.position_bernstein_m[0], 2U, piece.duration_s);
  const auto yaw_rate_controls = derivative_controls(
    piece.yaw_bernstein_rad, 1U, piece.duration_s);
  const auto yaw_acceleration_controls = derivative_controls(
    piece.yaw_bernstein_rad, 2U, piece.duration_s);

  for (std::size_t index = 0U; index <= 100U; ++index) {
    const double u = static_cast<double>(index) / 100.0;
    const auto sample = trajectory.sample_at(u * piece.duration_s);
    ASSERT_TRUE(sample.has_value());
    EXPECT_NEAR(
      sample->translation.position[0],
      evaluate_bernstein(piece.position_bernstein_m[0], 6U, u), 1e-12);
    EXPECT_NEAR(
      sample->translation.velocity[0],
      evaluate_bernstein(velocity_controls, 5U, u), 1e-12);
    EXPECT_NEAR(
      sample->translation.acceleration[0],
      evaluate_bernstein(acceleration_controls, 4U, u), 1e-12);
    EXPECT_NEAR(
      sample->yaw.unwrapped_yaw_rad,
      evaluate_bernstein(piece.yaw_bernstein_rad, 6U, u), 1e-12);
    EXPECT_NEAR(
      sample->yaw.yaw_rate_rad_s,
      evaluate_bernstein(yaw_rate_controls, 5U, u), 1e-12);
    EXPECT_NEAR(
      sample->yaw.yaw_acceleration_rad_s2,
      evaluate_bernstein(yaw_acceleration_controls, 4U, u), 1e-12);
  }
}

TEST(CanonicalPiecewiseTrajectory, ExposesRealizedBoundariesSeparatelyFromRequests)
{
  const std::vector<QuinticKnot> knots{
    make_knot(-0.8, 0.4, 0.1, 0.25, 0.02, 0.0),
    make_knot(0.6, 0.0, 0.0, 0.25, 0.0, 0.0)};
  auto result = CanonicalPiecewiseTrajectory::create(knots, {3.0});
  ASSERT_EQ(result.status, CanonicalTrajectoryBuildStatus::Ready);
  ASSERT_TRUE(result.trajectory.has_value());
  const auto & trajectory = *result.trajectory;
  const auto start_sample = trajectory.sample_at(0.0);
  const auto terminal_sample = trajectory.sample_at(trajectory.duration_s());
  ASSERT_TRUE(start_sample.has_value());
  ASSERT_TRUE(terminal_sample.has_value());

  EXPECT_DOUBLE_EQ(
    trajectory.start_knot().translation.velocity[0], 0.4);
  EXPECT_NE(
    start_sample->translation.velocity[0],
    trajectory.start_knot().translation.velocity[0]);
  const auto realized_start = trajectory.realized_start_knot();
  const auto realized_terminal = trajectory.realized_terminal_knot();
  EXPECT_EQ(
    realized_start.translation.position,
    start_sample->translation.position);
  EXPECT_EQ(
    realized_start.translation.velocity,
    start_sample->translation.velocity);
  EXPECT_EQ(
    realized_start.translation.acceleration,
    start_sample->translation.acceleration);
  EXPECT_EQ(realized_start.yaw.unwrapped_yaw_rad,
    start_sample->yaw.unwrapped_yaw_rad);
  EXPECT_EQ(
    realized_terminal.translation.position,
    terminal_sample->translation.position);
  EXPECT_EQ(
    realized_terminal.translation.velocity,
    terminal_sample->translation.velocity);
  EXPECT_EQ(
    realized_terminal.translation.acceleration,
    terminal_sample->translation.acceleration);
  EXPECT_EQ(realized_terminal.yaw.yaw_rate_rad_s,
    terminal_sample->yaw.yaw_rate_rad_s);
}

TEST(CanonicalPiecewiseTrajectory, RejectsOutOfRangeTimesInsteadOfClamping)
{
  auto result = CanonicalPiecewiseTrajectory::create(
    {make_knot(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
      make_knot(1.0, 0.0, 0.0, 0.0, 0.0, 0.0)},
    {1.0});
  ASSERT_EQ(result.status, CanonicalTrajectoryBuildStatus::Ready);
  ASSERT_TRUE(result.trajectory.has_value());

  EXPECT_FALSE(result.trajectory->sample_at(-1.0e-9).has_value());
  EXPECT_FALSE(result.trajectory->sample_at(1.0 + 1.0e-9).has_value());
  EXPECT_FALSE(
    result.trajectory->sample_at(
      std::numeric_limits<double>::quiet_NaN()).has_value());
  EXPECT_TRUE(result.trajectory->sample_at(0.0).has_value());
  EXPECT_TRUE(result.trajectory->sample_at(1.0).has_value());
}

TEST(CanonicalPiecewiseTrajectory, PublishesGapFreeBinaryClockIntervals)
{
  auto result = CanonicalPiecewiseTrajectory::create(
    {make_knot(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
      make_knot(1.0, 0.0, 0.0, 0.1, 0.0, 0.0),
      make_knot(2.0, 0.0, 0.0, 0.2, 0.0, 0.0),
      make_knot(3.0, 0.0, 0.0, 0.3, 0.0, 0.0)},
    {0.1, 0.2, 0.3});
  ASSERT_EQ(result.status, CanonicalTrajectoryBuildStatus::Ready);
  ASSERT_TRUE(result.trajectory.has_value());
  const auto & trajectory = *result.trajectory;

  for (std::size_t index = 0U; index < trajectory.piece_count(); ++index) {
    const auto & piece = trajectory.piece(index);
    EXPECT_DOUBLE_EQ(
      piece.duration_s, piece.end_time_s - piece.start_time_s);
    if (index + 1U < trajectory.piece_count()) {
      EXPECT_DOUBLE_EQ(
        piece.end_time_s, trajectory.piece(index + 1U).start_time_s);
      EXPECT_TRUE(trajectory.sample_at(piece.end_time_s).has_value());
    }
  }
  EXPECT_DOUBLE_EQ(
    trajectory.piece(trajectory.piece_count() - 1U).end_time_s,
    trajectory.duration_s());
}

TEST(CanonicalPiecewiseTrajectory, FailsClosedOnInvalidInputsAndWorkLimits)
{
  const auto first = make_knot(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  const auto second = make_knot(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  const auto third = make_knot(2.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  EXPECT_EQ(
    CanonicalPiecewiseTrajectory::create({}, {}).status,
    CanonicalTrajectoryBuildStatus::InvalidInput);
  EXPECT_EQ(
    CanonicalPiecewiseTrajectory::create({first, second}, {}).status,
    CanonicalTrajectoryBuildStatus::InvalidInput);
  EXPECT_EQ(
    CanonicalPiecewiseTrajectory::create(
      {first, second}, {std::nextafter(kMinimumQuinticDurationS, 0.0)}).status,
    CanonicalTrajectoryBuildStatus::InvalidInput);

  auto nonfinite = second;
  nonfinite.yaw.unwrapped_yaw_rad =
    std::numeric_limits<double>::infinity();
  EXPECT_EQ(
    CanonicalPiecewiseTrajectory::create({first, nonfinite}, {1.0}).status,
    CanonicalTrajectoryBuildStatus::InvalidInput);

  CanonicalTrajectoryBuildLimits one_piece_only{};
  one_piece_only.maximum_piece_count = 1U;
  EXPECT_EQ(
    CanonicalPiecewiseTrajectory::create(
      {first, second, third}, {1.0, 1.0}, one_piece_only).status,
    CanonicalTrajectoryBuildStatus::ResourceLimit);

  CanonicalTrajectoryBuildLimits short_total{};
  short_total.maximum_total_duration_s = 1.5;
  EXPECT_EQ(
    CanonicalPiecewiseTrajectory::create(
      {first, second, third}, {1.0, 1.0}, short_total).status,
    CanonicalTrajectoryBuildStatus::ResourceLimit);
}

TEST(CanonicalPiecewiseTrajectory, CanRepresentPreviewIndependentZeroTerminalState)
{
  const auto terminal = make_knot(2.0, 0.0, 0.0, 1.0, 0.0, 0.0);
  auto result = CanonicalPiecewiseTrajectory::create(
    {make_knot(0.0, 0.5, 0.0, 0.5, 0.2, 0.0), terminal}, {2.0});

  ASSERT_EQ(result.status, CanonicalTrajectoryBuildStatus::Ready);
  ASSERT_TRUE(result.trajectory.has_value());
  const auto & final_knot = result.trajectory->terminal_knot();
  const std::array<double, 3> zero_vector{};
  EXPECT_EQ(final_knot.translation.velocity, zero_vector);
  EXPECT_EQ(final_knot.translation.acceleration, zero_vector);
  EXPECT_DOUBLE_EQ(final_knot.yaw.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(final_knot.yaw.yaw_acceleration_rad_s2, 0.0);
}

}  // namespace
}  // namespace racing_planning
