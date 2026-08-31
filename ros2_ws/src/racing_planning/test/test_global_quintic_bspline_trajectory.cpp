#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <iterator>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "racing_planning/global_quintic_bspline_trajectory.hpp"

namespace racing_planning
{
namespace
{

std::vector<double> ReferenceKnots(
  const std::vector<double> & breaks, std::size_t internal_multiplicity)
{
  std::vector<double> knots(6U, breaks.front());
  for (std::size_t index = 1U; index + 1U < breaks.size(); ++index) {
    knots.insert(knots.end(), internal_multiplicity, breaks[index]);
  }
  knots.insert(knots.end(), 6U, breaks.back());
  return knots;
}

std::optional<long double> ReferenceScalar(
  const std::vector<double> & source_control_points,
  const std::vector<double> & source_knots,
  double time_s, std::size_t derivative_order)
{
  std::vector<long double> control_points(
    source_control_points.begin(), source_control_points.end());
  std::vector<long double> knots(source_knots.begin(), source_knots.end());
  std::size_t degree = 5U;
  for (std::size_t order = 0U; order < derivative_order; ++order) {
    std::vector<long double> derivative(control_points.size() - 1U);
    for (std::size_t index = 0U; index < derivative.size(); ++index) {
      const long double denominator =
        knots[index + degree + 1U] - knots[index + 1U];
      if (!(denominator > 0.0L)) {
        return std::nullopt;
      }
      derivative[index] = static_cast<long double>(degree) *
        (control_points[index + 1U] - control_points[index]) / denominator;
    }
    control_points = std::move(derivative);
    knots.erase(knots.begin());
    knots.pop_back();
    --degree;
  }

  std::size_t span = control_points.size() - 1U;
  if (time_s < static_cast<double>(knots[control_points.size()])) {
    span = static_cast<std::size_t>(
      std::distance(
        knots.begin(),
        std::upper_bound(knots.begin(), knots.end(), time_s)) - 1);
  }

  // Basis-functions evaluation (Piegl-Tiller A2.2), independent of De Boor's
  // control-point interpolation used by the production sampler.
  std::vector<long double> basis(degree + 1U, 0.0L);
  std::vector<long double> left(degree + 1U, 0.0L);
  std::vector<long double> right(degree + 1U, 0.0L);
  basis[0U] = 1.0L;
  for (std::size_t column = 1U; column <= degree; ++column) {
    left[column] = time_s - knots[span + 1U - column];
    right[column] = knots[span + column] - time_s;
    long double saved = 0.0L;
    for (std::size_t row = 0U; row < column; ++row) {
      const long double denominator = right[row + 1U] + left[column - row];
      if (!(denominator > 0.0L)) {
        return std::nullopt;
      }
      const long double temporary = basis[row] / denominator;
      basis[row] = saved + right[row + 1U] * temporary;
      saved = left[column - row] * temporary;
    }
    basis[column] = saved;
  }

  long double value = 0.0L;
  for (std::size_t index = 0U; index <= degree; ++index) {
    value += basis[index] * control_points[span - degree + index];
  }
  return value;
}

std::vector<double> AxisControls(
  const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
  control_points, std::size_t axis)
{
  std::vector<double> result{};
  result.reserve(control_points.size());
  for (const auto & point : control_points) {
    result.push_back(point[axis]);
  }
  return result;
}

TEST(GlobalQuinticBsplineTrajectory, SamplesOneSpanLinearMotionAndYaw)
{
  using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;
  const std::vector<double> breaks{0.0, 2.0};
  std::vector<Point> translation{};
  std::vector<double> yaw{};
  for (std::size_t index = 0U; index < 6U; ++index) {
    const double fraction = static_cast<double>(index) / 5.0;
    translation.push_back({2.0 * fraction, 4.0 * fraction, 1.0});
    yaw.push_back(3.0 + 0.4 * fraction);
  }

  const auto built = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);

  ASSERT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  ASSERT_TRUE(built.trajectory.has_value());
  const auto & trajectory = *built.trajectory;
  EXPECT_EQ(trajectory.piece_count(), 1U);
  EXPECT_DOUBLE_EQ(trajectory.duration_s(), 2.0);
  EXPECT_DOUBLE_EQ(trajectory.break_time_s(0U), 0.0);
  EXPECT_DOUBLE_EQ(trajectory.break_time_s(1U), 2.0);
  EXPECT_EQ(trajectory.translation_control_points_m(), translation);
  EXPECT_EQ(trajectory.yaw_control_points_rad(), yaw);
  ASSERT_EQ(trajectory.translation_velocity_control_points_m_s().size(), 5U);
  ASSERT_EQ(
    trajectory.translation_acceleration_control_points_m_s2().size(), 4U);
  ASSERT_EQ(trajectory.yaw_rate_control_points_rad_s().size(), 5U);
  ASSERT_EQ(trajectory.yaw_acceleration_control_points_rad_s2().size(), 4U);
  for (const auto & velocity :
    trajectory.translation_velocity_control_points_m_s())
  {
    EXPECT_NEAR(velocity[0U], 1.0, 2.0e-15);
    EXPECT_NEAR(velocity[1U], 2.0, 4.0e-15);
    EXPECT_DOUBLE_EQ(velocity[2U], 0.0);
  }
  for (const auto & acceleration :
    trajectory.translation_acceleration_control_points_m_s2())
  {
    EXPECT_NEAR(acceleration[0U], 0.0, 2.0e-15);
    EXPECT_NEAR(acceleration[1U], 0.0, 4.0e-15);
    EXPECT_DOUBLE_EQ(acceleration[2U], 0.0);
  }
  for (const double yaw_rate : trajectory.yaw_rate_control_points_rad_s()) {
    EXPECT_NEAR(yaw_rate, 0.2, 1.0e-15);
  }
  for (const double yaw_acceleration :
    trajectory.yaw_acceleration_control_points_rad_s2())
  {
    EXPECT_NEAR(yaw_acceleration, 0.0, 3.0e-15);
  }
  EXPECT_EQ(
    trajectory.representation_profile_id(),
    "racing-planning-global-quintic-bspline-f64-x87ext80-feval0-rne-gradual-"
    "nofastmath-cached-pva-deboor-v1");
  EXPECT_EQ(
    trajectory.representation_profile_id(),
    global_quintic_bspline_representation_profile_id());
  EXPECT_TRUE(global_quintic_bspline_numeric_environment_supported());

  const auto sample = trajectory.sample_at(0.75);
  ASSERT_TRUE(sample.has_value());
  EXPECT_NEAR(sample->translation.position[0], 0.75, 1.0e-13);
  EXPECT_NEAR(sample->translation.position[1], 1.5, 1.0e-13);
  EXPECT_NEAR(sample->translation.position[2], 1.0, 1.0e-13);
  EXPECT_NEAR(sample->translation.velocity[0], 1.0, 1.0e-13);
  EXPECT_NEAR(sample->translation.velocity[1], 2.0, 1.0e-13);
  EXPECT_NEAR(sample->translation.acceleration[0], 0.0, 1.0e-13);
  EXPECT_NEAR(sample->yaw.unwrapped_yaw_rad, 3.15, 1.0e-13);
  EXPECT_NEAR(sample->yaw.yaw_rate_rad_s, 0.2, 1.0e-13);
  EXPECT_NEAR(sample->yaw.yaw_acceleration_rad_s2, 0.0, 1.0e-13);

  const auto start = trajectory.realized_start_knot();
  const auto finish = trajectory.realized_terminal_knot();
  const auto sampled_start = trajectory.sample_at(0.0);
  const auto sampled_finish = trajectory.sample_at(trajectory.duration_s());
  ASSERT_TRUE(sampled_start.has_value());
  ASSERT_TRUE(sampled_finish.has_value());
  EXPECT_EQ(start.translation.position, sampled_start->translation.position);
  EXPECT_EQ(start.translation.velocity, sampled_start->translation.velocity);
  EXPECT_EQ(
    start.translation.acceleration,
    sampled_start->translation.acceleration);
  EXPECT_DOUBLE_EQ(
    start.yaw.unwrapped_yaw_rad,
    sampled_start->yaw.unwrapped_yaw_rad);
  EXPECT_DOUBLE_EQ(start.yaw.yaw_rate_rad_s, sampled_start->yaw.yaw_rate_rad_s);
  EXPECT_DOUBLE_EQ(
    start.yaw.yaw_acceleration_rad_s2,
    sampled_start->yaw.yaw_acceleration_rad_s2);
  EXPECT_EQ(finish.translation.position, sampled_finish->translation.position);
  EXPECT_EQ(finish.translation.velocity, sampled_finish->translation.velocity);
  EXPECT_EQ(
    finish.translation.acceleration,
    sampled_finish->translation.acceleration);
  EXPECT_DOUBLE_EQ(
    finish.yaw.unwrapped_yaw_rad,
    sampled_finish->yaw.unwrapped_yaw_rad);
  EXPECT_DOUBLE_EQ(
    finish.yaw.yaw_rate_rad_s,
    sampled_finish->yaw.yaw_rate_rad_s);
  EXPECT_DOUBLE_EQ(
    finish.yaw.yaw_acceleration_rad_s2,
    sampled_finish->yaw.yaw_acceleration_rad_s2);
  EXPECT_DOUBLE_EQ(start.translation.position[0], 0.0);
  EXPECT_DOUBLE_EQ(finish.translation.position[0], 2.0);
  EXPECT_DOUBLE_EQ(start.yaw.unwrapped_yaw_rad, 3.0);
  EXPECT_DOUBLE_EQ(finish.yaw.unwrapped_yaw_rad, 3.4);
}

TEST(GlobalQuinticBsplineTrajectory, MatchesIndependentReferenceAcrossThreeNonuniformSpans)
{
  using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;
  const std::vector<double> breaks{0.0, 0.4, 1.7, 3.2};
  const std::vector<Point> translation{
    Point{0.0, 1.0, -0.2}, Point{0.1, 1.4, 0.0},
    Point{0.6, 0.7, 0.4}, Point{1.2, -0.3, 0.8},
    Point{1.9, -0.8, 0.3}, Point{2.4, 0.2, -0.1},
    Point{2.8, 1.1, 0.5}, Point{3.5, 1.6, 0.9}};
  const std::vector<double> yaw{
    5.7, 5.9, 6.1, 6.35, 6.55, 6.8,
    7.05, 7.3, 7.55, 7.9, 8.15, 8.4};

  const auto built = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);
  ASSERT_EQ(built.status, GlobalQuinticBsplineBuildStatus::Ready);
  ASSERT_TRUE(built.trajectory.has_value());
  const auto & trajectory = *built.trajectory;
  const auto translation_knots = ReferenceKnots(breaks, 1U);
  const auto yaw_knots = ReferenceKnots(breaks, 3U);

  for (std::size_t tick = 0U; tick <= 640U; ++tick) {
    const double time_s = 3.2 * static_cast<double>(tick) / 640.0;
    const auto sample = trajectory.sample_at(time_s);
    ASSERT_TRUE(sample.has_value());
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      const auto controls = AxisControls(translation, axis);
      const auto position = ReferenceScalar(controls, translation_knots, time_s, 0U);
      const auto velocity = ReferenceScalar(controls, translation_knots, time_s, 1U);
      const auto acceleration = ReferenceScalar(controls, translation_knots, time_s, 2U);
      ASSERT_TRUE(position.has_value());
      ASSERT_TRUE(velocity.has_value());
      ASSERT_TRUE(acceleration.has_value());
      EXPECT_NEAR(sample->translation.position[axis], static_cast<double>(*position), 2.0e-12);
      EXPECT_NEAR(sample->translation.velocity[axis], static_cast<double>(*velocity), 2.0e-11);
      EXPECT_NEAR(
        sample->translation.acceleration[axis],
        static_cast<double>(*acceleration), 2.0e-10);
    }
    const auto reference_yaw = ReferenceScalar(yaw, yaw_knots, time_s, 0U);
    const auto reference_rate = ReferenceScalar(yaw, yaw_knots, time_s, 1U);
    const auto reference_acceleration = ReferenceScalar(yaw, yaw_knots, time_s, 2U);
    ASSERT_TRUE(reference_yaw.has_value());
    ASSERT_TRUE(reference_rate.has_value());
    ASSERT_TRUE(reference_acceleration.has_value());
    EXPECT_NEAR(sample->yaw.unwrapped_yaw_rad, static_cast<double>(*reference_yaw), 2.0e-12);
    EXPECT_NEAR(sample->yaw.yaw_rate_rad_s, static_cast<double>(*reference_rate), 2.0e-11);
    EXPECT_NEAR(
      sample->yaw.yaw_acceleration_rad_s2,
      static_cast<double>(*reference_acceleration), 2.0e-10);
  }

  for (std::size_t join_index = 1U; join_index + 1U < breaks.size(); ++join_index) {
    const double join = breaks[join_index];
    const auto exact = trajectory.sample_at(join);
    const auto left = trajectory.sample_at(std::nextafter(join, 0.0));
    const auto right = trajectory.sample_at(std::nextafter(join, trajectory.duration_s()));
    ASSERT_TRUE(exact.has_value());
    ASSERT_TRUE(left.has_value());
    ASSERT_TRUE(right.has_value());
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      EXPECT_NEAR(left->translation.position[axis], exact->translation.position[axis], 2.0e-13);
      EXPECT_NEAR(right->translation.position[axis], exact->translation.position[axis], 2.0e-13);
      EXPECT_NEAR(left->translation.velocity[axis], exact->translation.velocity[axis], 2.0e-12);
      EXPECT_NEAR(right->translation.velocity[axis], exact->translation.velocity[axis], 2.0e-12);
      EXPECT_NEAR(
        left->translation.acceleration[axis], exact->translation.acceleration[axis],
        2.0e-11);
      EXPECT_NEAR(
        right->translation.acceleration[axis], exact->translation.acceleration[axis],
        2.0e-11);
    }
    EXPECT_NEAR(left->yaw.unwrapped_yaw_rad, exact->yaw.unwrapped_yaw_rad, 2.0e-13);
    EXPECT_NEAR(right->yaw.unwrapped_yaw_rad, exact->yaw.unwrapped_yaw_rad, 2.0e-13);
    EXPECT_NEAR(left->yaw.yaw_rate_rad_s, exact->yaw.yaw_rate_rad_s, 2.0e-12);
    EXPECT_NEAR(right->yaw.yaw_rate_rad_s, exact->yaw.yaw_rate_rad_s, 2.0e-12);
    EXPECT_NEAR(
      left->yaw.yaw_acceleration_rad_s2,
      exact->yaw.yaw_acceleration_rad_s2, 2.0e-11);
    EXPECT_NEAR(
      right->yaw.yaw_acceleration_rad_s2,
      exact->yaw.yaw_acceleration_rad_s2, 2.0e-11);
  }

  const auto unwrapped = trajectory.sample_at(2.5);
  ASSERT_TRUE(unwrapped.has_value());
  EXPECT_GT(unwrapped->yaw.unwrapped_yaw_rad, 2.0 * 3.14159265358979323846);
}

TEST(GlobalQuinticBsplineTrajectory, RejectsMalformedOrNonfiniteInputs)
{
  using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;
  const std::vector<Point> translation(6U, Point{0.0, 0.0, 0.0});
  const std::vector<double> yaw(6U, 0.0);
  const auto expect_invalid = [&](const std::vector<double> & breaks,
      const std::vector<Point> & points, const std::vector<double> & yaw_points)
    {
      const auto built = GlobalQuinticBsplineTrajectory::create(
        breaks, points, yaw_points);
      EXPECT_EQ(built.status, GlobalQuinticBsplineBuildStatus::InvalidInput);
      EXPECT_FALSE(built.trajectory.has_value());
    };

  expect_invalid({}, {}, {});
  expect_invalid({0.0}, {}, {});
  expect_invalid({0.0, 1.0}, std::vector<Point>(5U), yaw);
  expect_invalid({0.0, 1.0}, translation, std::vector<double>(5U));
  expect_invalid({0.1, 1.0}, translation, yaw);
  expect_invalid({-0.0, 1.0}, translation, yaw);
  expect_invalid({0.0, 0.0}, translation, yaw);
  expect_invalid({0.0, -1.0}, translation, yaw);
  expect_invalid({0.0, 0.5 * kMinimumQuinticDurationS}, translation, yaw);
  expect_invalid({0.0, std::numeric_limits<double>::quiet_NaN()}, translation, yaw);

  auto invalid_translation = translation;
  invalid_translation[2U][1U] = std::numeric_limits<double>::infinity();
  expect_invalid({0.0, 1.0}, invalid_translation, yaw);
  auto invalid_yaw = yaw;
  invalid_yaw[3U] = std::numeric_limits<double>::quiet_NaN();
  expect_invalid({0.0, 1.0}, translation, invalid_yaw);
}

TEST(GlobalQuinticBsplineTrajectory, EnforcesHardCapBeforeCallerVectorScan)
{
  using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;
  std::vector<double> breaks(34U);
  for (std::size_t index = 0U; index < breaks.size(); ++index) {
    breaks[index] = static_cast<double>(index);
  }
  const auto over_cap = GlobalQuinticBsplineTrajectory::create(
    breaks,
    std::vector<Point>{Point{
        std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}},
    std::vector<double>{std::numeric_limits<double>::quiet_NaN()});
  EXPECT_EQ(over_cap.status, GlobalQuinticBsplineBuildStatus::ResourceLimit);
  EXPECT_FALSE(over_cap.trajectory.has_value());

  breaks.resize(33U);
  const std::vector<Point> translation(37U, Point{1.0, -2.0, 3.0});
  const std::vector<double> yaw(99U, 7.0);
  const auto at_cap = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);
  ASSERT_EQ(at_cap.status, GlobalQuinticBsplineBuildStatus::Ready);
  ASSERT_TRUE(at_cap.trajectory.has_value());
  EXPECT_EQ(at_cap.trajectory->piece_count(), 32U);
}

TEST(GlobalQuinticBsplineTrajectory, FailsClosedForNumericAndSamplingErrors)
{
  using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;
  std::vector<Point> translation(6U, Point{0.0, 0.0, 0.0});
  translation.back()[0U] = 1.0;
  const std::vector<double> yaw(6U, 0.0);
  const auto too_small = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0e-320}, translation, yaw);
  EXPECT_EQ(too_small.status, GlobalQuinticBsplineBuildStatus::InvalidInput);
  EXPECT_FALSE(too_small.trajectory.has_value());

  translation.front()[0U] = -std::numeric_limits<double>::max();
  translation.back()[0U] = std::numeric_limits<double>::max();
  const auto derivative_overflow = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, translation, yaw);
  EXPECT_EQ(
    derivative_overflow.status,
    GlobalQuinticBsplineBuildStatus::NumericallyUnrepresentable);
  EXPECT_FALSE(derivative_overflow.trajectory.has_value());

  const auto duration_overflow = GlobalQuinticBsplineTrajectory::create(
    {0.0, 60.0 + kMinimumQuinticDurationS},
    std::vector<Point>(6U, Point{0.0, 0.0, 0.0}), yaw);
  EXPECT_EQ(
    duration_overflow.status,
    GlobalQuinticBsplineBuildStatus::ResourceLimit);
  EXPECT_FALSE(duration_overflow.trajectory.has_value());

  const auto built = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, std::vector<Point>(6U, Point{0.0, 0.0, 0.0}), yaw);
  ASSERT_TRUE(built.trajectory.has_value());
  EXPECT_FALSE(built.trajectory->sample_at(-1.0e-9).has_value());
  EXPECT_FALSE(built.trajectory->sample_at(1.0 + 1.0e-9).has_value());
  EXPECT_FALSE(
    built.trajectory->sample_at(
      std::numeric_limits<double>::quiet_NaN()).has_value());
  EXPECT_FALSE(
    built.trajectory->sample_at(
      std::numeric_limits<double>::infinity()).has_value());

  const double maximum = std::numeric_limits<double>::max();
  std::vector<Point> near_limit_translation(6U);
  std::vector<double> near_limit_yaw(6U);
  for (std::size_t index = 0U; index < 6U; ++index) {
    const double value = maximum *
      (0.99 + 0.001 * static_cast<double>(index));
    near_limit_translation[index] = Point{value, value, value};
    near_limit_yaw[index] = value;
  }
  const auto near_limit = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, near_limit_translation, near_limit_yaw);
  ASSERT_EQ(near_limit.status, GlobalQuinticBsplineBuildStatus::Ready);
  ASSERT_TRUE(near_limit.trajectory.has_value());
  for (std::size_t tick = 0U; tick <= 100U; ++tick) {
    const auto sample = near_limit.trajectory->sample_at(
      static_cast<double>(tick) / 100.0);
    ASSERT_TRUE(sample.has_value());
    EXPECT_TRUE(std::isfinite(sample->translation.position[0U]));
    EXPECT_LE(sample->translation.position[0U], near_limit_translation.back()[0U]);
    EXPECT_GE(sample->translation.position[0U], near_limit_translation.front()[0U]);
    EXPECT_TRUE(std::isfinite(sample->yaw.unwrapped_yaw_rad));
  }
}

TEST(GlobalQuinticBsplineTrajectory, RepeatedConstructionAndSamplingAreDeterministic)
{
  using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;
  const std::vector<double> breaks{0.0, 0.25, 1.5, 2.0};
  const std::vector<Point> translation{
    Point{0.0, 0.0, 0.0}, Point{0.2, -0.1, 0.3},
    Point{0.8, 0.4, -0.2}, Point{1.0, 1.0, 0.5},
    Point{1.7, 0.2, 0.7}, Point{2.2, -0.5, 0.1},
    Point{2.8, 0.8, 0.9}, Point{3.0, 1.2, 1.0}};
  const std::vector<double> yaw{
    2.0, 2.2, 2.4, 2.8, 3.0, 3.3,
    3.7, 3.9, 4.2, 4.6, 4.9, 5.1};
  const auto first = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);
  const auto second = GlobalQuinticBsplineTrajectory::create(
    breaks, translation, yaw);
  ASSERT_TRUE(first.trajectory.has_value());
  ASSERT_TRUE(second.trajectory.has_value());

  for (std::size_t tick = 0U; tick <= 200U; ++tick) {
    const double time_s = 2.0 * static_cast<double>(tick) / 200.0;
    const auto a = first.trajectory->sample_at(time_s);
    const auto b = second.trajectory->sample_at(time_s);
    ASSERT_TRUE(a.has_value());
    ASSERT_TRUE(b.has_value());
    EXPECT_EQ(a->translation.position, b->translation.position);
    EXPECT_EQ(a->translation.velocity, b->translation.velocity);
    EXPECT_EQ(a->translation.acceleration, b->translation.acceleration);
    EXPECT_DOUBLE_EQ(a->yaw.unwrapped_yaw_rad, b->yaw.unwrapped_yaw_rad);
    EXPECT_DOUBLE_EQ(a->yaw.yaw_rate_rad_s, b->yaw.yaw_rate_rad_s);
    EXPECT_DOUBLE_EQ(
      a->yaw.yaw_acceleration_rad_s2,
      b->yaw.yaw_acceleration_rad_s2);
  }
}

TEST(GlobalQuinticBsplineTrajectory, FailsClosedOutsideNearestRoundingProfile)
{
  using Point = GlobalQuinticBsplineTrajectory::TranslationControlPoint;
  const auto built = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, std::vector<Point>(6U, Point{0.0, 0.0, 0.0}),
    std::vector<double>(6U, 0.0));
  ASSERT_TRUE(built.trajectory.has_value());

  const int original_rounding = std::fegetround();
  ASSERT_NE(original_rounding, -1);
  if (std::fesetround(FE_DOWNWARD) != 0) {
    GTEST_SKIP() << "The platform does not expose a changeable FP environment";
  }
  const bool environment_supported =
    global_quintic_bspline_numeric_environment_supported();
  const auto rejected = GlobalQuinticBsplineTrajectory::create(
    {0.0, 1.0}, std::vector<Point>(6U, Point{0.0, 0.0, 0.0}),
    std::vector<double>(6U, 0.0));
  const auto rejected_sample = built.trajectory->sample_at(0.5);
  const int restore_status = std::fesetround(original_rounding);

  ASSERT_EQ(restore_status, 0);
  EXPECT_FALSE(environment_supported);
  EXPECT_EQ(
    rejected.status,
    GlobalQuinticBsplineBuildStatus::NumericallyUnrepresentable);
  EXPECT_FALSE(rejected.trajectory.has_value());
  EXPECT_FALSE(rejected_sample.has_value());
  EXPECT_TRUE(global_quintic_bspline_numeric_environment_supported());
}

}  // namespace
}  // namespace racing_planning
