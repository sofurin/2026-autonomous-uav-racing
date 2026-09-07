#include "racing_planning/global_spline_continuous_witness.hpp"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>
#include <vector>

namespace racing_planning
{
namespace
{

constexpr std::size_t kDegree = 5U;
constexpr std::size_t kEndpointMultiplicity = kDegree + 1U;
constexpr std::string_view kCertifierProfileId{
  "racing-planning-global-spline-returned-range-f64-feval0-rne-gradual-"
  "nofastmath-nofpcontract-sqrt-rn-nextup-axisbox-p3-y2-v1"};

#if defined(__FAST_MATH__)
constexpr bool kCertifierCompiledWithFastMath = true;
#else
constexpr bool kCertifierCompiledWithFastMath = false;
#endif

#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0
constexpr bool kCertifierCompiledWithFiniteMathOnly = true;
#else
constexpr bool kCertifierCompiledWithFiniteMathOnly = false;
#endif

#if defined(RACING_PLANNING_STRICT_FP_CERTIFIER) && \
  RACING_PLANNING_STRICT_FP_CERTIFIER == 1
constexpr bool kCertifierBuiltWithConfiguredStrictFpFlags = true;
#else
constexpr bool kCertifierBuiltWithConfiguredStrictFpFlags = false;
#endif

constexpr bool kSupportedCertifierCompileProfile =
  kCertifierBuiltWithConfiguredStrictFpFlags &&
  !kCertifierCompiledWithFastMath &&
  !kCertifierCompiledWithFiniteMathOnly &&
  std::numeric_limits<double>::is_iec559 && FLT_EVAL_METHOD == 0;

struct NumericalFailure final : std::runtime_error
{
  NumericalFailure()
  : std::runtime_error("global spline interval arithmetic failed") {}
};

struct Interval
{
  double lower{0.0};
  double upper{0.0};
};

using IntervalVector = std::array<Interval, 3>;
using IntervalVectorNet = std::vector<IntervalVector>;
using IntervalScalarNet = std::vector<Interval>;

double next_down(const double value)
{
  if (!std::isfinite(value)) {
    throw NumericalFailure{};
  }
  const double result = std::nextafter(
    value, -std::numeric_limits<double>::infinity());
  if (!std::isfinite(result)) {
    throw NumericalFailure{};
  }
  return result;
}

double next_up(const double value)
{
  if (!std::isfinite(value)) {
    throw NumericalFailure{};
  }
  const double result = std::nextafter(
    value, std::numeric_limits<double>::infinity());
  if (!std::isfinite(result)) {
    throw NumericalFailure{};
  }
  return result;
}

bool is_point(const Interval value, const double point)
{
  return value.lower == point && value.upper == point;
}

Interval point_interval(const double value)
{
  if (!std::isfinite(value)) {
    throw NumericalFailure{};
  }
  return {value, value};
}

Interval outward_add(const Interval left, const Interval right)
{
  if (is_point(left, 0.0)) {
    return right;
  }
  if (is_point(right, 0.0)) {
    return left;
  }
  return {
    next_down(left.lower + right.lower),
    next_up(left.upper + right.upper)};
}

Interval outward_subtract(const Interval left, const Interval right)
{
  if (is_point(right, 0.0)) {
    return left;
  }
  if (left.lower == left.upper && right.lower == right.upper &&
    left.lower == right.lower)
  {
    return {};
  }
  return {
    next_down(left.lower - right.upper),
    next_up(left.upper - right.lower)};
}

Interval outward_negate(const Interval value)
{
  return {-value.upper, -value.lower};
}

Interval outward_multiply(
  const Interval left, const Interval right)
{
  if (is_point(left, 0.0) || is_point(right, 0.0)) {
    return {};
  }
  if (is_point(left, 1.0)) {
    return right;
  }
  if (is_point(right, 1.0)) {
    return left;
  }
  if (is_point(left, -1.0)) {
    return outward_negate(right);
  }
  if (is_point(right, -1.0)) {
    return outward_negate(left);
  }
  const std::array<double, 4> products{{
    left.lower * right.lower,
    left.lower * right.upper,
    left.upper * right.lower,
    left.upper * right.upper}};
  if (!std::all_of(
      products.begin(), products.end(),
      [](const double value) {return std::isfinite(value);}))
  {
    throw NumericalFailure{};
  }
  const auto extrema = std::minmax_element(products.begin(), products.end());
  return {next_down(*extrema.first), next_up(*extrema.second)};
}

Interval outward_divide(
  const Interval numerator, const Interval positive_denominator)
{
  if (!(positive_denominator.lower > 0.0) ||
    !std::isfinite(positive_denominator.upper))
  {
    throw NumericalFailure{};
  }
  if (is_point(numerator, 0.0)) {
    return {};
  }
  const std::array<double, 4> quotients{{
    numerator.lower / positive_denominator.lower,
    numerator.lower / positive_denominator.upper,
    numerator.upper / positive_denominator.lower,
    numerator.upper / positive_denominator.upper}};
  if (!std::all_of(
      quotients.begin(), quotients.end(),
      [](const double value) {return std::isfinite(value);}))
  {
    throw NumericalFailure{};
  }
  const auto extrema = std::minmax_element(
    quotients.begin(), quotients.end());
  return {next_down(*extrema.first), next_up(*extrema.second)};
}

double maximum_absolute(const Interval value)
{
  if (!std::isfinite(value.lower) || !std::isfinite(value.upper) ||
    value.lower > value.upper)
  {
    throw NumericalFailure{};
  }
  return std::max(std::abs(value.lower), std::abs(value.upper));
}

double outward_vector_norm(const IntervalVector & vector)
{
  Interval squared_sum{};
  std::size_t nonzero_components = 0U;
  double sole_component = 0.0;
  for (const Interval component : vector) {
    const double magnitude = maximum_absolute(component);
    if (magnitude == 0.0) {
      continue;
    }
    ++nonzero_components;
    sole_component = magnitude;
    squared_sum = outward_add(
      squared_sum,
      outward_multiply(
        point_interval(magnitude), point_interval(magnitude)));
  }
  if (nonzero_components == 0U) {
    return 0.0;
  }
  if (nonzero_components == 1U) {
    return sole_component;
  }
  const double root = std::sqrt(std::max(0.0, squared_sum.upper));
  return next_up(root);
}

bool finite_vector(const std::array<double, 3> & vector)
{
  return std::all_of(
    vector.begin(), vector.end(),
    [](const double value) {return std::isfinite(value);});
}

bool finite_yaw(const YawState & yaw)
{
  return std::isfinite(yaw.unwrapped_yaw_rad) &&
         std::isfinite(yaw.yaw_rate_rad_s) &&
         std::isfinite(yaw.yaw_acceleration_rad_s2);
}

bool finite_knot(const QuinticKnot & knot)
{
  return finite_vector(knot.translation.position) &&
         finite_vector(knot.translation.velocity) &&
         finite_vector(knot.translation.acceleration) &&
         finite_yaw(knot.yaw);
}

bool same_binary64(const double left, const double right) noexcept
{
  static_assert(sizeof(double) == sizeof(std::uint64_t));
  std::uint64_t left_bits = 0U;
  std::uint64_t right_bits = 0U;
  std::memcpy(&left_bits, &left, sizeof(left_bits));
  std::memcpy(&right_bits, &right, sizeof(right_bits));
  return left_bits == right_bits;
}

bool same_vector_bits(
  const std::array<double, 3> & left,
  const std::array<double, 3> & right) noexcept
{
  return same_binary64(left[0], right[0]) &&
         same_binary64(left[1], right[1]) &&
         same_binary64(left[2], right[2]);
}

bool same_knot(const QuinticKnot & left, const QuinticKnot & right) noexcept
{
  return same_vector_bits(
    left.translation.position, right.translation.position) &&
         same_vector_bits(
    left.translation.velocity, right.translation.velocity) &&
         same_vector_bits(
    left.translation.acceleration, right.translation.acceleration) &&
         same_binary64(
    left.yaw.unwrapped_yaw_rad, right.yaw.unwrapped_yaw_rad) &&
         same_binary64(left.yaw.yaw_rate_rad_s, right.yaw.yaw_rate_rad_s) &&
         same_binary64(
    left.yaw.yaw_acceleration_rad_s2,
    right.yaw.yaw_acceleration_rad_s2);
}

bool valid_requirements(
  const GlobalSplineContinuousRequirements & limits)
{
  return std::isfinite(limits.maximum_trajectory_duration_s) &&
         limits.maximum_trajectory_duration_s > 0.0 &&
         std::isfinite(limits.maximum_translational_speed_m_s) &&
         limits.maximum_translational_speed_m_s > 0.0 &&
         std::isfinite(limits.maximum_translational_acceleration_m_s2) &&
         limits.maximum_translational_acceleration_m_s2 > 0.0 &&
         std::isfinite(
    limits.maximum_stored_acceleration_field_rate_m_s3) &&
         limits.maximum_stored_acceleration_field_rate_m_s3 > 0.0 &&
         std::isfinite(limits.maximum_ideal_position_jerk_m_s3) &&
         limits.maximum_ideal_position_jerk_m_s3 > 0.0 &&
         std::isfinite(limits.maximum_yaw_rate_rad_s) &&
         limits.maximum_yaw_rate_rad_s > 0.0 &&
         std::isfinite(limits.maximum_yaw_acceleration_rad_s2) &&
         limits.maximum_yaw_acceleration_rad_s2 > 0.0 &&
         std::isfinite(limits.maximum_velocity_consistency_error_m_s) &&
         limits.maximum_velocity_consistency_error_m_s >= 0.0 &&
         std::isfinite(limits.maximum_acceleration_consistency_error_m_s2) &&
         limits.maximum_acceleration_consistency_error_m_s2 >= 0.0 &&
         std::isfinite(limits.maximum_yaw_rate_consistency_error_rad_s) &&
         limits.maximum_yaw_rate_consistency_error_rad_s >= 0.0 &&
         std::isfinite(
    limits.maximum_yaw_acceleration_consistency_error_rad_s2) &&
         limits.maximum_yaw_acceleration_consistency_error_rad_s2 >= 0.0 &&
         std::isfinite(limits.corridor_clearance_m) &&
         limits.corridor_clearance_m >= 0.0;
}

bool valid_work_limits(const GlobalSplineContinuousWorkLimits & limits)
{
  return limits.maximum_span_count > 0U &&
         limits.maximum_span_count <=
         kGlobalSplineContinuousHardMaximumSpanCount &&
         limits.maximum_corridor_count > 0U &&
         limits.maximum_corridor_count <=
         kGlobalSplineContinuousHardMaximumCorridorCount &&
         limits.maximum_total_half_spaces > 0U &&
         limits.maximum_total_half_spaces <=
         kGlobalSplineContinuousHardMaximumTotalHalfSpaces &&
         limits.maximum_span_corridor_checks > 0U &&
         limits.maximum_span_corridor_checks <=
         kGlobalSplineContinuousHardMaximumSpanCorridorChecks &&
         limits.maximum_half_space_projections > 0U &&
         limits.maximum_half_space_projections <=
         kGlobalSplineContinuousHardMaximumHalfSpaceProjections;
}

bool valid_half_space(const ConvexHalfSpace & half_space)
{
  return finite_vector(half_space.normal) &&
         std::isfinite(half_space.maximum_projection_m) &&
         std::any_of(
    half_space.normal.begin(), half_space.normal.end(),
    [](const double component) {return component != 0.0;});
}

std::vector<double> make_knots(
  const GlobalQuinticBsplineTrajectory & trajectory,
  const std::size_t internal_multiplicity)
{
  std::vector<double> knots{};
  knots.reserve(
    2U * kEndpointMultiplicity +
    (trajectory.piece_count() - 1U) * internal_multiplicity);
  knots.insert(knots.end(), kEndpointMultiplicity, 0.0);
  for (std::size_t index = 1U; index < trajectory.piece_count(); ++index) {
    knots.insert(
      knots.end(), internal_multiplicity,
      trajectory.break_time_s(index));
  }
  knots.insert(
    knots.end(), kEndpointMultiplicity, trajectory.duration_s());
  return knots;
}

IntervalVectorNet point_vector_net(
  const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
  controls)
{
  IntervalVectorNet result(controls.size());
  for (std::size_t index = 0U; index < controls.size(); ++index) {
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      result[index][axis] = point_interval(controls[index][axis]);
    }
  }
  return result;
}

IntervalScalarNet point_scalar_net(const std::vector<double> & controls)
{
  IntervalScalarNet result{};
  result.reserve(controls.size());
  for (const double control : controls) {
    result.push_back(point_interval(control));
  }
  return result;
}

IntervalVectorNet differentiate_vector_net(
  const IntervalVectorNet & source,
  const std::vector<double> & knots,
  const std::size_t degree,
  const std::size_t knot_trim)
{
  if (degree == 0U || source.size() < 2U ||
    knots.size() < 2U * knot_trim ||
    knots.size() - 2U * knot_trim != source.size() + degree + 1U)
  {
    throw NumericalFailure{};
  }
  IntervalVectorNet derivative(source.size() - 1U);
  for (std::size_t index = 0U; index < derivative.size(); ++index) {
    const Interval denominator = outward_subtract(
      point_interval(knots[knot_trim + index + degree + 1U]),
      point_interval(knots[knot_trim + index + 1U]));
    if (!(denominator.lower > 0.0)) {
      throw NumericalFailure{};
    }
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      derivative[index][axis] = outward_divide(
        outward_multiply(
          outward_subtract(
            source[index + 1U][axis], source[index][axis]),
          point_interval(static_cast<double>(degree))),
        denominator);
    }
  }
  return derivative;
}

IntervalScalarNet differentiate_scalar_net(
  const IntervalScalarNet & source,
  const std::vector<double> & knots,
  const std::size_t degree,
  const std::size_t knot_trim)
{
  if (degree == 0U || source.size() < 2U ||
    knots.size() < 2U * knot_trim ||
    knots.size() - 2U * knot_trim != source.size() + degree + 1U)
  {
    throw NumericalFailure{};
  }
  IntervalScalarNet derivative(source.size() - 1U);
  for (std::size_t index = 0U; index < derivative.size(); ++index) {
    const Interval denominator = outward_subtract(
      point_interval(knots[knot_trim + index + degree + 1U]),
      point_interval(knots[knot_trim + index + 1U]));
    if (!(denominator.lower > 0.0)) {
      throw NumericalFailure{};
    }
    derivative[index] = outward_divide(
      outward_multiply(
        outward_subtract(source[index + 1U], source[index]),
        point_interval(static_cast<double>(degree))),
      denominator);
  }
  return derivative;
}

bool contains(const Interval interval, const double value)
{
  return std::isfinite(value) && value >= interval.lower &&
         value <= interval.upper;
}

bool stored_vector_net_is_enclosed(
  const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
  stored,
  const IntervalVectorNet & enclosure)
{
  if (stored.size() != enclosure.size()) {
    return false;
  }
  for (std::size_t index = 0U; index < stored.size(); ++index) {
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      if (!contains(enclosure[index][axis], stored[index][axis])) {
        return false;
      }
    }
  }
  return true;
}

bool stored_scalar_net_is_enclosed(
  const std::vector<double> & stored,
  const IntervalScalarNet & enclosure)
{
  if (stored.size() != enclosure.size()) {
    return false;
  }
  for (std::size_t index = 0U; index < stored.size(); ++index) {
    if (!contains(enclosure[index], stored[index])) {
      return false;
    }
  }
  return true;
}

IntervalVector active_axis_box(
  const IntervalVectorNet & controls,
  const std::size_t first,
  const std::size_t count)
{
  if (count == 0U || first > controls.size() ||
    count > controls.size() - first)
  {
    throw NumericalFailure{};
  }
  IntervalVector box = controls[first];
  for (std::size_t index = first + 1U; index < first + count; ++index) {
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      box[axis].lower = std::min(box[axis].lower, controls[index][axis].lower);
      box[axis].upper = std::max(box[axis].upper, controls[index][axis].upper);
    }
  }
  return box;
}

Interval active_scalar_box(
  const IntervalScalarNet & controls,
  const std::size_t first,
  const std::size_t count)
{
  if (count == 0U || first > controls.size() ||
    count > controls.size() - first)
  {
    throw NumericalFailure{};
  }
  Interval box = controls[first];
  for (std::size_t index = first + 1U; index < first + count; ++index) {
    box.lower = std::min(box.lower, controls[index].lower);
    box.upper = std::max(box.upper, controls[index].upper);
  }
  return box;
}

IntervalVectorNet vector_consistency_net(
  const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
  stored,
  const IntervalVectorNet & ideal)
{
  if (stored.size() != ideal.size()) {
    throw NumericalFailure{};
  }
  IntervalVectorNet result(stored.size());
  for (std::size_t index = 0U; index < stored.size(); ++index) {
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      result[index][axis] = outward_subtract(
        point_interval(stored[index][axis]), ideal[index][axis]);
    }
  }
  return result;
}

IntervalScalarNet scalar_consistency_net(
  const std::vector<double> & stored,
  const IntervalScalarNet & ideal)
{
  if (stored.size() != ideal.size()) {
    throw NumericalFailure{};
  }
  IntervalScalarNet result(stored.size());
  for (std::size_t index = 0U; index < stored.size(); ++index) {
    result[index] = outward_subtract(
      point_interval(stored[index]), ideal[index]);
  }
  return result;
}

Interval outward_projection(
  const IntervalVector & box,
  const std::array<double, 3> & direction)
{
  Interval result{};
  for (std::size_t axis = 0U; axis < 3U; ++axis) {
    result = outward_add(
      result,
      outward_multiply(box[axis], point_interval(direction[axis])));
  }
  return result;
}

double clearance_projection_upper(
  const double clearance_m,
  const std::array<double, 3> & normal)
{
  if (clearance_m == 0.0) {
    return 0.0;
  }
  IntervalVector normal_box{};
  for (std::size_t axis = 0U; axis < 3U; ++axis) {
    normal_box[axis] = point_interval(normal[axis]);
  }
  return outward_multiply(
    point_interval(clearance_m),
    point_interval(outward_vector_norm(normal_box))).upper;
}

bool box_is_in_corridor(
  const IntervalVector & box,
  const std::vector<ConvexHalfSpace> & corridor,
  const double clearance_m)
{
  for (const auto & half_space : corridor) {
    const Interval projection = outward_projection(box, half_space.normal);
    const double clearance = clearance_projection_upper(
      clearance_m, half_space.normal);
    const double swept_upper = outward_add(
      point_interval(projection.upper), point_interval(clearance)).upper;
    if (swept_upper > half_space.maximum_projection_m) {
      return false;
    }
  }
  return true;
}

GlobalSplineContinuousResult failure(
  const GlobalSplineContinuousStatus status,
  GlobalSplineContinuousResult result = {})
{
  result.status = status;
  result.witness.reset();
  return result;
}

bool certifier_numeric_environment_supported() noexcept
{
  // This check is intentionally compiled in the interval-certifier
  // translation unit. The trajectory library's corresponding compile-time
  // macros cannot detect unsafe flags applied to this file alone.
  return kSupportedCertifierCompileProfile &&
         global_quintic_bspline_numeric_environment_supported();
}

}  // namespace

std::string_view global_spline_continuous_certifier_profile_id() noexcept
{
  return kCertifierProfileId;
}

GlobalSplineContinuousWitness::GlobalSplineContinuousWitness(
  GlobalQuinticBsplineTrajectory trajectory,
  const QuinticKnot required_start,
  const QuinticKnot required_terminal,
  std::vector<std::vector<ConvexHalfSpace>> corridor_union,
  std::vector<std::size_t> assigned_corridor_indices,
  const GlobalSplineContinuousRequirements requirements,
  const GlobalSplineContinuousWorkLimits work_limits,
  const GlobalSplineContinuousBounds bounds)
: trajectory_(std::move(trajectory)),
  required_start_(required_start),
  required_terminal_(required_terminal),
  corridor_union_(std::move(corridor_union)),
  assigned_corridor_indices_(std::move(assigned_corridor_indices)),
  requirements_(requirements),
  work_limits_(work_limits),
  bounds_(bounds) {}

const GlobalQuinticBsplineTrajectory &
GlobalSplineContinuousWitness::trajectory() const noexcept
{
  return trajectory_;
}

const QuinticKnot &
GlobalSplineContinuousWitness::required_start() const noexcept
{
  return required_start_;
}

const QuinticKnot &
GlobalSplineContinuousWitness::required_terminal() const noexcept
{
  return required_terminal_;
}

const std::vector<std::vector<ConvexHalfSpace>> &
GlobalSplineContinuousWitness::corridor_union() const noexcept
{
  return corridor_union_;
}

const std::vector<std::size_t> &
GlobalSplineContinuousWitness::assigned_corridor_indices() const noexcept
{
  return assigned_corridor_indices_;
}

const GlobalSplineContinuousRequirements &
GlobalSplineContinuousWitness::requirements() const noexcept
{
  return requirements_;
}

const GlobalSplineContinuousWorkLimits &
GlobalSplineContinuousWitness::work_limits() const noexcept
{
  return work_limits_;
}

const GlobalSplineContinuousBounds &
GlobalSplineContinuousWitness::bounds() const noexcept
{
  return bounds_;
}

std::string_view
GlobalSplineContinuousWitness::certifier_profile_id() const noexcept
{
  return global_spline_continuous_certifier_profile_id();
}

GlobalSplineContinuousResult check_global_spline_continuous_witness(
  const GlobalQuinticBsplineTrajectory & trajectory,
  const QuinticKnot & required_start,
  const QuinticKnot & required_terminal,
  const std::vector<std::vector<ConvexHalfSpace>> & corridor_union,
  const GlobalSplineContinuousRequirements requirements,
  const GlobalSplineContinuousWorkLimits work_limits)
{
  GlobalSplineContinuousResult result{};
  if (!valid_requirements(requirements) ||
    !valid_work_limits(work_limits) || !finite_knot(required_start) ||
    !finite_knot(required_terminal) || corridor_union.empty())
  {
    return result;
  }
  if (trajectory.piece_count() > work_limits.maximum_span_count ||
    corridor_union.size() > work_limits.maximum_corridor_count)
  {
    return failure(GlobalSplineContinuousStatus::ResourceLimit, result);
  }

  std::size_t total_half_spaces = 0U;
  for (const auto & corridor : corridor_union) {
    if (corridor.empty()) {
      return result;
    }
    if (corridor.size() >
      work_limits.maximum_total_half_spaces - total_half_spaces)
    {
      return failure(GlobalSplineContinuousStatus::ResourceLimit, result);
    }
    if (!std::all_of(
        corridor.begin(), corridor.end(), valid_half_space))
    {
      return result;
    }
    total_half_spaces += corridor.size();
  }

  if (trajectory.representation_profile_id() !=
    global_quintic_bspline_representation_profile_id())
  {
    return failure(
      GlobalSplineContinuousStatus::UnsupportedRepresentationProfile,
      result);
  }
  if (!certifier_numeric_environment_supported()) {
    return failure(
      GlobalSplineContinuousStatus::UnsupportedNumericEnvironment, result);
  }
  if (!same_knot(trajectory.realized_start_knot(), required_start) ||
    !same_knot(trajectory.realized_terminal_knot(), required_terminal))
  {
    return failure(GlobalSplineContinuousStatus::BoundaryMismatch, result);
  }
  if (trajectory.duration_s() > requirements.maximum_trajectory_duration_s) {
    return failure(
      GlobalSplineContinuousStatus::DurationLimitNotProven, result);
  }

  try {
    const std::size_t piece_count = trajectory.piece_count();
    const auto translation_knots = make_knots(trajectory, 1U);
    const auto yaw_knots = make_knots(trajectory, 3U);

    const auto translation_position = point_vector_net(
      trajectory.translation_control_points_m());
    const auto ideal_velocity = differentiate_vector_net(
      translation_position, translation_knots, 5U, 0U);
    const auto ideal_acceleration = differentiate_vector_net(
      ideal_velocity, translation_knots, 4U, 1U);
    const auto ideal_jerk = differentiate_vector_net(
      ideal_acceleration, translation_knots, 3U, 2U);
    const auto returned_velocity = point_vector_net(
      trajectory.translation_velocity_control_points_m_s());
    const auto returned_acceleration = point_vector_net(
      trajectory.translation_acceleration_control_points_m_s2());
    const auto stored_acceleration_field_rate = differentiate_vector_net(
      returned_acceleration, translation_knots, 3U, 2U);

    const auto yaw_position = point_scalar_net(
      trajectory.yaw_control_points_rad());
    const auto ideal_yaw_rate = differentiate_scalar_net(
      yaw_position, yaw_knots, 5U, 0U);
    const auto ideal_yaw_acceleration = differentiate_scalar_net(
      ideal_yaw_rate, yaw_knots, 4U, 1U);
    const auto returned_yaw_rate = point_scalar_net(
      trajectory.yaw_rate_control_points_rad_s());
    const auto returned_yaw_acceleration = point_scalar_net(
      trajectory.yaw_acceleration_control_points_rad_s2());

    if (!stored_vector_net_is_enclosed(
        trajectory.translation_velocity_control_points_m_s(),
        ideal_velocity) ||
      !stored_vector_net_is_enclosed(
        trajectory.translation_acceleration_control_points_m_s2(),
        ideal_acceleration) ||
      !stored_scalar_net_is_enclosed(
        trajectory.yaw_rate_control_points_rad_s(), ideal_yaw_rate) ||
      !stored_scalar_net_is_enclosed(
        trajectory.yaw_acceleration_control_points_rad_s2(),
        ideal_yaw_acceleration))
    {
      return failure(
        GlobalSplineContinuousStatus::NumericalEnclosureFailure, result);
    }

    const auto velocity_consistency = vector_consistency_net(
      trajectory.translation_velocity_control_points_m_s(), ideal_velocity);
    const auto acceleration_consistency = vector_consistency_net(
      trajectory.translation_acceleration_control_points_m_s2(),
      ideal_acceleration);
    const auto yaw_rate_consistency = scalar_consistency_net(
      trajectory.yaw_rate_control_points_rad_s(), ideal_yaw_rate);
    const auto yaw_acceleration_consistency = scalar_consistency_net(
      trajectory.yaw_acceleration_control_points_rad_s2(),
      ideal_yaw_acceleration);

    GlobalSplineContinuousBounds bounds{};
    std::vector<std::size_t> assigned_corridor_indices{};
    assigned_corridor_indices.reserve(piece_count);
    for (std::size_t span = 0U; span < piece_count; ++span) {
      const double returned_velocity_bound = outward_vector_norm(
        active_axis_box(returned_velocity, span, 5U));
      const double ideal_speed = outward_vector_norm(
        active_axis_box(ideal_velocity, span, 5U));
      const double returned_acceleration_bound = outward_vector_norm(
        active_axis_box(returned_acceleration, span, 4U));
      const double ideal_acceleration_bound = outward_vector_norm(
        active_axis_box(ideal_acceleration, span, 4U));
      const double stored_acceleration_field_rate_bound = outward_vector_norm(
        active_axis_box(stored_acceleration_field_rate, span, 3U));
      const double ideal_position_jerk_bound = outward_vector_norm(
        active_axis_box(ideal_jerk, span, 3U));
      const double returned_yaw_rate_bound = maximum_absolute(
        active_scalar_box(returned_yaw_rate, 3U * span, 5U));
      const double ideal_yaw_rate_bound = maximum_absolute(
        active_scalar_box(ideal_yaw_rate, 3U * span, 5U));
      const double returned_yaw_acceleration_bound = maximum_absolute(
        active_scalar_box(returned_yaw_acceleration, 3U * span, 4U));
      const double ideal_yaw_acceleration_bound = maximum_absolute(
        active_scalar_box(ideal_yaw_acceleration, 3U * span, 4U));

      bounds.maximum_returned_velocity_field_norm_m_s = std::max(
        bounds.maximum_returned_velocity_field_norm_m_s,
        returned_velocity_bound);
      bounds.maximum_ideal_velocity_field_norm_m_s = std::max(
        bounds.maximum_ideal_velocity_field_norm_m_s, ideal_speed);
      bounds.maximum_returned_acceleration_field_norm_m_s2 = std::max(
        bounds.maximum_returned_acceleration_field_norm_m_s2,
        returned_acceleration_bound);
      bounds.maximum_ideal_acceleration_field_norm_m_s2 = std::max(
        bounds.maximum_ideal_acceleration_field_norm_m_s2,
        ideal_acceleration_bound);
      bounds.maximum_stored_acceleration_field_rate_norm_m_s3 = std::max(
        bounds.maximum_stored_acceleration_field_rate_norm_m_s3,
        stored_acceleration_field_rate_bound);
      bounds.maximum_ideal_position_jerk_norm_m_s3 = std::max(
        bounds.maximum_ideal_position_jerk_norm_m_s3,
        ideal_position_jerk_bound);
      bounds.maximum_returned_yaw_rate_field_abs_rad_s = std::max(
        bounds.maximum_returned_yaw_rate_field_abs_rad_s,
        returned_yaw_rate_bound);
      bounds.maximum_ideal_yaw_rate_field_abs_rad_s = std::max(
        bounds.maximum_ideal_yaw_rate_field_abs_rad_s,
        ideal_yaw_rate_bound);
      bounds.maximum_returned_yaw_acceleration_field_abs_rad_s2 = std::max(
        bounds.maximum_returned_yaw_acceleration_field_abs_rad_s2,
        returned_yaw_acceleration_bound);
      bounds.maximum_ideal_yaw_acceleration_field_abs_rad_s2 = std::max(
        bounds.maximum_ideal_yaw_acceleration_field_abs_rad_s2,
        ideal_yaw_acceleration_bound);
      bounds.maximum_velocity_consistency_error_m_s = std::max(
        bounds.maximum_velocity_consistency_error_m_s,
        outward_vector_norm(
          active_axis_box(velocity_consistency, span, 5U)));
      bounds.maximum_acceleration_consistency_error_m_s2 = std::max(
        bounds.maximum_acceleration_consistency_error_m_s2,
        outward_vector_norm(
          active_axis_box(acceleration_consistency, span, 4U)));
      bounds.maximum_yaw_rate_consistency_error_rad_s = std::max(
        bounds.maximum_yaw_rate_consistency_error_rad_s,
        maximum_absolute(
          active_scalar_box(yaw_rate_consistency, 3U * span, 5U)));
      bounds.maximum_yaw_acceleration_consistency_error_rad_s2 = std::max(
        bounds.maximum_yaw_acceleration_consistency_error_rad_s2,
        maximum_absolute(
          active_scalar_box(yaw_acceleration_consistency, 3U * span, 4U)));

      if (bounds.maximum_velocity_consistency_error_m_s >
        requirements.maximum_velocity_consistency_error_m_s ||
        bounds.maximum_acceleration_consistency_error_m_s2 >
        requirements.maximum_acceleration_consistency_error_m_s2 ||
        bounds.maximum_yaw_rate_consistency_error_rad_s >
        requirements.maximum_yaw_rate_consistency_error_rad_s ||
        bounds.maximum_yaw_acceleration_consistency_error_rad_s2 >
        requirements.maximum_yaw_acceleration_consistency_error_rad_s2)
      {
        return failure(
          GlobalSplineContinuousStatus::KinematicConsistencyNotProven,
          result);
      }

      if (returned_velocity_bound >
        requirements.maximum_translational_speed_m_s ||
        ideal_speed > requirements.maximum_translational_speed_m_s ||
        returned_acceleration_bound >
        requirements.maximum_translational_acceleration_m_s2 ||
        ideal_acceleration_bound >
        requirements.maximum_translational_acceleration_m_s2 ||
        stored_acceleration_field_rate_bound >
        requirements.maximum_stored_acceleration_field_rate_m_s3 ||
        ideal_position_jerk_bound >
        requirements.maximum_ideal_position_jerk_m_s3 ||
        returned_yaw_rate_bound > requirements.maximum_yaw_rate_rad_s ||
        ideal_yaw_rate_bound > requirements.maximum_yaw_rate_rad_s ||
        returned_yaw_acceleration_bound >
        requirements.maximum_yaw_acceleration_rad_s2 ||
        ideal_yaw_acceleration_bound >
        requirements.maximum_yaw_acceleration_rad_s2)
      {
        return failure(
          GlobalSplineContinuousStatus::DynamicsLimitsNotProven, result);
      }

      const IntervalVector position_box = active_axis_box(
        translation_position, span, 6U);
      bool contained = false;
      for (std::size_t corridor_index = 0U;
        corridor_index < corridor_union.size(); ++corridor_index)
      {
        const auto & corridor = corridor_union[corridor_index];
        if (result.span_corridor_checks >=
          work_limits.maximum_span_corridor_checks ||
          corridor.size() > work_limits.maximum_half_space_projections -
          result.half_space_projections)
        {
          return failure(
            GlobalSplineContinuousStatus::WorkBudgetExceeded, result);
        }
        ++result.span_corridor_checks;
        result.half_space_projections += corridor.size();
        if (box_is_in_corridor(
            position_box, corridor, requirements.corridor_clearance_m))
        {
          assigned_corridor_indices.push_back(corridor_index);
          contained = true;
          break;
        }
      }
      if (!contained) {
        return failure(
          GlobalSplineContinuousStatus::CorridorContainmentNotProven, result);
      }
      ++result.spans_checked;
    }

    GlobalSplineContinuousWitness witness{
      trajectory, required_start, required_terminal, corridor_union,
      std::move(assigned_corridor_indices), requirements, work_limits,
      bounds};
    result.witness = std::optional<GlobalSplineContinuousWitness>{
      std::move(witness)};
    result.status =
      GlobalSplineContinuousStatus::ContinuousRangeWitnessBuilt;
    return result;
  } catch (const NumericalFailure &) {
    return failure(
      GlobalSplineContinuousStatus::NumericalEnclosureFailure, result);
  } catch (const std::bad_alloc &) {
    return failure(GlobalSplineContinuousStatus::ResourceLimit, result);
  }
}

}  // namespace racing_planning
