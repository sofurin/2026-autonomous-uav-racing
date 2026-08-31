#include "racing_planning/global_quintic_bspline_trajectory.hpp"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cfenv>
#include <cmath>
#include <limits>
#include <new>
#include <utility>

#if defined(__SSE__)
#include <xmmintrin.h>
#endif

namespace racing_planning
{
namespace
{

constexpr std::size_t kDegree = 5U;
constexpr std::size_t kEndpointMultiplicity = kDegree + 1U;
constexpr std::size_t kMaximumPieceCount = 32U;
constexpr double kMaximumTotalDurationS = 60.0;

#if LDBL_MANT_DIG == 64 && LDBL_MAX_EXP == 16384 && FLT_EVAL_METHOD == 0
constexpr std::string_view kRepresentationProfileId{
  "racing-planning-global-quintic-bspline-f64-x87ext80-feval0-rne-gradual-"
  "nofastmath-cached-pva-deboor-v1"};
constexpr bool kSupportedCompileTimeFloatingProfile = true;
#elif LDBL_MANT_DIG == 113 && LDBL_MAX_EXP == 16384 && FLT_EVAL_METHOD == 0
constexpr std::string_view kRepresentationProfileId{
  "racing-planning-global-quintic-bspline-f64-binary128-feval0-rne-gradual-"
  "nofastmath-cached-pva-deboor-v1"};
constexpr bool kSupportedCompileTimeFloatingProfile = true;
#elif LDBL_MANT_DIG == 53 && LDBL_MAX_EXP == 1024 && FLT_EVAL_METHOD == 0
constexpr std::string_view kRepresentationProfileId{
  "racing-planning-global-quintic-bspline-f64-binary64-feval0-rne-gradual-"
  "nofastmath-cached-pva-deboor-v1"};
constexpr bool kSupportedCompileTimeFloatingProfile = true;
#else
constexpr std::string_view kRepresentationProfileId{
  "racing-planning-global-quintic-bspline-unsupported-floating-profile-v1"};
constexpr bool kSupportedCompileTimeFloatingProfile = false;
#endif

#if defined(__FAST_MATH__)
constexpr bool kCompiledWithFastMath = true;
#else
constexpr bool kCompiledWithFastMath = false;
#endif

template<std::size_t Dimension>
using Point = std::array<double, Dimension>;

bool narrow(long double source, double & target) noexcept
{
  if (!std::isfinite(source) ||
    std::fabs(source) >
    static_cast<long double>(std::numeric_limits<double>::max()))
  {
    return false;
  }
  target = static_cast<double>(source);
  return std::isfinite(target);
}

template<std::size_t Dimension>
bool make_derivative_controls(
  const std::vector<Point<Dimension>> & source,
  const std::vector<double> & base_knots,
  std::size_t degree,
  std::size_t knot_trim,
  std::vector<Point<Dimension>> & derivative)
{
  if (degree == 0U || source.size() < 2U) {
    return false;
  }
  derivative.clear();
  derivative.resize(source.size() - 1U);
  for (std::size_t index = 0U; index < derivative.size(); ++index) {
    const long double denominator =
      static_cast<long double>(base_knots[knot_trim + index + degree + 1U]) -
      base_knots[knot_trim + index + 1U];
    if (!(denominator > 0.0L) || !std::isfinite(denominator)) {
      return false;
    }
    for (std::size_t axis = 0U; axis < Dimension; ++axis) {
      const long double value = static_cast<long double>(degree) *
        (static_cast<long double>(source[index + 1U][axis]) -
        source[index][axis]) / denominator;
      if (!narrow(value, derivative[index][axis])) {
        return false;
      }
    }
  }
  return true;
}

bool make_scalar_derivative_controls(
  const std::vector<double> & source,
  const std::vector<double> & base_knots,
  std::size_t degree,
  std::size_t knot_trim,
  std::vector<double> & derivative)
{
  if (degree == 0U || source.size() < 2U) {
    return false;
  }
  derivative.clear();
  derivative.resize(source.size() - 1U);
  for (std::size_t index = 0U; index < derivative.size(); ++index) {
    const long double denominator =
      static_cast<long double>(base_knots[knot_trim + index + degree + 1U]) -
      base_knots[knot_trim + index + 1U];
    if (!(denominator > 0.0L) || !std::isfinite(denominator)) {
      return false;
    }
    const long double value = static_cast<long double>(degree) *
      (static_cast<long double>(source[index + 1U]) - source[index]) /
      denominator;
    if (!narrow(value, derivative[index])) {
      return false;
    }
  }
  return true;
}

template<std::size_t Dimension>
std::optional<Point<Dimension>> evaluate_active_support(
  const std::vector<Point<Dimension>> & control_points,
  const std::vector<double> & base_knots,
  std::size_t degree,
  std::size_t knot_trim,
  double time_s) noexcept
{
  if (control_points.empty() || degree > kDegree ||
    base_knots.size() < 2U * knot_trim ||
    base_knots.size() - 2U * knot_trim !=
    control_points.size() + degree + 1U)
  {
    return std::nullopt;
  }

  const auto knot_begin = base_knots.begin() +
    static_cast<std::ptrdiff_t>(knot_trim);
  const auto knot_end = base_knots.end() -
    static_cast<std::ptrdiff_t>(knot_trim);
  const double domain_start = *(knot_begin + static_cast<std::ptrdiff_t>(degree));
  const double domain_finish =
    *(knot_begin + static_cast<std::ptrdiff_t>(control_points.size()));
  if (!std::isfinite(time_s) || time_s < domain_start || time_s > domain_finish) {
    return std::nullopt;
  }

  std::size_t span = control_points.size() - 1U;
  if (time_s < domain_finish) {
    const auto upper = std::upper_bound(knot_begin, knot_end, time_s);
    if (upper == knot_begin) {
      return std::nullopt;
    }
    span = static_cast<std::size_t>(std::distance(knot_begin, upper) - 1);
    span = std::max(degree, std::min(span, control_points.size() - 1U));
  }

  std::array<std::array<long double, Dimension>, kDegree + 1U> working{};
  for (std::size_t index = 0U; index <= degree; ++index) {
    for (std::size_t axis = 0U; axis < Dimension; ++axis) {
      working[index][axis] = control_points[span - degree + index][axis];
    }
  }

  for (std::size_t recursion = 1U; recursion <= degree; ++recursion) {
    for (std::size_t index = degree + 1U; index-- > recursion; ) {
      const std::size_t local_knot_index = span - degree + index;
      const long double denominator =
        static_cast<long double>(*(knot_begin + static_cast<std::ptrdiff_t>(
          span + 1U + index - recursion))) -
        *(knot_begin + static_cast<std::ptrdiff_t>(local_knot_index));
      if (!(denominator > 0.0L) || !std::isfinite(denominator)) {
        return std::nullopt;
      }
      const long double alpha =
        (static_cast<long double>(time_s) -
        *(knot_begin + static_cast<std::ptrdiff_t>(local_knot_index))) /
        denominator;
      if (!std::isfinite(alpha) || alpha < 0.0L || alpha > 1.0L) {
        return std::nullopt;
      }
      for (std::size_t axis = 0U; axis < Dimension; ++axis) {
        const long double left = working[index - 1U][axis];
        const long double right = working[index][axis];
        const long double interpolated =
          (1.0L - alpha) * left + alpha * right;
        working[index][axis] = std::max(
          std::min(left, right), std::min(std::max(left, right), interpolated));
      }
    }
  }

  Point<Dimension> result{};
  for (std::size_t axis = 0U; axis < Dimension; ++axis) {
    if (!narrow(working[degree][axis], result[axis])) {
      return std::nullopt;
    }
  }
  return result;
}

std::optional<double> evaluate_scalar_active_support(
  const std::vector<double> & control_points,
  const std::vector<double> & base_knots,
  std::size_t degree,
  std::size_t knot_trim,
  double time_s) noexcept
{
  if (control_points.empty() || degree > kDegree ||
    base_knots.size() < 2U * knot_trim ||
    base_knots.size() - 2U * knot_trim !=
    control_points.size() + degree + 1U)
  {
    return std::nullopt;
  }

  const auto knot_begin = base_knots.begin() +
    static_cast<std::ptrdiff_t>(knot_trim);
  const auto knot_end = base_knots.end() -
    static_cast<std::ptrdiff_t>(knot_trim);
  const double domain_start = *(knot_begin + static_cast<std::ptrdiff_t>(degree));
  const double domain_finish =
    *(knot_begin + static_cast<std::ptrdiff_t>(control_points.size()));
  if (!std::isfinite(time_s) || time_s < domain_start || time_s > domain_finish) {
    return std::nullopt;
  }

  std::size_t span = control_points.size() - 1U;
  if (time_s < domain_finish) {
    const auto upper = std::upper_bound(knot_begin, knot_end, time_s);
    if (upper == knot_begin) {
      return std::nullopt;
    }
    span = static_cast<std::size_t>(std::distance(knot_begin, upper) - 1);
    span = std::max(degree, std::min(span, control_points.size() - 1U));
  }

  std::array<long double, kDegree + 1U> working{};
  for (std::size_t index = 0U; index <= degree; ++index) {
    working[index] = control_points[span - degree + index];
  }
  for (std::size_t recursion = 1U; recursion <= degree; ++recursion) {
    for (std::size_t index = degree + 1U; index-- > recursion; ) {
      const std::size_t local_knot_index = span - degree + index;
      const long double denominator =
        static_cast<long double>(*(knot_begin + static_cast<std::ptrdiff_t>(
          span + 1U + index - recursion))) -
        *(knot_begin + static_cast<std::ptrdiff_t>(local_knot_index));
      if (!(denominator > 0.0L) || !std::isfinite(denominator)) {
        return std::nullopt;
      }
      const long double alpha =
        (static_cast<long double>(time_s) -
        *(knot_begin + static_cast<std::ptrdiff_t>(local_knot_index))) /
        denominator;
      if (!std::isfinite(alpha) || alpha < 0.0L || alpha > 1.0L) {
        return std::nullopt;
      }
      const long double left = working[index - 1U];
      const long double right = working[index];
      const long double interpolated =
        (1.0L - alpha) * left + alpha * right;
      working[index] = std::max(
        std::min(left, right), std::min(std::max(left, right), interpolated));
    }
  }

  double result = 0.0;
  if (!narrow(working[degree], result)) {
    return std::nullopt;
  }
  return result;
}

std::vector<double> make_knots(
  const std::vector<double> & break_times_s,
  std::size_t internal_multiplicity)
{
  std::vector<double> knots{};
  knots.reserve(
    2U * kEndpointMultiplicity +
    (break_times_s.size() - 2U) * internal_multiplicity);
  knots.insert(knots.end(), kEndpointMultiplicity, break_times_s.front());
  for (std::size_t index = 1U; index + 1U < break_times_s.size(); ++index) {
    knots.insert(knots.end(), internal_multiplicity, break_times_s[index]);
  }
  knots.insert(knots.end(), kEndpointMultiplicity, break_times_s.back());
  return knots;
}

bool finite_translation_control_points(
  const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
  control_points) noexcept
{
  for (const auto & point : control_points) {
    for (const double value : point) {
      if (!std::isfinite(value)) {
        return false;
      }
    }
  }
  return true;
}

bool finite_scalar_control_points(
  const std::vector<double> & control_points) noexcept
{
  return std::all_of(
    control_points.begin(), control_points.end(),
    [](double value) {return std::isfinite(value);});
}

}  // namespace

std::string_view global_quintic_bspline_representation_profile_id() noexcept
{
  return kRepresentationProfileId;
}

bool global_quintic_bspline_numeric_environment_supported() noexcept
{
  if (!kSupportedCompileTimeFloatingProfile || kCompiledWithFastMath ||
    !std::numeric_limits<double>::is_iec559 ||
    std::fegetround() != FE_TONEAREST)
  {
    return false;
  }
#if defined(__SSE__)
  constexpr unsigned int kDenormalsAreZeroMask = 1U << 6U;
  constexpr unsigned int kFlushToZeroMask = 1U << 15U;
  const unsigned int control_status = _mm_getcsr();
  if ((control_status & (kDenormalsAreZeroMask | kFlushToZeroMask)) != 0U) {
    return false;
  }
#endif
  return true;
}

GlobalQuinticBsplineBuildResult GlobalQuinticBsplineTrajectory::create(
  const std::vector<double> & break_times_s,
  const std::vector<TranslationControlPoint> & translation_control_points_m,
  const std::vector<double> & yaw_control_points_rad)
{
  GlobalQuinticBsplineBuildResult result{};
  if (break_times_s.size() < 2U) {
    return result;
  }

  const std::size_t piece_count = break_times_s.size() - 1U;
  if (piece_count > kMaximumPieceCount) {
    result.status = GlobalQuinticBsplineBuildStatus::ResourceLimit;
    return result;
  }
  if (translation_control_points_m.size() != piece_count + 5U ||
    yaw_control_points_rad.size() != 3U * piece_count + 3U)
  {
    return result;
  }
  if (!global_quintic_bspline_numeric_environment_supported()) {
    result.status =
      GlobalQuinticBsplineBuildStatus::NumericallyUnrepresentable;
    return result;
  }

  if (!std::isfinite(break_times_s.front()) ||
    break_times_s.front() != 0.0 || std::signbit(break_times_s.front()))
  {
    return result;
  }
  for (std::size_t index = 1U; index < break_times_s.size(); ++index) {
    if (!std::isfinite(break_times_s[index]) ||
      !(break_times_s[index] > break_times_s[index - 1U]) ||
      break_times_s[index] - break_times_s[index - 1U] <
      kMinimumQuinticDurationS)
    {
      return result;
    }
  }
  if (break_times_s.back() > kMaximumTotalDurationS) {
    result.status = GlobalQuinticBsplineBuildStatus::ResourceLimit;
    return result;
  }
  if (!finite_translation_control_points(translation_control_points_m) ||
    !finite_scalar_control_points(yaw_control_points_rad))
  {
    return result;
  }

  try {
    auto translation_knots_s = make_knots(break_times_s, 1U);
    auto yaw_knots_s = make_knots(break_times_s, 3U);
    std::vector<TranslationControlPoint> translation_velocity_controls_m_s{};
    std::vector<TranslationControlPoint>
    translation_acceleration_controls_m_s2{};
    std::vector<double> yaw_rate_controls_rad_s{};
    std::vector<double> yaw_acceleration_controls_rad_s2{};
    if (!make_derivative_controls(
        translation_control_points_m, translation_knots_s, kDegree, 0U,
        translation_velocity_controls_m_s) ||
      !make_derivative_controls(
        translation_velocity_controls_m_s, translation_knots_s, kDegree - 1U,
        1U, translation_acceleration_controls_m_s2) ||
      !make_scalar_derivative_controls(
        yaw_control_points_rad, yaw_knots_s, kDegree, 0U,
        yaw_rate_controls_rad_s) ||
      !make_scalar_derivative_controls(
        yaw_rate_controls_rad_s, yaw_knots_s, kDegree - 1U, 1U,
        yaw_acceleration_controls_rad_s2))
    {
      result.status =
        GlobalQuinticBsplineBuildStatus::NumericallyUnrepresentable;
      return result;
    }

    QuinticKnot realized_start{};
    QuinticKnot realized_terminal{};
    realized_start.translation.position = translation_control_points_m.front();
    realized_start.translation.velocity =
      translation_velocity_controls_m_s.front();
    realized_start.translation.acceleration =
      translation_acceleration_controls_m_s2.front();
    realized_start.yaw.unwrapped_yaw_rad = yaw_control_points_rad.front();
    realized_start.yaw.yaw_rate_rad_s = yaw_rate_controls_rad_s.front();
    realized_start.yaw.yaw_acceleration_rad_s2 =
      yaw_acceleration_controls_rad_s2.front();
    realized_terminal.translation.position = translation_control_points_m.back();
    realized_terminal.translation.velocity =
      translation_velocity_controls_m_s.back();
    realized_terminal.translation.acceleration =
      translation_acceleration_controls_m_s2.back();
    realized_terminal.yaw.unwrapped_yaw_rad = yaw_control_points_rad.back();
    realized_terminal.yaw.yaw_rate_rad_s = yaw_rate_controls_rad_s.back();
    realized_terminal.yaw.yaw_acceleration_rad_s2 =
      yaw_acceleration_controls_rad_s2.back();

    result.trajectory.emplace(
      GlobalQuinticBsplineTrajectory{
        break_times_s, translation_control_points_m, yaw_control_points_rad,
        std::move(translation_knots_s), std::move(yaw_knots_s),
        std::move(translation_velocity_controls_m_s),
        std::move(translation_acceleration_controls_m_s2),
        std::move(yaw_rate_controls_rad_s),
        std::move(yaw_acceleration_controls_rad_s2),
        realized_start, realized_terminal});
    result.status = GlobalQuinticBsplineBuildStatus::Ready;
    return result;
  } catch (const std::bad_alloc &) {
    result.status = GlobalQuinticBsplineBuildStatus::ResourceLimit;
    return result;
  }
}

GlobalQuinticBsplineTrajectory::GlobalQuinticBsplineTrajectory(
  std::vector<double> break_times_s,
  std::vector<TranslationControlPoint> translation_control_points_m,
  std::vector<double> yaw_control_points_rad,
  std::vector<double> translation_knots_s,
  std::vector<double> yaw_knots_s,
  std::vector<TranslationControlPoint> translation_velocity_controls_m_s,
  std::vector<TranslationControlPoint> translation_acceleration_controls_m_s2,
  std::vector<double> yaw_rate_controls_rad_s,
  std::vector<double> yaw_acceleration_controls_rad_s2,
  QuinticKnot realized_start_knot,
  QuinticKnot realized_terminal_knot)
: break_times_s_(std::move(break_times_s)),
  translation_control_points_m_(std::move(translation_control_points_m)),
  yaw_control_points_rad_(std::move(yaw_control_points_rad)),
  translation_knots_s_(std::move(translation_knots_s)),
  yaw_knots_s_(std::move(yaw_knots_s)),
  translation_velocity_controls_m_s_(
    std::move(translation_velocity_controls_m_s)),
  translation_acceleration_controls_m_s2_(
    std::move(translation_acceleration_controls_m_s2)),
  yaw_rate_controls_rad_s_(std::move(yaw_rate_controls_rad_s)),
  yaw_acceleration_controls_rad_s2_(
    std::move(yaw_acceleration_controls_rad_s2)),
  realized_start_knot_(realized_start_knot),
  realized_terminal_knot_(realized_terminal_knot)
{
}

std::size_t GlobalQuinticBsplineTrajectory::piece_count() const noexcept
{
  return break_times_s_.size() - 1U;
}

double GlobalQuinticBsplineTrajectory::duration_s() const noexcept
{
  return break_times_s_.back();
}

double GlobalQuinticBsplineTrajectory::break_time_s(std::size_t index) const
{
  return break_times_s_.at(index);
}

const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
GlobalQuinticBsplineTrajectory::translation_control_points_m() const noexcept
{
  return translation_control_points_m_;
}

const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
GlobalQuinticBsplineTrajectory::translation_velocity_control_points_m_s() const noexcept
{
  return translation_velocity_controls_m_s_;
}

const std::vector<GlobalQuinticBsplineTrajectory::TranslationControlPoint> &
GlobalQuinticBsplineTrajectory::translation_acceleration_control_points_m_s2() const noexcept
{
  return translation_acceleration_controls_m_s2_;
}

const std::vector<double> &
GlobalQuinticBsplineTrajectory::yaw_control_points_rad() const noexcept
{
  return yaw_control_points_rad_;
}

const std::vector<double> &
GlobalQuinticBsplineTrajectory::yaw_rate_control_points_rad_s() const noexcept
{
  return yaw_rate_controls_rad_s_;
}

const std::vector<double> &
GlobalQuinticBsplineTrajectory::yaw_acceleration_control_points_rad_s2() const noexcept
{
  return yaw_acceleration_controls_rad_s2_;
}

std::optional<CanonicalTrajectorySample>
GlobalQuinticBsplineTrajectory::sample_at(double local_time_s) const noexcept
{
  if (!global_quintic_bspline_numeric_environment_supported() ||
    !std::isfinite(local_time_s) || local_time_s < 0.0 ||
    local_time_s > duration_s())
  {
    return std::nullopt;
  }

  const auto position = evaluate_active_support(
    translation_control_points_m_, translation_knots_s_, kDegree, 0U,
    local_time_s);
  const auto velocity = evaluate_active_support(
    translation_velocity_controls_m_s_, translation_knots_s_, kDegree - 1U,
    1U, local_time_s);
  const auto acceleration = evaluate_active_support(
    translation_acceleration_controls_m_s2_, translation_knots_s_,
    kDegree - 2U, 2U, local_time_s);
  const auto yaw = evaluate_scalar_active_support(
    yaw_control_points_rad_, yaw_knots_s_, kDegree, 0U, local_time_s);
  const auto yaw_rate = evaluate_scalar_active_support(
    yaw_rate_controls_rad_s_, yaw_knots_s_, kDegree - 1U, 1U, local_time_s);
  const auto yaw_acceleration = evaluate_scalar_active_support(
    yaw_acceleration_controls_rad_s2_, yaw_knots_s_, kDegree - 2U, 2U,
    local_time_s);
  if (!position || !velocity || !acceleration || !yaw || !yaw_rate ||
    !yaw_acceleration)
  {
    return std::nullopt;
  }

  CanonicalTrajectorySample sample{};
  sample.translation.position = *position;
  sample.translation.velocity = *velocity;
  sample.translation.acceleration = *acceleration;
  sample.yaw.unwrapped_yaw_rad = *yaw;
  sample.yaw.yaw_rate_rad_s = *yaw_rate;
  sample.yaw.yaw_acceleration_rad_s2 = *yaw_acceleration;
  return sample;
}

QuinticKnot GlobalQuinticBsplineTrajectory::realized_start_knot() const noexcept
{
  return realized_start_knot_;
}

QuinticKnot GlobalQuinticBsplineTrajectory::realized_terminal_knot() const noexcept
{
  return realized_terminal_knot_;
}

std::string_view
GlobalQuinticBsplineTrajectory::representation_profile_id() const noexcept
{
  return global_quintic_bspline_representation_profile_id();
}

}  // namespace racing_planning
