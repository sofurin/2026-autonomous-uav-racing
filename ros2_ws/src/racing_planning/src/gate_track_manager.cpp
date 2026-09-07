#include "racing_planning/gate_track_manager.hpp"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cfenv>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>

#if defined(__SSE__)
#include <xmmintrin.h>
#endif

namespace racing_planning
{
namespace
{

constexpr double kHalfPiRad = 1.57079632679489661923;
// For theta in [0, pi/2], theta <= (pi/2) sin(theta). This deliberately
// rounded-up decimal is greater than pi/2 and avoids depending on an inverse
// trigonometric implementation for a safety upper bound.
constexpr double kPlaneAngleFromSineUpperFactor = 1.571;
constexpr double kUninformativePlaneAngleUpperRad = 1.571;
constexpr std::size_t kHardMaximumStabilityWindowSamples = 64U;
constexpr std::size_t kHardMaximumObservationsPerBatch = 256U;
constexpr std::size_t kHardMaximumLiveTracks = 128U;
constexpr std::size_t kHardMaximumConsecutiveFullOutliers = 8U;
static_assert(
  kHardMaximumObservationsPerBatch <=
  static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()));
static_assert(
  kHardMaximumLiveTracks <=
  static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()));

std::uint32_t bounded_observation_diagnostic_count(const std::size_t count)
{
  if (count > kHardMaximumObservationsPerBatch) {
    throw std::logic_error("gate observation diagnostic count exceeded hard cap");
  }
  return static_cast<std::uint32_t>(count);
}

std::uint32_t bounded_track_diagnostic_count(const std::size_t count)
{
  if (count > kHardMaximumLiveTracks) {
    throw std::logic_error("gate track diagnostic count exceeded hard cap");
  }
  return static_cast<std::uint32_t>(count);
}

#if defined(__SSE__)
constexpr bool kTrackerCanInspectGradualUnderflowMode = true;
#else
constexpr bool kTrackerCanInspectGradualUnderflowMode = false;
#endif

#if defined(__FAST_MATH__)
constexpr bool kTrackerCompiledWithFastMath = true;
#else
constexpr bool kTrackerCompiledWithFastMath = false;
#endif

#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0
constexpr bool kTrackerCompiledWithFiniteMathOnly = true;
#else
constexpr bool kTrackerCompiledWithFiniteMathOnly = false;
#endif

#if defined(RACING_PLANNING_STRICT_FP_TRACKER) && \
  RACING_PLANNING_STRICT_FP_TRACKER == 1
constexpr bool kTrackerBuiltWithConfiguredStrictFpFlags = true;
#else
constexpr bool kTrackerBuiltWithConfiguredStrictFpFlags = false;
#endif

constexpr bool kSupportedTrackerCompileProfile =
  kTrackerBuiltWithConfiguredStrictFpFlags &&
  !kTrackerCompiledWithFastMath &&
  !kTrackerCompiledWithFiniteMathOnly &&
  std::numeric_limits<double>::is_iec559 && FLT_EVAL_METHOD == 0 &&
  kTrackerCanInspectGradualUnderflowMode;

bool tracker_numeric_environment_supported() noexcept
{
  if (!kSupportedTrackerCompileProfile || std::fegetround() != FE_TONEAREST) {
    return false;
  }
#if defined(__SSE__)
  constexpr unsigned int kDenormalsAreZeroMask = 1U << 6U;
  constexpr unsigned int kRoundingControlMask = 3U << 13U;
  constexpr unsigned int kFlushToZeroMask = 1U << 15U;
  const unsigned int control_status = _mm_getcsr();
  if ((control_status &
    (kDenormalsAreZeroMask | kRoundingControlMask | kFlushToZeroMask)) != 0U)
  {
    return false;
  }
#endif
  return true;
}

struct Interval
{
  double lower{0.0};
  double upper{0.0};
};

using AxisBox = std::array<Interval, 3>;

bool is_point(const Interval value, const double point) noexcept
{
  return value.lower == point && value.upper == point;
}

double next_down(const double value) noexcept
{
  return std::nextafter(value, -std::numeric_limits<double>::infinity());
}

double next_up(const double value) noexcept
{
  return std::nextafter(value, std::numeric_limits<double>::infinity());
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

Interval outward_multiply(const Interval left, const Interval right)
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
    return {-right.upper, -right.lower};
  }
  if (is_point(right, -1.0)) {
    return {-left.upper, -left.lower};
  }
  const std::array<double, 4> products{{
    left.lower * right.lower,
    left.lower * right.upper,
    left.upper * right.lower,
    left.upper * right.upper}};
  const auto extrema = std::minmax_element(products.begin(), products.end());
  return {next_down(*extrema.first), next_up(*extrema.second)};
}

Interval quotient_enclosure(const double numerator, const double denominator)
{
  if (numerator == 0.0) {
    return {};
  }
  if (numerator == denominator) {
    return {1.0, 1.0};
  }
  if (numerator == -denominator) {
    return {-1.0, -1.0};
  }
  const double quotient = numerator / denominator;
  return {next_down(quotient), next_up(quotient)};
}

double interval_absolute_upper(const Interval value) noexcept
{
  return std::max(std::abs(value.lower), std::abs(value.upper));
}

double interval_absolute_lower(const Interval value) noexcept
{
  if (value.lower <= 0.0 && value.upper >= 0.0) {
    return 0.0;
  }
  return std::min(std::abs(value.lower), std::abs(value.upper));
}

double nonnegative_sum_upper(const double left, const double right)
{
  if (!std::isfinite(left) || !std::isfinite(right)) {
    return std::numeric_limits<double>::infinity();
  }
  if (left == 0.0) {
    return right;
  }
  if (right == 0.0) {
    return left;
  }
  const double sum = left + right;
  if (!std::isfinite(sum)) {
    return std::numeric_limits<double>::infinity();
  }
  return next_up(sum);
}

double nonnegative_product_upper(const double left, const double right)
{
  if (left == 0.0 || right == 0.0) {
    return 0.0;
  }
  const double product = left * right;
  if (!std::isfinite(product)) {
    return std::numeric_limits<double>::infinity();
  }
  return next_up(product);
}

double positive_product_lower(const double left, const double right) noexcept
{
  if (!(left > 0.0) || !(right > 0.0)) {
    return 0.0;
  }
  const double product = left * right;
  if (!std::isfinite(product)) {
    return 0.0;
  }
  return std::max(0.0, next_down(product));
}

double axis_box_plane_angle_upper(const AxisBox & left, const AxisBox & right)
{
  const std::array<Interval, 3> cross{{
    outward_subtract(
      outward_multiply(left[1], right[2]),
      outward_multiply(left[2], right[1])),
    outward_subtract(
      outward_multiply(left[2], right[0]),
      outward_multiply(left[0], right[2])),
    outward_subtract(
      outward_multiply(left[0], right[1]),
      outward_multiply(left[1], right[0]))}};
  double cross_norm_upper = 0.0;
  for (const Interval component : cross) {
    cross_norm_upper = nonnegative_sum_upper(
      cross_norm_upper, interval_absolute_upper(component));
  }
  if (cross_norm_upper == 0.0) {
    return 0.0;
  }

  double left_norm_lower = 0.0;
  double right_norm_lower = 0.0;
  for (std::size_t axis = 0U; axis < left.size(); ++axis) {
    left_norm_lower = std::max(
      left_norm_lower, interval_absolute_lower(left[axis]));
    right_norm_lower = std::max(
      right_norm_lower, interval_absolute_lower(right[axis]));
  }
  const double norm_product_lower = positive_product_lower(
    left_norm_lower, right_norm_lower);
  if (!(norm_product_lower > 0.0) || !std::isfinite(cross_norm_upper)) {
    return kUninformativePlaneAngleUpperRad;
  }
  if (cross_norm_upper >= norm_product_lower) {
    return kUninformativePlaneAngleUpperRad;
  }
  const double sine_upper = next_up(cross_norm_upper / norm_product_lower);
  return std::min(
    kUninformativePlaneAngleUpperRad,
    nonnegative_product_upper(kPlaneAngleFromSineUpperFactor, sine_upper));
}

AxisBox point_axis_box(const std::array<double, 3> & axis) noexcept
{
  return {{{axis[0], axis[0]}, {axis[1], axis[1]}, {axis[2], axis[2]}}};
}

bool finite_vector(const std::array<double, 3> & value)
{
  return std::all_of(
    value.begin(), value.end(), [](const double component) {
      return std::isfinite(component);
    });
}

bool known_shape(const GateShape shape)
{
  return shape == GateShape::Rectangle || shape == GateShape::Circle;
}

bool canonical_plane_axis(
  const std::array<double, 3> & input, std::array<double, 3> & output,
  double & rounding_angle_upper_rad)
{
  if (!finite_vector(input)) {
    return false;
  }
  const double scale = std::max(
      {
        std::abs(input[0]), std::abs(input[1]), std::abs(input[2])});
  if (!(scale > 0.0) || !std::isfinite(scale)) {
    return false;
  }

  std::size_t dominant_axis = 0U;
  for (std::size_t axis = 1U; axis < input.size(); ++axis) {
    if (std::abs(input[axis]) > std::abs(input[dominant_axis])) {
      dominant_axis = axis;
    }
  }
  const bool flip_sign = input[dominant_axis] < 0.0;
  AxisBox exact_scaled_axis{};
  std::array<double, 3> rounded_scaled_axis{};
  for (std::size_t axis = 0U; axis < output.size(); ++axis) {
    const double numerator = flip_sign ? -input[axis] : input[axis];
    rounded_scaled_axis[axis] = numerator / scale;
    exact_scaled_axis[axis] = quotient_enclosure(numerator, scale);
  }
  const double rounded_norm = std::hypot(
    rounded_scaled_axis[0], rounded_scaled_axis[1], rounded_scaled_axis[2]);
  if (!(rounded_norm > 0.0) || !std::isfinite(rounded_norm)) {
    return false;
  }
  for (std::size_t axis = 0U; axis < output.size(); ++axis) {
    output[axis] = rounded_scaled_axis[axis] / rounded_norm;
    if (output[axis] == 0.0) {
      output[axis] = 0.0;
    }
  }
  if (!finite_vector(output)) {
    return false;
  }
  rounding_angle_upper_rad = axis_box_plane_angle_upper(
    exact_scaled_axis, point_axis_box(output));
  return std::isfinite(rounding_angle_upper_rad);
}

bool valid_observation_fields(const GateObservation & observation)
{
  return known_shape(observation.shape) &&
         finite_vector(observation.center) &&
         std::isfinite(observation.quality) && observation.quality >= 0.0 &&
         observation.quality <= 1.0 &&
         std::isfinite(observation.stamp_s) &&
         std::isfinite(observation.center_uncertainty_m) &&
         observation.center_uncertainty_m >= 0.0 &&
         std::isfinite(observation.normal_angle_uncertainty_rad) &&
         observation.normal_angle_uncertainty_rad >= 0.0;
}

double absolute_difference_upper(const double left, const double right) noexcept
{
  if (left == right) {
    return 0.0;
  }
  const double difference = left - right;
  if (!std::isfinite(difference)) {
    return std::numeric_limits<double>::infinity();
  }
  return next_up(std::abs(difference));
}

double absolute_difference_lower(const double left, const double right) noexcept
{
  if (left == right) {
    return 0.0;
  }
  const double difference = left - right;
  if (!std::isfinite(difference)) {
    // A binary64 interval cannot represent the overflowing exact difference.
    // Returning zero keeps every association edge possible and fails closed.
    return 0.0;
  }
  return std::max(0.0, next_down(std::abs(difference)));
}

double center_distance_upper(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  double l1_upper = 0.0;
  for (std::size_t axis = 0U; axis < left.size(); ++axis) {
    l1_upper = nonnegative_sum_upper(
      l1_upper, absolute_difference_upper(left[axis], right[axis]));
  }
  return l1_upper;
}

double nonnegative_difference_lower(
  const double lower_bound, const double upper_bound) noexcept
{
  if (!(lower_bound > 0.0) || !std::isfinite(lower_bound) ||
    !std::isfinite(upper_bound) || lower_bound <= upper_bound)
  {
    return 0.0;
  }
  return std::max(0.0, next_down(lower_bound - upper_bound));
}

double possible_center_separation_lower(
  const std::array<double, 3> & left, const double left_error_radius_m,
  const std::array<double, 3> & right, const double right_error_radius_m)
{
  if (!std::isfinite(left_error_radius_m) ||
    !std::isfinite(right_error_radius_m))
  {
    return 0.0;
  }
  double linf_lower = 0.0;
  for (std::size_t axis = 0U; axis < left.size(); ++axis) {
    linf_lower = std::max(
      linf_lower, absolute_difference_lower(left[axis], right[axis]));
  }
  return nonnegative_difference_lower(
    nonnegative_difference_lower(linf_lower, left_error_radius_m),
    right_error_radius_m);
}

double sign_invariant_plane_angle_upper(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  return axis_box_plane_angle_upper(
    point_axis_box(left), point_axis_box(right));
}

auto observation_key(const GateObservation & observation)
{
  return std::tuple{
    static_cast<std::uint8_t>(observation.shape),
    observation.center[0], observation.center[1], observation.center[2],
    observation.normal[0], observation.normal[1], observation.normal[2],
    observation.stamp_s, observation.partial, observation.quality,
    observation.center_uncertainty_m,
    observation.normal_angle_uncertainty_rad};
}

struct AssociationCandidate
{
  double distance_m{std::numeric_limits<double>::infinity()};
  bool certainly_within_radius{false};
  std::size_t track_index{0U};
  std::size_t canonical_observation_index{0U};
};

}  // namespace

GateTrackSnapshot::GateTrackSnapshot(
  const std::uint64_t tracker_source_instance,
  const std::uint64_t world_frame_epoch,
  const std::uint64_t monotonic_clock_epoch,
  const std::uint64_t batch_revision, const double snapshot_time_s,
  std::vector<GateTrack> tracks)
: tracker_source_instance_(tracker_source_instance),
  world_frame_epoch_(world_frame_epoch),
  monotonic_clock_epoch_(monotonic_clock_epoch),
  batch_revision_(batch_revision),
  snapshot_time_s_(snapshot_time_s),
  tracks_(std::move(tracks))
{
}

GateTrackSnapshot::GateTrackSnapshot(GateTrackSnapshot && source) noexcept
: tracker_source_instance_(source.tracker_source_instance_),
  world_frame_epoch_(source.world_frame_epoch_),
  monotonic_clock_epoch_(source.monotonic_clock_epoch_),
  batch_revision_(source.batch_revision_),
  snapshot_time_s_(source.snapshot_time_s_),
  tracks_(std::move(source.tracks_))
{
  source.tracker_source_instance_ = 0U;
  source.world_frame_epoch_ = 0U;
  source.monotonic_clock_epoch_ = 0U;
  source.batch_revision_ = 0U;
  source.snapshot_time_s_ = std::numeric_limits<double>::quiet_NaN();
  source.tracks_.clear();
}

bool GateTrackSnapshot::valid() const noexcept
{
  return tracker_source_instance_ != 0U && world_frame_epoch_ != 0U &&
         monotonic_clock_epoch_ != 0U && batch_revision_ != 0U &&
         std::isfinite(snapshot_time_s_);
}

std::uint64_t GateTrackSnapshot::tracker_source_instance() const noexcept
{
  return tracker_source_instance_;
}

std::uint64_t GateTrackSnapshot::world_frame_epoch() const noexcept
{
  return world_frame_epoch_;
}

std::uint64_t GateTrackSnapshot::monotonic_clock_epoch() const noexcept
{
  return monotonic_clock_epoch_;
}

std::uint64_t GateTrackSnapshot::batch_revision() const noexcept
{
  return batch_revision_;
}

double GateTrackSnapshot::snapshot_time_s() const noexcept
{
  return snapshot_time_s_;
}

const std::vector<GateTrack> & GateTrackSnapshot::tracks() const noexcept
{
  return tracks_;
}

GateTrackManager::GateTrackManager(
  GateTrackManagerProvenance provenance, const GateTrackConfig config)
: provenance_(std::move(provenance)), config_(config)
{
  if (provenance_.tracker_source_instance == 0U) {
    throw std::invalid_argument("gate tracker source instance must be nonzero");
  }
  if (provenance_.world_frame_epoch == 0U) {
    throw std::invalid_argument("gate tracker world-frame epoch must be nonzero");
  }
  if (provenance_.monotonic_clock_epoch == 0U) {
    throw std::invalid_argument("gate tracker monotonic-clock epoch must be nonzero");
  }
  if (!std::isfinite(config_.association_distance_m) ||
    config_.association_distance_m <= 0.0)
  {
    throw std::invalid_argument("gate association distance must be finite and positive");
  }
  if (config_.confirmations_required == 0U ||
    config_.confirmations_required > kHardMaximumStabilityWindowSamples)
  {
    throw std::invalid_argument(
            "gate confirmations required exceeds the stability-window cap");
  }
  if (!std::isfinite(config_.max_age_s) || config_.max_age_s < 0.0) {
    throw std::invalid_argument("gate track maximum age must be finite and nonnegative");
  }
  if (!std::isfinite(config_.maximum_stable_center_deviation_m) ||
    config_.maximum_stable_center_deviation_m < 0.0)
  {
    throw std::invalid_argument(
            "stable gate center deviation must be finite and nonnegative");
  }
  if (!std::isfinite(config_.maximum_stable_normal_angle_rad) ||
    config_.maximum_stable_normal_angle_rad < 0.0 ||
    config_.maximum_stable_normal_angle_rad >= kHalfPiRad)
  {
    throw std::invalid_argument(
            "stable gate plane-axis angle must be finite and below pi/2");
  }
  if (!std::isfinite(config_.maximum_identity_center_deviation_m) ||
    config_.maximum_identity_center_deviation_m < 0.0)
  {
    throw std::invalid_argument(
            "identity-anchor center deviation must be finite and nonnegative");
  }
  if (!std::isfinite(config_.maximum_identity_normal_angle_rad) ||
    config_.maximum_identity_normal_angle_rad < 0.0 ||
    config_.maximum_identity_normal_angle_rad >= kHalfPiRad)
  {
    throw std::invalid_argument(
            "identity-anchor plane-axis angle must be finite and below pi/2");
  }
  if (config_.maximum_observations_per_batch == 0U ||
    config_.maximum_observations_per_batch >
    kHardMaximumObservationsPerBatch)
  {
    throw std::invalid_argument(
            "gate observation batch limit must be between 1 and 256");
  }
  if (config_.maximum_live_tracks == 0U ||
    config_.maximum_live_tracks > kHardMaximumLiveTracks)
  {
    throw std::invalid_argument(
            "gate live-track limit must be between 1 and 128");
  }
  if (config_.maximum_consecutive_full_outliers >
    kHardMaximumConsecutiveFullOutliers)
  {
    throw std::invalid_argument(
            "gate full-observation outlier hysteresis exceeds the hard cap");
  }
  if (!tracker_numeric_environment_supported()) {
    throw std::runtime_error(
            "gate tracker requires strict binary64 round-to-nearest with gradual underflow");
  }
}

GateTrackSnapshot GateTrackManager::update(const GateObservationBatch & batch)
{
  if (!tracker_numeric_environment_supported()) {
    throw std::runtime_error(
            "gate tracker floating-point environment changed to an unsupported profile");
  }
  if (batch.target_tracker_source_instance !=
    provenance_.tracker_source_instance)
  {
    throw std::invalid_argument(
            "gate observation batch targets a different tracker source instance");
  }
  if (batch.world_frame_epoch != provenance_.world_frame_epoch) {
    throw std::invalid_argument(
            "gate observation batch world-frame epoch does not match tracker");
  }
  if (batch.monotonic_clock_epoch != provenance_.monotonic_clock_epoch) {
    throw std::invalid_argument(
            "gate observation batch monotonic-clock epoch does not match tracker");
  }
  if (!std::isfinite(batch.snapshot_time_s)) {
    throw std::invalid_argument("gate track snapshot time must be finite");
  }
  if (batch.observations.size() > config_.maximum_observations_per_batch) {
    throw std::length_error("gate observation batch exceeds configured resource limit");
  }
  if (clock_epoch_compromised_) {
    throw std::runtime_error(
            "gate tracker clock epoch is compromised and requires reset");
  }
  if (has_last_update_time_ && batch.snapshot_time_s < last_update_time_s_) {
    clock_epoch_compromised_ = true;
    throw std::invalid_argument(
            "gate tracker update time regressed within one monotonic-clock epoch");
  }
  if (batch_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    throw std::overflow_error("gate track batch revision exhausted");
  }

  // Run the complete update against a deep working copy. Snapshot allocation
  // is also completed before the no-throw state swap, providing the strong
  // exception guarantee for input, allocation, and arithmetic failures.
  GateTrackManager working{*this};
  GateTrackUpdateDiagnostics diagnostics =
    working.update_in_place(batch.observations, batch.snapshot_time_s);
  const std::uint64_t next_batch_revision = batch_revision_ + 1U;
  diagnostics.tracker_source_instance = provenance_.tracker_source_instance;
  diagnostics.world_frame_epoch = provenance_.world_frame_epoch;
  diagnostics.monotonic_clock_epoch = provenance_.monotonic_clock_epoch;
  diagnostics.batch_revision = next_batch_revision;
  diagnostics.snapshot_time_s = batch.snapshot_time_s;
  GateTrackSnapshot snapshot{
    provenance_.tracker_source_instance, provenance_.world_frame_epoch,
    provenance_.monotonic_clock_epoch, next_batch_revision,
    batch.snapshot_time_s,
    working.tracks_};

  tracks_.swap(working.tracks_);
  stability_windows_.swap(working.stability_windows_);
  next_track_id_ = working.next_track_id_;
  batch_revision_ = next_batch_revision;
  last_update_time_s_ = batch.snapshot_time_s;
  has_last_update_time_ = true;
  last_successful_update_diagnostics_ = diagnostics;
  return snapshot;
}

GateTrackUpdateDiagnostics
GateTrackManager::last_successful_update_diagnostics() const noexcept
{
  return last_successful_update_diagnostics_;
}

void GateTrackManager::reset_for_new_monotonic_clock_epoch(
  const std::uint64_t new_epoch)
{
  if (new_epoch <= provenance_.monotonic_clock_epoch) {
    throw std::invalid_argument(
            "new gate tracker monotonic-clock epoch must strictly increase");
  }
  tracks_.clear();
  stability_windows_.clear();
  last_update_time_s_ = 0.0;
  has_last_update_time_ = false;
  clock_epoch_compromised_ = false;
  provenance_.monotonic_clock_epoch = new_epoch;
}

GateTrackUpdateDiagnostics GateTrackManager::update_in_place(
  const std::vector<GateObservation> & observations, const double now_s)
{
  GateTrackUpdateDiagnostics diagnostics{};
  diagnostics.input_observation_count =
    bounded_observation_diagnostic_count(observations.size());
  std::size_t pruned_track_count = prune_expired(now_s);

  std::vector<GateObservation> canonical_observations;
  canonical_observations.reserve(observations.size());
  for (const auto & observation : observations) {
    const long double age_s =
      static_cast<long double>(now_s) -
      static_cast<long double>(observation.stamp_s);
    GateObservation canonical = observation;
    double normalization_rounding_angle_rad = 0.0;
    if (valid_observation_fields(observation) &&
      canonical_plane_axis(
        observation.normal, canonical.normal,
        normalization_rounding_angle_rad) &&
      std::isfinite(age_s) && age_s >= 0.0L &&
      age_s <= static_cast<long double>(config_.max_age_s))
    {
      canonical.normal_angle_uncertainty_rad = nonnegative_sum_upper(
        observation.normal_angle_uncertainty_rad,
        normalization_rounding_angle_rad);
      canonical_observations.push_back(canonical);
    }
  }
  std::sort(
    canonical_observations.begin(), canonical_observations.end(),
    [](const GateObservation & left, const GateObservation & right) {
      return observation_key(left) < observation_key(right);
    });
  diagnostics.valid_observation_count = bounded_observation_diagnostic_count(
    canonical_observations.size());
  diagnostics.invalid_observation_count = bounded_observation_diagnostic_count(
    observations.size() - canonical_observations.size());

  std::vector<AssociationCandidate> candidates;
  std::vector<bool> observation_superseded(canonical_observations.size(), false);
  for (std::size_t canonical_index = 0U;
    canonical_index < canonical_observations.size(); ++canonical_index)
  {
    const auto & observation = canonical_observations[canonical_index];
    for (std::size_t track_index = 0U; track_index < tracks_.size(); ++track_index) {
      const auto & track = tracks_[track_index];
      const double distance = center_distance_upper(
        track.center, observation.center);
      const double possible_separation = possible_center_separation_lower(
        track.center, track.center_error_radius_m,
        observation.center, observation.center_uncertainty_m);
      if (possible_separation > config_.association_distance_m) {
        continue;
      }
      if (observation.stamp_s <= track.last_seen_s) {
        observation_superseded[canonical_index] = true;
        continue;
      }
      const double worst_case_separation = nonnegative_sum_upper(
        nonnegative_sum_upper(
          distance, track.center_error_radius_m),
        observation.center_uncertainty_m);
      candidates.push_back(
        {distance, worst_case_separation <= config_.association_distance_m,
          track_index, canonical_index});
    }
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [this](const AssociationCandidate & left, const AssociationCandidate & right) {
      return std::tuple{
        left.distance_m, tracks_[left.track_index].id,
        left.canonical_observation_index} <
      std::tuple{
        right.distance_m, tracks_[right.track_index].id,
        right.canonical_observation_index};
    });

  std::vector<std::size_t> track_degree(tracks_.size(), 0U);
  std::vector<std::size_t> observation_degree(canonical_observations.size(), 0U);
  for (const auto & candidate : candidates) {
    ++track_degree[candidate.track_index];
    ++observation_degree[candidate.canonical_observation_index];
  }
  std::vector<bool> ambiguous_track(tracks_.size(), false);
  std::vector<bool> ambiguous_observation(canonical_observations.size(), false);
  for (const auto & candidate : candidates) {
    if (!candidate.certainly_within_radius) {
      ambiguous_track[candidate.track_index] = true;
      ambiguous_observation[candidate.canonical_observation_index] = true;
    }
  }
  for (std::size_t index = 0U; index < track_degree.size(); ++index) {
    ambiguous_track[index] = ambiguous_track[index] || track_degree[index] > 1U;
  }
  for (std::size_t index = 0U; index < observation_degree.size(); ++index) {
    ambiguous_observation[index] =
      ambiguous_observation[index] || observation_degree[index] > 1U;
  }
  bool ambiguity_expanded = true;
  while (ambiguity_expanded) {
    ambiguity_expanded = false;
    for (const auto & candidate : candidates) {
      if (ambiguous_track[candidate.track_index] ||
        ambiguous_observation[candidate.canonical_observation_index])
      {
        if (!ambiguous_track[candidate.track_index]) {
          ambiguous_track[candidate.track_index] = true;
          ambiguity_expanded = true;
        }
        if (!ambiguous_observation[candidate.canonical_observation_index]) {
          ambiguous_observation[candidate.canonical_observation_index] = true;
          ambiguity_expanded = true;
        }
      }
    }
  }
  std::size_t ambiguous_track_count = 0U;
  for (const bool is_ambiguous : ambiguous_track) {
    if (is_ambiguous) {
      ++ambiguous_track_count;
    }
  }
  diagnostics.ambiguous_track_count =
    bounded_track_diagnostic_count(ambiguous_track_count);

  const auto bump_geometry_revision = [](GateTrack & track) {
      if (track.geometry_revision == std::numeric_limits<std::uint64_t>::max()) {
        throw std::overflow_error("gate geometry revision exhausted");
      }
      ++track.geometry_revision;
    };
  const auto clear_geometry_authority = [this, &bump_geometry_revision](
    const std::size_t track_index) {
      auto & track = tracks_[track_index];
      auto & window = stability_windows_[track_index];
      window.consecutive_full_samples.clear();
      window.consecutive_full_outlier_count = 0U;
      track.confirmed = false;
      track.geometry_held_from_prior_full_observation = false;
      bump_geometry_revision(track);
    };
  for (std::size_t index = 0U; index < ambiguous_track.size(); ++index) {
    if (ambiguous_track[index]) {
      clear_geometry_authority(index);
    }
  }

  const auto update_track = [this, &bump_geometry_revision](
    const std::size_t track_index, const GateObservation & observation) {
      auto & track = tracks_[track_index];
      auto & window = stability_windows_[track_index];
      if (window.identity_anchor_set && !window.identity_authority_revoked) {
        const auto & anchor = window.identity_anchor;
        const double anchor_center_deviation = nonnegative_sum_upper(
          nonnegative_sum_upper(
            center_distance_upper(anchor.center, observation.center),
            anchor.center_uncertainty_m),
          observation.center_uncertainty_m);
        const double anchor_normal_deviation = nonnegative_sum_upper(
          nonnegative_sum_upper(
            sign_invariant_plane_angle_upper(
              anchor.plane_axis, observation.normal),
            anchor.normal_angle_uncertainty_rad),
          observation.normal_angle_uncertainty_rad);
        if (!std::isfinite(anchor_center_deviation) ||
          !std::isfinite(anchor_normal_deviation) ||
          anchor_center_deviation >
          config_.maximum_identity_center_deviation_m ||
          anchor_normal_deviation >
          config_.maximum_identity_normal_angle_rad)
        {
          window.identity_authority_revoked = true;
          window.consecutive_full_samples.clear();
        }
      }
      track.last_observation_partial = observation.partial;
      track.last_seen_s = observation.stamp_s;
      ++track.observation_count;

      const double partial_center_deviation = nonnegative_sum_upper(
        nonnegative_sum_upper(
          center_distance_upper(track.center, observation.center),
          track.center_error_radius_m),
        observation.center_uncertainty_m);
      const double partial_normal_deviation = nonnegative_sum_upper(
        nonnegative_sum_upper(
          sign_invariant_plane_angle_upper(track.normal, observation.normal),
          track.normal_angle_error_rad),
        observation.normal_angle_uncertainty_rad);
      const bool consistent_partial_continuation = observation.partial &&
        !window.identity_authority_revoked &&
        !window.consecutive_full_samples.empty() &&
        std::isfinite(partial_center_deviation) &&
        std::isfinite(partial_normal_deviation) &&
        partial_center_deviation <=
        config_.maximum_stable_center_deviation_m &&
        partial_normal_deviation <=
        config_.maximum_stable_normal_angle_rad;
      if (consistent_partial_continuation) {
        // A close-range crop can observe only part of a static gate. Preserve
        // the last full-frame geometry and its accumulated evidence: the
        // partial estimate is useful for identity continuity but is not
        // allowed to redefine planning geometry or contribute a confirmation.
        bump_geometry_revision(track);
        return;
      }
      if (observation.partial) {
        track.shape = observation.shape;
        track.center = observation.center;
        track.normal = observation.normal;
        track.quality = observation.quality;
        window.consecutive_full_samples.clear();
        window.consecutive_full_outlier_count = 0U;
        track.confirmed = false;
        track.geometry_held_from_prior_full_observation = false;
        track.center_error_radius_m = nonnegative_sum_upper(
          0.0, observation.center_uncertainty_m);
        track.normal_angle_error_rad = nonnegative_sum_upper(
          0.0, observation.normal_angle_uncertainty_rad);
        bump_geometry_revision(track);
        return;
      }

      ++track.full_observation_count;
      const GeometrySample latest_sample{
        observation.center, observation.normal,
        observation.center_uncertainty_m,
        observation.normal_angle_uncertainty_rad};
      bool prospective_pairwise_stable = true;
      const std::size_t retained_begin =
        window.consecutive_full_samples.size() >=
        config_.confirmations_required ? 1U : 0U;
      for (std::size_t index = retained_begin;
        index < window.consecutive_full_samples.size(); ++index)
      {
        const auto & prior = window.consecutive_full_samples[index];
        const double center_deviation = nonnegative_sum_upper(
          nonnegative_sum_upper(
            center_distance_upper(prior.center, latest_sample.center),
            prior.center_uncertainty_m),
          latest_sample.center_uncertainty_m);
        const double normal_deviation = nonnegative_sum_upper(
          nonnegative_sum_upper(
            sign_invariant_plane_angle_upper(
              prior.plane_axis, latest_sample.plane_axis),
            prior.normal_angle_uncertainty_rad),
          latest_sample.normal_angle_uncertainty_rad);
        prospective_pairwise_stable = prospective_pairwise_stable &&
          std::isfinite(center_deviation) &&
          std::isfinite(normal_deviation) &&
          center_deviation <= config_.maximum_stable_center_deviation_m &&
          normal_deviation <= config_.maximum_stable_normal_angle_rad;
      }
      if (!prospective_pairwise_stable && track.confirmed &&
        !window.identity_authority_revoked &&
        window.consecutive_full_outlier_count <
        config_.maximum_consecutive_full_outliers)
      {
        // Keep the last fully confirmed geometry for one explicitly bounded
        // close-range glitch. The outlier never enters the stability window,
        // and the selector exposes it only to an already locked incremental
        // target. A second outlier or any identity-anchor violation follows
        // the normal revocation path below.
        ++window.consecutive_full_outlier_count;
        track.geometry_held_from_prior_full_observation = true;
        bump_geometry_revision(track);
        return;
      }

      window.consecutive_full_outlier_count = 0U;
      track.geometry_held_from_prior_full_observation = false;
      track.shape = observation.shape;
      track.center = observation.center;
      track.normal = observation.normal;
      track.quality = observation.quality;
      window.consecutive_full_samples.push_back(
        latest_sample);
      if (window.consecutive_full_samples.size() >
        config_.confirmations_required)
      {
        window.consecutive_full_samples.erase(
          window.consecutive_full_samples.begin());
      }

      double center_radius = 0.0;
      double normal_radius = 0.0;
      double maximum_pairwise_center_deviation = 0.0;
      double maximum_pairwise_normal_angle = 0.0;
      for (std::size_t left = 0U;
        left < window.consecutive_full_samples.size(); ++left)
      {
        const auto & left_sample = window.consecutive_full_samples[left];
        center_radius = std::max(
          center_radius,
          nonnegative_sum_upper(
            center_distance_upper(track.center, left_sample.center),
            left_sample.center_uncertainty_m));
        normal_radius = std::max(
          normal_radius,
          nonnegative_sum_upper(
            sign_invariant_plane_angle_upper(
              track.normal, left_sample.plane_axis),
            left_sample.normal_angle_uncertainty_rad));
        for (std::size_t right = left + 1U;
          right < window.consecutive_full_samples.size(); ++right)
        {
          const auto & right_sample = window.consecutive_full_samples[right];
          maximum_pairwise_center_deviation = std::max(
            maximum_pairwise_center_deviation,
            nonnegative_sum_upper(
              nonnegative_sum_upper(
                center_distance_upper(left_sample.center, right_sample.center),
                left_sample.center_uncertainty_m),
              right_sample.center_uncertainty_m));
          maximum_pairwise_normal_angle = std::max(
            maximum_pairwise_normal_angle,
            nonnegative_sum_upper(
              nonnegative_sum_upper(
                sign_invariant_plane_angle_upper(
                  left_sample.plane_axis,
                  right_sample.plane_axis),
                left_sample.normal_angle_uncertainty_rad),
              right_sample.normal_angle_uncertainty_rad));
        }
      }
      const bool pairwise_stable =
        maximum_pairwise_center_deviation <=
        config_.maximum_stable_center_deviation_m &&
        maximum_pairwise_normal_angle <=
        config_.maximum_stable_normal_angle_rad;
      if (!pairwise_stable) {
        const GeometrySample latest_sample =
          window.consecutive_full_samples.back();
        window.consecutive_full_samples.clear();
        window.consecutive_full_samples.push_back(latest_sample);
        center_radius = nonnegative_sum_upper(
          0.0, latest_sample.center_uncertainty_m);
        normal_radius = nonnegative_sum_upper(
          0.0, latest_sample.normal_angle_uncertainty_rad);
      }
      track.center_error_radius_m = center_radius;
      track.normal_angle_error_rad = normal_radius;
      const bool stable_geometry_authority =
        window.consecutive_full_samples.size() == config_.confirmations_required &&
        std::isfinite(center_radius) && std::isfinite(normal_radius) &&
        center_radius <= config_.maximum_stable_center_deviation_m &&
        normal_radius <= config_.maximum_stable_normal_angle_rad &&
        pairwise_stable;
      if (!window.identity_anchor_set && !window.identity_authority_revoked &&
        stable_geometry_authority)
      {
        const auto & candidate_anchor =
          window.consecutive_full_samples.back();
        const double repeated_center_uncertainty = nonnegative_sum_upper(
          candidate_anchor.center_uncertainty_m,
          candidate_anchor.center_uncertainty_m);
        const double repeated_normal_uncertainty = nonnegative_sum_upper(
          candidate_anchor.normal_angle_uncertainty_rad,
          candidate_anchor.normal_angle_uncertainty_rad);
        if (repeated_center_uncertainty <=
          config_.maximum_identity_center_deviation_m &&
          repeated_normal_uncertainty <=
          config_.maximum_identity_normal_angle_rad)
        {
          // Provisional tracks have no planning authority. Seal the permanent
          // non-rolling identity anchor only after a stable full-observation
          // window exists, so a noisy first estimate cannot poison an
          // otherwise converging physical gate. Once sealed, any later bound
          // violation still revokes this ID permanently.
          window.identity_anchor = candidate_anchor;
          window.identity_anchor_set = true;
        }
      }
      track.confirmed = window.identity_anchor_set &&
        !window.identity_authority_revoked && stable_geometry_authority;
      bump_geometry_revision(track);
    };

  std::vector<bool> track_assigned(tracks_.size(), false);
  std::vector<bool> observation_assigned(canonical_observations.size(), false);
  std::size_t associated_observation_count = 0U;
  for (const auto & candidate : candidates) {
    if (ambiguous_track[candidate.track_index] ||
      ambiguous_observation[candidate.canonical_observation_index] ||
      track_assigned[candidate.track_index] ||
      observation_assigned[candidate.canonical_observation_index])
    {
      continue;
    }

    const auto & observation =
      canonical_observations[candidate.canonical_observation_index];
    track_assigned[candidate.track_index] = true;
    observation_assigned[candidate.canonical_observation_index] = true;
    update_track(candidate.track_index, observation);
    ++associated_observation_count;
  }

  std::vector<bool> suppress_new_track = ambiguous_observation;
  for (std::size_t left = 0U; left < canonical_observations.size(); ++left) {
    if (observation_assigned[left] || observation_superseded[left] ||
      canonical_observations[left].partial)
    {
      continue;
    }
    for (std::size_t right = left + 1U;
      right < canonical_observations.size(); ++right)
    {
      if (observation_assigned[right] || observation_superseded[right] ||
        canonical_observations[right].partial)
      {
        continue;
      }
      const double possible_separation = possible_center_separation_lower(
        canonical_observations[left].center,
        canonical_observations[left].center_uncertainty_m,
        canonical_observations[right].center,
        canonical_observations[right].center_uncertainty_m);
      if (possible_separation <= config_.association_distance_m) {
        suppress_new_track[left] = true;
        suppress_new_track[right] = true;
      }
    }
  }

  std::size_t created_track_count = 0U;
  std::size_t ambiguous_observation_count = 0U;
  std::size_t superseded_observation_count = 0U;
  std::size_t unassociated_partial_observation_count = 0U;
  for (std::size_t canonical_index = 0U;
    canonical_index < canonical_observations.size(); ++canonical_index)
  {
    if (observation_assigned[canonical_index]) {
      continue;
    }
    if (suppress_new_track[canonical_index]) {
      ++ambiguous_observation_count;
      continue;
    }
    if (observation_superseded[canonical_index]) {
      ++superseded_observation_count;
      continue;
    }
    const auto & observation = canonical_observations[canonical_index];
    if (observation.partial) {
      ++unassociated_partial_observation_count;
      continue;
    }
    if (tracks_.size() >= config_.maximum_live_tracks) {
      throw std::length_error("gate live tracks exceed configured resource limit");
    }
    if (next_track_id_ == 0U) {
      throw std::overflow_error("gate track identity exhausted");
    }
    GateTrack track{};
    track.id = next_track_id_;
    track.shape = observation.shape;
    track.center = observation.center;
    track.normal = observation.normal;
    track.quality = observation.quality;
    track.last_observation_partial = false;
    track.last_seen_s = observation.stamp_s;
    track.observation_count = 1U;
    track.full_observation_count = 1U;
    track.center_error_radius_m = nonnegative_sum_upper(
      0.0, observation.center_uncertainty_m);
    track.normal_angle_error_rad = nonnegative_sum_upper(
      0.0, observation.normal_angle_uncertainty_rad);
    const bool identity_anchor_informative =
      track.center_error_radius_m <=
      config_.maximum_identity_center_deviation_m &&
      track.normal_angle_error_rad <=
      config_.maximum_identity_normal_angle_rad;
    track.confirmed = config_.confirmations_required == 1U &&
      identity_anchor_informative &&
      track.center_error_radius_m <=
      config_.maximum_stable_center_deviation_m &&
      track.normal_angle_error_rad <=
      config_.maximum_stable_normal_angle_rad;
    track.geometry_revision = 1U;
    track.geometry_held_from_prior_full_observation = false;
    StabilityWindow window;
    // Complete every potentially allocating preparation before changing either
    // parallel container. The reserved sample capacity also keeps later
    // bounded window updates allocation-free, so an allocation failure cannot
    // leave tracks_ and stability_windows_ with different sizes.
    window.consecutive_full_samples.reserve(config_.confirmations_required);
    window.consecutive_full_samples.push_back(
      {observation.center, observation.normal,
        observation.center_uncertainty_m,
        observation.normal_angle_uncertainty_rad});
    if (track.confirmed) {
      window.identity_anchor = window.consecutive_full_samples.front();
      window.identity_anchor_set = true;
    }
    window.identity_authority_revoked = false;
    window.consecutive_full_outlier_count = 0U;
    if (tracks_.size() == tracks_.max_size() ||
      stability_windows_.size() == stability_windows_.max_size())
    {
      throw std::length_error("gate track storage exhausted");
    }
    tracks_.reserve(tracks_.size() + 1U);
    stability_windows_.reserve(stability_windows_.size() + 1U);
    tracks_.push_back(track);
    stability_windows_.push_back(std::move(window));
    ++next_track_id_;
    ++created_track_count;
  }

  pruned_track_count += prune_expired(now_s);
  const std::size_t invalid_observation_count =
    observations.size() - canonical_observations.size();
  const std::size_t discarded_observation_count =
    invalid_observation_count + ambiguous_observation_count +
    superseded_observation_count + unassociated_partial_observation_count;
  diagnostics.associated_observation_count =
    bounded_observation_diagnostic_count(associated_observation_count);
  diagnostics.created_track_count =
    bounded_observation_diagnostic_count(created_track_count);
  diagnostics.ambiguous_observation_count =
    bounded_observation_diagnostic_count(ambiguous_observation_count);
  diagnostics.superseded_observation_count =
    bounded_observation_diagnostic_count(superseded_observation_count);
  diagnostics.unassociated_partial_observation_count =
    bounded_observation_diagnostic_count(
    unassociated_partial_observation_count);
  diagnostics.discarded_observation_count =
    bounded_observation_diagnostic_count(discarded_observation_count);
  diagnostics.pruned_track_count =
    bounded_track_diagnostic_count(pruned_track_count);
  diagnostics.live_track_count_after_update =
    bounded_track_diagnostic_count(tracks_.size());
  return diagnostics;
}

const std::vector<GateTrack> &
GateTrackManager::unsafe_tracks_for_diagnostics() const noexcept
{
  return tracks_;
}

std::size_t GateTrackManager::prune_expired(const double now_s)
{
  const std::size_t tracks_before_prune = tracks_.size();
  for (std::size_t index = tracks_.size(); index > 0U; --index) {
    const std::size_t track_index = index - 1U;
    const long double age_s =
      static_cast<long double>(now_s) -
      static_cast<long double>(tracks_[track_index].last_seen_s);
    if (age_s > static_cast<long double>(config_.max_age_s)) {
      tracks_.erase(tracks_.begin() + static_cast<std::ptrdiff_t>(track_index));
      stability_windows_.erase(
        stability_windows_.begin() + static_cast<std::ptrdiff_t>(track_index));
    }
  }
  return tracks_before_prune - tracks_.size();
}

}  // namespace racing_planning
