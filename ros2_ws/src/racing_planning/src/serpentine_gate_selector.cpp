#include "racing_planning/serpentine_gate_selector.hpp"

#include <algorithm>
#include <cfloat>
#include <cfenv>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

#if defined(__SSE__)
#include <xmmintrin.h>
#endif

namespace racing_planning
{
namespace
{

constexpr std::size_t kHardMaximumCandidateTracks = 64U;
constexpr std::size_t kHardMaximumHypotheses = 16384U;
constexpr std::size_t kHardMaximumCourseGateSlots = 64U;

#if defined(__FAST_MATH__)
constexpr bool kSelectorCompiledWithFastMath = true;
#else
constexpr bool kSelectorCompiledWithFastMath = false;
#endif

#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0
constexpr bool kSelectorCompiledWithFiniteMathOnly = true;
#else
constexpr bool kSelectorCompiledWithFiniteMathOnly = false;
#endif

#if defined(RACING_PLANNING_STRICT_FP_SELECTOR) && \
  RACING_PLANNING_STRICT_FP_SELECTOR == 1
constexpr bool kSelectorBuiltWithConfiguredStrictFpFlags = true;
#else
constexpr bool kSelectorBuiltWithConfiguredStrictFpFlags = false;
#endif

#if defined(__SSE__) && (defined(__i386__) || defined(__x86_64__)) && \
  (defined(__GNUC__) || defined(__clang__))
constexpr bool kSelectorCanInspectFloatingPointControls = true;
#else
constexpr bool kSelectorCanInspectFloatingPointControls = false;
#endif

constexpr bool kSupportedSelectorCompileProfile =
  kSelectorBuiltWithConfiguredStrictFpFlags &&
  !kSelectorCompiledWithFastMath &&
  !kSelectorCompiledWithFiniteMathOnly &&
  std::numeric_limits<double>::is_iec559 &&
  std::numeric_limits<long double>::radix == 2 &&
  std::numeric_limits<long double>::digits >= 64 &&
  std::numeric_limits<long double>::max_exponent >
  std::numeric_limits<double>::max_exponent &&
  FLT_EVAL_METHOD == 0 && kSelectorCanInspectFloatingPointControls;

bool selector_numeric_environment_supported() noexcept
{
  if (!kSupportedSelectorCompileProfile || std::fegetround() != FE_TONEAREST) {
    return false;
  }
#if defined(__SSE__) && (defined(__i386__) || defined(__x86_64__)) && \
  (defined(__GNUC__) || defined(__clang__))
  constexpr unsigned int kDenormalsAreZeroMask = 1U << 6U;
  constexpr unsigned int kSseRoundingControlMask = 3U << 13U;
  constexpr unsigned int kFlushToZeroMask = 1U << 15U;
  const unsigned int control_status = _mm_getcsr();
  if ((control_status &
    (kDenormalsAreZeroMask | kSseRoundingControlMask | kFlushToZeroMask)) != 0U)
  {
    return false;
  }
  unsigned short x87_control_word = 0U;
  __asm__ volatile ("fnstcw %0" : "=m" (x87_control_word));
  constexpr unsigned short kX87PrecisionControlMask = 3U << 8U;
  constexpr unsigned short kX87ExtendedPrecision = 3U << 8U;
  constexpr unsigned short kX87RoundingControlMask = 3U << 10U;
  if ((x87_control_word & kX87PrecisionControlMask) != kX87ExtendedPrecision ||
    (x87_control_word & kX87RoundingControlMask) != 0U)
  {
    return false;
  }
#endif
  return true;
}

bool finite(const double value)
{
  return std::isfinite(value);
}

template<std::size_t Size>
bool finite_array(const std::array<double, Size> & values)
{
  return std::all_of(values.begin(), values.end(), finite);
}

long double next_down(const long double value) noexcept
{
  return std::nextafter(value, -std::numeric_limits<long double>::infinity());
}

long double next_up(const long double value) noexcept
{
  return std::nextafter(value, std::numeric_limits<long double>::infinity());
}

struct Interval
{
  long double lower{0.0L};
  long double upper{0.0L};
};

bool valid_interval(const Interval value) noexcept
{
  return std::isfinite(value.lower) && std::isfinite(value.upper) &&
         value.lower <= value.upper;
}

bool is_point(const Interval value) noexcept
{
  return value.lower == value.upper;
}

Interval add_outward(const Interval left, const Interval right)
{
  if (is_point(left) && left.lower == 0.0L) {
    return right;
  }
  if (is_point(right) && right.lower == 0.0L) {
    return left;
  }
  return {
    next_down(left.lower + right.lower),
    next_up(left.upper + right.upper)};
}

Interval subtract_outward(const Interval left, const Interval right)
{
  if (is_point(right) && right.lower == 0.0L) {
    return left;
  }
  if (is_point(left) && is_point(right) && left.lower == right.lower) {
    return {};
  }
  return {
    next_down(left.lower - right.upper),
    next_up(left.upper - right.lower)};
}

Interval multiply_points_outward(
  const long double left, const long double right)
{
  if (left == 0.0L || right == 0.0L) {
    return {};
  }
  if (left == 1.0L) {
    return {right, right};
  }
  if (right == 1.0L) {
    return {left, left};
  }
  if (left == -1.0L) {
    return {-right, -right};
  }
  if (right == -1.0L) {
    return {-left, -left};
  }
  const long double product = left * right;
  return {next_down(product), next_up(product)};
}

Interval dot_xy_outward(
  const std::array<double, 2> & point,
  const std::array<long double, 2> & axis)
{
  return add_outward(
    multiply_points_outward(static_cast<long double>(point[0]), axis[0]),
    multiply_points_outward(static_cast<long double>(point[1]), axis[1]));
}

Interval dot_xy_outward(
  const std::array<double, 3> & point,
  const std::array<long double, 2> & axis)
{
  return add_outward(
    multiply_points_outward(static_cast<long double>(point[0]), axis[0]),
    multiply_points_outward(static_cast<long double>(point[1]), axis[1]));
}

long double nonnegative_sum_upper(
  const long double left, const long double right)
{
  if (left == 0.0L) {
    return right;
  }
  if (right == 0.0L) {
    return left;
  }
  return next_up(left + right);
}

long double nonnegative_product_upper(
  const long double left, const long double right)
{
  if (left == 0.0L || right == 0.0L) {
    return 0.0L;
  }
  return next_up(left * right);
}

long double conservative_deadline_lower(
  const double start_s, const double duration_s) noexcept
{
  if (duration_s == 0.0) {
    return static_cast<long double>(start_s);
  }
  const long double deadline =
    static_cast<long double>(start_s) + static_cast<long double>(duration_s);
  if (!std::isfinite(deadline)) {
    return -std::numeric_limits<long double>::infinity();
  }
  return next_down(deadline);
}

long double absolute_difference_lower(const double left, const double right)
{
  if (left == right) {
    return 0.0L;
  }
  const long double difference = static_cast<long double>(left) -
    static_cast<long double>(right);
  return std::max(0.0L, next_down(std::abs(difference)));
}

long double absolute_difference_upper(const double left, const double right)
{
  if (left == right) {
    return 0.0L;
  }
  const long double difference = static_cast<long double>(left) -
    static_cast<long double>(right);
  return next_up(std::abs(difference));
}

long double distance_xy_lower(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  return std::max(
    absolute_difference_lower(left[0], right[0]),
    absolute_difference_lower(left[1], right[1]));
}

long double distance_xyz_lower(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  return std::max(
      {
        absolute_difference_lower(left[0], right[0]),
        absolute_difference_lower(left[1], right[1]),
        absolute_difference_lower(left[2], right[2])});
}

long double distance_xyz_upper(
  const std::array<double, 3> & left, const std::array<double, 3> & right)
{
  return nonnegative_sum_upper(
    nonnegative_sum_upper(
      absolute_difference_upper(left[0], right[0]),
      absolute_difference_upper(left[1], right[1])),
    absolute_difference_upper(left[2], right[2]));
}

Interval expand_outward(
  const Interval value, const long double radius,
  const long double axis_norm_upper)
{
  const long double projection_error =
    nonnegative_product_upper(radius, axis_norm_upper);
  if (projection_error == 0.0L) {
    return value;
  }
  return {
    next_down(value.lower - projection_error),
    next_up(value.upper + projection_error)};
}

long double absolute_upper(const Interval value) noexcept
{
  return std::max(std::abs(value.lower), std::abs(value.upper));
}

long double horizontal_distance_upper(
  const std::array<double, 2> & left,
  const std::array<double, 3> & right,
  const long double combined_error_radius)
{
  const long double nominal_upper = nonnegative_sum_upper(
    absolute_difference_upper(right[0], left[0]),
    absolute_difference_upper(right[1], left[1]));
  return nonnegative_sum_upper(nominal_upper, combined_error_radius);
}

bool rebind_is_possible(
  const std::array<double, 3> & locked_center, const GateTrack & track,
  const double locked_center_error_radius_m, const double rebind_radius_m)
{
  const long double nominal_distance_lower = distance_xyz_lower(
    locked_center, track.center);
  const long double combined_error = nonnegative_sum_upper(
    static_cast<long double>(locked_center_error_radius_m),
    static_cast<long double>(track.center_error_radius_m));
  const long double possible_reach = nonnegative_sum_upper(
    static_cast<long double>(rebind_radius_m), combined_error);
  return std::isfinite(nominal_distance_lower) &&
         std::isfinite(possible_reach) &&
         nominal_distance_lower <= possible_reach;
}

bool rebind_is_certainly_compatible(
  const std::array<double, 3> & locked_center, const GateTrack & track,
  const double locked_center_error_radius_m, const double rebind_radius_m)
{
  const long double nominal_distance_upper = distance_xyz_upper(
    locked_center, track.center);
  const long double combined_error = nonnegative_sum_upper(
    static_cast<long double>(locked_center_error_radius_m),
    static_cast<long double>(track.center_error_radius_m));
  const long double worst_case_distance = nonnegative_sum_upper(
    nominal_distance_upper, combined_error);
  return std::isfinite(worst_case_distance) &&
         worst_case_distance <= static_cast<long double>(rebind_radius_m);
}

struct ProjectedTrack
{
  const GateTrack * track{nullptr};
  Interval along_world_m{};
  Interval lateral_world_m{};
  Interval along_from_anchor_m{};
  long double nominal_along_world_m{0.0L};
};

struct LegHypothesis
{
  std::vector<ProjectedTrack> ordered{};
  Interval feasible_row_center_m{};
  int inferred_sweep_lateral_sign{0};
};

std::uint32_t diagnostic_count(const std::size_t value) noexcept
{
  return value > std::numeric_limits<std::uint32_t>::max() ?
         std::numeric_limits<std::uint32_t>::max() :
         static_cast<std::uint32_t>(value);
}

SerpentineSelection diagnostic_selection(
  const SerpentineSelectionStatus status,
  const SerpentineSelectionReason reason,
  const SerpentineSelectionDiagnostics diagnostics = {}) noexcept
{
  return {status, std::nullopt, reason, diagnostics};
}

}  // namespace

std::uint64_t OrderedFreshGatePrefix::tracker_source_instance() const noexcept
{
  return tracker_source_instance_;
}

std::uint64_t OrderedFreshGatePrefix::world_frame_epoch() const noexcept
{
  return world_frame_epoch_;
}

std::uint64_t OrderedFreshGatePrefix::monotonic_clock_epoch() const noexcept
{
  return monotonic_clock_epoch_;
}

std::uint64_t OrderedFreshGatePrefix::batch_revision() const noexcept
{
  return batch_revision_;
}

double OrderedFreshGatePrefix::snapshot_time_s() const noexcept
{
  return snapshot_time_s_;
}

std::size_t OrderedFreshGatePrefix::completed_gate_count() const noexcept
{
  return completed_gate_count_;
}

std::size_t OrderedFreshGatePrefix::gate_count() const noexcept
{
  return gate_count_;
}

const std::array<
  SerpentineTarget,
  OrderedFreshGatePrefix::kMaximumGateCount> &
OrderedFreshGatePrefix::gates() const noexcept
{
  return gates_;
}

OrderedFreshGatePrefixStopReason
OrderedFreshGatePrefix::stop_reason() const noexcept
{
  return stop_reason_;
}

const std::optional<LogicalGateSlot> &
OrderedFreshGatePrefix::first_blocked_slot() const noexcept
{
  return first_blocked_slot_;
}

std::uint32_t OrderedFreshGatePrefix::possible_candidate_count() const noexcept
{
  return possible_candidate_count_;
}

std::uint32_t OrderedFreshGatePrefix::compatible_candidate_count() const noexcept
{
  return compatible_candidate_count_;
}

std::uint32_t OrderedFreshGatePrefix::cross_slot_conflict_count() const noexcept
{
  return cross_slot_conflict_count_;
}

SerpentineSelectionWithOrderedFreshGatePrefix::
SerpentineSelectionWithOrderedFreshGatePrefix(
  SerpentineSelection selection,
  std::optional<OrderedFreshGatePrefix> ordered_fresh_gate_prefix) noexcept
: selection_(std::move(selection)),
  ordered_fresh_gate_prefix_(std::move(ordered_fresh_gate_prefix))
{
}

const SerpentineSelection &
SerpentineSelectionWithOrderedFreshGatePrefix::selection() const noexcept
{
  return selection_;
}

const std::optional<OrderedFreshGatePrefix> &
SerpentineSelectionWithOrderedFreshGatePrefix::
ordered_fresh_gate_prefix() const noexcept
{
  return ordered_fresh_gate_prefix_;
}

SerpentineGateSelector::SerpentineGateSelector(
  SerpentineCourseConfig config, CourseFrame course_frame)
: config_(std::move(config)), course_frame_(course_frame),
  leg_anchor_(course_frame.start_position),
  leg_anchor_error_radius_m_(course_frame.start_position_error_radius_m)
{
  if (!selector_numeric_environment_supported()) {
    throw std::runtime_error(
            "serpentine selector requires strict extended-precision bounds");
  }
  const auto positive_finite = [](const double value) {
      return finite(value) && value > 0.0;
    };
  const auto nonnegative_finite = [](const double value) {
      return finite(value) && value >= 0.0;
    };

  if (config_.leg_gate_counts.empty() ||
    std::any_of(
      config_.leg_gate_counts.begin(), config_.leg_gate_counts.end(),
      [](const std::size_t count) {return count == 0U;}))
  {
    throw std::invalid_argument("leg_gate_counts must contain only positive counts");
  }
  if (config_.sweep_lateral_sign != -1 &&
    config_.sweep_lateral_sign != 0 &&
    config_.sweep_lateral_sign != 1)
  {
    throw std::invalid_argument("sweep_lateral_sign must be -1, 0, or 1");
  }
  resolved_sweep_lateral_sign_ = config_.sweep_lateral_sign;
  const auto largest_leg = *std::max_element(
    config_.leg_gate_counts.begin(), config_.leg_gate_counts.end());
  if (config_.maximum_candidate_tracks < largest_leg) {
    throw std::invalid_argument("maximum_candidate_tracks is smaller than a configured leg");
  }
  if (config_.maximum_candidate_tracks > kHardMaximumCandidateTracks ||
    config_.maximum_hypotheses == 0U ||
    config_.maximum_hypotheses > kHardMaximumHypotheses ||
    config_.maximum_track_aliases_per_slot == 0U ||
    config_.maximum_track_aliases_per_slot >
    kHardMaximumTrackAliasesPerSlot ||
    config_.maximum_retired_tracker_source_instances == 0U ||
    config_.maximum_retired_tracker_source_instances >
    kHardMaximumRetiredTrackerSourceInstances)
  {
    throw std::invalid_argument("serpentine resource limit exceeds hard safety cap");
  }
  for (const std::size_t count : config_.leg_gate_counts) {
    if (count > kHardMaximumCourseGateSlots - configured_gate_count_) {
      throw std::invalid_argument(
              "configured course exceeds hard gate-slot cap");
    }
    configured_gate_count_ += count;
  }
  if (!nonnegative_finite(config_.minimum_track_quality) ||
    config_.minimum_track_quality > 1.0 ||
    !nonnegative_finite(config_.maximum_track_age_s) ||
    !positive_finite(config_.maximum_row_lateral_residual_m) ||
    !positive_finite(config_.minimum_gate_spacing_m) ||
    !positive_finite(config_.maximum_gate_spacing_m) ||
    config_.minimum_gate_spacing_m >= config_.maximum_gate_spacing_m ||
    !positive_finite(config_.maximum_initial_lateral_offset_m) ||
    !nonnegative_finite(config_.minimum_inter_leg_lateral_offset_m) ||
    !positive_finite(config_.maximum_inter_leg_lateral_offset_m) ||
    config_.minimum_inter_leg_lateral_offset_m >=
    config_.maximum_inter_leg_lateral_offset_m ||
    !positive_finite(config_.maximum_transition_distance_m) ||
    !nonnegative_finite(config_.maximum_first_gate_backward_m) ||
    !positive_finite(config_.maximum_leg_lateral_slope) ||
    !positive_finite(config_.target_rebind_radius_m) ||
    !positive_finite(config_.completed_exclusion_radius_m) ||
    config_.completed_exclusion_radius_m < config_.target_rebind_radius_m ||
    config_.target_rebind_radius_m >= config_.minimum_gate_spacing_m ||
    config_.completed_exclusion_radius_m >= config_.minimum_gate_spacing_m ||
    !finite_array(course_frame_.start_position) ||
    !finite(course_frame_.start_heading_rad) ||
    !nonnegative_finite(course_frame_.start_position_error_radius_m) ||
    course_frame_.expected_tracker_source_instance == 0U ||
    course_frame_.world_frame_epoch == 0U ||
    course_frame_.monotonic_clock_epoch == 0U)
  {
    throw std::invalid_argument("invalid serpentine course configuration");
  }
  if (config_.leg_gate_counts.size() > 1U &&
    (config_.maximum_initial_lateral_offset_m >=
    config_.minimum_inter_leg_lateral_offset_m ||
    config_.maximum_inter_leg_lateral_offset_m >=
    2.0 * config_.minimum_inter_leg_lateral_offset_m))
  {
    throw std::invalid_argument("leg corridor ranges overlap");
  }
  active_leg_plan_.reserve(largest_leg);
  retired_slots_.reserve(configured_gate_count_);
}

SerpentineSelection SerpentineGateSelector::select(
  const GateTrackSnapshot & snapshot) noexcept
{
  if (reset_required_) {
    return diagnostic_selection(
      SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::ResetLatched);
  }
  if (!selector_numeric_environment_supported()) {
    latch_reset_required();
    return diagnostic_selection(
      SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::NumericEnvironmentUnsupported);
  }
  if (!snapshot.valid()) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::InvalidInput,
      SerpentineSelectionReason::InvalidSnapshot);
  }
  if (snapshot.tracker_source_instance() !=
    course_frame_.expected_tracker_source_instance ||
    snapshot.world_frame_epoch() != course_frame_.world_frame_epoch ||
    snapshot.monotonic_clock_epoch() !=
    course_frame_.monotonic_clock_epoch)
  {
    latch_reset_required();
    return diagnostic_selection(
      SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::SnapshotProvenanceMismatch);
  }
  if (has_snapshot_cursor_ &&
    ((snapshot_floor_is_exclusive_ &&
    snapshot.batch_revision() <= last_snapshot_batch_revision_) ||
    snapshot.batch_revision() < last_snapshot_batch_revision_ ||
    snapshot.snapshot_time_s() < last_snapshot_time_s_ ||
    (snapshot.batch_revision() == last_snapshot_batch_revision_ &&
    snapshot.snapshot_time_s() != last_snapshot_time_s_)))
  {
    latch_reset_required();
    return diagnostic_selection(
      SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::SnapshotRollback);
  }
  has_snapshot_cursor_ = true;
  snapshot_floor_is_exclusive_ = false;
  last_snapshot_batch_revision_ = snapshot.batch_revision();
  last_snapshot_time_s_ = snapshot.snapshot_time_s();
  try {
    return select_tracks(snapshot.tracks(), snapshot.snapshot_time_s());
  } catch (...) {
    // This provenance-valid snapshot is already part of the anti-replay high
    // water. Mission state may be partially built, so only an explicit reset
    // may continue and the admitted revision is deliberately not rolled back.
    latch_reset_required();
    return diagnostic_selection(
      SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::InternalFailure);
  }
}

SerpentineSelectionWithOrderedFreshGatePrefix
SerpentineGateSelector::select_with_ordered_fresh_prefix(
  const GateTrackSnapshot & snapshot) noexcept
{
  auto selection = select(snapshot);
  if (selection.status != SerpentineSelectionStatus::TargetReady ||
    !selection.active_target.has_value())
  {
    return {std::move(selection), std::nullopt};
  }

  OrderedFreshGatePrefix prefix;
  prefix.tracker_source_instance_ = snapshot.tracker_source_instance();
  prefix.world_frame_epoch_ = snapshot.world_frame_epoch();
  prefix.monotonic_clock_epoch_ = snapshot.monotonic_clock_epoch();
  prefix.batch_revision_ = snapshot.batch_revision();
  prefix.snapshot_time_s_ = snapshot.snapshot_time_s();
  prefix.completed_gate_count_ = completed_gate_count_;
  prefix.gates_[0U] = *selection.active_target;
  prefix.gate_count_ = 1U;

  // The active leg was locked by select() from this immutable snapshot or an
  // earlier admitted one. Future entries are observational previews only: an
  // exact identity must still be fresh, uniquely possible, certainly inside
  // its acquisition enclosure, and disjoint from every other uncompleted slot.
  std::size_t plan_index = current_slot_index_ + 1U;
  for (;
    plan_index < active_leg_plan_.size() &&
    prefix.gate_count_ < OrderedFreshGatePrefix::kMaximumGateCount;
    ++plan_index)
  {
    const auto & planned = active_leg_plan_[plan_index];
    if (planned.slot.leg_index !=
      selection.active_target->slot.leg_index || planned.rebound)
    {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::InternalPlanInvariant;
      prefix.first_blocked_slot_ = planned.slot;
      break;
    }

    const GateTrack * exact = nullptr;
    bool exact_present = false;
    bool exact_eligible = false;
    bool exact_possible = false;
    std::size_t possible_candidate_count = 0U;
    std::size_t compatible_candidate_count = 0U;
    std::size_t cross_slot_conflict_count = 0U;
    for (const auto & track : snapshot.tracks()) {
      if (track.id == planned.track_id) {
        exact_present = true;
      }
      if (!track_is_eligible(track, snapshot.snapshot_time_s())) {
        continue;
      }
      if (track.id == planned.track_id) {
        exact_eligible = true;
      }
      if (!rebind_is_possible(
          planned.locked_center, track,
          planned.locked_center_error_radius_m,
          config_.target_rebind_radius_m))
      {
        continue;
      }
      if (track.id == planned.track_id) {
        exact_possible = true;
      }
      ++possible_candidate_count;

      bool track_crosses_slot = false;
      for (std::size_t other_index = current_slot_index_;
        other_index < active_leg_plan_.size(); ++other_index)
      {
        if (other_index == plan_index) {
          continue;
        }
        const auto & other = active_leg_plan_[other_index];
        if (has_alias(other, track.id) ||
          rebind_is_possible(
            other.locked_center, track,
            other.locked_center_error_radius_m,
            config_.target_rebind_radius_m))
        {
          track_crosses_slot = true;
          break;
        }
      }
      if (track_crosses_slot) {
        ++cross_slot_conflict_count;
      }

      const bool compatible = rebind_is_certainly_compatible(
          planned.locked_center, track,
          planned.locked_center_error_radius_m,
          config_.target_rebind_radius_m);
      if (compatible) {
        ++compatible_candidate_count;
      }
      if (track.id == planned.track_id && compatible) {
        exact = &track;
      }
    }

    prefix.possible_candidate_count_ = diagnostic_count(
      possible_candidate_count);
    prefix.compatible_candidate_count_ = diagnostic_count(
      compatible_candidate_count);
    prefix.cross_slot_conflict_count_ = diagnostic_count(
      cross_slot_conflict_count);
    if (!exact_present) {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::FutureExactTrackAbsent;
      prefix.first_blocked_slot_ = planned.slot;
      break;
    }
    if (!exact_eligible) {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::FutureExactTrackIneligible;
      prefix.first_blocked_slot_ = planned.slot;
      break;
    }
    if (!exact_possible) {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::FutureExactTrackIncompatible;
      prefix.first_blocked_slot_ = planned.slot;
      break;
    }
    if (exact == nullptr) {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::FutureExactTrackUncertain;
      prefix.first_blocked_slot_ = planned.slot;
      break;
    }
    if (possible_candidate_count != 1U || compatible_candidate_count != 1U) {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::FutureSlotAmbiguous;
      prefix.first_blocked_slot_ = planned.slot;
      break;
    }
    if (cross_slot_conflict_count != 0U) {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::CrossSlotConflict;
      prefix.first_blocked_slot_ = planned.slot;
      break;
    }
    prefix.gates_[prefix.gate_count_] = {
      planned.slot, *exact, planned.locked_center, false};
    ++prefix.gate_count_;
  }

  if (!prefix.first_blocked_slot_.has_value()) {
    const bool configured_leg_has_unobserved_slots =
      config_.allow_incremental_leg_acquisition &&
      active_leg_plan_.size() <
      config_.leg_gate_counts.at(current_leg_index_);
    if (configured_leg_has_unobserved_slots &&
      plan_index >= active_leg_plan_.size())
    {
      prefix.stop_reason_ =
        OrderedFreshGatePrefixStopReason::FutureSlotUnobserved;
      prefix.first_blocked_slot_ = LogicalGateSlot{
        current_leg_index_, active_leg_plan_.size(),
        course_index(current_leg_index_, active_leg_plan_.size())};
    } else {
      prefix.stop_reason_ = plan_index >= active_leg_plan_.size() ?
        OrderedFreshGatePrefixStopReason::CurrentLegEnd :
        OrderedFreshGatePrefixStopReason::CapacityReached;
    }
    prefix.possible_candidate_count_ = 0U;
    prefix.compatible_candidate_count_ = 0U;
    prefix.cross_slot_conflict_count_ = 0U;
  }

  return {
    std::move(selection),
    std::optional<OrderedFreshGatePrefix>{std::move(prefix)}};
}

SerpentineSelection SerpentineGateSelector::select_tracks(
  const std::vector<GateTrack> & tracks, const double now_s)
{
  if (reset_required_) {
    return diagnostic_selection(
      SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::ResetLatched);
  }
  if (!finite(now_s)) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::InvalidInput,
      SerpentineSelectionReason::SnapshotTimeInvalid);
  }
  if (course_complete()) {
    return diagnostic_selection(
      SerpentineSelectionStatus::CourseComplete,
      SerpentineSelectionReason::CourseCompleted);
  }

  const auto eligible = eligible_tracks(tracks, now_s);
  SerpentineSelectionDiagnostics diagnostics;
  diagnostics.eligible_candidate_count = diagnostic_count(eligible.size());
  const auto duplicate_id = std::adjacent_find(
    eligible.begin(), eligible.end(),
    [](const GateTrack * left, const GateTrack * right) {return left->id == right->id;});
  if (duplicate_id != eligible.end()) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::DuplicateEligibleTrackId, diagnostics);
  }
  if (eligible.size() > config_.maximum_candidate_tracks) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::CandidateLimitExceeded, diagnostics);
  }
  if (active_leg_plan_.empty()) {
    return infer_and_lock_current_leg(eligible, now_s, diagnostics);
  }
  if (config_.allow_incremental_leg_acquisition) {
    diagnostics.required_candidate_count = diagnostic_count(
      config_.leg_gate_counts.at(current_leg_index_));
    const auto extension = extend_incremental_leg_plan(eligible, diagnostics);
    if (extension == IncrementalLegExtensionResult::RebaseRequired) {
      // An incomplete leg has no crossing authority, so a newly observed gate
      // that is provably earlier than the locked prefix can safely trigger a
      // complete reacquisition. infer_and_lock_current_leg is transactional:
      // it replaces the plan only after proving one unique ordered hypothesis.
      revoke_target_authority();
      return infer_and_lock_current_leg(eligible, now_s, diagnostics);
    }
    if (extension == IncrementalLegExtensionResult::Ambiguous) {
      revoke_target_authority();
      return diagnostic_selection(
        SerpentineSelectionStatus::Ambiguous,
        SerpentineSelectionReason::UnselectedTrackConflict, diagnostics);
    }
    if (extension == IncrementalLegExtensionResult::InvalidProjection) {
      revoke_target_authority();
      return diagnostic_selection(
        SerpentineSelectionStatus::InvalidInput,
        SerpentineSelectionReason::ProjectionNumericInvalid, diagnostics);
    }
  } else {
    diagnostics.required_candidate_count = 1U;
  }
  return resolve_active_target(eligible, now_s, diagnostics);
}

CrossingResult SerpentineGateSelector::confirm_crossing(
  const VerifiedGateCrossing & crossing) noexcept
{
  if (reset_required_) {
    return CrossingResult::ResetRequired;
  }
  if (!selector_numeric_environment_supported()) {
    latch_reset_required();
    return CrossingResult::ResetRequired;
  }
  if (course_complete()) {
    return CrossingResult::CourseComplete;
  }
  if (!target_has_been_presented_ || active_leg_plan_.empty()) {
    return CrossingResult::NoActiveTarget;
  }
  if (!crossing.plane_crossing_verified) {
    return CrossingResult::NotVerified;
  }
  if (crossing.world_frame_epoch != course_frame_.world_frame_epoch) {
    return CrossingResult::WrongEpoch;
  }
  if (current_slot_index_ >= active_leg_plan_.size()) {
    latch_reset_required();
    return CrossingResult::ResetRequired;
  }
  const auto & active = active_leg_plan_[current_slot_index_];
  if (crossing.slot != active.slot) {
    return CrossingResult::WrongSlot;
  }
  if (crossing.track_id != active.track_id) {
    return CrossingResult::WrongTrack;
  }
  if (config_.allow_incremental_leg_acquisition &&
    active_leg_plan_.size() < config_.leg_gate_counts.at(current_leg_index_))
  {
    return CrossingResult::OrderedLegIncomplete;
  }
  if (!finite(crossing.stamp_s) || crossing.stamp_s < target_ready_since_s_ ||
    (has_accepted_crossing_watermark_ &&
    crossing.stamp_s <= last_accepted_crossing_time_s_) ||
    static_cast<long double>(crossing.stamp_s) >= target_valid_until_s_)
  {
    return CrossingResult::StaleEvent;
  }

  if (active.alias_count == 0U ||
    retired_slots_.size() >= configured_gate_count_)
  {
    latch_reset_required();
    return CrossingResult::ResetRequired;
  }
  RetiredSlot retired;
  retired.slot = active.slot;
  retired.aliases = active.aliases;
  retired.alias_count = active.alias_count;
  // Rebinding is proven against this immutable acquisition enclosure. Keeping
  // it as the retirement geometry prevents an A->B->C chain from moving the
  // exclusion center away from an earlier physical-gate identity.
  retired.center = active.locked_center;
  retired.center_error_radius_m = active.locked_center_error_radius_m;
  try {
    // Capacity for every configured slot was reserved at construction. Keeping
    // all aliases and geometry in one value makes retirement all-or-nothing.
    retired_slots_.push_back(retired);
  } catch (...) {
    latch_reset_required();
    return CrossingResult::ResetRequired;
  }
  has_accepted_crossing_watermark_ = true;
  last_accepted_crossing_time_s_ = crossing.stamp_s;
  ++completed_gate_count_;
  revoke_target_authority();

  if (current_slot_index_ + 1U < active_leg_plan_.size()) {
    ++current_slot_index_;
    return CrossingResult::Accepted;
  }

  leg_anchor_ = {
    active.latest_resolved_center[0], active.latest_resolved_center[1]};
  leg_anchor_error_radius_m_ = active.latest_resolved_center_error_radius_m;
  ++current_leg_index_;
  current_slot_index_ = 0U;
  active_leg_plan_.clear();
  return CrossingResult::Accepted;
}

void SerpentineGateSelector::reset(const CourseFrame course_frame)
{
  if (!selector_numeric_environment_supported()) {
    latch_reset_required();
    throw std::runtime_error(
            "serpentine selector floating-point environment changed");
  }
  if (!finite_array(course_frame.start_position) ||
    !finite(course_frame.start_heading_rad) ||
    !finite(course_frame.start_position_error_radius_m) ||
    course_frame.start_position_error_radius_m < 0.0 ||
    course_frame.expected_tracker_source_instance == 0U ||
    course_frame.world_frame_epoch == 0U ||
    course_frame.monotonic_clock_epoch == 0U)
  {
    throw std::invalid_argument("invalid course frame");
  }
  const bool same_source =
    course_frame.expected_tracker_source_instance ==
    course_frame_.expected_tracker_source_instance;
  if (same_source) {
    if (course_frame.world_frame_epoch != course_frame_.world_frame_epoch) {
      latch_reset_required();
      throw std::invalid_argument(
              "one tracker source cannot change world-frame epoch");
    }
    if (course_frame.monotonic_clock_epoch <
      course_frame_.monotonic_clock_epoch)
    {
      latch_reset_required();
      throw std::invalid_argument(
              "tracker monotonic-clock epoch cannot decrease");
    }
  } else {
    if (tracker_source_is_retired(
        course_frame.expected_tracker_source_instance))
    {
      latch_reset_required();
      throw std::invalid_argument(
              "retired tracker source instance cannot be reused");
    }
    if (!retire_current_tracker_source()) {
      latch_reset_required();
      throw std::runtime_error(
              "retired tracker source history exhausted");
    }
  }
  const bool same_provenance = same_source &&
    course_frame.monotonic_clock_epoch ==
    course_frame_.monotonic_clock_epoch;
  course_frame_ = course_frame;
  leg_anchor_ = course_frame.start_position;
  leg_anchor_error_radius_m_ = course_frame.start_position_error_radius_m;
  current_leg_index_ = 0U;
  current_slot_index_ = 0U;
  completed_gate_count_ = 0U;
  resolved_sweep_lateral_sign_ = config_.sweep_lateral_sign;
  active_leg_plan_.clear();
  retired_slots_.clear();
  revoke_target_authority();
  if (same_provenance) {
    // A mission reset cannot reopen any previously admitted revision in the
    // same tracker/world/clock namespace. Accepted crossing timestamps are
    // likewise retained so a pre-reset proof cannot complete the fresh mission.
    snapshot_floor_is_exclusive_ = has_snapshot_cursor_;
  } else {
    has_accepted_crossing_watermark_ = false;
    last_accepted_crossing_time_s_ = 0.0;
    has_snapshot_cursor_ = false;
    snapshot_floor_is_exclusive_ = false;
    last_snapshot_batch_revision_ = 0U;
    last_snapshot_time_s_ = 0.0;
  }
  reset_required_ = false;
}

std::size_t SerpentineGateSelector::completed_gate_count() const noexcept
{
  return completed_gate_count_;
}

bool SerpentineGateSelector::course_complete() const noexcept
{
  return current_leg_index_ >= config_.leg_gate_counts.size();
}

bool SerpentineGateSelector::track_is_eligible(
  const GateTrack & track, const double now_s) const
{
  const bool locked_incremental_continuation =
    config_.allow_incremental_leg_acquisition &&
    std::any_of(
    active_leg_plan_.begin(), active_leg_plan_.end(),
    [&track](const PlannedSlot & planned) {
      return has_alias(planned, track.id);
    });
  const double normal_norm_squared =
    track.normal[0] * track.normal[0] +
    track.normal[1] * track.normal[1] +
    track.normal[2] * track.normal[2];
  if (track.id == 0U || !track.confirmed ||
    (!locked_incremental_continuation && track.last_observation_partial) ||
    (!locked_incremental_continuation &&
    track.geometry_held_from_prior_full_observation) ||
    !finite_array(track.center) || !finite_array(track.normal) ||
    !finite(normal_norm_squared) || normal_norm_squared <= 1.0e-12 ||
    track.geometry_revision == 0U ||
    !finite(track.center_error_radius_m) || track.center_error_radius_m < 0.0 ||
    !finite(track.normal_angle_error_rad) || track.normal_angle_error_rad < 0.0 ||
    !finite(track.quality) ||
    (!locked_incremental_continuation &&
    track.quality < config_.minimum_track_quality) ||
    track.quality > 1.0 || !finite(track.last_seen_s) ||
    track.last_seen_s > now_s)
  {
    return false;
  }
  const long double freshness_deadline = conservative_deadline_lower(
    track.last_seen_s, config_.maximum_track_age_s);
  if (!std::isfinite(freshness_deadline) ||
    static_cast<long double>(now_s) >= freshness_deadline)
  {
    return false;
  }
  return std::none_of(
    retired_slots_.begin(), retired_slots_.end(),
    [&track, this](const RetiredSlot & retired) {
      if (has_alias(retired, track.id)) {
        return true;
      }
      const long double nominal_distance_lower = distance_xy_lower(
        retired.center, track.center);
      const long double combined_center_error = nonnegative_sum_upper(
        static_cast<long double>(retired.center_error_radius_m),
        static_cast<long double>(track.center_error_radius_m));
      const long double possible_exclusion_reach = nonnegative_sum_upper(
        static_cast<long double>(config_.completed_exclusion_radius_m),
        combined_center_error);
      return !std::isfinite(nominal_distance_lower) ||
      !std::isfinite(possible_exclusion_reach) ||
      nominal_distance_lower <= possible_exclusion_reach;
    });
}

std::vector<const GateTrack *> SerpentineGateSelector::eligible_tracks(
  const std::vector<GateTrack> & tracks, const double now_s) const
{
  std::vector<const GateTrack *> result;
  result.reserve(std::min(tracks.size(), config_.maximum_candidate_tracks + 1U));
  for (const auto & track : tracks) {
    if (track_is_eligible(track, now_s)) {
      result.push_back(&track);
      if (result.size() > config_.maximum_candidate_tracks) {
        break;
      }
    }
  }
  std::sort(
    result.begin(), result.end(),
    [](const GateTrack * left, const GateTrack * right) {return left->id < right->id;});
  return result;
}

SerpentineSelection SerpentineGateSelector::infer_and_lock_current_leg(
  const std::vector<const GateTrack *> & tracks, const double now_s,
  SerpentineSelectionDiagnostics diagnostics)
{
  const std::size_t required = config_.leg_gate_counts.at(current_leg_index_);
  diagnostics.required_candidate_count = diagnostic_count(required);
  const std::size_t acquisition_count =
    config_.allow_incremental_leg_acquisition ?
    std::min(required, tracks.size()) : required;
  if (acquisition_count == 0U || tracks.size() < acquisition_count) {
    return diagnostic_selection(
      SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::CandidateTracksInsufficient, diagnostics);
  }

  // The odd leg is the exact negation of the initial outbound vector. Adding
  // pi and evaluating trigonometry again would create a spurious lateral term.
  std::array<long double, 2> direction{
    std::cos(static_cast<long double>(course_frame_.start_heading_rad)),
    std::sin(static_cast<long double>(course_frame_.start_heading_rad))};
  const long double direction_norm = std::hypot(direction[0], direction[1]);
  if (!std::isfinite(direction_norm) || direction_norm <= 0.0L) {
    return diagnostic_selection(
      SerpentineSelectionStatus::InvalidInput,
      SerpentineSelectionReason::ProjectionNumericInvalid, diagnostics);
  }
  if (direction_norm != 1.0L) {
    direction[0] /= direction_norm;
    direction[1] /= direction_norm;
  }
  if (current_leg_index_ % 2U != 0U) {
    direction[0] = -direction[0];
    direction[1] = -direction[1];
  }
  const std::array<long double, 2> lateral_direction{
    -direction[1], direction[0]};
  // The L1 norm safely upper-bounds the Euclidean norm without relying on a
  // square-root implementation's rounding quality. It is deliberately more
  // conservative for diagonal course headings.
  const long double axis_norm_upper = nonnegative_sum_upper(
    std::abs(direction[0]), std::abs(direction[1]));
  if (!std::isfinite(axis_norm_upper) || axis_norm_upper < 1.0L) {
    return diagnostic_selection(
      SerpentineSelectionStatus::InvalidInput,
      SerpentineSelectionReason::ProjectionNumericInvalid, diagnostics);
  }

  const auto anchor_along_world = expand_outward(
    dot_xy_outward(leg_anchor_, direction),
    static_cast<long double>(leg_anchor_error_radius_m_), axis_norm_upper);
  const auto anchor_lateral_world = expand_outward(
    dot_xy_outward(leg_anchor_, lateral_direction),
    static_cast<long double>(leg_anchor_error_radius_m_), axis_norm_upper);
  if (!valid_interval(anchor_along_world) ||
    !valid_interval(anchor_lateral_world))
  {
    return diagnostic_selection(
      SerpentineSelectionStatus::InvalidInput,
      SerpentineSelectionReason::ProjectionNumericInvalid, diagnostics);
  }

  std::vector<ProjectedTrack> projected;
  projected.reserve(tracks.size());
  for (const auto * track : tracks) {
    const auto along_world = expand_outward(
      dot_xy_outward(track->center, direction),
      static_cast<long double>(track->center_error_radius_m), axis_norm_upper);
    const auto lateral_world = expand_outward(
      dot_xy_outward(track->center, lateral_direction),
      static_cast<long double>(track->center_error_radius_m), axis_norm_upper);
    const auto along_from_anchor = subtract_outward(
      along_world, anchor_along_world);
    const long double nominal_along_world =
      static_cast<long double>(track->center[0]) * direction[0] +
      static_cast<long double>(track->center[1]) * direction[1];
    if (valid_interval(along_world) && valid_interval(lateral_world) &&
      valid_interval(along_from_anchor) &&
      std::isfinite(nominal_along_world))
    {
      projected.push_back(
        {track, along_world, lateral_world, along_from_anchor,
          nominal_along_world});
    }
  }
  diagnostics.projected_candidate_count = diagnostic_count(projected.size());
  if (projected.size() < acquisition_count) {
    return diagnostic_selection(
      SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::ProjectionNumericInvalid, diagnostics);
  }

  std::vector<LegHypothesis> hypotheses;
  std::vector<std::size_t> chosen;
  chosen.reserve(acquisition_count);
  std::size_t evaluated_hypotheses = 0U;
  bool hypothesis_budget_exhausted = false;
  std::function<void(std::size_t)> enumerate = [&](const std::size_t next) {
      if (hypothesis_budget_exhausted) {
        return;
      }
      if (chosen.size() == acquisition_count) {
        if (evaluated_hypotheses >= config_.maximum_hypotheses) {
          hypothesis_budget_exhausted = true;
          return;
        }
        ++evaluated_hypotheses;
        LegHypothesis hypothesis;
        hypothesis.ordered.reserve(acquisition_count);
        for (const auto index : chosen) {
          hypothesis.ordered.push_back(projected[index]);
        }
        std::sort(
          hypothesis.ordered.begin(), hypothesis.ordered.end(),
          [](const ProjectedTrack & left, const ProjectedTrack & right) {
            if (left.nominal_along_world_m != right.nominal_along_world_m) {
              return left.nominal_along_world_m < right.nominal_along_world_m;
            }
            return left.track->id < right.track->id;
          });

        long double row_center_lower =
          -std::numeric_limits<long double>::infinity();
        long double row_center_upper =
          std::numeric_limits<long double>::infinity();
        const long double row_residual = static_cast<long double>(
          config_.maximum_row_lateral_residual_m);
        for (const auto & candidate : hypothesis.ordered) {
          row_center_lower = std::max(
            row_center_lower,
            next_up(candidate.lateral_world_m.upper - row_residual));
          row_center_upper = std::min(
            row_center_upper,
            next_down(candidate.lateral_world_m.lower + row_residual));
        }
        if (!std::isfinite(row_center_lower) ||
          !std::isfinite(row_center_upper) ||
          row_center_lower > row_center_upper)
        {
          return;
        }

        long double corridor_lower = 0.0L;
        long double corridor_upper = 0.0L;
        if (current_leg_index_ == 0U) {
          const long double maximum_offset = static_cast<long double>(
            config_.maximum_initial_lateral_offset_m);
          corridor_lower = next_up(
            anchor_lateral_world.upper - maximum_offset);
          corridor_upper = next_down(
            anchor_lateral_world.lower + maximum_offset);
        } else {
          const long double minimum_offset = static_cast<long double>(
            config_.minimum_inter_leg_lateral_offset_m);
          const long double maximum_offset = static_cast<long double>(
            config_.maximum_inter_leg_lateral_offset_m);
          int expected_lateral_sign = 0;
          if (resolved_sweep_lateral_sign_ == 0) {
            const Interval positive_corridor{
              next_up(anchor_lateral_world.upper + minimum_offset),
              next_down(anchor_lateral_world.lower + maximum_offset)};
            const Interval negative_corridor{
              next_up(anchor_lateral_world.upper - maximum_offset),
              next_down(anchor_lateral_world.lower - minimum_offset)};
            const Interval positive_intersection{
              std::max(row_center_lower, positive_corridor.lower),
              std::min(row_center_upper, positive_corridor.upper)};
            const Interval negative_intersection{
              std::max(row_center_lower, negative_corridor.lower),
              std::min(row_center_upper, negative_corridor.upper)};
            const bool positive_valid = valid_interval(positive_intersection);
            const bool negative_valid = valid_interval(negative_intersection);
            // One selected row whose uncertainty reaches both sweep sides
            // cannot safely establish a global S direction. Distinct robust
            // rows on opposite sides remain two hypotheses and are reported
            // as MultipleRobustHypotheses below.
            if (positive_valid == negative_valid) {
              return;
            }
            expected_lateral_sign = positive_valid ? 1 : -1;
            const auto selected_corridor = positive_valid ?
              positive_intersection : negative_intersection;
            row_center_lower = selected_corridor.lower;
            row_center_upper = selected_corridor.upper;
            hypothesis.inferred_sweep_lateral_sign =
              current_leg_index_ % 2U == 0U ?
              expected_lateral_sign : -expected_lateral_sign;
          } else {
            expected_lateral_sign = current_leg_index_ % 2U == 0U ?
              resolved_sweep_lateral_sign_ :
              -resolved_sweep_lateral_sign_;
          }
          if (expected_lateral_sign > 0) {
            corridor_lower = next_up(
              anchor_lateral_world.upper + minimum_offset);
            corridor_upper = next_down(
              anchor_lateral_world.lower + maximum_offset);
          } else {
            corridor_lower = next_up(
              anchor_lateral_world.upper - maximum_offset);
            corridor_upper = next_down(
              anchor_lateral_world.lower - minimum_offset);
          }
        }
        if (current_leg_index_ == 0U ||
          resolved_sweep_lateral_sign_ != 0)
        {
          row_center_lower = std::max(row_center_lower, corridor_lower);
          row_center_upper = std::min(row_center_upper, corridor_upper);
        }
        if (!std::isfinite(row_center_lower) ||
          !std::isfinite(row_center_upper) ||
          row_center_lower > row_center_upper)
        {
          return;
        }
        hypothesis.feasible_row_center_m = {
          row_center_lower, row_center_upper};

        const auto & first = hypothesis.ordered.front();
        if (first.along_from_anchor_m.lower <
          -static_cast<long double>(config_.maximum_first_gate_backward_m))
        {
          return;
        }
        const long double transition_error = nonnegative_sum_upper(
          static_cast<long double>(leg_anchor_error_radius_m_),
          static_cast<long double>(first.track->center_error_radius_m));
        const long double transition_upper = horizontal_distance_upper(
          leg_anchor_, first.track->center, transition_error);
        if (!std::isfinite(transition_upper) ||
          transition_upper >
          static_cast<long double>(config_.maximum_transition_distance_m))
        {
          return;
        }

        for (std::size_t index = 1U; index < hypothesis.ordered.size(); ++index) {
          const auto spacing = subtract_outward(
            hypothesis.ordered[index].along_world_m,
            hypothesis.ordered[index - 1U].along_world_m);
          if (!valid_interval(spacing) ||
            spacing.lower <
            static_cast<long double>(config_.minimum_gate_spacing_m) ||
            spacing.upper >
            static_cast<long double>(config_.maximum_gate_spacing_m))
          {
            return;
          }
        }

        if (hypothesis.ordered.size() > 1U) {
          const auto & last = hypothesis.ordered.back();
          const auto forward = subtract_outward(
            last.along_world_m, first.along_world_m);
          const auto lateral = subtract_outward(
            last.lateral_world_m, first.lateral_world_m);
          if (!valid_interval(forward) || !valid_interval(lateral) ||
            forward.lower <= 0.0L)
          {
            return;
          }
          const long double lateral_upper = absolute_upper(lateral);
          const long double slope_forward_lower = next_down(
            static_cast<long double>(config_.maximum_leg_lateral_slope) *
            forward.lower);
          if (!std::isfinite(lateral_upper) ||
            !std::isfinite(slope_forward_lower) ||
            lateral_upper > slope_forward_lower)
          {
            return;
          }
        }
        if (hypotheses.size() < 2U) {
          hypotheses.push_back(std::move(hypothesis));
        }
        return;
      }
      const std::size_t remaining = acquisition_count - chosen.size();
      for (std::size_t index = next; index + remaining <= projected.size(); ++index) {
        chosen.push_back(index);
        enumerate(index + 1U);
        chosen.pop_back();
        if (hypothesis_budget_exhausted) {
          break;
        }
      }
    };
  enumerate(0U);
  diagnostics.evaluated_hypothesis_count =
    diagnostic_count(evaluated_hypotheses);
  diagnostics.robust_hypothesis_count = diagnostic_count(hypotheses.size());

  if (hypothesis_budget_exhausted) {
    return diagnostic_selection(
      SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::HypothesisBudgetExhausted, diagnostics);
  }

  if (hypotheses.empty()) {
    return diagnostic_selection(
      SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::NoRobustHypothesis, diagnostics);
  }
  if (hypotheses.size() > 1U) {
    return diagnostic_selection(
      SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::MultipleRobustHypotheses, diagnostics);
  }
  const auto & unique = hypotheses.front();

  for (const auto & candidate : projected) {
    const bool selected = std::any_of(
      unique.ordered.begin(), unique.ordered.end(),
      [&candidate](const ProjectedTrack & member) {
        return member.track->id == candidate.track->id;
      });
    if (selected) {
      continue;
    }
    const long double row_residual = static_cast<long double>(
      config_.maximum_row_lateral_residual_m);
    const Interval possible_row_center{
      next_down(candidate.lateral_world_m.lower - row_residual),
      next_up(candidate.lateral_world_m.upper + row_residual)};
    const bool possible_row_conflict =
      possible_row_center.upper >= unique.feasible_row_center_m.lower &&
      possible_row_center.lower <= unique.feasible_row_center_m.upper;
    const long double maximum_spacing = static_cast<long double>(
      config_.maximum_gate_spacing_m);
    const long double relevant_along_lower = next_down(
      unique.ordered.front().along_from_anchor_m.lower - maximum_spacing);
    const long double relevant_along_upper = next_up(
      unique.ordered.back().along_from_anchor_m.upper + maximum_spacing);
    const bool possible_along_conflict =
      candidate.along_from_anchor_m.upper >= relevant_along_lower &&
      candidate.along_from_anchor_m.lower <= relevant_along_upper;
    if (possible_row_conflict && possible_along_conflict) {
      diagnostics.conflict_candidate_count = 1U;
      return diagnostic_selection(
        SerpentineSelectionStatus::Ambiguous,
        SerpentineSelectionReason::UnselectedTrackConflict, diagnostics);
    }
  }

  active_leg_plan_.clear();
  active_leg_plan_.reserve(unique.ordered.size());
  for (std::size_t slot_index = 0U; slot_index < unique.ordered.size(); ++slot_index) {
    const auto * track = unique.ordered[slot_index].track;
    PlannedSlot planned;
    planned.slot = {
      current_leg_index_, slot_index,
      course_index(current_leg_index_, slot_index)};
    planned.track_id = track->id;
    planned.aliases[0U] = track->id;
    planned.alias_count = 1U;
    planned.locked_center = track->center;
    planned.locked_center_error_radius_m = track->center_error_radius_m;
    planned.latest_resolved_center = track->center;
    planned.latest_resolved_center_error_radius_m =
      track->center_error_radius_m;
    active_leg_plan_.push_back(planned);
  }
  if (resolved_sweep_lateral_sign_ == 0 && current_leg_index_ > 0U) {
    if (unique.inferred_sweep_lateral_sign != -1 &&
      unique.inferred_sweep_lateral_sign != 1)
    {
      active_leg_plan_.clear();
      return diagnostic_selection(
        SerpentineSelectionStatus::InvalidInput,
        SerpentineSelectionReason::InternalFailure, diagnostics);
    }
    resolved_sweep_lateral_sign_ = unique.inferred_sweep_lateral_sign;
  }
  current_slot_index_ = 0U;
  revoke_target_authority();
  return resolve_active_target(tracks, now_s, diagnostics);
}

SerpentineGateSelector::IncrementalLegExtensionResult
SerpentineGateSelector::extend_incremental_leg_plan(
  const std::vector<const GateTrack *> & tracks,
  SerpentineSelectionDiagnostics & diagnostics)
{
  const std::size_t configured_leg_count =
    config_.leg_gate_counts.at(current_leg_index_);
  if (!config_.allow_incremental_leg_acquisition ||
    active_leg_plan_.empty())
  {
    return IncrementalLegExtensionResult::Unchanged;
  }

  std::array<long double, 2> direction{
    std::cos(static_cast<long double>(course_frame_.start_heading_rad)),
    std::sin(static_cast<long double>(course_frame_.start_heading_rad))};
  const long double direction_norm = std::hypot(direction[0], direction[1]);
  if (!std::isfinite(direction_norm) || direction_norm <= 0.0L) {
    return IncrementalLegExtensionResult::InvalidProjection;
  }
  if (direction_norm != 1.0L) {
    direction[0] /= direction_norm;
    direction[1] /= direction_norm;
  }
  if (current_leg_index_ % 2U != 0U) {
    direction[0] = -direction[0];
    direction[1] = -direction[1];
  }
  const std::array<long double, 2> lateral_direction{
    -direction[1], direction[0]};
  const long double axis_norm_upper = nonnegative_sum_upper(
    std::abs(direction[0]), std::abs(direction[1]));
  if (!std::isfinite(axis_norm_upper) || axis_norm_upper < 1.0L) {
    return IncrementalLegExtensionResult::InvalidProjection;
  }

  const auto project = [&](
    const std::array<double, 3> & center, const double error_radius_m,
    const GateTrack * track) -> std::optional<ProjectedTrack>
    {
      const auto along_world = expand_outward(
        dot_xy_outward(center, direction),
        static_cast<long double>(error_radius_m), axis_norm_upper);
      const auto lateral_world = expand_outward(
        dot_xy_outward(center, lateral_direction),
        static_cast<long double>(error_radius_m), axis_norm_upper);
      const long double nominal_along_world =
        static_cast<long double>(center[0]) * direction[0] +
        static_cast<long double>(center[1]) * direction[1];
      if (!valid_interval(along_world) || !valid_interval(lateral_world) ||
        !std::isfinite(nominal_along_world))
      {
        return std::nullopt;
      }
      return ProjectedTrack{
      track, along_world, lateral_world, {}, nominal_along_world};
    };

  const auto first = project(
    active_leg_plan_.front().locked_center,
    active_leg_plan_.front().locked_center_error_radius_m, nullptr);
  const auto last = project(
    active_leg_plan_.back().locked_center,
    active_leg_plan_.back().locked_center_error_radius_m, nullptr);
  if (!first.has_value() || !last.has_value()) {
    return IncrementalLegExtensionResult::InvalidProjection;
  }

  const long double row_residual = static_cast<long double>(
    config_.maximum_row_lateral_residual_m);
  Interval feasible_row_center{
    -std::numeric_limits<long double>::infinity(),
    std::numeric_limits<long double>::infinity()};
  for (const auto & planned : active_leg_plan_) {
    const auto projected = project(
      planned.locked_center, planned.locked_center_error_radius_m, nullptr);
    if (!projected.has_value()) {
      return IncrementalLegExtensionResult::InvalidProjection;
    }
    feasible_row_center.lower = std::max(
      feasible_row_center.lower,
      next_up(projected->lateral_world_m.upper - row_residual));
    feasible_row_center.upper = std::min(
      feasible_row_center.upper,
      next_down(projected->lateral_world_m.lower + row_residual));
  }

  const auto anchor_lateral_world = expand_outward(
    dot_xy_outward(leg_anchor_, lateral_direction),
    static_cast<long double>(leg_anchor_error_radius_m_), axis_norm_upper);
  if (!valid_interval(anchor_lateral_world)) {
    return IncrementalLegExtensionResult::InvalidProjection;
  }
  long double corridor_lower = 0.0L;
  long double corridor_upper = 0.0L;
  if (current_leg_index_ == 0U) {
    const long double maximum_offset = static_cast<long double>(
      config_.maximum_initial_lateral_offset_m);
    corridor_lower = next_up(anchor_lateral_world.upper - maximum_offset);
    corridor_upper = next_down(anchor_lateral_world.lower + maximum_offset);
  } else {
    if (resolved_sweep_lateral_sign_ == 0) {
      return IncrementalLegExtensionResult::InvalidProjection;
    }
    const int expected_lateral_sign = current_leg_index_ % 2U == 0U ?
      resolved_sweep_lateral_sign_ : -resolved_sweep_lateral_sign_;
    const long double minimum_offset = static_cast<long double>(
      config_.minimum_inter_leg_lateral_offset_m);
    const long double maximum_offset = static_cast<long double>(
      config_.maximum_inter_leg_lateral_offset_m);
    if (expected_lateral_sign > 0) {
      corridor_lower = next_up(anchor_lateral_world.upper + minimum_offset);
      corridor_upper = next_down(anchor_lateral_world.lower + maximum_offset);
    } else {
      corridor_lower = next_up(anchor_lateral_world.upper - maximum_offset);
      corridor_upper = next_down(anchor_lateral_world.lower - minimum_offset);
    }
  }
  feasible_row_center.lower = std::max(
    feasible_row_center.lower, corridor_lower);
  feasible_row_center.upper = std::min(
    feasible_row_center.upper, corridor_upper);
  if (!valid_interval(feasible_row_center)) {
    return IncrementalLegExtensionResult::InvalidProjection;
  }

  std::vector<ProjectedTrack> relevant;
  relevant.reserve(tracks.size());
  std::size_t projected_new_count = 0U;
  for (const auto * track : tracks) {
    const bool already_planned = std::any_of(
      active_leg_plan_.begin(), active_leg_plan_.end(),
      [track](const PlannedSlot & planned) {
        return has_alias(planned, track->id);
      });
    if (already_planned) {
      continue;
    }
    const auto candidate = project(
      track->center, track->center_error_radius_m, track);
    if (!candidate.has_value()) {
      return IncrementalLegExtensionResult::InvalidProjection;
    }
    ++projected_new_count;
    const Interval possible_row_center{
      next_down(candidate->lateral_world_m.lower - row_residual),
      next_up(candidate->lateral_world_m.upper + row_residual)};
    const bool can_share_locked_row =
      possible_row_center.upper >= feasible_row_center.lower &&
      possible_row_center.lower <= feasible_row_center.upper;
    if (can_share_locked_row) {
      relevant.push_back(*candidate);
    }
  }
  diagnostics.projected_candidate_count = diagnostic_count(
    projected_new_count);
  if (relevant.empty()) {
    return IncrementalLegExtensionResult::Unchanged;
  }
  std::sort(
    relevant.begin(), relevant.end(),
    [](const ProjectedTrack & left, const ProjectedTrack & right) {
      if (left.nominal_along_world_m != right.nominal_along_world_m) {
        return left.nominal_along_world_m < right.nominal_along_world_m;
      }
      return left.track->id < right.track->id;
    });
  if (active_leg_plan_.size() >= configured_leg_count) {
    // Before this leg's first crossing, all same-row evidence may still be
    // reconsidered transactionally. Once any slot has been crossed, history
    // is immutable and a new same-row candidate must fail closed.
    if (current_slot_index_ != 0U) {
      return IncrementalLegExtensionResult::Ambiguous;
    }
    return IncrementalLegExtensionResult::RebaseRequired;
  }
  const bool requires_rebase = std::any_of(
    relevant.begin(), relevant.end(),
    [&last](const ProjectedTrack & candidate) {
      return candidate.along_world_m.upper < last->along_world_m.lower;
    });
  if (requires_rebase) {
    if (current_slot_index_ != 0U) {
      return IncrementalLegExtensionResult::Ambiguous;
    }
    return IncrementalLegExtensionResult::RebaseRequired;
  }
  const std::size_t remaining_slots =
    configured_leg_count - active_leg_plan_.size();
  if (relevant.size() > remaining_slots) {
    diagnostics.conflict_candidate_count = diagnostic_count(relevant.size());
    return IncrementalLegExtensionResult::Ambiguous;
  }

  Interval predecessor_along = last->along_world_m;
  for (const auto & candidate : relevant) {
    const auto spacing = subtract_outward(
      candidate.along_world_m, predecessor_along);
    if (!valid_interval(spacing) ||
      spacing.lower < static_cast<long double>(config_.minimum_gate_spacing_m) ||
      spacing.upper > static_cast<long double>(config_.maximum_gate_spacing_m))
    {
      diagnostics.conflict_candidate_count = 1U;
      return IncrementalLegExtensionResult::Ambiguous;
    }
    const long double next_row_lower = std::max(
      feasible_row_center.lower,
      next_up(candidate.lateral_world_m.upper - row_residual));
    const long double next_row_upper = std::min(
      feasible_row_center.upper,
      next_down(candidate.lateral_world_m.lower + row_residual));
    if (!std::isfinite(next_row_lower) || !std::isfinite(next_row_upper) ||
      next_row_lower > next_row_upper)
    {
      diagnostics.conflict_candidate_count = 1U;
      return IncrementalLegExtensionResult::Ambiguous;
    }
    feasible_row_center = {next_row_lower, next_row_upper};
    predecessor_along = candidate.along_world_m;
  }

  const auto forward = subtract_outward(
    relevant.back().along_world_m, first->along_world_m);
  const auto lateral = subtract_outward(
    relevant.back().lateral_world_m, first->lateral_world_m);
  if (!valid_interval(forward) || !valid_interval(lateral) ||
    forward.lower <= 0.0L)
  {
    return IncrementalLegExtensionResult::InvalidProjection;
  }
  const long double lateral_upper = absolute_upper(lateral);
  const long double slope_forward_lower = next_down(
    static_cast<long double>(config_.maximum_leg_lateral_slope) *
    forward.lower);
  if (!std::isfinite(lateral_upper) ||
    !std::isfinite(slope_forward_lower) ||
    lateral_upper > slope_forward_lower)
  {
    diagnostics.conflict_candidate_count = 1U;
    return IncrementalLegExtensionResult::Ambiguous;
  }

  for (const auto & candidate : relevant) {
    PlannedSlot planned;
    const std::size_t slot_index = active_leg_plan_.size();
    planned.slot = {
      current_leg_index_, slot_index,
      course_index(current_leg_index_, slot_index)};
    planned.track_id = candidate.track->id;
    planned.aliases[0U] = candidate.track->id;
    planned.alias_count = 1U;
    planned.locked_center = candidate.track->center;
    planned.locked_center_error_radius_m =
      candidate.track->center_error_radius_m;
    planned.latest_resolved_center = candidate.track->center;
    planned.latest_resolved_center_error_radius_m =
      candidate.track->center_error_radius_m;
    active_leg_plan_.push_back(planned);
  }
  return IncrementalLegExtensionResult::Extended;
}

SerpentineSelection SerpentineGateSelector::resolve_active_target(
  const std::vector<const GateTrack *> & tracks, const double now_s,
  SerpentineSelectionDiagnostics diagnostics)
{
  if (active_leg_plan_.empty() || current_slot_index_ >= active_leg_plan_.size()) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::NeedMoreEvidence,
      SerpentineSelectionReason::InternalPlanUnavailable, diagnostics);
  }
  auto & active = active_leg_plan_[current_slot_index_];
  const GateTrack * exact = nullptr;
  std::vector<const GateTrack *> possible;
  std::vector<const GateTrack *> compatible;
  std::size_t future_slot_conflict_count = 0U;
  for (const auto * track : tracks) {
    if (!rebind_is_possible(
        active.locked_center, *track, active.locked_center_error_radius_m,
        config_.target_rebind_radius_m))
    {
      continue;
    }

    bool reserved_for_other_slot = false;
    bool overlaps_other_slot = false;
    for (std::size_t index = current_slot_index_ + 1U;
      index < active_leg_plan_.size(); ++index)
    {
      const auto & other = active_leg_plan_[index];
      reserved_for_other_slot = reserved_for_other_slot ||
        has_alias(other, track->id);
      overlaps_other_slot = overlaps_other_slot ||
        rebind_is_possible(
        other.locked_center, *track, other.locked_center_error_radius_m,
        config_.target_rebind_radius_m);
    }
    if (reserved_for_other_slot || overlaps_other_slot) {
      ++future_slot_conflict_count;
      continue;
    }
    possible.push_back(track);
    if (rebind_is_certainly_compatible(
        active.locked_center, *track, active.locked_center_error_radius_m,
        config_.target_rebind_radius_m))
    {
      compatible.push_back(track);
      if (track->id == active.track_id) {
        exact = track;
      }
    }
  }
  diagnostics.rebind_possible_candidate_count = diagnostic_count(possible.size());
  diagnostics.rebind_compatible_candidate_count =
    diagnostic_count(compatible.size());
  diagnostics.conflict_candidate_count =
    diagnostic_count(future_slot_conflict_count);

  if (future_slot_conflict_count > 0U) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::RebindFutureSlotConflict, diagnostics);
  }

  if (possible.size() > 1U || compatible.size() > 1U) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::Ambiguous,
      SerpentineSelectionReason::RebindMultipleCandidates, diagnostics);
  }

  if (possible.empty()) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::ReacquirePending,
      SerpentineSelectionReason::RebindNoCandidate, diagnostics);
  }
  if (compatible.empty()) {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::ReacquirePending,
      SerpentineSelectionReason::RebindUncertainCandidate, diagnostics);
  }

  const GateTrack * resolved = exact;
  if (resolved == nullptr) {
    resolved = compatible.front();
  }
  const bool resolved_id_changed = resolved->id != active.track_id;
  if (!has_alias(active, resolved->id) && !append_alias(active, resolved->id)) {
    latch_reset_required();
    return diagnostic_selection(
      SerpentineSelectionStatus::ResetRequired,
      SerpentineSelectionReason::RebindAliasBudgetExhausted, diagnostics);
  }
  if (resolved_id_changed) {
    active.track_id = resolved->id;
    active.rebound = true;
  }

  double ready_lower_bound_s = now_s;
  if (has_accepted_crossing_watermark_) {
    ready_lower_bound_s = std::max(
      ready_lower_bound_s, last_accepted_crossing_time_s_);
  }
  if (!target_has_been_presented_ || resolved_id_changed) {
    target_ready_since_s_ = ready_lower_bound_s;
  }
  target_has_been_presented_ = true;
  active.latest_resolved_center = resolved->center;
  active.latest_resolved_center_error_radius_m =
    resolved->center_error_radius_m;
  target_valid_until_s_ = conservative_deadline_lower(
    resolved->last_seen_s, config_.maximum_track_age_s);
  if (!std::isfinite(target_valid_until_s_) ||
    static_cast<long double>(now_s) >= target_valid_until_s_ ||
    static_cast<long double>(target_ready_since_s_) >= target_valid_until_s_)
  {
    revoke_target_authority();
    return diagnostic_selection(
      SerpentineSelectionStatus::ReacquirePending,
      SerpentineSelectionReason::TargetLeaseExpired, diagnostics);
  }
  return {
    SerpentineSelectionStatus::TargetReady,
    SerpentineTarget{active.slot, *resolved, active.locked_center, active.rebound},
    SerpentineSelectionReason::TargetResolved,
    diagnostics};
}

std::size_t SerpentineGateSelector::course_index(
  const std::size_t leg_index, const std::size_t slot_index) const
{
  return std::accumulate(
    config_.leg_gate_counts.begin(),
    config_.leg_gate_counts.begin() + static_cast<std::ptrdiff_t>(leg_index),
    slot_index);
}

bool SerpentineGateSelector::has_alias(
  const PlannedSlot & slot, const std::uint64_t track_id) noexcept
{
  return std::find(
    slot.aliases.begin(),
    slot.aliases.begin() + static_cast<std::ptrdiff_t>(slot.alias_count),
    track_id) !=
         slot.aliases.begin() + static_cast<std::ptrdiff_t>(slot.alias_count);
}

bool SerpentineGateSelector::has_alias(
  const RetiredSlot & slot, const std::uint64_t track_id) noexcept
{
  return std::find(
    slot.aliases.begin(),
    slot.aliases.begin() + static_cast<std::ptrdiff_t>(slot.alias_count),
    track_id) !=
         slot.aliases.begin() + static_cast<std::ptrdiff_t>(slot.alias_count);
}

bool SerpentineGateSelector::append_alias(
  PlannedSlot & slot, const std::uint64_t track_id) noexcept
{
  if (has_alias(slot, track_id)) {
    return true;
  }
  if (track_id == 0U ||
    slot.alias_count >= config_.maximum_track_aliases_per_slot ||
    slot.alias_count >= slot.aliases.size())
  {
    return false;
  }
  slot.aliases[slot.alias_count] = track_id;
  ++slot.alias_count;
  return true;
}

bool SerpentineGateSelector::tracker_source_is_retired(
  const std::uint64_t source_instance) const noexcept
{
  const auto history_end = retired_tracker_source_instances_.begin() +
    static_cast<std::ptrdiff_t>(retired_tracker_source_count_);
  return std::find(
    retired_tracker_source_instances_.begin(), history_end,
    source_instance) != history_end;
}

bool SerpentineGateSelector::retire_current_tracker_source() noexcept
{
  const std::uint64_t current_source =
    course_frame_.expected_tracker_source_instance;
  if (current_source == 0U || tracker_source_is_retired(current_source) ||
    retired_tracker_source_count_ >=
    config_.maximum_retired_tracker_source_instances ||
    retired_tracker_source_count_ >= retired_tracker_source_instances_.size())
  {
    return false;
  }
  retired_tracker_source_instances_[retired_tracker_source_count_] =
    current_source;
  ++retired_tracker_source_count_;
  return true;
}

void SerpentineGateSelector::revoke_target_authority() noexcept
{
  target_has_been_presented_ = false;
  target_ready_since_s_ = 0.0;
  target_valid_until_s_ = 0.0L;
}

void SerpentineGateSelector::latch_reset_required() noexcept
{
  reset_required_ = true;
  revoke_target_authority();
}

}  // namespace racing_planning
