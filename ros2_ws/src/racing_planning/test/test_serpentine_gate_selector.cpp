#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "racing_planning/serpentine_gate_selector.hpp"

namespace
{

thread_local bool fail_next_allocation = false;

void * selector_test_allocate(const std::size_t size)
{
  if (fail_next_allocation) {
    fail_next_allocation = false;
    throw std::bad_alloc{};
  }
  void * const allocation = std::malloc(size == 0U ? 1U : size);
  if (allocation == nullptr) {
    throw std::bad_alloc{};
  }
  return allocation;
}

}  // namespace

void * operator new(const std::size_t size)
{
  return selector_test_allocate(size);
}

void * operator new[](const std::size_t size)
{
  return selector_test_allocate(size);
}

void operator delete(void * const allocation) noexcept
{
  std::free(allocation);
}

void operator delete[](void * const allocation) noexcept
{
  std::free(allocation);
}

void operator delete(void * const allocation, const std::size_t) noexcept
{
  std::free(allocation);
}

void operator delete[](void * const allocation, const std::size_t) noexcept
{
  std::free(allocation);
}

namespace racing_planning
{
namespace
{

using SelectorSelectMember = decltype(&SerpentineGateSelector::select);
using SelectorSelectWithOrderedFreshPrefixMember = decltype(
  &SerpentineGateSelector::select_with_ordered_fresh_prefix);
constexpr bool kSelectorAcceptsRawTrackVector = std::is_invocable_v<
  SelectorSelectMember, SerpentineGateSelector &,
  const std::vector<GateTrack> &, double, std::uint64_t>;
static_assert(!kSelectorAcceptsRawTrackVector);
static_assert(!std::is_default_constructible_v<OrderedFreshGatePrefix>);
static_assert(!std::is_aggregate_v<OrderedFreshGatePrefix>);
static_assert(!std::is_default_constructible_v<
  SerpentineSelectionWithOrderedFreshGatePrefix>);
static_assert(!std::is_aggregate_v<
  SerpentineSelectionWithOrderedFreshGatePrefix>);
static_assert(std::is_nothrow_move_constructible_v<SerpentineSelection>);
static_assert(std::is_nothrow_move_constructible_v<OrderedFreshGatePrefix>);
static_assert(std::is_nothrow_move_constructible_v<
  SerpentineSelectionWithOrderedFreshGatePrefix>);
static_assert(!std::is_copy_constructible_v<SerpentineGateSelector>);
static_assert(!std::is_copy_assignable_v<SerpentineGateSelector>);
static_assert(!std::is_move_constructible_v<SerpentineGateSelector>);
static_assert(!std::is_move_assignable_v<SerpentineGateSelector>);
static_assert(
  noexcept(
    std::declval<SerpentineGateSelector &>().select(
      std::declval<const GateTrackSnapshot &>())));
static_assert(
  noexcept(
    std::declval<SerpentineGateSelector &>().select_with_ordered_fresh_prefix(
      std::declval<const GateTrackSnapshot &>())));
static_assert(
  noexcept(
    std::declval<SerpentineGateSelector &>().confirm_crossing(
      std::declval<const VerifiedGateCrossing &>())));

constexpr std::uint64_t kTrackerSourceInstance = 1001U;
constexpr std::uint64_t kWorldFrameEpoch = 7U;
constexpr std::uint64_t kMonotonicClockEpoch = 21U;

static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionStatus::TargetReady) == 0U);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionStatus::NeedMoreEvidence) == 1U);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionStatus::Ambiguous) == 2U);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionStatus::ReacquirePending) == 3U);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionStatus::CourseComplete) == 4U);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionStatus::ResetRequired) == 5U);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionStatus::InvalidInput) == 6U);
static_assert(std::is_same_v<
    std::underlying_type_t<SerpentineSelectionStatus>, std::uint8_t>);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionReason::None) == 0U);
static_assert(
  static_cast<std::uint8_t>(SerpentineSelectionReason::TargetResolved) == 1U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::CandidateTracksInsufficient) == 2U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::ProjectionNumericInvalid) == 3U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::NoRobustHypothesis) == 4U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::MultipleRobustHypotheses) == 5U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::HypothesisBudgetExhausted) == 6U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::UnselectedTrackConflict) == 7U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::RebindNoCandidate) == 8U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::RebindMultipleCandidates) == 9U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::RebindFutureSlotConflict) == 10U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::TargetLeaseExpired) == 11U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::CourseCompleted) == 12U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::InvalidSnapshot) == 13U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::SnapshotProvenanceMismatch) == 14U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::SnapshotRollback) == 15U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::ResetLatched) == 16U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::NumericEnvironmentUnsupported) == 17U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::DuplicateEligibleTrackId) == 18U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::CandidateLimitExceeded) == 19U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::RebindAliasBudgetExhausted) == 20U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::InternalFailure) == 21U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::SnapshotTimeInvalid) == 22U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::InternalPlanUnavailable) == 23U);
static_assert(
  static_cast<std::uint8_t>(
    SerpentineSelectionReason::RebindUncertainCandidate) == 24U);
static_assert(std::is_same_v<
    std::underlying_type_t<SerpentineSelectionReason>, std::uint8_t>);
static_assert(std::is_trivially_copyable_v<SerpentineSelectionDiagnostics>);
static_assert(
  sizeof(SerpentineSelectionDiagnostics) == 8U * sizeof(std::uint32_t));

CourseFrame test_course_frame(
  const std::uint64_t source_instance = kTrackerSourceInstance,
  const std::uint64_t world_frame_epoch = kWorldFrameEpoch,
  const std::uint64_t monotonic_clock_epoch = kMonotonicClockEpoch,
  const double start_heading_rad = 0.0,
  const double start_position_error_radius_m = 0.0)
{
  CourseFrame frame;
  frame.start_position = {0.0, 0.0};
  frame.start_heading_rad = start_heading_rad;
  frame.expected_tracker_source_instance = source_instance;
  frame.world_frame_epoch = world_frame_epoch;
  frame.monotonic_clock_epoch = monotonic_clock_epoch;
  frame.start_position_error_radius_m = start_position_error_radius_m;
  return frame;
}

GateTrackConfig test_tracker_config(const double association_distance_m = 0.02)
{
  GateTrackConfig config;
  config.association_distance_m = association_distance_m;
  config.confirmations_required = 1U;
  config.max_age_s = 2.0;
  config.maximum_stable_center_deviation_m = 0.75;
  config.maximum_stable_normal_angle_rad = 0.5;
  config.maximum_identity_center_deviation_m = 1.0;
  config.maximum_identity_normal_angle_rad = 0.75;
  return config;
}

class TestSnapshotStream
{
public:
  explicit TestSnapshotStream(
    const std::uint64_t source_instance = kTrackerSourceInstance,
    const std::uint64_t world_frame_epoch = kWorldFrameEpoch,
    const std::uint64_t monotonic_clock_epoch = kMonotonicClockEpoch,
    const double association_distance_m = 0.02)
  : source_instance_(source_instance), world_frame_epoch_(world_frame_epoch),
    monotonic_clock_epoch_(monotonic_clock_epoch),
    manager_(
      {source_instance, world_frame_epoch, monotonic_clock_epoch},
      test_tracker_config(association_distance_m))
  {
  }

  TestSnapshotStream(
    const std::uint64_t source_instance,
    const std::uint64_t world_frame_epoch,
    const std::uint64_t monotonic_clock_epoch,
    const GateTrackConfig tracker_config)
  : source_instance_(source_instance), world_frame_epoch_(world_frame_epoch),
    monotonic_clock_epoch_(monotonic_clock_epoch),
    manager_(
      {source_instance, world_frame_epoch, monotonic_clock_epoch},
      tracker_config)
  {
  }

  GateTrackSnapshot update(
    const std::vector<GateTrack> & specifications, const double snapshot_time_s)
  {
    std::vector<GateObservation> observations;
    observations.reserve(specifications.size());
    for (const auto & specification : specifications) {
      GateObservation observation;
      observation.shape = specification.shape;
      observation.center = specification.center;
      observation.normal = specification.normal;
      observation.quality = specification.quality;
      observation.partial = specification.last_observation_partial ||
        !specification.confirmed;
      observation.stamp_s = std::isfinite(specification.last_seen_s) ?
        specification.last_seen_s : snapshot_time_s;
      observation.center_uncertainty_m = specification.center_error_radius_m;
      observation.normal_angle_uncertainty_rad =
        specification.normal_angle_error_rad;
      observations.push_back(observation);
    }
    return manager_.update(
      {source_instance_, world_frame_epoch_, monotonic_clock_epoch_,
        snapshot_time_s, std::move(observations)});
  }

  void reset_for_new_monotonic_clock_epoch(const std::uint64_t new_epoch)
  {
    manager_.reset_for_new_monotonic_clock_epoch(new_epoch);
    monotonic_clock_epoch_ = new_epoch;
  }

private:
  std::uint64_t source_instance_;
  std::uint64_t world_frame_epoch_;
  std::uint64_t monotonic_clock_epoch_;
  GateTrackManager manager_;
};

class SealedSelectorHarness
{
public:
  SealedSelectorHarness(
    SerpentineCourseConfig config, const CourseFrame course_frame,
    const double association_distance_m = 0.02)
  : course_frame_(course_frame), association_distance_m_(association_distance_m),
    selector_(std::move(config), course_frame),
    snapshots_(std::make_unique<TestSnapshotStream>(
        course_frame.expected_tracker_source_instance,
        course_frame.world_frame_epoch,
        course_frame.monotonic_clock_epoch, association_distance_m))
  {
  }

  SerpentineSelection select(
    const std::vector<GateTrack> & specifications, const double snapshot_time_s,
    const std::uint64_t world_frame_epoch)
  {
    if (world_frame_epoch != course_frame_.world_frame_epoch) {
      TestSnapshotStream mismatched{
        course_frame_.expected_tracker_source_instance, world_frame_epoch,
        course_frame_.monotonic_clock_epoch};
      const auto snapshot = mismatched.update(specifications, snapshot_time_s);
      return selector_.select(snapshot);
    }
    const auto snapshot = snapshots_->update(specifications, snapshot_time_s);
    return selector_.select(snapshot);
  }

  CrossingResult confirm_crossing(const VerifiedGateCrossing & crossing)
  {
    return selector_.confirm_crossing(crossing);
  }

  void reset(const CourseFrame course_frame)
  {
    selector_.reset(course_frame);
    course_frame_ = course_frame;
    snapshots_ = std::make_unique<TestSnapshotStream>(
      course_frame.expected_tracker_source_instance,
      course_frame.world_frame_epoch,
      course_frame.monotonic_clock_epoch, association_distance_m_);
  }

  std::size_t completed_gate_count() const noexcept
  {
    return selector_.completed_gate_count();
  }

  bool course_complete() const noexcept
  {
    return selector_.course_complete();
  }

private:
  CourseFrame course_frame_;
  double association_distance_m_;
  SerpentineGateSelector selector_;
  std::unique_ptr<TestSnapshotStream> snapshots_;
};

SerpentineCourseConfig test_config(const std::vector<std::size_t> & leg_gate_counts)
{
  SerpentineCourseConfig config;
  config.leg_gate_counts = leg_gate_counts;
  config.sweep_lateral_sign = leg_gate_counts.size() > 1U ? 1 : 0;
  config.minimum_track_quality = 0.5;
  config.maximum_track_age_s = 1.0;
  config.maximum_row_lateral_residual_m = 0.25;
  config.minimum_gate_spacing_m = 1.0;
  config.maximum_gate_spacing_m = 4.0;
  config.maximum_initial_lateral_offset_m = 0.5;
  config.minimum_inter_leg_lateral_offset_m = 1.5;
  config.maximum_inter_leg_lateral_offset_m = 2.5;
  config.maximum_transition_distance_m = 5.01;
  config.maximum_first_gate_backward_m = 0.25;
  config.maximum_leg_lateral_slope = 0.26;
  config.target_rebind_radius_m = 0.35;
  config.completed_exclusion_radius_m = 0.6;
  config.maximum_candidate_tracks = 24U;
  config.maximum_hypotheses = 4096U;
  return config;
}

GateTrack track(
  const std::uint64_t id, const double x, const double y, const double z,
  const GateShape shape,
  const double stamp_s = std::numeric_limits<double>::quiet_NaN())
{
  return GateTrack{
    id,
    shape,
    {x, y, z},
    {1.0, 0.0, 0.0},
    0.9,
    false,
    stamp_s,
    4U,
    4U,
    true};
}

TEST(SerpentineGateSelector, SelectsOnlyFromASealedGateTrackSnapshot)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const auto snapshot = snapshots.update(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
      track(12U, 7.0, 0.0, 1.0, GateShape::Circle)},
    10.1);

  const auto selection = selector.select(snapshot);

  ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
  EXPECT_EQ(selection.reason, SerpentineSelectionReason::TargetResolved);
  EXPECT_EQ(selection.diagnostics.eligible_candidate_count, 3U);
  EXPECT_EQ(selection.diagnostics.required_candidate_count, 3U);
  EXPECT_EQ(selection.diagnostics.robust_hypothesis_count, 1U);
  ASSERT_TRUE(selection.active_target.has_value());
  EXPECT_DOUBLE_EQ(selection.active_target->track.center[0], 3.0);
}

TEST(SerpentineGateSelector, SealsAtMostThreeOrderedFreshGatesFromOneSnapshot)
{
  SerpentineGateSelector selector(
    test_config({4U}), test_course_frame());
  TestSnapshotStream snapshots;
  const auto snapshot = snapshots.update(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.0, 1.1, GateShape::Rectangle),
      track(12U, 7.0, 0.0, 1.2, GateShape::Circle),
      track(13U, 9.0, 0.0, 1.3, GateShape::Rectangle)},
    10.1);
  const auto expected_batch_revision = snapshot.batch_revision();

  const auto result = selector.select_with_ordered_fresh_prefix(snapshot);

  ASSERT_EQ(result.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(result.selection().active_target.has_value());
  ASSERT_TRUE(result.ordered_fresh_gate_prefix().has_value());
  const auto & prefix = *result.ordered_fresh_gate_prefix();
  EXPECT_EQ(prefix.tracker_source_instance(), kTrackerSourceInstance);
  EXPECT_EQ(prefix.world_frame_epoch(), kWorldFrameEpoch);
  EXPECT_EQ(prefix.monotonic_clock_epoch(), kMonotonicClockEpoch);
  EXPECT_EQ(prefix.batch_revision(), expected_batch_revision);
  EXPECT_DOUBLE_EQ(prefix.snapshot_time_s(), 10.1);
  EXPECT_EQ(prefix.completed_gate_count(), 0U);
  ASSERT_EQ(prefix.gate_count(), OrderedFreshGatePrefix::kMaximumGateCount);
  EXPECT_EQ(
    prefix.stop_reason(),
    OrderedFreshGatePrefixStopReason::CapacityReached);
  EXPECT_FALSE(prefix.first_blocked_slot().has_value());
  const auto & gates = prefix.gates();
  EXPECT_EQ(gates[0U].slot, result.selection().active_target->slot);
  EXPECT_EQ(gates[0U].track.id, result.selection().active_target->track.id);
  EXPECT_EQ(
    gates[0U].track.geometry_revision,
    result.selection().active_target->track.geometry_revision);
  EXPECT_EQ(gates[0U].track.center, result.selection().active_target->track.center);
  EXPECT_EQ(gates[0U].locked_center, result.selection().active_target->locked_center);
  EXPECT_EQ(gates[0U].rebound, result.selection().active_target->rebound);
  EXPECT_EQ(gates[0U].slot, (LogicalGateSlot{0U, 0U, 0U}));
  EXPECT_EQ(gates[1U].slot, (LogicalGateSlot{0U, 1U, 1U}));
  EXPECT_EQ(gates[2U].slot, (LogicalGateSlot{0U, 2U, 2U}));
  EXPECT_DOUBLE_EQ(gates[0U].track.center[0], 3.0);
  EXPECT_DOUBLE_EQ(gates[1U].track.center[0], 5.0);
  EXPECT_DOUBLE_EQ(gates[2U].track.center[0], 7.0);
  EXPECT_FALSE(gates[1U].rebound);
  EXPECT_FALSE(gates[2U].rebound);
  for (std::size_t index = 1U; index < prefix.gate_count(); ++index) {
    const auto found = std::find_if(
      snapshot.tracks().begin(), snapshot.tracks().end(),
      [&gates, index](const GateTrack & candidate) {
        return candidate.id == gates[index].track.id;
      });
    ASSERT_NE(found, snapshot.tracks().end());
    EXPECT_EQ(gates[index].track.geometry_revision, found->geometry_revision);
    EXPECT_EQ(gates[index].track.center, found->center);
    EXPECT_EQ(gates[index].track.normal, found->normal);
    EXPECT_DOUBLE_EQ(gates[index].track.last_seen_s, found->last_seen_s);
    EXPECT_DOUBLE_EQ(gates[index].track.quality, found->quality);
    EXPECT_EQ(gates[index].track.confirmed, found->confirmed);
    EXPECT_EQ(
      gates[index].track.last_observation_partial,
      found->last_observation_partial);
    EXPECT_DOUBLE_EQ(
      gates[index].track.center_error_radius_m,
      found->center_error_radius_m);
    EXPECT_DOUBLE_EQ(
      gates[index].track.normal_angle_error_rad,
      found->normal_angle_error_rad);
  }
}

TEST(SerpentineGateSelector, NonReadySelectionNeverCarriesAnOrderedFreshPrefix)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const auto snapshot = snapshots.update(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.0, 1.0, GateShape::Circle)},
    10.1);

  const auto result = selector.select_with_ordered_fresh_prefix(snapshot);

  EXPECT_EQ(
    result.selection().status,
    SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(result.selection().active_target.has_value());
  EXPECT_FALSE(result.ordered_fresh_gate_prefix().has_value());
}

TEST(SerpentineGateSelector, IncrementalObservedPrefixExpandsFromOneToThreeGates)
{
  auto config = test_config({3U});
  config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots;

  const auto one = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(10U, 3.0, 0.0, 1.0, GateShape::Circle)}, 10.1));

  ASSERT_EQ(one.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(one.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(one.ordered_fresh_gate_prefix()->gate_count(), 1U);
  EXPECT_DOUBLE_EQ(
    one.ordered_fresh_gate_prefix()->gates()[0U].track.center[0], 3.0);
  EXPECT_EQ(
    one.ordered_fresh_gate_prefix()->stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureSlotUnobserved);
  ASSERT_TRUE(
    one.ordered_fresh_gate_prefix()->first_blocked_slot().has_value());
  EXPECT_EQ(
    *one.ordered_fresh_gate_prefix()->first_blocked_slot(),
    (LogicalGateSlot{0U, 1U, 1U}));

  const auto two = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
        track(11U, 5.0, 0.0, 1.2, GateShape::Rectangle)},
      10.2));

  ASSERT_EQ(two.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(two.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(two.ordered_fresh_gate_prefix()->gate_count(), 2U);
  EXPECT_DOUBLE_EQ(
    two.ordered_fresh_gate_prefix()->gates()[0U].track.center[0], 3.0);
  EXPECT_DOUBLE_EQ(
    two.ordered_fresh_gate_prefix()->gates()[1U].track.center[0], 5.0);
  EXPECT_EQ(
    two.ordered_fresh_gate_prefix()->stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureSlotUnobserved);

  const auto three = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
        track(11U, 5.0, 0.0, 1.2, GateShape::Rectangle),
        track(12U, 7.0, 0.0, 0.8, GateShape::Circle)},
      10.3));

  ASSERT_EQ(three.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(three.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(three.ordered_fresh_gate_prefix()->gate_count(), 3U);
  EXPECT_DOUBLE_EQ(
    three.ordered_fresh_gate_prefix()->gates()[2U].track.center[0], 7.0);
  EXPECT_EQ(
    three.ordered_fresh_gate_prefix()->stop_reason(),
    OrderedFreshGatePrefixStopReason::CurrentLegEnd);
  EXPECT_FALSE(
    three.ordered_fresh_gate_prefix()->first_blocked_slot().has_value());
}

TEST(SerpentineGateSelector, IncrementalPrefixRebasesWhenAnEarlierRowGateAppears)
{
  auto config = test_config({3U});
  config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots;

  const auto initial = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(10U, 3.0, 0.0, 1.0, GateShape::Circle)}, 10.1));
  ASSERT_EQ(initial.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial.selection().active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, initial.selection().active_target->slot,
        initial.selection().active_target->track.id, 10.15, true}),
    CrossingResult::OrderedLegIncomplete);

  const auto rebased = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(20U, 1.0, 0.0, 1.1, GateShape::Rectangle),
        track(10U, 3.0, 0.0, 1.0, GateShape::Circle)},
      10.2));

  ASSERT_EQ(rebased.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(rebased.selection().active_target.has_value());
  EXPECT_DOUBLE_EQ(
    rebased.selection().active_target->track.center[0],
    1.0);
  EXPECT_EQ(rebased.selection().active_target->slot.slot_index, 0U);
  ASSERT_TRUE(rebased.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(rebased.ordered_fresh_gate_prefix()->gate_count(), 2U);
  EXPECT_DOUBLE_EQ(
    rebased.ordered_fresh_gate_prefix()->gates()[0U].track.center[0],
    1.0);
  EXPECT_DOUBLE_EQ(
    rebased.ordered_fresh_gate_prefix()->gates()[1U].track.center[0],
    3.0);
  EXPECT_EQ(
    rebased.ordered_fresh_gate_prefix()->stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureSlotUnobserved);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, IncrementalFullPlanRechecksANewEarlierRowGate)
{
  auto config = test_config({3U});
  config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots;

  const auto initial = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
        track(11U, 5.0, 0.0, 1.0, GateShape::Rectangle),
        track(12U, 7.0, 0.0, 1.0, GateShape::Circle)},
      10.1));
  ASSERT_EQ(initial.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial.selection().active_target.has_value());
  EXPECT_EQ(selector.completed_gate_count(), 0U);

  const auto rechecked = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(20U, 1.0, 0.0, 1.1, GateShape::Rectangle),
        track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
        track(11U, 5.0, 0.0, 1.0, GateShape::Rectangle),
        track(12U, 7.0, 0.0, 1.0, GateShape::Circle)},
      10.2));

  EXPECT_EQ(rechecked.selection().status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(rechecked.selection().active_target.has_value());
  EXPECT_FALSE(rechecked.ordered_fresh_gate_prefix().has_value());
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, IncrementalPlanNeverReordersAfterACrossing)
{
  auto config = test_config({3U});
  config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots;

  const auto initial = selector.select(
    snapshots.update(
      {track(10U, 1.0, 0.0, 1.0, GateShape::Circle),
        track(11U, 3.0, 0.0, 1.0, GateShape::Rectangle),
        track(12U, 5.0, 0.0, 1.0, GateShape::Circle)},
      10.1));
  ASSERT_EQ(initial.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, initial.active_target->slot,
        initial.active_target->track.id, 10.15, true}),
    CrossingResult::Accepted);
  ASSERT_EQ(selector.completed_gate_count(), 1U);

  const auto conflict = selector.select(
    snapshots.update(
      {track(10U, 1.0, 0.0, 1.0, GateShape::Circle),
        track(20U, 2.0, 0.0, 1.1, GateShape::Rectangle),
        track(11U, 3.0, 0.0, 1.0, GateShape::Rectangle),
        track(12U, 5.0, 0.0, 1.0, GateShape::Circle)},
      10.2));

  EXPECT_EQ(conflict.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_EQ(
    conflict.reason,
    SerpentineSelectionReason::UnselectedTrackConflict);
  EXPECT_FALSE(conflict.active_target.has_value());
  EXPECT_EQ(selector.completed_gate_count(), 1U);
}

TEST(SerpentineGateSelector, IncompleteIncrementalLegCannotAcceptCrossing)
{
  auto config = test_config({3U});
  config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots;
  const auto selected = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {track(10U, 3.0, 0.0, 1.0, GateShape::Circle)}, 10.1));
  ASSERT_EQ(selected.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(selected.selection().active_target.has_value());
  const auto & target = *selected.selection().active_target;

  const auto crossing = selector.confirm_crossing(
    {kWorldFrameEpoch, target.slot, target.track.id, 10.2, true});

  EXPECT_EQ(crossing, CrossingResult::OrderedLegIncomplete);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
  EXPECT_FALSE(selector.course_complete());
}

TEST(SerpentineGateSelector, IncrementalLockedGateSurvivesSafeObservationHysteresis)
{
  auto config = test_config({3U});
  config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots;
  auto locked_gate = track(10U, 3.0, 0.0, 1.0, GateShape::Circle);
  const auto initial = selector.select_with_ordered_fresh_prefix(
    snapshots.update({locked_gate}, 10.1));
  ASSERT_EQ(initial.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial.selection().active_target.has_value());
  const auto locked_id = initial.selection().active_target->track.id;

  locked_gate.last_observation_partial = true;
  const auto partial = selector.select_with_ordered_fresh_prefix(
    snapshots.update({locked_gate}, 10.2));
  ASSERT_EQ(partial.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(partial.selection().active_target.has_value());
  EXPECT_EQ(partial.selection().active_target->track.id, locked_id);
  EXPECT_TRUE(partial.selection().active_target->track.last_observation_partial);
  ASSERT_TRUE(partial.ordered_fresh_gate_prefix().has_value());
  EXPECT_EQ(partial.ordered_fresh_gate_prefix()->gate_count(), 1U);

  locked_gate.last_observation_partial = false;
  locked_gate.quality = 0.4;
  auto unplanned_low_quality =
    track(11U, 5.0, 0.0, 1.0, GateShape::Rectangle);
  unplanned_low_quality.quality = 0.4;
  const auto low_quality = selector.select_with_ordered_fresh_prefix(
    snapshots.update({locked_gate, unplanned_low_quality}, 10.3));
  ASSERT_EQ(
    low_quality.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(low_quality.selection().active_target.has_value());
  EXPECT_EQ(low_quality.selection().active_target->track.id, locked_id);
  ASSERT_TRUE(low_quality.ordered_fresh_gate_prefix().has_value());
  EXPECT_EQ(low_quality.ordered_fresh_gate_prefix()->gate_count(), 1U);
  EXPECT_EQ(
    low_quality.ordered_fresh_gate_prefix()->stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureSlotUnobserved);
  EXPECT_EQ(low_quality.selection().diagnostics.eligible_candidate_count, 1U);

}

TEST(SerpentineGateSelector, IncrementalLockedGateCanUseHeldConfirmedGeometry)
{
  auto course_config = test_config({3U});
  course_config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(course_config, test_course_frame());
  auto tracker_config = test_tracker_config(0.75);
  tracker_config.confirmations_required = 3U;
  tracker_config.maximum_stable_center_deviation_m = 0.20;
  tracker_config.maximum_consecutive_full_outliers = 1U;
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch,
    tracker_config};
  const auto nominal = track(10U, 3.0, 0.0, 1.0, GateShape::Circle);
  (void)snapshots.update({nominal}, 10.0);
  (void)snapshots.update({nominal}, 10.1);
  const auto initial = selector.select_with_ordered_fresh_prefix(
    snapshots.update({nominal}, 10.2));
  ASSERT_EQ(initial.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial.selection().active_target.has_value());
  const auto locked_id = initial.selection().active_target->track.id;

  auto outlier = nominal;
  outlier.center[0] = 3.30;
  outlier.quality = 0.2;
  const auto held_geometry = selector.select_with_ordered_fresh_prefix(
    snapshots.update({outlier}, 10.3));
  ASSERT_EQ(
    held_geometry.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(held_geometry.selection().active_target.has_value());
  EXPECT_EQ(held_geometry.selection().active_target->track.id, locked_id);
  EXPECT_TRUE(
    held_geometry.selection().active_target->track.
    geometry_held_from_prior_full_observation);
  ASSERT_TRUE(held_geometry.ordered_fresh_gate_prefix().has_value());
  EXPECT_EQ(held_geometry.ordered_fresh_gate_prefix()->gate_count(), 1U);
  EXPECT_EQ(
    held_geometry.selection().diagnostics.eligible_candidate_count, 1U);
}

TEST(SerpentineGateSelector, HeldGeometryCannotAcquireANewIncrementalGate)
{
  auto course_config = test_config({3U});
  course_config.allow_incremental_leg_acquisition = true;
  SerpentineGateSelector selector(course_config, test_course_frame());
  auto tracker_config = test_tracker_config(0.75);
  tracker_config.confirmations_required = 3U;
  tracker_config.maximum_stable_center_deviation_m = 0.20;
  tracker_config.maximum_consecutive_full_outliers = 1U;
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch,
    tracker_config};
  const auto nominal = track(20U, 5.0, 0.0, 1.0, GateShape::Rectangle);
  (void)snapshots.update({nominal}, 20.0);
  (void)snapshots.update({nominal}, 20.1);
  (void)snapshots.update({nominal}, 20.2);
  auto outlier = nominal;
  outlier.center[0] = 5.30;

  const auto result = selector.select_with_ordered_fresh_prefix(
    snapshots.update({outlier}, 20.3));

  EXPECT_EQ(
    result.selection().status,
    SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_EQ(
    result.selection().reason,
    SerpentineSelectionReason::CandidateTracksInsufficient);
  EXPECT_EQ(result.selection().diagnostics.eligible_candidate_count, 0U);
  EXPECT_FALSE(result.ordered_fresh_gate_prefix().has_value());
}

TEST(SerpentineGateSelector, FreshPrefixStopsAtTheFirstMissingExactFutureTrack)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select_with_ordered_fresh_prefix(
    snapshots.update(initial, 10.1));
  ASSERT_TRUE(locked.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(locked.ordered_fresh_gate_prefix()->gate_count(), 3U);

  const auto refreshed_snapshot =
    snapshots.update({initial[0U], initial[2U]}, 12.2);
  const auto later_gate = std::find_if(
    refreshed_snapshot.tracks().begin(), refreshed_snapshot.tracks().end(),
    [](const GateTrack & candidate) {
      return candidate.confirmed && candidate.center[0] == 7.0;
    });
  ASSERT_NE(later_gate, refreshed_snapshot.tracks().end());
  const auto refreshed = selector.select_with_ordered_fresh_prefix(
    refreshed_snapshot);

  ASSERT_EQ(
    refreshed.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(refreshed.ordered_fresh_gate_prefix().has_value());
  const auto & prefix = *refreshed.ordered_fresh_gate_prefix();
  EXPECT_EQ(prefix.gate_count(), 1U);
  EXPECT_DOUBLE_EQ(
    prefix.gates()[0U].track.center[0], 3.0);
  EXPECT_EQ(
    prefix.stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureExactTrackAbsent);
  ASSERT_TRUE(prefix.first_blocked_slot().has_value());
  EXPECT_EQ(*prefix.first_blocked_slot(), (LogicalGateSlot{0U, 1U, 1U}));
  EXPECT_EQ(prefix.possible_candidate_count(), 0U);
}

TEST(SerpentineGateSelector, FreshPrefixRejectsAnUncertainExactFutureTrack)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 0.5};
  std::vector<GateTrack> gates{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  ASSERT_EQ(
    selector.select_with_ordered_fresh_prefix(
      snapshots.update(gates, 10.1)).selection().status,
    SerpentineSelectionStatus::TargetReady);
  gates[1U].center_error_radius_m = 0.4;

  const auto refreshed = selector.select_with_ordered_fresh_prefix(
    snapshots.update(gates, 10.2));

  ASSERT_EQ(
    refreshed.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(refreshed.ordered_fresh_gate_prefix().has_value());
  const auto & uncertain_prefix = *refreshed.ordered_fresh_gate_prefix();
  EXPECT_EQ(uncertain_prefix.gate_count(), 1U);
  EXPECT_EQ(
    uncertain_prefix.stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureExactTrackUncertain);
  ASSERT_TRUE(uncertain_prefix.first_blocked_slot().has_value());
  EXPECT_EQ(
    *uncertain_prefix.first_blocked_slot(),
    (LogicalGateSlot{0U, 1U, 1U}));
}

TEST(SerpentineGateSelector, FreshPrefixDistinguishesAnIncompatibleExactTrack)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 0.9};
  std::vector<GateTrack> gates{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  ASSERT_EQ(
    selector.select_with_ordered_fresh_prefix(
      snapshots.update(gates, 10.1)).selection().status,
    SerpentineSelectionStatus::TargetReady);
  gates[1U].center[0] = 5.6;

  const auto refreshed = selector.select_with_ordered_fresh_prefix(
    snapshots.update(gates, 10.2));

  ASSERT_EQ(
    refreshed.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(refreshed.ordered_fresh_gate_prefix().has_value());
  const auto & prefix = *refreshed.ordered_fresh_gate_prefix();
  EXPECT_EQ(prefix.gate_count(), 1U);
  EXPECT_EQ(
    prefix.stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureExactTrackIncompatible);
  ASSERT_TRUE(prefix.first_blocked_slot().has_value());
  EXPECT_EQ(
    *prefix.first_blocked_slot(),
    (LogicalGateSlot{0U, 1U, 1U}));
  EXPECT_EQ(prefix.possible_candidate_count(), 0U);
  EXPECT_EQ(prefix.compatible_candidate_count(), 0U);
}

TEST(SerpentineGateSelector, FreshPrefixRejectsAFutureSlotCompetitor)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  ASSERT_EQ(
    selector.select_with_ordered_fresh_prefix(
      snapshots.update(initial, 10.1)).selection().status,
    SerpentineSelectionStatus::TargetReady);
  auto with_competitor = initial;
  with_competitor.push_back(
    track(99U, 5.1, 0.0, 1.0, GateShape::Rectangle));

  const auto refreshed = selector.select_with_ordered_fresh_prefix(
    snapshots.update(with_competitor, 10.2));

  ASSERT_EQ(
    refreshed.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(refreshed.ordered_fresh_gate_prefix().has_value());
  const auto & ambiguous_prefix = *refreshed.ordered_fresh_gate_prefix();
  EXPECT_EQ(ambiguous_prefix.gate_count(), 1U);
  EXPECT_EQ(
    ambiguous_prefix.stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureSlotAmbiguous);
  EXPECT_EQ(ambiguous_prefix.possible_candidate_count(), 2U);
}

TEST(SerpentineGateSelector, FreshPrefixRejectsCrossSlotOverlap)
{
  auto config = test_config({3U});
  config.target_rebind_radius_m = 0.62;
  config.completed_exclusion_radius_m = 0.7;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 0.55};
  const std::vector<GateTrack> initial{
    track(10U, 2.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 4.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 5.1, 0.0, 1.0, GateShape::Circle),
  };
  ASSERT_EQ(
    selector.select_with_ordered_fresh_prefix(
      snapshots.update(initial, 10.1)).selection().status,
    SerpentineSelectionStatus::TargetReady);
  auto with_overlap = initial;
  // The exact slot-1 track remains its only possible/compatible candidate,
  // but its current uncertainty enclosure also reaches slot 2. This makes the
  // test depend specifically on the cross-slot rejection branch.
  with_overlap[1U].center_error_radius_m = 0.49;

  const auto refreshed = selector.select_with_ordered_fresh_prefix(
    snapshots.update(with_overlap, 10.2));

  ASSERT_EQ(
    refreshed.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(refreshed.ordered_fresh_gate_prefix().has_value());
  const auto & conflict_prefix = *refreshed.ordered_fresh_gate_prefix();
  EXPECT_EQ(conflict_prefix.gate_count(), 1U);
  EXPECT_EQ(
    conflict_prefix.stop_reason(),
    OrderedFreshGatePrefixStopReason::CrossSlotConflict);
  EXPECT_EQ(conflict_prefix.possible_candidate_count(), 1U);
  EXPECT_EQ(conflict_prefix.compatible_candidate_count(), 1U);
  EXPECT_EQ(conflict_prefix.cross_slot_conflict_count(), 1U);
}

TEST(SerpentineGateSelector, FreshPrefixDoesNotRebindAFutureSlotEarly)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select_with_ordered_fresh_prefix(
    snapshots.update(initial, 10.1));
  ASSERT_TRUE(locked.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(locked.ordered_fresh_gate_prefix()->gate_count(), 3U);
  const auto original_future_id =
    locked.ordered_fresh_gate_prefix()->gates()[1U].track.id;

  const std::vector<GateTrack> replacement_visible{
    initial[0U],
    track(99U, 5.1, 0.0, 1.0, GateShape::Rectangle),
    initial[2U],
  };
  const auto before_crossing_snapshot =
    snapshots.update(replacement_visible, 11.2);
  const auto replacement_track = std::find_if(
    before_crossing_snapshot.tracks().begin(),
    before_crossing_snapshot.tracks().end(),
    [](const GateTrack & candidate) {
      return candidate.confirmed && candidate.center[0] == 5.1;
    });
  ASSERT_NE(replacement_track, before_crossing_snapshot.tracks().end());
  ASSERT_NE(replacement_track->id, original_future_id);
  const auto before_crossing = selector.select_with_ordered_fresh_prefix(
    before_crossing_snapshot);
  ASSERT_EQ(
    before_crossing.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(before_crossing.selection().active_target.has_value());
  ASSERT_TRUE(before_crossing.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(before_crossing.ordered_fresh_gate_prefix()->gate_count(), 1U);
  EXPECT_EQ(
    before_crossing.ordered_fresh_gate_prefix()->stop_reason(),
    OrderedFreshGatePrefixStopReason::FutureExactTrackIneligible);
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, before_crossing.selection().active_target->slot,
        before_crossing.selection().active_target->track.id, 11.21, true}),
    CrossingResult::Accepted);

  auto revoked_replacement = replacement_visible[1U];
  revoked_replacement.confirmed = false;
  revoked_replacement.last_observation_partial = true;
  const auto after_crossing = selector.select_with_ordered_fresh_prefix(
    snapshots.update(
      {initial[0U], initial[1U], revoked_replacement, initial[2U]}, 11.3));

  ASSERT_EQ(
    after_crossing.selection().status,
    SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(after_crossing.selection().active_target.has_value());
  EXPECT_EQ(
    after_crossing.selection().active_target->track.id,
    original_future_id);
  EXPECT_FALSE(after_crossing.selection().active_target->rebound);
}

TEST(SerpentineGateSelector, FreshPrefixNeverCrossesTheCurrentLegBoundary)
{
  SerpentineGateSelector selector(
    test_config({3U, 3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(22U, 3.0, 2.0, 0.5, GateShape::Circle),
    track(11U, 7.0, 0.0, 2.8, GateShape::Circle),
    track(20U, 9.0, 2.0, 1.1, GateShape::Rectangle),
    track(10U, 5.0, 0.0, 3.0, GateShape::Rectangle),
    track(21U, 6.0, 2.0, 2.4, GateShape::Circle),
    track(12U, 9.0, 0.0, 0.8, GateShape::Circle),
  };
  auto result = selector.select_with_ordered_fresh_prefix(
    snapshots.update(tracks, 10.1));
  ASSERT_TRUE(result.ordered_fresh_gate_prefix().has_value());
  ASSERT_EQ(result.ordered_fresh_gate_prefix()->gate_count(), 3U);

  for (std::size_t completed = 0U; completed < 2U; ++completed) {
    ASSERT_TRUE(result.selection().active_target.has_value());
    ASSERT_EQ(
      selector.confirm_crossing(
        {kWorldFrameEpoch, result.selection().active_target->slot,
          result.selection().active_target->track.id,
          10.15 + static_cast<double>(completed) * 0.1, true}),
      CrossingResult::Accepted);
    result = selector.select_with_ordered_fresh_prefix(
      snapshots.update(
        tracks, 10.2 + static_cast<double>(completed) * 0.1));
  }

  ASSERT_EQ(result.selection().status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(result.selection().active_target.has_value());
  ASSERT_TRUE(result.ordered_fresh_gate_prefix().has_value());
  EXPECT_EQ(result.selection().active_target->slot.leg_index, 0U);
  EXPECT_EQ(result.selection().active_target->slot.slot_index, 2U);
  EXPECT_EQ(result.ordered_fresh_gate_prefix()->completed_gate_count(), 2U);
  ASSERT_EQ(result.ordered_fresh_gate_prefix()->gate_count(), 1U);
  EXPECT_EQ(
    result.ordered_fresh_gate_prefix()->stop_reason(),
    OrderedFreshGatePrefixStopReason::CurrentLegEnd);
  EXPECT_EQ(
    result.ordered_fresh_gate_prefix()->gates()[0U].slot,
    result.selection().active_target->slot);
}

TEST(SerpentineGateSelector, RejectsZeroSnapshotProvenanceExpectations)
{
  auto zero_source = test_course_frame();
  zero_source.expected_tracker_source_instance = 0U;
  EXPECT_THROW(
    SerpentineGateSelector(test_config({3U}), zero_source),
    std::invalid_argument);

  auto zero_world = test_course_frame();
  zero_world.world_frame_epoch = 0U;
  EXPECT_THROW(
    SerpentineGateSelector(test_config({3U}), zero_world),
    std::invalid_argument);

  auto zero_clock = test_course_frame();
  zero_clock.monotonic_clock_epoch = 0U;
  EXPECT_THROW(
    SerpentineGateSelector(test_config({3U}), zero_clock),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, SnapshotProvenanceMismatchLatchesResetRequired)
{
  const std::vector<GateTrack> gates{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto expect_mismatch_latched = [&gates](
    TestSnapshotStream mismatched_stream)
    {
      SerpentineGateSelector selector(
        test_config({3U}), test_course_frame());
      TestSnapshotStream expected_stream;
      const auto mismatched = mismatched_stream.update(gates, 10.1);
      EXPECT_EQ(
        selector.select(mismatched).status,
        SerpentineSelectionStatus::ResetRequired);
      const auto expected = expected_stream.update(gates, 10.2);
      EXPECT_EQ(
        selector.select(expected).status,
        SerpentineSelectionStatus::ResetRequired);
    };

  expect_mismatch_latched(
    TestSnapshotStream{
        kTrackerSourceInstance + 1U, kWorldFrameEpoch,
        kMonotonicClockEpoch});
  expect_mismatch_latched(
    TestSnapshotStream{
        kTrackerSourceInstance, kWorldFrameEpoch + 1U,
        kMonotonicClockEpoch});
  expect_mismatch_latched(
    TestSnapshotStream{
        kTrackerSourceInstance, kWorldFrameEpoch,
        kMonotonicClockEpoch + 1U});
}

TEST(SerpentineGateSelector, MovedFromSnapshotIsInvalidButDoesNotLatchReset)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  auto moved_from = snapshots.update(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
      track(12U, 7.0, 0.0, 1.0, GateShape::Circle)},
    10.1);
  const auto initial_presentation = moved_from;
  const auto locked = selector.select(initial_presentation);
  ASSERT_EQ(locked.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(locked.active_target.has_value());
  const auto valid = std::move(moved_from);

  const auto invalid = selector.select(moved_from);
  EXPECT_EQ(invalid.status, SerpentineSelectionStatus::InvalidInput);
  EXPECT_EQ(invalid.reason, SerpentineSelectionReason::InvalidSnapshot);
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, locked.active_target->slot,
        locked.active_target->track.id, 10.15, true}),
    CrossingResult::NoActiveTarget);
  EXPECT_EQ(
    selector.select(valid).status,
    SerpentineSelectionStatus::TargetReady);
}

TEST(SerpentineGateSelector, BatchRevisionRollbackAtOneTimeRequiresReset)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> gates{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto revision_one = snapshots.update(gates, 10.1);
  const auto revision_two = snapshots.update(gates, 10.1);
  ASSERT_EQ(
    selector.select(revision_two).status,
    SerpentineSelectionStatus::TargetReady);

  EXPECT_EQ(
    selector.select(revision_one).status,
    SerpentineSelectionStatus::ResetRequired);
}

TEST(SerpentineGateSelector, SameRevisionAtDifferentTimeRequiresReset)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream first_source;
  TestSnapshotStream duplicate_source;
  const std::vector<GateTrack> gates{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto first = first_source.update(gates, 10.1);
  const auto conflicting = duplicate_source.update(gates, 10.2);
  ASSERT_EQ(first.batch_revision(), conflicting.batch_revision());
  ASSERT_EQ(
    selector.select(first).status,
    SerpentineSelectionStatus::TargetReady);

  EXPECT_EQ(
    selector.select(conflicting).status,
    SerpentineSelectionStatus::ResetRequired);
}

TEST(SerpentineGateSelector, HigherRevisionAtTheSameTimeIsAllowed)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> gates{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto revision_one = snapshots.update(gates, 10.1);
  snapshots.update(gates, 10.1);
  const auto revision_three = snapshots.update(gates, 10.1);
  ASSERT_GT(revision_three.batch_revision(), revision_one.batch_revision() + 1U);

  EXPECT_EQ(
    selector.select(revision_one).status,
    SerpentineSelectionStatus::TargetReady);
  EXPECT_EQ(
    selector.select(revision_three).status,
    SerpentineSelectionStatus::TargetReady);
}

TEST(SerpentineGateSelector, SameSealedRebindBatchIsIdempotent)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_snapshot = snapshots.update(initial, 10.1);
  const auto locked = selector.select(initial_snapshot);
  ASSERT_TRUE(locked.active_target.has_value());
  const auto locked_track_id = locked.active_target->track.id;

  auto revoked_old_track = initial.front();
  revoked_old_track.last_observation_partial = true;
  const std::vector<GateTrack> replacement{
    revoked_old_track,
    track(99U, 3.1, 0.05, 1.0, GateShape::Rectangle),
    initial[1U],
    initial[2U],
  };
  const auto rebound_snapshot = snapshots.update(replacement, 10.2);
  const auto rebound_snapshot_copy = rebound_snapshot;
  const auto first = selector.select(rebound_snapshot);
  const auto retry = selector.select(rebound_snapshot_copy);

  ASSERT_EQ(first.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_EQ(retry.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(first.active_target.has_value());
  ASSERT_TRUE(retry.active_target.has_value());
  EXPECT_NE(first.active_target->track.id, locked_track_id);
  EXPECT_EQ(retry.active_target->track.id, first.active_target->track.id);
  EXPECT_TRUE(first.active_target->rebound);
  EXPECT_TRUE(retry.active_target->rebound);
}

TEST(SerpentineGateSelector, ExactTrackOutsideThreeDimensionalRebindRadiusIsNotReady)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 0.6};
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_snapshot = snapshots.update(initial, 10.1);
  const auto locked = selector.select(initial_snapshot);
  ASSERT_TRUE(locked.active_target.has_value());

  auto moved_in_height = initial;
  moved_in_height.front().center[2] = 1.4;
  const auto moved_snapshot = snapshots.update(moved_in_height, 10.2);
  const auto selection = selector.select(moved_snapshot);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::ReacquirePending);
  EXPECT_EQ(selection.reason, SerpentineSelectionReason::RebindNoCandidate);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, ExactTrackWhoseErrorBallExceedsRebindRadiusIsNotReady)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 0.6};
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_snapshot = snapshots.update(initial, 10.1);
  ASSERT_EQ(
    selector.select(initial_snapshot).status,
    SerpentineSelectionStatus::TargetReady);

  auto uncertain = initial;
  uncertain.front().center[0] = 3.2;
  uncertain.front().center_error_radius_m = 0.2;
  const auto uncertain_snapshot = snapshots.update(uncertain, 10.2);
  const auto selection = selector.select(uncertain_snapshot);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::ReacquirePending);
  EXPECT_EQ(
    selection.reason,
    SerpentineSelectionReason::RebindUncertainCandidate);
  EXPECT_EQ(selection.diagnostics.rebind_possible_candidate_count, 1U);
  EXPECT_EQ(selection.diagnostics.rebind_compatible_candidate_count, 0U);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, PossibleUncertainCompetitorMakesExactTargetAmbiguous)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_snapshot = snapshots.update(initial, 10.1);
  ASSERT_EQ(
    selector.select(initial_snapshot).status,
    SerpentineSelectionStatus::TargetReady);

  auto uncertain_competitor = track(
    99U, 3.5, 0.0, 1.0, GateShape::Rectangle);
  uncertain_competitor.center_error_radius_m = 0.2;
  auto competing = initial;
  competing.push_back(uncertain_competitor);
  const auto competing_snapshot = snapshots.update(competing, 10.2);
  const auto selection = selector.select(competing_snapshot);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, SelectsCurrentLegWhenAFutureGateIsCloser)
{
  SealedSelectorHarness selector(
    test_config({3U, 3U}), test_course_frame());
  std::vector<GateTrack> tracks{
    track(22U, 3.0, 2.0, 0.5, GateShape::Circle),
    track(11U, 7.0, 0.0, 2.8, GateShape::Circle),
    track(20U, 9.0, 2.0, 1.1, GateShape::Rectangle),
    track(10U, 5.0, 0.0, 3.0, GateShape::Rectangle),
    track(21U, 6.0, 2.0, 2.4, GateShape::Circle),
    track(12U, 9.0, 0.0, 0.8, GateShape::Circle),
  };

  const auto selection = selector.select(tracks, 10.1, 7U);

  ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(selection.active_target.has_value());
  EXPECT_EQ(selection.active_target->slot, (LogicalGateSlot{0U, 0U, 0U}));
  EXPECT_DOUBLE_EQ(selection.active_target->track.center[0], 5.0);
  const auto locked_track_id = selection.active_target->track.id;

  std::reverse(tracks.begin(), tracks.end());
  const auto repeated = selector.select(tracks, 10.2, 7U);
  ASSERT_EQ(repeated.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(repeated.active_target.has_value());
  EXPECT_EQ(repeated.active_target->track.id, locked_track_id);
  EXPECT_DOUBLE_EQ(repeated.active_target->track.center[0], 5.0);
}

TEST(SerpentineGateSelector, NeedsCurrentLegEvidenceEvenWhenFutureLegIsComplete)
{
  SealedSelectorHarness selector(
    test_config({3U, 3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(11U, 7.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 9.0, 0.0, 2.0, GateShape::Circle),
    track(20U, 9.0, 2.0, 1.5, GateShape::Circle),
    track(21U, 6.0, 2.0, 1.5, GateShape::Circle),
    track(22U, 3.0, 2.0, 1.5, GateShape::Circle),
  };

  const auto selection = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, RejectsFourPlausibleSameRowTracksAsAmbiguous)
{
  SealedSelectorHarness selector(
    test_config({3U, 3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(1U, 3.0, 0.0, 0.8, GateShape::Circle),
    track(2U, 5.0, 0.0, 1.4, GateShape::Rectangle),
    track(3U, 7.0, 0.0, 2.0, GateShape::Circle),
    track(4U, 9.0, 0.0, 2.6, GateShape::Rectangle),
  };

  const auto selection = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, RejectsSymmetricRowTieWithoutUsingTrackIds)
{
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(100U, 3.0, 0.4, 1.0, GateShape::Circle),
    track(101U, 5.0, 0.4, 1.0, GateShape::Circle),
    track(102U, 7.0, 0.4, 1.0, GateShape::Circle),
    track(1U, 3.0, -0.4, 2.0, GateShape::Rectangle),
    track(2U, 5.0, -0.4, 2.0, GateShape::Rectangle),
    track(3U, 7.0, -0.4, 2.0, GateShape::Rectangle),
  };

  const auto selection = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, AdvancesOnlyOnVerifiedCurrentSlotCrossing)
{
  SealedSelectorHarness selector(
    test_config({3U, 3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(10U, 5.0, 0.0, 2.4, GateShape::Rectangle),
    track(11U, 7.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 9.0, 0.0, 2.8, GateShape::Circle),
    track(20U, 9.0, 2.0, 0.8, GateShape::Circle),
    track(21U, 6.0, 2.0, 2.2, GateShape::Rectangle),
    track(22U, 3.0, 2.0, 1.6, GateShape::Circle),
  };

  const auto first = selector.select(tracks, 10.1, 7U);
  ASSERT_TRUE(first.active_target.has_value());
  const VerifiedGateCrossing first_crossing{
    7U, first.active_target->slot, first.active_target->track.id, 10.2, true};
  auto unverified = first_crossing;
  unverified.plane_crossing_verified = false;
  EXPECT_EQ(selector.confirm_crossing(unverified), CrossingResult::NotVerified);
  auto wrong_track = first_crossing;
  wrong_track.track_id = 999U;
  EXPECT_EQ(selector.confirm_crossing(wrong_track), CrossingResult::WrongTrack);
  EXPECT_EQ(selector.completed_gate_count(), 0U);

  EXPECT_EQ(selector.confirm_crossing(first_crossing), CrossingResult::Accepted);
  EXPECT_EQ(selector.completed_gate_count(), 1U);
  const auto second = selector.select(tracks, 10.3, 7U);
  ASSERT_TRUE(second.active_target.has_value());
  EXPECT_DOUBLE_EQ(second.active_target->track.center[0], 7.0);
  EXPECT_EQ(selector.confirm_crossing(first_crossing), CrossingResult::WrongSlot);

  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, second.active_target->slot, second.active_target->track.id, 10.4, true}),
    CrossingResult::Accepted);
  const auto third = selector.select(tracks, 10.5, 7U);
  ASSERT_TRUE(third.active_target.has_value());
  EXPECT_DOUBLE_EQ(third.active_target->track.center[0], 9.0);
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, third.active_target->slot, third.active_target->track.id, 10.6, true}),
    CrossingResult::Accepted);

  const auto second_leg = selector.select(tracks, 10.7, 7U);
  ASSERT_EQ(second_leg.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(second_leg.active_target.has_value());
  EXPECT_EQ(second_leg.active_target->slot, (LogicalGateSlot{1U, 0U, 3U}));
  EXPECT_DOUBLE_EQ(second_leg.active_target->track.center[0], 9.0);
  EXPECT_DOUBLE_EQ(second_leg.active_target->track.center[1], 2.0);
}

TEST(SerpentineGateSelector, RebindsLockedSlotOnlyToOneCompatibleConfirmedTrack)
{
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 2.5, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.8, GateShape::Circle),
  };
  const auto locked = selector.select(initial, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());
  const auto locked_track_id = locked.active_target->track.id;

  auto revoked_old_track = initial.front();
  revoked_old_track.last_observation_partial = true;

  const std::vector<GateTrack> rebuilt{
    revoked_old_track,
    track(99U, 3.1, 0.05, 2.55, GateShape::Rectangle, 10.2),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle, 10.2),
    track(12U, 7.0, 0.0, 1.8, GateShape::Circle, 10.2),
  };
  const auto rebound = selector.select(rebuilt, 10.2, 7U);

  ASSERT_EQ(rebound.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(rebound.active_target.has_value());
  EXPECT_EQ(rebound.active_target->slot, locked.active_target->slot);
  EXPECT_NE(rebound.active_target->track.id, locked_track_id);
  EXPECT_NEAR(rebound.active_target->track.center[0], 3.1, 1.0e-12);
  EXPECT_EQ(rebound.active_target->locked_center, locked.active_target->locked_center);
  EXPECT_TRUE(rebound.active_target->rebound);
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, rebound.active_target->slot, locked_track_id, 10.3, true}),
    CrossingResult::WrongTrack);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, AmbiguousRebindInvalidatesOldCrossingAuthority)
{
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select(initial, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());

  auto revoked_old_track = initial.front();
  revoked_old_track.last_observation_partial = true;

  const std::vector<GateTrack> competing_rebinds{
    revoked_old_track,
    track(99U, 3.1, 0.05, 1.0, GateShape::Rectangle, 10.2),
    track(100U, 2.9, -0.05, 1.0, GateShape::Circle, 10.2),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle, 10.2),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle, 10.2),
  };
  const auto ambiguous = selector.select(competing_rebinds, 10.2, 7U);

  EXPECT_EQ(ambiguous.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(ambiguous.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, locked.active_target->slot, locked.active_target->track.id, 10.3, true}),
    CrossingResult::NoActiveTarget);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, ExactTrackWithCompatibleCompetitorRevokesTargetAuthority)
{
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select(initial, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());
  const auto locked_track_id = locked.active_target->track.id;

  const std::vector<GateTrack> exact_and_competitor{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle, 10.2),
    track(99U, 3.1, 0.05, 1.0, GateShape::Rectangle, 10.2),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle, 10.2),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle, 10.2),
  };
  const auto ambiguous = selector.select(exact_and_competitor, 10.2, 7U);

  EXPECT_EQ(ambiguous.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(ambiguous.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, locked.active_target->slot, locked_track_id, 10.25, true}),
    CrossingResult::NoActiveTarget);

  auto revoked_competitor = exact_and_competitor[1U];
  revoked_competitor.last_observation_partial = true;
  revoked_competitor.last_seen_s = std::numeric_limits<double>::quiet_NaN();
  auto reacquisition = initial;
  reacquisition.push_back(revoked_competitor);
  const auto reacquired = selector.select(reacquisition, 10.3, 7U);
  ASSERT_EQ(reacquired.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(reacquired.active_target.has_value());
  EXPECT_EQ(reacquired.active_target->track.id, locked_track_id);
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, locked.active_target->slot, locked_track_id, 10.25, true}),
    CrossingResult::StaleEvent);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, SupportsSixAndNineGateProfilesWithoutRecompilation)
{
  const std::vector<GateTrack> all_tracks{
    track(10U, 1.0, 0.0, 2.8, GateShape::Rectangle),
    track(11U, 3.0, 0.0, 0.7, GateShape::Circle),
    track(12U, 5.0, 0.0, 1.9, GateShape::Rectangle),
    track(20U, 5.0, 2.0, 0.6, GateShape::Circle),
    track(21U, 3.0, 2.0, 2.7, GateShape::Rectangle),
    track(22U, 1.0, 2.0, 1.4, GateShape::Circle),
    track(30U, 1.0, 4.0, 2.5, GateShape::Rectangle),
    track(31U, 3.0, 4.0, 0.9, GateShape::Circle),
    track(32U, 5.0, 4.0, 1.7, GateShape::Rectangle),
  };

  const auto run_profile = [&all_tracks](
    const std::vector<std::size_t> & profile,
    const std::vector<std::array<double, 2>> & expected_centers)
    {
      SealedSelectorHarness selector(
        test_config(profile), test_course_frame());
      double now_s = 10.05;
      for (std::size_t index = 0U; index < expected_centers.size(); ++index) {
        const auto selection = selector.select(all_tracks, now_s, 7U);
        ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
        ASSERT_TRUE(selection.active_target.has_value());
        EXPECT_DOUBLE_EQ(
          selection.active_target->track.center[0], expected_centers[index][0]);
        EXPECT_DOUBLE_EQ(
          selection.active_target->track.center[1], expected_centers[index][1]);
        EXPECT_EQ(selection.active_target->slot.course_index, index);
        EXPECT_EQ(
          selector.confirm_crossing(
            {7U, selection.active_target->slot, selection.active_target->track.id,
              now_s + 0.01, true}),
          CrossingResult::Accepted);
        now_s += 0.05;
      }
      EXPECT_TRUE(selector.course_complete());
      EXPECT_EQ(selector.completed_gate_count(), expected_centers.size());
      EXPECT_EQ(
        selector.select(all_tracks, now_s, 7U).status,
        SerpentineSelectionStatus::CourseComplete);
    };

  run_profile(
    {3U, 3U},
    {{{1.0, 0.0}, {3.0, 0.0}, {5.0, 0.0},
      {5.0, 2.0}, {3.0, 2.0}, {1.0, 2.0}}});
  run_profile(
    {3U, 3U, 3U},
    {{{1.0, 0.0}, {3.0, 0.0}, {5.0, 0.0},
      {5.0, 2.0}, {3.0, 2.0}, {1.0, 2.0},
      {1.0, 4.0}, {3.0, 4.0}, {5.0, 4.0}}});
}

TEST(SerpentineGateSelector, InferenceIgnoresInputOrderShapeAndHeight)
{
  const std::vector<GateTrack> geometry{
    track(10U, 5.0, 0.0, 0.5, GateShape::Circle),
    track(11U, 7.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 9.0, 0.0, 1.5, GateShape::Circle),
    track(20U, 9.0, 2.0, 2.0, GateShape::Circle),
    track(21U, 6.0, 2.0, 2.5, GateShape::Circle),
    track(22U, 3.0, 2.0, 3.0, GateShape::Circle),
  };
  std::array<std::size_t, 6> permutation{0U, 1U, 2U, 3U, 4U, 5U};
  std::size_t iteration = 0U;
  do {
    std::vector<GateTrack> shuffled;
    shuffled.reserve(geometry.size());
    for (const auto source_index : permutation) {
      auto candidate = geometry[source_index];
      candidate.shape = ((iteration + source_index) % 2U == 0U) ?
        GateShape::Circle : GateShape::Rectangle;
      candidate.center[2] = 0.5 +
        static_cast<double>((iteration + 3U * source_index) % 27U) * 0.1;
      shuffled.push_back(candidate);
    }
    SealedSelectorHarness selector(
      test_config({3U, 3U}), test_course_frame());
    const auto selection = selector.select(shuffled, 10.1, 7U);
    ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
    ASSERT_TRUE(selection.active_target.has_value());
    EXPECT_DOUBLE_EQ(selection.active_target->track.center[0], 5.0);
    EXPECT_DOUBLE_EQ(selection.active_target->track.center[1], 0.0);
    ++iteration;
  } while (std::next_permutation(permutation.begin(), permutation.end()));
  EXPECT_EQ(iteration, 720U);
}

TEST(SerpentineGateSelector, UnsafeTracksCannotCompleteALegHypothesis)
{
  std::vector<GateTrack> tracks{
    track(1U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(2U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(3U, 7.0, 0.0, 1.0, GateShape::Circle),
    track(4U, 7.1, 0.0, 1.0, GateShape::Circle),
    track(5U, 7.2, 0.0, 1.0, GateShape::Circle, 8.0),
    track(6U, 7.3, 0.0, 1.0, GateShape::Circle),
    track(7U, 7.4, 0.0, 1.0, GateShape::Circle),
  };
  tracks[2].confirmed = false;
  tracks[3].last_observation_partial = true;
  tracks[5].quality = 0.4;
  tracks[6].normal = {0.0, 0.0, 0.0};
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());

  const auto selection = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, ExcludesCompletedGeometryAfterTrackIdChanges)
{
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto first = selector.select(initial, 10.1, 7U);
  ASSERT_TRUE(first.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {7U, first.active_target->slot, first.active_target->track.id, 10.2, true}),
    CrossingResult::Accepted);

  const std::vector<GateTrack> changed_ids{
    track(99U, 3.05, 0.02, 2.8, GateShape::Rectangle, 10.3),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle, 10.3),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle, 10.3),
  };
  const auto second = selector.select(changed_ids, 10.3, 7U);

  ASSERT_EQ(second.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(second.active_target.has_value());
  EXPECT_DOUBLE_EQ(second.active_target->track.center[0], 5.0);
  EXPECT_EQ(selector.completed_gate_count(), 1U);
}

TEST(SerpentineGateSelector, WorldFrameEpochMismatchRequiresExplicitReset)
{
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select(tracks, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());

  const auto mismatch = selector.select(tracks, 10.2, 8U);
  EXPECT_EQ(mismatch.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_FALSE(mismatch.active_target.has_value());
  EXPECT_EQ(
    selector.select(tracks, 10.3, 7U).status,
    SerpentineSelectionStatus::ResetRequired);
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, locked.active_target->slot, locked.active_target->track.id, 10.3, true}),
    CrossingResult::ResetRequired);

  selector.reset(
    test_course_frame(
      kTrackerSourceInstance + 1U, 8U, kMonotonicClockEpoch));
  const auto after_reset = selector.select(tracks, 10.3, 8U);
  ASSERT_EQ(after_reset.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(after_reset.active_target.has_value());
  EXPECT_DOUBLE_EQ(after_reset.active_target->track.center[0], 3.0);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, RetiredTrackerSourceCannotReturnAfterAtoBTransition)
{
  const auto source_a_frame = test_course_frame();
  const auto source_b_frame = test_course_frame(
    kTrackerSourceInstance + 1U, kWorldFrameEpoch + 1U,
    kMonotonicClockEpoch);
  SerpentineGateSelector selector(test_config({3U}), source_a_frame);
  TestSnapshotStream source_a;
  TestSnapshotStream source_b(
    source_b_frame.expected_tracker_source_instance,
    source_b_frame.world_frame_epoch,
    source_b_frame.monotonic_clock_epoch);
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto old_source_a_snapshot = source_a.update(tracks, 10.1);
  const auto source_a_target = selector.select(old_source_a_snapshot);
  ASSERT_EQ(source_a_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(source_a_target.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {source_a_frame.world_frame_epoch, source_a_target.active_target->slot,
        source_a_target.active_target->track.id, 10.8, true}),
    CrossingResult::Accepted);
  selector.reset(source_b_frame);
  const auto source_b_target = selector.select(source_b.update(tracks, 1.0));
  ASSERT_EQ(source_b_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(source_b_target.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {source_b_frame.world_frame_epoch, source_b_target.active_target->slot,
        source_b_target.active_target->track.id, 1.5, true}),
    CrossingResult::Accepted);

  EXPECT_THROW(selector.reset(source_a_frame), std::invalid_argument);
  EXPECT_EQ(
    selector.select(old_source_a_snapshot).status,
    SerpentineSelectionStatus::ResetRequired);

  selector.reset(source_b_frame);
  ASSERT_EQ(
    selector.select(source_b.update(tracks, 1.1)).status,
    SerpentineSelectionStatus::TargetReady);
  EXPECT_THROW(selector.reset(source_a_frame), std::invalid_argument);
}

TEST(SerpentineGateSelector, SameTrackerSourceCannotChangeWorldFrameEpoch)
{
  const auto frame = test_course_frame();
  SerpentineGateSelector selector(test_config({3U}), frame);
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_target = selector.select(snapshots.update(tracks, 10.1));
  ASSERT_EQ(initial_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial_target.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, initial_target.active_target->slot,
        initial_target.active_target->track.id, 10.8, true}),
    CrossingResult::Accepted);
  auto changed_world = frame;
  ++changed_world.world_frame_epoch;

  EXPECT_THROW(selector.reset(changed_world), std::invalid_argument);
  EXPECT_EQ(
    selector.select(snapshots.update(tracks, 10.2)).status,
    SerpentineSelectionStatus::ResetRequired);
}

TEST(SerpentineGateSelector, SameTrackerSourceClockEpochMustStrictlyAdvance)
{
  const auto initial_frame = test_course_frame();
  auto advanced_frame = initial_frame;
  ++advanced_frame.monotonic_clock_epoch;
  SerpentineGateSelector selector(test_config({3U}), initial_frame);
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_target = selector.select(snapshots.update(tracks, 10.1));
  ASSERT_EQ(initial_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial_target.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, initial_target.active_target->slot,
        initial_target.active_target->track.id, 10.8, true}),
    CrossingResult::Accepted);

  snapshots.reset_for_new_monotonic_clock_epoch(
    advanced_frame.monotonic_clock_epoch);
  selector.reset(advanced_frame);
  const auto advanced_target = selector.select(snapshots.update(tracks, 1.0));
  ASSERT_EQ(advanced_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(advanced_target.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, advanced_target.active_target->slot,
        advanced_target.active_target->track.id, 1.5, true}),
    CrossingResult::Accepted);

  EXPECT_THROW(selector.reset(initial_frame), std::invalid_argument);
  EXPECT_EQ(
    selector.select(snapshots.update(tracks, 1.1)).status,
    SerpentineSelectionStatus::ResetRequired);
}

TEST(SerpentineGateSelector, RetiredTrackerSourceHistoryExhaustionFailsClosed)
{
  auto config = test_config({3U});
  config.maximum_retired_tracker_source_instances = 1U;
  const auto source_a_frame = test_course_frame();
  const auto source_b_frame = test_course_frame(
    kTrackerSourceInstance + 1U, kWorldFrameEpoch + 1U,
    kMonotonicClockEpoch);
  const auto source_c_frame = test_course_frame(
    kTrackerSourceInstance + 2U, kWorldFrameEpoch + 2U,
    kMonotonicClockEpoch);
  SerpentineGateSelector selector(config, source_a_frame);
  TestSnapshotStream source_b(
    source_b_frame.expected_tracker_source_instance,
    source_b_frame.world_frame_epoch,
    source_b_frame.monotonic_clock_epoch);
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  selector.reset(source_b_frame);
  ASSERT_EQ(
    selector.select(source_b.update(tracks, 20.1)).status,
    SerpentineSelectionStatus::TargetReady);

  EXPECT_THROW(selector.reset(source_c_frame), std::runtime_error);
  EXPECT_EQ(
    selector.select(source_b.update(tracks, 20.2)).status,
    SerpentineSelectionStatus::ResetRequired);

  selector.reset(source_b_frame);
  ASSERT_EQ(
    selector.select(source_b.update(tracks, 20.3)).status,
    SerpentineSelectionStatus::TargetReady);
  EXPECT_THROW(selector.reset(source_c_frame), std::runtime_error);
}

TEST(SerpentineGateSelector, StaleCrossingProofCannotAdvanceALockedSlot)
{
  SealedSelectorHarness selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select(tracks, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());

  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, locked.active_target->slot, locked.active_target->track.id, 11.11, true}),
    CrossingResult::StaleEvent);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, CannotSkipAnIncompleteLegForACompleteLaterLeg)
{
  SealedSelectorHarness selector(
    test_config({3U, 3U, 3U}), test_course_frame());
  const std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle),
  };
  double now_s = 10.1;
  for (const double expected_x : {1.0, 3.0, 5.0}) {
    const auto selection = selector.select(first_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_DOUBLE_EQ(selection.active_target->track.center[0], expected_x);
    ASSERT_EQ(
      selector.confirm_crossing(
        {7U, selection.active_target->slot, selection.active_target->track.id,
          now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const std::vector<GateTrack> incomplete_current_complete_future{
    track(20U, 5.0, 2.0, 1.0, GateShape::Circle, now_s),
    track(21U, 3.0, 2.0, 1.0, GateShape::Circle, now_s),
    track(30U, 1.0, 4.0, 1.0, GateShape::Circle, now_s),
    track(31U, 3.0, 4.0, 1.0, GateShape::Circle, now_s),
    track(32U, 5.0, 4.0, 1.0, GateShape::Circle, now_s),
  };
  const auto selection = selector.select(
    incomplete_current_complete_future, now_s + 0.01, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
  EXPECT_EQ(selector.completed_gate_count(), 3U);
}

TEST(SerpentineGateSelector, CombinationBudgetExhaustionFailsClosed)
{
  auto config = test_config({3U});
  config.maximum_hypotheses = 5U;
  SealedSelectorHarness selector(
    config, test_course_frame());
  const std::vector<GateTrack> tracks{
    track(1U, 2.0, 0.0, 1.0, GateShape::Circle),
    track(2U, 4.0, 0.0, 1.0, GateShape::Circle),
    track(3U, 6.0, 0.0, 1.0, GateShape::Circle),
    track(4U, 8.0, 0.0, 1.0, GateShape::Circle),
    track(5U, 10.0, 0.0, 1.0, GateShape::Circle),
    track(6U, 12.0, 0.0, 1.0, GateShape::Circle),
  };

  const auto selection = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, RejectsOverlappingLegCorridorConfiguration)
{
  auto initial_overlap = test_config({3U, 3U});
  initial_overlap.maximum_initial_lateral_offset_m = 1.5;
  EXPECT_THROW(
    SerpentineGateSelector(
      initial_overlap, test_course_frame()),
    std::invalid_argument);

  auto skipped_leg_overlap = test_config({3U, 3U, 3U});
  skipped_leg_overlap.minimum_inter_leg_lateral_offset_m = 1.0;
  skipped_leg_overlap.maximum_inter_leg_lateral_offset_m = 2.0;
  EXPECT_THROW(
    SerpentineGateSelector(
      skipped_leg_overlap, test_course_frame()),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, RejectsSweepDirectionOutsideTheTriStateContract)
{
  auto config = test_config({3U, 3U});
  config.sweep_lateral_sign = 2;
  EXPECT_THROW(
    SerpentineGateSelector(config, test_course_frame()),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, RawDiagnosticTrackVectorIsNotASelectorInput)
{
  EXPECT_FALSE(kSelectorAcceptsRawTrackVector);
}

TEST(SerpentineGateSelector, ClockRegressionWithinOneEpochRequiresReset)
{
  SerpentineGateSelector selector(
    test_config({3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  TestSnapshotStream later_source;
  TestSnapshotStream regressed_source;
  const auto later = later_source.update(tracks, 10.2);
  regressed_source.update(tracks, 10.0);
  const auto higher_revision_but_earlier = regressed_source.update(tracks, 10.1);
  ASSERT_GT(
    higher_revision_but_earlier.batch_revision(), later.batch_revision());
  ASSERT_EQ(
    selector.select(later).status,
    SerpentineSelectionStatus::TargetReady);

  const auto regressed = selector.select(higher_revision_but_earlier);

  EXPECT_EQ(regressed.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_FALSE(regressed.active_target.has_value());
  const auto after_regression = later_source.update(tracks, 10.3);
  EXPECT_EQ(
    selector.select(after_regression).status,
    SerpentineSelectionStatus::ResetRequired);
}

TEST(SerpentineGateSelector, RejectsResourceLimitsAboveHardSafetyCaps)
{
  auto too_many_candidates = test_config({3U});
  too_many_candidates.maximum_candidate_tracks = 65U;
  EXPECT_THROW(
    SerpentineGateSelector(
      too_many_candidates, test_course_frame()),
    std::invalid_argument);

  auto too_many_hypotheses = test_config({3U});
  too_many_hypotheses.maximum_hypotheses = 16385U;
  EXPECT_THROW(
    SerpentineGateSelector(
      too_many_hypotheses, test_course_frame()),
    std::invalid_argument);

  auto zero_retired_sources = test_config({3U});
  zero_retired_sources.maximum_retired_tracker_source_instances = 0U;
  EXPECT_THROW(
    SerpentineGateSelector(
      zero_retired_sources, test_course_frame()),
    std::invalid_argument);

  auto too_many_retired_sources = test_config({3U});
  too_many_retired_sources.maximum_retired_tracker_source_instances = 65U;
  EXPECT_THROW(
    SerpentineGateSelector(
      too_many_retired_sources, test_course_frame()),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, ThirdLegCannotFoldBackAcrossTheGlobalSweepDirection)
{
  SealedSelectorHarness selector(
    test_config({3U, 3U, 3U}), test_course_frame());
  double now_s = 10.1;
  const std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(11U, 3.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle, now_s),
  };
  for (const double expected_x : {1.0, 3.0, 5.0}) {
    const auto selection = selector.select(first_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_DOUBLE_EQ(selection.active_target->track.center[0], expected_x);
    ASSERT_EQ(
      selector.confirm_crossing(
        {7U, selection.active_target->slot, selection.active_target->track.id,
          now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const std::vector<GateTrack> second_leg{
    track(20U, 5.0, 2.0, 1.0, GateShape::Circle, now_s),
    track(21U, 3.0, 2.0, 1.0, GateShape::Circle, now_s),
    track(22U, 1.0, 2.0, 1.0, GateShape::Circle, now_s),
  };
  for (const double expected_x : {5.0, 3.0, 1.0}) {
    const auto selection = selector.select(second_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_DOUBLE_EQ(selection.active_target->track.center[0], expected_x);
    ASSERT_EQ(
      selector.confirm_crossing(
        {7U, selection.active_target->slot, selection.active_target->track.id,
          now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const std::vector<GateTrack> correct_and_opposite_rows{
    track(30U, 3.0, 4.0, 1.0, GateShape::Circle, now_s),
    track(31U, 5.0, 4.0, 1.0, GateShape::Circle, now_s),
    track(32U, 7.0, 4.0, 1.0, GateShape::Circle, now_s),
    track(40U, 1.7, 0.0, 1.0, GateShape::Circle, now_s),
    track(41U, 3.7, 0.0, 1.0, GateShape::Circle, now_s),
    track(42U, 5.7, 0.0, 1.0, GateShape::Circle, now_s),
  };
  const auto third_leg = selector.select(correct_and_opposite_rows, now_s, 7U);

  ASSERT_EQ(third_leg.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(third_leg.active_target.has_value());
  EXPECT_DOUBLE_EQ(third_leg.active_target->track.center[0], 3.0);
  EXPECT_DOUBLE_EQ(third_leg.active_target->track.center[1], 4.0);
}

TEST(SerpentineGateSelector, AutoSweepDirectionLocksFromAUniqueSecondRow)
{
  auto config = test_config({3U, 3U, 3U});
  config.sweep_lateral_sign = 0;
  SealedSelectorHarness selector(config, test_course_frame());
  double now_s = 10.1;
  const std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(11U, 3.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle, now_s),
  };
  for (const double expected_x : {1.0, 3.0, 5.0}) {
    const auto selection = selector.select(first_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_DOUBLE_EQ(selection.active_target->track.center[0], expected_x);
    ASSERT_EQ(
      selector.confirm_crossing(
        {7U, selection.active_target->slot, selection.active_target->track.id,
          now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const std::vector<GateTrack> second_leg{
    track(20U, 5.0, 2.0, 1.0, GateShape::Circle, now_s),
    track(21U, 3.0, 2.0, 1.0, GateShape::Circle, now_s),
    track(22U, 1.0, 2.0, 1.0, GateShape::Circle, now_s),
  };
  for (const double expected_x : {5.0, 3.0, 1.0}) {
    const auto selection = selector.select(second_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_DOUBLE_EQ(selection.active_target->track.center[0], expected_x);
    ASSERT_EQ(
      selector.confirm_crossing(
        {7U, selection.active_target->slot, selection.active_target->track.id,
          now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const auto third_leg = selector.select(
    {track(30U, 3.0, 4.0, 1.0, GateShape::Circle, now_s),
      track(31U, 5.0, 4.0, 1.0, GateShape::Circle, now_s),
      track(32U, 7.0, 4.0, 1.0, GateShape::Circle, now_s),
      track(40U, 1.7, 0.0, 1.0, GateShape::Circle, now_s),
      track(41U, 3.7, 0.0, 1.0, GateShape::Circle, now_s),
      track(42U, 5.7, 0.0, 1.0, GateShape::Circle, now_s)},
    now_s, 7U);

  ASSERT_EQ(third_leg.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(third_leg.active_target.has_value());
  EXPECT_DOUBLE_EQ(third_leg.active_target->track.center[1], 4.0);
}

TEST(SerpentineGateSelector, AutoSweepDirectionRejectsTwoPossibleSecondRows)
{
  auto config = test_config({3U, 3U});
  config.sweep_lateral_sign = 0;
  SealedSelectorHarness selector(config, test_course_frame());
  double now_s = 20.1;
  const std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(11U, 3.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle, now_s),
  };
  for (std::size_t slot = 0U; slot < first_leg.size(); ++slot) {
    const auto selection = selector.select(first_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_EQ(
      selector.confirm_crossing(
        {7U, selection.active_target->slot, selection.active_target->track.id,
          now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const auto ambiguous = selector.select(
    {track(20U, 5.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(21U, 3.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(22U, 1.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(30U, 5.0, -2.0, 1.0, GateShape::Circle, now_s),
      track(31U, 3.0, -2.0, 1.0, GateShape::Circle, now_s),
      track(32U, 1.0, -2.0, 1.0, GateShape::Circle, now_s)},
    now_s, 7U);

  EXPECT_EQ(ambiguous.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_EQ(
    ambiguous.reason,
    SerpentineSelectionReason::MultipleRobustHypotheses);
  EXPECT_FALSE(ambiguous.active_target.has_value());
}

TEST(SerpentineGateSelector, AutoSweepSupportsIncrementalSecondRowAcquisition)
{
  auto config = test_config({3U, 3U});
  config.sweep_lateral_sign = 0;
  config.allow_incremental_leg_acquisition = true;
  SealedSelectorHarness selector(config, test_course_frame());
  double now_s = 30.1;
  const std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(11U, 3.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle, now_s),
  };
  for (std::size_t slot = 0U; slot < first_leg.size(); ++slot) {
    const auto selection = selector.select(first_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_EQ(
      selector.confirm_crossing(
        {7U, selection.active_target->slot, selection.active_target->track.id,
          now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const auto one = selector.select(
    {track(20U, 5.0, 2.0, 1.0, GateShape::Circle, now_s)}, now_s, 7U);
  ASSERT_EQ(one.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(one.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, one.active_target->slot, one.active_target->track.id,
        now_s + 0.01, true}),
    CrossingResult::OrderedLegIncomplete);

  now_s += 0.05;
  const auto two = selector.select(
    {track(20U, 5.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(21U, 3.0, 2.0, 1.0, GateShape::Circle, now_s)},
    now_s, 7U);
  ASSERT_EQ(two.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(two.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, two.active_target->slot, two.active_target->track.id,
        now_s + 0.01, true}),
    CrossingResult::OrderedLegIncomplete);

  now_s += 0.05;
  const auto three = selector.select(
    {track(20U, 5.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(21U, 3.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(22U, 1.0, 2.0, 1.0, GateShape::Circle, now_s)},
    now_s, 7U);
  ASSERT_EQ(three.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(three.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, three.active_target->slot, three.active_target->track.id,
        now_s + 0.01, true}),
    CrossingResult::Accepted);
}

TEST(SerpentineGateSelector, RejectsCompletedExclusionSmallerThanRebindRadius)
{
  auto config = test_config({3U});
  config.target_rebind_radius_m = 0.7;
  config.completed_exclusion_radius_m = 0.6;

  EXPECT_THROW(
    SerpentineGateSelector(config, test_course_frame()),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, IgnoresFiniteTracksWhoseDerivedProjectionOverflows)
{
  auto config = test_config({3U});
  SealedSelectorHarness selector(
    config, test_course_frame(
      kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch,
      0.7853981633974483));
  const double along_scale = std::sqrt(0.5);
  const double maximum = std::numeric_limits<double>::max();
  const std::vector<GateTrack> tracks{
    track(10U, 3.0 * along_scale, 3.0 * along_scale, 1.0, GateShape::Circle),
    track(11U, 5.0 * along_scale, 5.0 * along_scale, 1.0, GateShape::Circle),
    track(12U, 7.0 * along_scale, 7.0 * along_scale, 1.0, GateShape::Circle),
    track(99U, maximum, maximum, 1.0, GateShape::Circle),
  };

  const auto selection = selector.select(tracks, 10.1, 7U);

  ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(selection.active_target.has_value());
  EXPECT_NEAR(selection.active_target->track.center[0], 3.0 * along_scale, 1.0e-12);
  EXPECT_NEAR(selection.active_target->track.center[1], 3.0 * along_scale, 1.0e-12);
}

TEST(SerpentineGateSelector, RowProofIncludesEveryTrackCenterErrorBall)
{
  const std::vector<GateTrack> nominal{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  SealedSelectorHarness nominal_selector(test_config({3U}), test_course_frame());
  EXPECT_EQ(
    nominal_selector.select(nominal, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  auto uncertain = track(11U, 5.0, 0.0, 1.0, GateShape::Circle);
  uncertain.center_error_radius_m = 0.3;
  SealedSelectorHarness selector(test_config({3U}), test_course_frame());

  const auto selection = selector.select(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle), uncertain,
      track(12U, 7.0, 0.0, 1.0, GateShape::Circle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, SpacingProofIncludesBothTrackErrorBalls)
{
  std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 4.15, 0.0, 1.0, GateShape::Circle),
    track(12U, 5.3, 0.0, 1.0, GateShape::Circle),
  };
  SealedSelectorHarness nominal_selector(test_config({3U}), test_course_frame());
  EXPECT_EQ(
    nominal_selector.select(tracks, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  for (auto & candidate : tracks) {
    candidate.center_error_radius_m = 0.1;
  }
  SealedSelectorHarness selector(test_config({3U}), test_course_frame());

  const auto selection = selector.select(tracks, 10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, FirstGateBackwardProofIncludesAnchorAndTrackErrors)
{
  auto first = track(10U, -0.2, 0.0, 1.0, GateShape::Circle);
  const std::vector<GateTrack> nominal{
    first, track(11U, 1.8, 0.0, 1.0, GateShape::Circle),
    track(12U, 3.8, 0.0, 1.0, GateShape::Circle),
  };
  SealedSelectorHarness nominal_selector(test_config({3U}), test_course_frame());
  EXPECT_EQ(
    nominal_selector.select(nominal, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  first.center_error_radius_m = 0.1;
  SealedSelectorHarness selector(test_config({3U}), test_course_frame());

  const auto selection = selector.select(
    {first, track(11U, 1.8, 0.0, 1.0, GateShape::Circle),
      track(12U, 3.8, 0.0, 1.0, GateShape::Circle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, HorizontalTransitionProofIncludesErrorBalls)
{
  auto first = track(10U, 4.95, 0.0, 1.0, GateShape::Circle);
  const std::vector<GateTrack> nominal{
    first, track(11U, 6.95, 0.0, 1.0, GateShape::Circle),
    track(12U, 8.95, 0.0, 1.0, GateShape::Circle),
  };
  SealedSelectorHarness nominal_selector(test_config({3U}), test_course_frame());
  EXPECT_EQ(
    nominal_selector.select(nominal, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  first.center_error_radius_m = 0.1;
  SealedSelectorHarness selector(test_config({3U}), test_course_frame());

  const auto selection = selector.select(
    {first, track(11U, 6.95, 0.0, 1.0, GateShape::Circle),
      track(12U, 8.95, 0.0, 1.0, GateShape::Circle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, HeadingConeProofIncludesEndpointErrorBalls)
{
  auto config = test_config({3U});
  config.maximum_row_lateral_residual_m = 0.5;
  std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  SealedSelectorHarness nominal_selector(config, test_course_frame());
  EXPECT_EQ(
    nominal_selector.select(tracks, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  for (auto & candidate : tracks) {
    candidate.center_error_radius_m = 0.45;
  }
  SealedSelectorHarness selector(config, test_course_frame());

  const auto selection = selector.select(tracks, 10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, InitialCorridorIncludesStartPositionError)
{
  const std::vector<GateTrack> nominal{
    track(10U, 3.0, 0.45, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.45, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.45, 1.0, GateShape::Circle),
  };
  SealedSelectorHarness nominal_selector(test_config({3U}), test_course_frame());
  EXPECT_EQ(
    nominal_selector.select(nominal, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  SealedSelectorHarness selector(
    test_config({3U}),
    test_course_frame(
      kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 0.0,
      0.3));

  const auto selection = selector.select(
    {track(10U, 3.0, 0.45, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.45, 1.0, GateShape::Circle),
      track(12U, 7.0, 0.45, 1.0, GateShape::Circle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, EveryRobustFeasibleHypothesisRemainsAmbiguous)
{
  auto low_quality = track(20U, 3.0, 0.45, 1.0, GateShape::Circle);
  low_quality.quality = 0.6;
  SealedSelectorHarness selector(test_config({3U}), test_course_frame());
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
    low_quality,
    track(21U, 5.0, 0.45, 1.0, GateShape::Rectangle),
    track(22U, 7.0, 0.45, 1.0, GateShape::Rectangle),
  };

  const auto selection = selector.select(tracks, 10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, UnselectedUncertainTrackThatCouldBelongToRowIsConflict)
{
  auto uncertain = track(99U, 5.0, 0.7, 1.0, GateShape::Rectangle);
  uncertain.center_error_radius_m = 0.5;
  SealedSelectorHarness selector(test_config({3U}), test_course_frame());

  const auto selection = selector.select(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
      track(12U, 7.0, 0.0, 1.0, GateShape::Circle), uncertain},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, LatestResolvedCenterAndErrorAnchorTheNextLeg)
{
  auto config = test_config({3U, 3U});
  config.minimum_gate_spacing_m = 2.0;
  config.maximum_gate_spacing_m = 5.0;
  config.maximum_transition_distance_m = 12.0;
  config.target_rebind_radius_m = 0.8;
  config.completed_exclusion_radius_m = 1.0;
  SerpentineGateSelector selector(config, test_course_frame());
  TestSnapshotStream snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 1.0};
  std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 9.0, 0.0, 1.0, GateShape::Circle),
  };
  double now_s = 10.1;
  for (std::size_t slot = 0U; slot < first_leg.size(); ++slot) {
    if (slot == 2U) {
      first_leg.back().center[1] = 0.2;
      first_leg.back().center_error_radius_m = 0.4;
    }
    const auto snapshot = snapshots.update(first_leg, now_s);
    const auto selection = selector.select(snapshot);
    ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_EQ(
      selector.confirm_crossing(
        {kWorldFrameEpoch, selection.active_target->slot,
          selection.active_target->track.id, now_s + 0.01, true}),
      CrossingResult::Accepted);
    now_s += 0.05;
  }

  const auto second_leg = snapshots.update(
    {track(20U, 9.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(21U, 5.0, 2.0, 1.0, GateShape::Circle, now_s),
      track(22U, 1.0, 2.0, 1.0, GateShape::Circle, now_s)},
    now_s);
  const auto selection = selector.select(second_leg);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, DiagonalSpacingProjectionFailsClosedWithUncertainty)
{
  auto config = test_config({3U});
  config.minimum_gate_spacing_m = 1.99;
  const double component = std::sqrt(0.5);
  std::vector<GateTrack> tracks{
    track(10U, 3.0 * component, 3.0 * component, 1.0, GateShape::Circle),
    track(11U, 5.0 * component, 5.0 * component, 1.0, GateShape::Circle),
    track(12U, 7.0 * component, 7.0 * component, 1.0, GateShape::Circle),
  };
  for (auto & candidate : tracks) {
    candidate.center_error_radius_m = 0.01;
  }
  SealedSelectorHarness selector(
    config, test_course_frame(
      kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch,
      0.7853981633974483));

  const auto selection = selector.select(tracks, 10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, StartPositionErrorAndHeadingSlopeMustBeValid)
{
  auto negative = test_course_frame();
  negative.start_position_error_radius_m = -0.1;
  EXPECT_THROW(
    SerpentineGateSelector(test_config({3U}), negative), std::invalid_argument);

  auto infinite = test_course_frame();
  infinite.start_position_error_radius_m =
    std::numeric_limits<double>::infinity();
  EXPECT_THROW(
    SerpentineGateSelector(test_config({3U}), infinite), std::invalid_argument);

  auto zero_slope = test_config({3U});
  zero_slope.maximum_leg_lateral_slope = 0.0;
  EXPECT_THROW(
    SerpentineGateSelector(zero_slope, test_course_frame()),
    std::invalid_argument);

  auto infinite_slope = test_config({3U});
  infinite_slope.maximum_leg_lateral_slope =
    std::numeric_limits<double>::infinity();
  EXPECT_THROW(
    SerpentineGateSelector(infinite_slope, test_course_frame()),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, ExactSpacingThresholdFailsClosedAfterOutwardRounding)
{
  const std::vector<GateTrack> nominal{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 4.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle),
  };
  SealedSelectorHarness threshold_selector(test_config({3U}), test_course_frame());
  EXPECT_EQ(
    threshold_selector.select(nominal, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::NeedMoreEvidence);

  auto wider_config = test_config({3U});
  wider_config.minimum_gate_spacing_m = 0.99;
  SealedSelectorHarness wider_selector(wider_config, test_course_frame());
  const auto selection = wider_selector.select(nominal, 10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
  EXPECT_TRUE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, RebindProofRetainsTheAcquisitionErrorRadius)
{
  auto config = test_config({3U});
  config.target_rebind_radius_m = 0.4;
  std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  tracks.front().center_error_radius_m = 0.1;
  SealedSelectorHarness selector(config, test_course_frame(), 0.6);
  ASSERT_EQ(
    selector.select(tracks, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);

  tracks.front().center[0] = 3.25;
  const auto selection = selector.select(tracks, 10.2, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::ReacquirePending);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, RuntimeRoundingModeChangeRevokesTargetAuthority)
{
  SerpentineGateSelector selector(test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_snapshot = snapshots.update(tracks, 10.1);
  const auto target = selector.select(initial_snapshot);
  ASSERT_EQ(target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(target.active_target.has_value());
  const auto later_snapshot = snapshots.update(tracks, 10.2);
  const int original_rounding_mode = std::fegetround();
  ASSERT_EQ(original_rounding_mode, FE_TONEAREST);
  if (std::fesetround(FE_DOWNWARD) != 0) {
    GTEST_SKIP() << "platform cannot change the process rounding mode";
  }

  const auto selection = selector.select(later_snapshot);
  const int restore_result = std::fesetround(original_rounding_mode);

  ASSERT_EQ(restore_result, 0);
  EXPECT_EQ(selection.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_EQ(
    selection.reason,
    SerpentineSelectionReason::NumericEnvironmentUnsupported);
  EXPECT_FALSE(selection.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, target.active_target->slot,
        target.active_target->track.id, 10.15, true}),
    CrossingResult::ResetRequired);
  EXPECT_EQ(
    selector.select(later_snapshot).status,
    SerpentineSelectionStatus::ResetRequired);
}

TEST(SerpentineGateSelector, PostAdmissionAllocationFailureLatchesAndRetainsHighWater)
{
  const auto frame = test_course_frame();
  SerpentineGateSelector selector(test_config({3U}), frame);
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto initial_snapshot = snapshots.update(tracks, 10.0);
  const auto initial_target = selector.select(initial_snapshot);
  ASSERT_EQ(initial_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial_target.active_target.has_value());
  const auto admitted_then_failed = snapshots.update(tracks, 10.1);
  fail_next_allocation = true;

  const auto failed = selector.select(admitted_then_failed);
  fail_next_allocation = false;

  EXPECT_EQ(failed.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_EQ(failed.reason, SerpentineSelectionReason::InternalFailure);
  EXPECT_FALSE(failed.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, initial_target.active_target->slot,
        initial_target.active_target->track.id, 10.05, true}),
    CrossingResult::ResetRequired);

  selector.reset(frame);
  EXPECT_EQ(
    selector.select(admitted_then_failed).status,
    SerpentineSelectionStatus::ResetRequired);

  selector.reset(frame);
  const auto strictly_newer = snapshots.update(tracks, 10.1);
  EXPECT_EQ(
    selector.select(strictly_newer).status,
    SerpentineSelectionStatus::TargetReady);
}

TEST(SerpentineGateSelector, CrossingCommitPerformsNoAllocationAfterConstruction)
{
  SerpentineGateSelector selector(test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto snapshot = snapshots.update(tracks, 10.1);
  const auto target = selector.select(snapshot);
  ASSERT_EQ(target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(target.active_target.has_value());
  fail_next_allocation = true;

  const auto result = selector.confirm_crossing(
    {kWorldFrameEpoch, target.active_target->slot,
      target.active_target->track.id, 10.2, true});
  fail_next_allocation = false;

  EXPECT_EQ(result, CrossingResult::Accepted);
  EXPECT_EQ(selector.completed_gate_count(), 1U);
}

TEST(SerpentineGateSelector, SameProvenanceResetUsesExclusiveAntiReplayFloor)
{
  const auto frame = test_course_frame();
  SerpentineGateSelector selector(test_config({3U}), frame);
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto old_snapshot = snapshots.update(tracks, 10.1);
  ASSERT_EQ(
    selector.select(old_snapshot).status,
    SerpentineSelectionStatus::TargetReady);

  selector.reset(frame);
  EXPECT_EQ(
    selector.select(old_snapshot).status,
    SerpentineSelectionStatus::ResetRequired);

  selector.reset(frame);
  const auto newer_at_same_time = snapshots.update(tracks, 10.1);
  EXPECT_EQ(
    selector.select(newer_at_same_time).status,
    SerpentineSelectionStatus::TargetReady);
}

TEST(SerpentineGateSelector, SameProvenanceResetRetainsCrossingAntiReplayFloor)
{
  const auto frame = test_course_frame();
  SerpentineGateSelector selector(test_config({3U}), frame);
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto old_target = selector.select(snapshots.update(tracks, 10.1));
  ASSERT_EQ(old_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(old_target.active_target.has_value());
  const VerifiedGateCrossing old_crossing{
    kWorldFrameEpoch, old_target.active_target->slot,
    old_target.active_target->track.id, 10.8, true};
  ASSERT_EQ(
    selector.confirm_crossing(old_crossing), CrossingResult::Accepted);

  selector.reset(frame);
  const auto fresh_target = selector.select(snapshots.update(tracks, 10.1));
  ASSERT_EQ(fresh_target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(fresh_target.active_target.has_value());
  ASSERT_EQ(fresh_target.active_target->slot, old_crossing.slot);
  ASSERT_EQ(fresh_target.active_target->track.id, old_crossing.track_id);

  EXPECT_EQ(
    selector.confirm_crossing(old_crossing), CrossingResult::StaleEvent);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, fresh_target.active_target->slot,
        fresh_target.active_target->track.id, 10.9, true}),
    CrossingResult::Accepted);
}

TEST(SerpentineGateSelector, TracksThreeAliasesAndFailsClosedAtConfiguredCap)
{
  auto config = test_config({3U});
  config.maximum_track_aliases_per_slot = 3U;
  SealedSelectorHarness selector(config, test_course_frame());
  const auto a = track(10U, 3.0, 0.0, 1.0, GateShape::Circle);
  const auto gate_two = track(11U, 5.0, 0.0, 1.0, GateShape::Circle);
  const auto gate_three = track(12U, 7.0, 0.0, 1.0, GateShape::Circle);
  ASSERT_EQ(
    selector.select({a, gate_two, gate_three}, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);

  auto revoked_a = a;
  revoked_a.last_observation_partial = true;
  const auto b = track(20U, 3.1, 0.0, 1.0, GateShape::Rectangle, 10.2);
  const auto rebound_b = selector.select(
    {revoked_a, b, gate_two, gate_three}, 10.2, kWorldFrameEpoch);
  ASSERT_EQ(rebound_b.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(rebound_b.active_target.has_value());

  auto revoked_b = b;
  revoked_b.last_observation_partial = true;
  revoked_b.last_seen_s = 10.3;
  const auto c = track(30U, 3.2, 0.0, 1.0, GateShape::Circle, 10.3);
  const auto rebound_c = selector.select(
    {revoked_a, revoked_b, c, gate_two, gate_three}, 10.3, kWorldFrameEpoch);
  ASSERT_EQ(rebound_c.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(rebound_c.active_target.has_value());
  EXPECT_NE(
    rebound_c.active_target->track.id,
    rebound_b.active_target->track.id);

  auto revoked_c = c;
  revoked_c.last_observation_partial = true;
  revoked_c.last_seen_s = 10.4;
  const auto d = track(40U, 3.25, 0.0, 1.0, GateShape::Rectangle, 10.4);
  const auto exhausted = selector.select(
    {revoked_a, revoked_b, revoked_c, d, gate_two, gate_three},
    10.4, kWorldFrameEpoch);

  EXPECT_EQ(exhausted.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_EQ(
    exhausted.reason,
    SerpentineSelectionReason::RebindAliasBudgetExhausted);
  EXPECT_FALSE(exhausted.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, rebound_c.active_target->slot,
        rebound_c.active_target->track.id, 10.35, true}),
    CrossingResult::ResetRequired);
}

TEST(SerpentineGateSelector, CompletedExclusionIncludesBothCenterUncertainties)
{
  auto config = test_config({1U, 1U});
  config.minimum_inter_leg_lateral_offset_m = 0.7;
  config.maximum_inter_leg_lateral_offset_m = 1.2;
  config.target_rebind_radius_m = 0.45;
  SealedSelectorHarness selector(config, test_course_frame());
  auto first_specification = track(10U, 3.0, 0.0, 1.0, GateShape::Circle);
  first_specification.center_error_radius_m = 0.2;
  const auto first = selector.select(
    {first_specification}, 10.1, kWorldFrameEpoch);
  ASSERT_EQ(first.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(first.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, first.active_target->slot,
        first.active_target->track.id, 10.2, true}),
    CrossingResult::Accepted);

  auto possible_completed_geometry =
    track(99U, 3.0, 0.9, 1.0, GateShape::Rectangle, 10.3);
  possible_completed_geometry.center_error_radius_m = 0.2;
  const auto selection = selector.select(
    {possible_completed_geometry}, 10.3, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, CrossingValidityIsHalfOpenAtConservativeDeadline)
{
  SerpentineGateSelector selector(test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto snapshot = snapshots.update(tracks, 10.1);
  const auto target = selector.select(snapshot);
  ASSERT_EQ(target.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(target.active_target.has_value());

  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, target.active_target->slot,
        target.active_target->track.id, 11.1, true}),
    CrossingResult::StaleEvent);
  EXPECT_EQ(selector.completed_gate_count(), 0U);

  auto observations_at_original_time = tracks;
  for (auto & specification : observations_at_original_time) {
    specification.last_seen_s = 10.1;
  }
  const auto exact_expiry = snapshots.update(
    observations_at_original_time, 11.1);
  const auto selection_at_expiry = selector.select(exact_expiry);
  EXPECT_EQ(
    selection_at_expiry.status,
    SerpentineSelectionStatus::ReacquirePending);
  EXPECT_FALSE(selection_at_expiry.active_target.has_value());
}

TEST(SerpentineGateSelector, CrossingTimesStayStrictlyOrderedAfterSnapshotReplay)
{
  SerpentineGateSelector selector(test_config({3U}), test_course_frame());
  TestSnapshotStream snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto snapshot = snapshots.update(tracks, 10.1);
  const auto first = selector.select(snapshot);
  ASSERT_EQ(first.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(first.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, first.active_target->slot,
        first.active_target->track.id, 10.8, true}),
    CrossingResult::Accepted);

  const auto second = selector.select(snapshot);
  ASSERT_EQ(second.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(second.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, second.active_target->slot,
        second.active_target->track.id, 10.2, true}),
    CrossingResult::StaleEvent);

  const auto higher_revision_at_old_time = snapshots.update(tracks, 10.1);
  const auto refreshed_second = selector.select(higher_revision_at_old_time);
  ASSERT_EQ(refreshed_second.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(refreshed_second.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, refreshed_second.active_target->slot,
        refreshed_second.active_target->track.id, 10.8, true}),
    CrossingResult::StaleEvent);
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, refreshed_second.active_target->slot,
        refreshed_second.active_target->track.id, 10.9, true}),
    CrossingResult::Accepted);
}

TEST(SerpentineGateSelector, RetiresOlderAliasesBeforeTheyCanCompeteForFutureSlot)
{
  auto config = test_config({2U});
  config.target_rebind_radius_m = 0.9;
  config.completed_exclusion_radius_m = 0.95;
  SealedSelectorHarness selector(config, test_course_frame(), 0.1);
  const auto a = track(10U, 3.0, 0.0, 1.0, GateShape::Circle);
  const auto future = track(11U, 4.3, 0.0, 1.0, GateShape::Circle);
  const auto initial = selector.select({a, future}, 10.1, kWorldFrameEpoch);
  ASSERT_EQ(initial.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(initial.active_target.has_value());

  auto revoked_a = a;
  revoked_a.last_observation_partial = true;
  const auto b = track(20U, 3.2, 0.0, 1.0, GateShape::Rectangle, 10.2);
  const auto rebound_b = selector.select(
    {revoked_a, b, future}, 10.2, kWorldFrameEpoch);
  ASSERT_EQ(rebound_b.status, SerpentineSelectionStatus::TargetReady);

  auto revoked_b = b;
  revoked_b.last_observation_partial = true;
  revoked_b.last_seen_s = 10.3;
  const auto c = track(30U, 2.2, 0.0, 1.0, GateShape::Circle, 10.3);
  const auto rebound_c = selector.select(
    {revoked_a, revoked_b, c, future}, 10.3, kWorldFrameEpoch);
  ASSERT_EQ(rebound_c.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(rebound_c.active_target.has_value());
  ASSERT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, rebound_c.active_target->slot,
        rebound_c.active_target->track.id, 10.35, true}),
    CrossingResult::Accepted);

  SerpentineSelection future_selection;
  double now_s = 10.4;
  for (const double old_alias_x :
    {3.2, 3.29, 3.38, 3.47, 3.56, 3.65, 3.74, 3.83, 3.92, 4.01})
  {
    future_selection = selector.select(
      {track(20U, old_alias_x, 0.0, 1.0, GateShape::Rectangle), future},
      now_s, kWorldFrameEpoch);
    ASSERT_EQ(
      future_selection.status,
      SerpentineSelectionStatus::TargetReady);
    now_s += 0.1;
  }
  ASSERT_TRUE(future_selection.active_target.has_value());
  EXPECT_DOUBLE_EQ(future_selection.active_target->track.center[0], 4.3);
}

TEST(SerpentineGateSelector, RejectsAliasResourceLimitsOutsideHardCap)
{
  auto zero = test_config({3U});
  zero.maximum_track_aliases_per_slot = 0U;
  EXPECT_THROW(
    SerpentineGateSelector(zero, test_course_frame()),
    std::invalid_argument);

  auto above_hard_cap = test_config({3U});
  above_hard_cap.maximum_track_aliases_per_slot = 17U;
  EXPECT_THROW(
    SerpentineGateSelector(above_hard_cap, test_course_frame()),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, RejectsTotalCourseSlotsAboveHardCap)
{
  const auto at_cap = test_config(std::vector<std::size_t>(64U, 1U));
  EXPECT_NO_THROW(
      {
        SerpentineGateSelector selector(at_cap, test_course_frame());
        EXPECT_EQ(selector.completed_gate_count(), 0U);
      });

  auto config = test_config(std::vector<std::size_t>(65U, 1U));
  EXPECT_THROW(
    SerpentineGateSelector(config, test_course_frame()),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, ReportsCandidateShortageWithoutExposingGateDetails)
{
  SealedSelectorHarness selector(test_config({3U}), test_course_frame());

  const auto selection = selector.select(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.0, 1.0, GateShape::Rectangle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_EQ(
    selection.reason,
    SerpentineSelectionReason::CandidateTracksInsufficient);
  EXPECT_EQ(selection.diagnostics.eligible_candidate_count, 2U);
  EXPECT_EQ(selection.diagnostics.required_candidate_count, 3U);
  EXPECT_EQ(selection.diagnostics.projected_candidate_count, 0U);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, DistinguishesNoRobustAndMultipleRobustHypotheses)
{
  SealedSelectorHarness no_hypothesis(
    test_config({3U}), test_course_frame());
  const auto none = no_hypothesis.select(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 3.5, 0.0, 1.0, GateShape::Circle),
      track(12U, 4.0, 0.0, 1.0, GateShape::Circle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(none.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_EQ(none.reason, SerpentineSelectionReason::NoRobustHypothesis);
  EXPECT_EQ(none.diagnostics.projected_candidate_count, 3U);
  EXPECT_EQ(none.diagnostics.robust_hypothesis_count, 0U);

  SealedSelectorHarness multiple(
    test_config({3U}), test_course_frame());
  const auto ambiguous = multiple.select(
    {track(20U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(21U, 5.0, 0.0, 1.0, GateShape::Circle),
      track(22U, 7.0, 0.0, 1.0, GateShape::Circle),
      track(30U, 3.0, 0.45, 1.0, GateShape::Rectangle),
      track(31U, 5.0, 0.45, 1.0, GateShape::Rectangle),
      track(32U, 7.0, 0.45, 1.0, GateShape::Rectangle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(ambiguous.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_EQ(
    ambiguous.reason,
    SerpentineSelectionReason::MultipleRobustHypotheses);
  EXPECT_EQ(ambiguous.diagnostics.robust_hypothesis_count, 2U);
  EXPECT_FALSE(ambiguous.active_target.has_value());
}

TEST(SerpentineGateSelector, ReportsHypothesisBudgetAndUnselectedConflict)
{
  auto budget_config = test_config({3U});
  budget_config.maximum_hypotheses = 1U;
  SealedSelectorHarness budget_selector(
    budget_config, test_course_frame());
  const auto exhausted = budget_selector.select(
    {track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
      track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
      track(13U, 9.0, 2.0, 1.0, GateShape::Rectangle)},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(exhausted.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_EQ(
    exhausted.reason,
    SerpentineSelectionReason::HypothesisBudgetExhausted);
  EXPECT_EQ(exhausted.diagnostics.evaluated_hypothesis_count, 1U);

  auto uncertain = track(99U, 5.0, 0.7, 1.0, GateShape::Rectangle);
  uncertain.center_error_radius_m = 0.5;
  SealedSelectorHarness conflict_selector(
    test_config({3U}), test_course_frame());
  const auto conflict = conflict_selector.select(
    {track(20U, 3.0, 0.0, 1.0, GateShape::Circle),
      track(21U, 5.0, 0.0, 1.0, GateShape::Circle),
      track(22U, 7.0, 0.0, 1.0, GateShape::Circle), uncertain},
    10.1, kWorldFrameEpoch);

  EXPECT_EQ(conflict.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_EQ(
    conflict.reason,
    SerpentineSelectionReason::UnselectedTrackConflict);
  EXPECT_EQ(conflict.diagnostics.conflict_candidate_count, 1U);
}

TEST(SerpentineGateSelector, DistinguishesRebindCandidateAndFutureSlotFailures)
{
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };

  SerpentineGateSelector missing_selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream missing_snapshots{
    kTrackerSourceInstance, kWorldFrameEpoch, kMonotonicClockEpoch, 0.6};
  ASSERT_EQ(
    missing_selector.select(missing_snapshots.update(initial, 10.1)).status,
    SerpentineSelectionStatus::TargetReady);
  auto moved = initial;
  moved.front().center[2] = 1.4;
  const auto missing = missing_selector.select(
    missing_snapshots.update(moved, 10.2));
  EXPECT_EQ(missing.status, SerpentineSelectionStatus::ReacquirePending);
  EXPECT_EQ(missing.reason, SerpentineSelectionReason::RebindNoCandidate);
  EXPECT_EQ(missing.diagnostics.rebind_possible_candidate_count, 0U);

  SealedSelectorHarness multiple_selector(
    test_config({3U}), test_course_frame());
  ASSERT_EQ(
    multiple_selector.select(initial, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  const auto multiple = multiple_selector.select(
    {initial[0U],
      track(99U, 3.1, 0.05, 1.0, GateShape::Rectangle, 10.2),
      initial[1U], initial[2U]},
    10.2, kWorldFrameEpoch);
  EXPECT_EQ(multiple.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_EQ(
    multiple.reason,
    SerpentineSelectionReason::RebindMultipleCandidates);
  EXPECT_GE(multiple.diagnostics.rebind_possible_candidate_count, 2U);

  auto future_config = test_config({3U});
  future_config.target_rebind_radius_m = 0.54;
  SealedSelectorHarness future_selector(
    future_config, test_course_frame());
  const std::vector<GateTrack> close_spacing{
    track(20U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(21U, 4.1, 0.0, 1.0, GateShape::Circle),
    track(22U, 5.2, 0.0, 1.0, GateShape::Circle),
  };
  ASSERT_EQ(
    future_selector.select(close_spacing, 10.1, kWorldFrameEpoch).status,
    SerpentineSelectionStatus::TargetReady);
  auto future_conflict = track(
    30U, 3.55, 0.0, 1.0, GateShape::Rectangle, 10.2);
  future_conflict.center_error_radius_m = 0.02;
  const auto conflicted = future_selector.select(
    {close_spacing[0U], future_conflict, close_spacing[1U], close_spacing[2U]},
    10.2, kWorldFrameEpoch);
  EXPECT_EQ(conflicted.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_EQ(
    conflicted.reason,
    SerpentineSelectionReason::RebindFutureSlotConflict);
  EXPECT_GE(conflicted.diagnostics.conflict_candidate_count, 1U);
}

TEST(SerpentineGateSelector, ReportsLeaseAndSnapshotAdmissionReasons)
{
  SerpentineGateSelector lease_selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream lease_snapshots;
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  auto staggered_observations = tracks;
  staggered_observations[1U].last_seen_s = 10.0;
  const auto staggered_snapshot = lease_snapshots.update(
    staggered_observations, 10.1);
  const auto first = lease_selector.select(staggered_snapshot);
  ASSERT_EQ(first.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(first.active_target.has_value());
  ASSERT_EQ(
    lease_selector.confirm_crossing(
      {kWorldFrameEpoch, first.active_target->slot,
        first.active_target->track.id, 11.05, true}),
    CrossingResult::Accepted);
  const auto expired = lease_selector.select(staggered_snapshot);
  EXPECT_EQ(expired.status, SerpentineSelectionStatus::ReacquirePending);
  EXPECT_EQ(expired.reason, SerpentineSelectionReason::TargetLeaseExpired);

  SerpentineGateSelector provenance_selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream wrong_source{
    kTrackerSourceInstance + 1U, kWorldFrameEpoch, kMonotonicClockEpoch};
  const auto mismatch = provenance_selector.select(
    wrong_source.update(tracks, 10.1));
  EXPECT_EQ(mismatch.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_EQ(
    mismatch.reason,
    SerpentineSelectionReason::SnapshotProvenanceMismatch);

  TestSnapshotStream expected_source;
  const auto latched = provenance_selector.select(
    expected_source.update(tracks, 10.2));
  EXPECT_EQ(latched.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_EQ(latched.reason, SerpentineSelectionReason::ResetLatched);

  SerpentineGateSelector rollback_selector(
    test_config({3U}), test_course_frame());
  TestSnapshotStream rollback_snapshots;
  const auto older = rollback_snapshots.update(tracks, 10.1);
  const auto newer = rollback_snapshots.update(tracks, 10.2);
  ASSERT_EQ(
    rollback_selector.select(newer).status,
    SerpentineSelectionStatus::TargetReady);
  const auto rollback = rollback_selector.select(older);
  EXPECT_EQ(rollback.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_EQ(rollback.reason, SerpentineSelectionReason::SnapshotRollback);
}

}  // namespace
}  // namespace racing_planning
