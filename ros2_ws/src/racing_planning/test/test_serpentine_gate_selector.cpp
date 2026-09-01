#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "racing_planning/serpentine_gate_selector.hpp"

namespace racing_planning
{
namespace
{

using SelectorSelectMember = decltype(&SerpentineGateSelector::select);
constexpr bool kSelectorAcceptsRawTrackVector = std::is_invocable_v<
  SelectorSelectMember, SerpentineGateSelector &,
  const std::vector<GateTrack> &, double, std::uint64_t>;
static_assert(!kSelectorAcceptsRawTrackVector);

constexpr std::uint64_t kTrackerSourceInstance = 1001U;
constexpr std::uint64_t kWorldFrameEpoch = 7U;
constexpr std::uint64_t kMonotonicClockEpoch = 21U;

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
  ASSERT_TRUE(selection.active_target.has_value());
  EXPECT_DOUBLE_EQ(selection.active_target->track.center[0], 3.0);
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

  EXPECT_EQ(
    selector.select(moved_from).status,
    SerpentineSelectionStatus::InvalidInput);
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
    CrossingResult::NoActiveTarget);

  selector.reset(
    test_course_frame(
      kTrackerSourceInstance, 8U, kMonotonicClockEpoch));
  const auto after_reset = selector.select(tracks, 10.3, 8U);
  ASSERT_EQ(after_reset.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(after_reset.active_target.has_value());
  EXPECT_DOUBLE_EQ(after_reset.active_target->track.center[0], 3.0);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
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
  EXPECT_EQ(selection.status, SerpentineSelectionStatus::InvalidInput);
  EXPECT_FALSE(selection.active_target.has_value());
  EXPECT_EQ(
    selector.confirm_crossing(
      {kWorldFrameEpoch, target.active_target->slot,
        target.active_target->track.id, 10.15, true}),
    CrossingResult::NoActiveTarget);
}

}  // namespace
}  // namespace racing_planning
