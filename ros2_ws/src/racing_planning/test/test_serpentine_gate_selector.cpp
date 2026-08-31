#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "racing_planning/serpentine_gate_selector.hpp"

namespace racing_planning
{
namespace
{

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
  config.maximum_transition_distance_m = 5.0;
  config.maximum_first_gate_backward_m = 0.25;
  config.maximum_leg_heading_error_rad = 0.25;
  config.minimum_hypothesis_score_margin = 0.1;
  config.target_rebind_radius_m = 0.35;
  config.completed_exclusion_radius_m = 0.6;
  config.maximum_candidate_tracks = 24U;
  config.maximum_hypotheses = 4096U;
  return config;
}

GateTrack track(
  const std::uint64_t id, const double x, const double y, const double z,
  const GateShape shape, const double stamp_s = 10.0)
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

TEST(SerpentineGateSelector, SelectsCurrentLegWhenAFutureGateIsCloser)
{
  SerpentineGateSelector selector(
    test_config({3U, 3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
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
  EXPECT_EQ(selection.active_target->track.id, 10U);

  std::reverse(tracks.begin(), tracks.end());
  const auto repeated = selector.select(tracks, 10.2, 7U);
  ASSERT_EQ(repeated.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(repeated.active_target.has_value());
  EXPECT_EQ(repeated.active_target->track.id, 10U);
}

TEST(SerpentineGateSelector, NeedsCurrentLegEvidenceEvenWhenFutureLegIsComplete)
{
  SerpentineGateSelector selector(
    test_config({3U, 3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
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
  SerpentineGateSelector selector(
    test_config({3U, 3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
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
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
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
  SerpentineGateSelector selector(
    test_config({3U, 3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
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
    7U, first.active_target->slot, 10U, 10.2, true};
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
  EXPECT_EQ(second.active_target->track.id, 11U);
  EXPECT_EQ(selector.confirm_crossing(first_crossing), CrossingResult::WrongSlot);

  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, second.active_target->slot, second.active_target->track.id, 10.4, true}),
    CrossingResult::Accepted);
  const auto third = selector.select(tracks, 10.5, 7U);
  ASSERT_TRUE(third.active_target.has_value());
  EXPECT_EQ(third.active_target->track.id, 12U);
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, third.active_target->slot, third.active_target->track.id, 10.6, true}),
    CrossingResult::Accepted);

  const auto second_leg = selector.select(tracks, 10.7, 7U);
  ASSERT_EQ(second_leg.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(second_leg.active_target.has_value());
  EXPECT_EQ(second_leg.active_target->slot, (LogicalGateSlot{1U, 0U, 3U}));
  EXPECT_EQ(second_leg.active_target->track.id, 20U);
}

TEST(SerpentineGateSelector, RebindsLockedSlotOnlyToOneCompatibleConfirmedTrack)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 2.5, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.8, GateShape::Circle),
  };
  const auto locked = selector.select(initial, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());
  ASSERT_EQ(locked.active_target->track.id, 10U);

  const std::vector<GateTrack> rebuilt{
    track(99U, 3.1, 0.05, 0.7, GateShape::Rectangle, 10.2),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle, 10.2),
    track(12U, 7.0, 0.0, 1.8, GateShape::Circle, 10.2),
  };
  const auto rebound = selector.select(rebuilt, 10.2, 7U);

  ASSERT_EQ(rebound.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(rebound.active_target.has_value());
  EXPECT_EQ(rebound.active_target->slot, locked.active_target->slot);
  EXPECT_EQ(rebound.active_target->track.id, 99U);
  EXPECT_EQ(rebound.active_target->locked_center, locked.active_target->locked_center);
  EXPECT_TRUE(rebound.active_target->rebound);
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, rebound.active_target->slot, 10U, 10.3, true}),
    CrossingResult::WrongTrack);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, AmbiguousRebindInvalidatesOldCrossingAuthority)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select(initial, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());

  const std::vector<GateTrack> competing_rebinds{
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
      {7U, locked.active_target->slot, 10U, 10.3, true}),
    CrossingResult::NoActiveTarget);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, ExactTrackWithCompatibleCompetitorRevokesTargetAuthority)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  const std::vector<GateTrack> initial{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select(initial, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());
  ASSERT_EQ(locked.active_target->track.id, 10U);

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
      {7U, locked.active_target->slot, 10U, 10.25, true}),
    CrossingResult::NoActiveTarget);

  const auto reacquired = selector.select(initial, 10.3, 7U);
  ASSERT_EQ(reacquired.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(reacquired.active_target.has_value());
  EXPECT_EQ(reacquired.active_target->track.id, 10U);
  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, locked.active_target->slot, 10U, 10.25, true}),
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
    const std::vector<std::uint64_t> & expected_order)
    {
      SerpentineGateSelector selector(
        test_config(profile), CourseFrame{{0.0, 0.0}, 0.0, 7U});
      double now_s = 10.05;
      for (std::size_t index = 0U; index < expected_order.size(); ++index) {
        const auto selection = selector.select(all_tracks, now_s, 7U);
        ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
        ASSERT_TRUE(selection.active_target.has_value());
        EXPECT_EQ(selection.active_target->track.id, expected_order[index]);
        EXPECT_EQ(selection.active_target->slot.course_index, index);
        EXPECT_EQ(
          selector.confirm_crossing(
            {7U, selection.active_target->slot, selection.active_target->track.id,
              now_s + 0.01, true}),
          CrossingResult::Accepted);
        now_s += 0.05;
      }
      EXPECT_TRUE(selector.course_complete());
      EXPECT_EQ(selector.completed_gate_count(), expected_order.size());
      EXPECT_EQ(
        selector.select(all_tracks, now_s, 7U).status,
        SerpentineSelectionStatus::CourseComplete);
    };

  run_profile({3U, 3U}, {10U, 11U, 12U, 20U, 21U, 22U});
  run_profile(
    {3U, 3U, 3U},
    {10U, 11U, 12U, 20U, 21U, 22U, 30U, 31U, 32U});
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
    SerpentineGateSelector selector(
      test_config({3U, 3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
    const auto selection = selector.select(shuffled, 10.1, 7U);
    ASSERT_EQ(selection.status, SerpentineSelectionStatus::TargetReady);
    ASSERT_TRUE(selection.active_target.has_value());
    EXPECT_EQ(selection.active_target->track.id, 10U);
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
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});

  const auto selection = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::NeedMoreEvidence);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, ExcludesCompletedGeometryAfterTrackIdChanges)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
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
  EXPECT_EQ(second.active_target->track.id, 11U);
  EXPECT_EQ(selector.completed_gate_count(), 1U);
}

TEST(SerpentineGateSelector, WorldFrameEpochMismatchRequiresExplicitReset)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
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

  selector.reset(CourseFrame{{0.0, 0.0}, 0.0, 8U});
  const auto after_reset = selector.select(tracks, 10.3, 8U);
  ASSERT_EQ(after_reset.status, SerpentineSelectionStatus::TargetReady);
  ASSERT_TRUE(after_reset.active_target.has_value());
  EXPECT_EQ(after_reset.active_target->track.id, 10U);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, StaleCrossingProofCannotAdvanceALockedSlot)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  const auto locked = selector.select(tracks, 10.1, 7U);
  ASSERT_TRUE(locked.active_target.has_value());

  EXPECT_EQ(
    selector.confirm_crossing(
      {7U, locked.active_target->slot, locked.active_target->track.id, 11.01, true}),
    CrossingResult::StaleEvent);
  EXPECT_EQ(selector.completed_gate_count(), 0U);
}

TEST(SerpentineGateSelector, CannotSkipAnIncompleteLegForACompleteLaterLeg)
{
  SerpentineGateSelector selector(
    test_config({3U, 3U, 3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  const std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle),
  };
  double now_s = 10.1;
  for (const auto expected_id : {10U, 11U, 12U}) {
    const auto selection = selector.select(first_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_EQ(selection.active_target->track.id, expected_id);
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
  SerpentineGateSelector selector(
    config, CourseFrame{{0.0, 0.0}, 0.0, 7U});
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
      initial_overlap, CourseFrame{{0.0, 0.0}, 0.0, 7U}),
    std::invalid_argument);

  auto skipped_leg_overlap = test_config({3U, 3U, 3U});
  skipped_leg_overlap.minimum_inter_leg_lateral_offset_m = 1.0;
  skipped_leg_overlap.maximum_inter_leg_lateral_offset_m = 2.0;
  EXPECT_THROW(
    SerpentineGateSelector(
      skipped_leg_overlap, CourseFrame{{0.0, 0.0}, 0.0, 7U}),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, DuplicateTrackIdsFailClosedEvenWhenOneIsAnOutlier)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(10U, 20.0, 8.0, 1.0, GateShape::Rectangle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };

  const auto selection = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(selection.status, SerpentineSelectionStatus::Ambiguous);
  EXPECT_FALSE(selection.active_target.has_value());
}

TEST(SerpentineGateSelector, ClockRegressionWithinOneEpochRequiresReset)
{
  SerpentineGateSelector selector(
    test_config({3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  const std::vector<GateTrack> tracks{
    track(10U, 3.0, 0.0, 1.0, GateShape::Circle),
    track(11U, 5.0, 0.0, 1.0, GateShape::Circle),
    track(12U, 7.0, 0.0, 1.0, GateShape::Circle),
  };
  ASSERT_EQ(
    selector.select(tracks, 10.2, 7U).status,
    SerpentineSelectionStatus::TargetReady);

  const auto regressed = selector.select(tracks, 10.1, 7U);

  EXPECT_EQ(regressed.status, SerpentineSelectionStatus::ResetRequired);
  EXPECT_FALSE(regressed.active_target.has_value());
  EXPECT_EQ(
    selector.select(tracks, 10.3, 7U).status,
    SerpentineSelectionStatus::ResetRequired);
}

TEST(SerpentineGateSelector, RejectsResourceLimitsAboveHardSafetyCaps)
{
  auto too_many_candidates = test_config({3U});
  too_many_candidates.maximum_candidate_tracks = 65U;
  EXPECT_THROW(
    SerpentineGateSelector(
      too_many_candidates, CourseFrame{{0.0, 0.0}, 0.0, 7U}),
    std::invalid_argument);

  auto too_many_hypotheses = test_config({3U});
  too_many_hypotheses.maximum_hypotheses = 16385U;
  EXPECT_THROW(
    SerpentineGateSelector(
      too_many_hypotheses, CourseFrame{{0.0, 0.0}, 0.0, 7U}),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, ThirdLegCannotFoldBackAcrossTheGlobalSweepDirection)
{
  SerpentineGateSelector selector(
    test_config({3U, 3U, 3U}), CourseFrame{{0.0, 0.0}, 0.0, 7U});
  double now_s = 10.1;
  const std::vector<GateTrack> first_leg{
    track(10U, 1.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(11U, 3.0, 0.0, 1.0, GateShape::Circle, now_s),
    track(12U, 5.0, 0.0, 1.0, GateShape::Circle, now_s),
  };
  for (const auto expected_id : {10U, 11U, 12U}) {
    const auto selection = selector.select(first_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_EQ(selection.active_target->track.id, expected_id);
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
  for (const auto expected_id : {20U, 21U, 22U}) {
    const auto selection = selector.select(second_leg, now_s, 7U);
    ASSERT_TRUE(selection.active_target.has_value());
    ASSERT_EQ(selection.active_target->track.id, expected_id);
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
  EXPECT_EQ(third_leg.active_target->track.id, 30U);
}

TEST(SerpentineGateSelector, RejectsCompletedExclusionSmallerThanRebindRadius)
{
  auto config = test_config({3U});
  config.target_rebind_radius_m = 0.7;
  config.completed_exclusion_radius_m = 0.6;

  EXPECT_THROW(
    SerpentineGateSelector(config, CourseFrame{{0.0, 0.0}, 0.0, 7U}),
    std::invalid_argument);
}

TEST(SerpentineGateSelector, IgnoresFiniteTracksWhoseDerivedProjectionOverflows)
{
  auto config = test_config({3U});
  SerpentineGateSelector selector(
    config, CourseFrame{{0.0, 0.0}, 0.7853981633974483, 7U});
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
  EXPECT_EQ(selection.active_target->track.id, 10U);
}

}  // namespace
}  // namespace racing_planning
