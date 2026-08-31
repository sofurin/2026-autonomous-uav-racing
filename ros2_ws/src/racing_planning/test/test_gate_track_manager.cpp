#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "racing_planning/gate_track_manager.hpp"

namespace racing_planning
{
namespace
{

GateObservation observation(
  const GateShape shape, const double x, const double stamp_s,
  const bool partial = false, const double quality = 0.8)
{
  return GateObservation{
    shape,
    {x, 0.0, 1.0},
    {1.0, 0.0, 0.0},
    quality,
    partial,
    stamp_s};
}

const GateTrack & track_near(const std::vector<GateTrack> & tracks, const double x)
{
  const auto found = std::min_element(
    tracks.begin(), tracks.end(),
    [x](const GateTrack & left, const GateTrack & right) {
      return std::abs(left.center[0] - x) < std::abs(right.center[0] - x);
    });
  if (found == tracks.end()) {
    throw std::runtime_error("expected a gate track");
  }
  return *found;
}

TEST(GateTrackManager, ConfirmsAfterConfiguredNumberOfFullObservationsWithStableId)
{
  GateTrackManager manager{{0.75, 3U, 2.0}};

  manager.update({observation(GateShape::Rectangle, 1.0, 0.0)}, 0.0);
  ASSERT_EQ(manager.tracks().size(), 1U);
  const std::uint64_t id = manager.tracks().front().id;
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().observation_count, 1U);

  manager.update({observation(GateShape::Rectangle, 1.1, 0.1)}, 0.1);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_FALSE(manager.tracks().front().confirmed);

  manager.update({observation(GateShape::Rectangle, 1.2, 0.2)}, 0.2);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_TRUE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().observation_count, 3U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().last_seen_s, 0.2);
}

TEST(GateTrackManager, RequiresMatchingShapeAndAssociationDistance)
{
  GateTrackManager manager{{0.5, 1U, 2.0}};

  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  manager.update({observation(GateShape::Circle, 0.1, 0.1)}, 0.1);
  manager.update({observation(GateShape::Rectangle, 2.0, 0.2)}, 0.2);

  ASSERT_EQ(manager.tracks().size(), 3U);
  EXPECT_EQ(
    std::count_if(
      manager.tracks().begin(), manager.tracks().end(),
      [](const GateTrack & track) {return track.shape == GateShape::Rectangle;}),
    2);
  EXPECT_EQ(
    std::count_if(
      manager.tracks().begin(), manager.tracks().end(),
      [](const GateTrack & track) {return track.shape == GateShape::Circle;}),
    1);
}

TEST(GateTrackManager, PartialObservationCannotCreateOrConfirmButUpdatesConfirmedTrack)
{
  GateTrackManager manager{{0.75, 2U, 2.0}};

  manager.update({observation(GateShape::Rectangle, 4.0, 0.0, true)}, 0.0);
  EXPECT_TRUE(manager.tracks().empty());

  manager.update({observation(GateShape::Rectangle, 1.0, 0.1)}, 0.1);
  manager.update({observation(GateShape::Rectangle, 1.1, 0.2, true)}, 0.2);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().observation_count, 1U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 1.0);

  manager.update({observation(GateShape::Rectangle, 1.1, 0.3)}, 0.3);
  ASSERT_TRUE(manager.tracks().front().confirmed);
  const auto id = manager.tracks().front().id;
  manager.update({observation(GateShape::Rectangle, 1.25, 0.4, true, 0.6)}, 0.4);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_TRUE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().observation_count, 3U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 1.25);
  EXPECT_DOUBLE_EQ(manager.tracks().front().quality, 0.6);
  EXPECT_TRUE(manager.tracks().front().last_observation_partial);
}

TEST(GateTrackManager, RetainsTracksAcrossDropsUntilMaximumAgeIsExceeded)
{
  GateTrackManager manager{{0.75, 1U, 1.0}};
  manager.update({observation(GateShape::Rectangle, 1.0, 10.0)}, 10.0);
  const auto id = manager.tracks().front().id;

  manager.update({}, 10.5);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);

  manager.update({}, 11.0);
  ASSERT_EQ(manager.tracks().size(), 1U);

  manager.update({}, 11.0001);
  EXPECT_TRUE(manager.tracks().empty());
}

TEST(GateTrackManager, AssociationIsOneToOneAndIndependentOfObservationInputOrder)
{
  GateTrackManager ordered{{0.5, 1U, 2.0}};
  GateTrackManager reversed{{0.5, 1U, 2.0}};
  const std::vector<GateObservation> seed{
    observation(GateShape::Rectangle, 0.0, 0.0),
    observation(GateShape::Rectangle, 0.4, 0.0)};
  ordered.update(seed, 0.0);
  reversed.update(seed, 0.0);

  const std::vector<GateObservation> next{
    observation(GateShape::Rectangle, 0.1, 0.1),
    observation(GateShape::Rectangle, 0.3, 0.1)};
  ordered.update(next, 0.1);
  reversed.update(std::vector<GateObservation>(next.rbegin(), next.rend()), 0.1);

  ASSERT_EQ(ordered.tracks().size(), 2U);
  ASSERT_EQ(reversed.tracks().size(), 2U);
  for (const auto & track : ordered.tracks()) {
    const auto matching_id = std::find_if(
      reversed.tracks().begin(), reversed.tracks().end(),
      [&track](const GateTrack & candidate) {return candidate.id == track.id;});
    ASSERT_NE(matching_id, reversed.tracks().end());
    EXPECT_EQ(track.observation_count, 2U);
    EXPECT_EQ(matching_id->observation_count, 2U);
    EXPECT_EQ(track.center, matching_id->center);
  }
  EXPECT_NE(track_near(ordered.tracks(), 0.1).id, track_near(ordered.tracks(), 0.3).id);
}

TEST(GateTrackManager, NewTrackIdsAreStableWhenFirstBatchOrderChanges)
{
  GateTrackManager ordered{{0.5, 1U, 2.0}};
  GateTrackManager reversed{{0.5, 1U, 2.0}};
  const auto left = observation(GateShape::Rectangle, -1.0, 0.0);
  const auto right = observation(GateShape::Circle, 1.0, 0.0);

  ordered.update({left, right}, 0.0);
  reversed.update({right, left}, 0.0);

  ASSERT_EQ(ordered.tracks().size(), 2U);
  ASSERT_EQ(reversed.tracks().size(), 2U);
  EXPECT_EQ(track_near(ordered.tracks(), -1.0).id, track_near(reversed.tracks(), -1.0).id);
  EXPECT_EQ(track_near(ordered.tracks(), 1.0).id, track_near(reversed.tracks(), 1.0).id);
}

TEST(GateTrackManager, RejectsInvalidObservationFields)
{
  GateTrackManager manager{{0.75, 1U, 2.0}};

  auto nan_center = observation(GateShape::Rectangle, 0.0, 0.0);
  nan_center.center[1] = std::numeric_limits<double>::quiet_NaN();
  auto infinite_normal = observation(GateShape::Rectangle, 0.0, 0.0);
  infinite_normal.normal[2] = std::numeric_limits<double>::infinity();
  auto zero_normal = observation(GateShape::Rectangle, 0.0, 0.0);
  zero_normal.normal = {0.0, 0.0, 0.0};
  auto nan_stamp = observation(GateShape::Rectangle, 0.0, 0.0);
  nan_stamp.stamp_s = std::numeric_limits<double>::quiet_NaN();
  manager.update(
    {
      observation(GateShape::Unknown, 0.0, 0.0),
      observation(GateShape::Rectangle, 1.0, 0.0, false, -0.1),
      observation(GateShape::Rectangle, 1.5, 0.0, false, 1.1),
      observation(
        GateShape::Rectangle, 2.0, 0.0, false,
        std::numeric_limits<double>::infinity()),
      observation(
        GateShape::Rectangle, 3.0, 0.0, false,
        std::numeric_limits<double>::quiet_NaN()),
      nan_center,
      infinite_normal,
      zero_normal,
      nan_stamp,
    },
    0.0);

  EXPECT_TRUE(manager.tracks().empty());
}

TEST(GateTrackManager, RejectsObservationsFromTheFuture)
{
  GateTrackManager manager{{0.75, 1U, 2.0}};

  manager.update({observation(GateShape::Rectangle, 1.0, 10.1)}, 10.0);

  EXPECT_TRUE(manager.tracks().empty());
}

TEST(GateTrackManager, StaleObservationCannotStealCurrentAssociation)
{
  GateTrackManager manager{{0.75, 1U, 2.0}};
  manager.update({observation(GateShape::Rectangle, 0.0, 1.0)}, 1.0);
  ASSERT_EQ(manager.tracks().size(), 1U);
  const auto id = manager.tracks().front().id;

  manager.update(
    {
      observation(GateShape::Rectangle, 0.0, 0.9),
      observation(GateShape::Rectangle, 0.2, 1.1),
    },
    1.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_EQ(manager.tracks().front().observation_count, 2U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 0.2);
  EXPECT_DOUBLE_EQ(manager.tracks().front().last_seen_s, 1.1);
}

TEST(GateTrackManager, RejectsInvalidConfigurationAndUpdateTime)
{
  EXPECT_THROW(GateTrackManager({0.0, 1U, 1.0}), std::invalid_argument);
  EXPECT_THROW(GateTrackManager({1.0, 0U, 1.0}), std::invalid_argument);
  EXPECT_THROW(GateTrackManager({1.0, 1U, -1.0}), std::invalid_argument);

  GateTrackManager manager{{1.0, 1U, 1.0}};
  EXPECT_THROW(
    manager.update({}, std::numeric_limits<double>::infinity()),
    std::invalid_argument);
}

}  // namespace
}  // namespace racing_planning
