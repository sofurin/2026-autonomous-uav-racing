#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#if defined(__SSE__)
#include <xmmintrin.h>
#endif

#include "racing_planning/gate_track_manager.hpp"

namespace racing_planning
{
namespace
{

GateObservation observation(
  const GateShape shape, const double x, const double stamp_s,
  const bool partial = false, const double quality = 0.8)
{
  GateObservation result{
    shape,
    {x, 0.0, 1.0},
    {1.0, 0.0, 0.0},
    quality,
    partial,
    stamp_s};
  result.center_uncertainty_m = 0.0;
  result.normal_angle_uncertainty_rad = 0.0;
  return result;
}

GateObservation observation_with_normal(
  const double x, const double stamp_s,
  const std::array<double, 3> & normal)
{
  auto result = observation(GateShape::Rectangle, x, stamp_s);
  result.normal = normal;
  return result;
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
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_stable_normal_angle_rad = 0.2;
  GateTrackManager manager{config};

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
  EXPECT_NEAR(manager.tracks().front().center_error_radius_m, 0.2, 1.0e-12);
  EXPECT_DOUBLE_EQ(manager.tracks().front().normal_angle_error_rad, 0.0);
  EXPECT_EQ(manager.tracks().front().geometry_revision, 3U);
}

TEST(GateTrackManager, GradualDriftCannotConfirmARecentStabilityWindow)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_identity_center_deviation_m = 2.0;
  GateTrackManager manager{config};

  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  manager.update({observation(GateShape::Rectangle, 0.7, 0.1)}, 0.1);
  manager.update({observation(GateShape::Rectangle, 1.4, 0.2)}, 0.2);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().observation_count, 3U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 1.4);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center_error_radius_m, 0.0);
}

TEST(GateTrackManager, StableRecentSamplesCanRecoverAfterEarlierDrift)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_identity_center_deviation_m = 2.0;
  GateTrackManager manager{config};

  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  manager.update({observation(GateShape::Rectangle, 0.7, 0.1)}, 0.1);
  manager.update({observation(GateShape::Rectangle, 1.4, 0.2)}, 0.2);
  ASSERT_FALSE(manager.tracks().front().confirmed);

  manager.update({observation(GateShape::Rectangle, 1.45, 0.3)}, 0.3);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  manager.update({observation(GateShape::Rectangle, 1.5, 0.4)}, 0.4);

  EXPECT_TRUE(manager.tracks().front().confirmed);
  EXPECT_NEAR(manager.tracks().front().center_error_radius_m, 0.1, 1.0e-12);
}

TEST(GateTrackManager, SlowCenterDriftPermanentlyRevokesTheOriginalIdentity)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_identity_center_deviation_m = 0.35;
  GateTrackManager manager{config};

  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  manager.update({observation(GateShape::Rectangle, 0.1, 0.1)}, 0.1);
  manager.update({observation(GateShape::Rectangle, 0.2, 0.2)}, 0.2);
  ASSERT_TRUE(manager.tracks().front().confirmed);
  const auto id = manager.tracks().front().id;

  manager.update({observation(GateShape::Rectangle, 0.3, 0.3)}, 0.3);
  ASSERT_TRUE(manager.tracks().front().confirmed);
  manager.update({observation(GateShape::Rectangle, 0.4, 0.4)}, 0.4);
  ASSERT_FALSE(manager.tracks().front().confirmed);

  manager.update({observation(GateShape::Rectangle, 0.1, 0.5)}, 0.5);
  manager.update({observation(GateShape::Rectangle, 0.1, 0.6)}, 0.6);
  manager.update({observation(GateShape::Rectangle, 0.1, 0.7)}, 0.7);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_FALSE(manager.tracks().front().confirmed);
}

TEST(GateTrackManager, SlowPlaneRotationPermanentlyRevokesTheOriginalIdentity)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.20;
  config.maximum_identity_normal_angle_rad = 0.18;
  GateTrackManager manager{config};
  const auto normal_at = [](const double angle_rad) {
      return std::array<double, 3>{
      std::cos(angle_rad), std::sin(angle_rad), 0.0};
    };

  manager.update({observation_with_normal(0.0, 0.0, normal_at(0.00))}, 0.0);
  manager.update({observation_with_normal(0.0, 0.1, normal_at(0.04))}, 0.1);
  manager.update({observation_with_normal(0.0, 0.2, normal_at(0.08))}, 0.2);
  ASSERT_TRUE(manager.tracks().front().confirmed);
  const auto id = manager.tracks().front().id;

  manager.update({observation_with_normal(0.0, 0.3, normal_at(0.12))}, 0.3);
  manager.update({observation_with_normal(0.0, 0.4, normal_at(0.16))}, 0.4);
  manager.update({observation_with_normal(0.0, 0.5, normal_at(0.20))}, 0.5);
  ASSERT_FALSE(manager.tracks().front().confirmed);

  manager.update({observation_with_normal(0.0, 0.6, normal_at(0.00))}, 0.6);
  manager.update({observation_with_normal(0.0, 0.7, normal_at(0.00))}, 0.7);
  manager.update({observation_with_normal(0.0, 0.8, normal_at(0.00))}, 0.8);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_FALSE(manager.tracks().front().confirmed);
}

TEST(GateTrackManager, IdentityAnchorIncludesBothCenterUncertaintyBounds)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.5;
  config.maximum_identity_center_deviation_m = 0.15;
  GateTrackManager manager{config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.center_uncertainty_m = 0.08;
  auto second = observation(GateShape::Rectangle, 0.0, 0.1);
  second.center_uncertainty_m = 0.08;

  manager.update({first}, 0.0);
  const auto id = manager.tracks().front().id;
  manager.update({second}, 0.1);
  ASSERT_FALSE(manager.tracks().front().confirmed);

  manager.update({observation(GateShape::Rectangle, 0.0, 0.2)}, 0.2);
  manager.update({observation(GateShape::Rectangle, 0.0, 0.3)}, 0.3);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_FALSE(manager.tracks().front().confirmed);
}

TEST(GateTrackManager, IdentityAnchorIncludesBothPlaneAngleUncertaintyBounds)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.3;
  config.maximum_identity_normal_angle_rad = 0.15;
  GateTrackManager manager{config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.normal_angle_uncertainty_rad = 0.08;
  auto second = observation(GateShape::Rectangle, 0.0, 0.1);
  second.normal_angle_uncertainty_rad = 0.08;

  manager.update({first}, 0.0);
  const auto id = manager.tracks().front().id;
  manager.update({second}, 0.1);
  ASSERT_FALSE(manager.tracks().front().confirmed);

  manager.update({observation(GateShape::Rectangle, 0.0, 0.2)}, 0.2);
  manager.update({observation(GateShape::Rectangle, 0.0, 0.3)}, 0.3);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_FALSE(manager.tracks().front().confirmed);
}

TEST(GateTrackManager, IdentityAnchorCenterThresholdFailsClosedAtEquality)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.3;
  config.maximum_identity_center_deviation_m = 0.2;
  GateTrackManager manager{config};

  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  const auto id = manager.tracks().front().id;
  manager.update({observation(GateShape::Rectangle, 0.2, 0.1)}, 0.1);
  ASSERT_FALSE(manager.tracks().front().confirmed);

  manager.update({observation(GateShape::Rectangle, 0.0, 0.2)}, 0.2);
  manager.update({observation(GateShape::Rectangle, 0.0, 0.3)}, 0.3);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_FALSE(manager.tracks().front().confirmed);
}

TEST(GateTrackManager, NormalizesPlaneAxesAndTreatsOppositeSignsAsEquivalent)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.05;
  GateTrackManager manager{config};

  manager.update({observation_with_normal(1.0, 0.0, {2.0, 0.0, 0.0})}, 0.0);
  manager.update({observation_with_normal(1.0, 0.1, {-4.0, 0.0, 0.0})}, 0.1);
  manager.update({observation_with_normal(1.0, 0.2, {8.0, 0.0, 0.0})}, 0.2);

  ASSERT_EQ(manager.tracks().size(), 1U);
  const auto & track = manager.tracks().front();
  EXPECT_TRUE(track.confirmed);
  EXPECT_DOUBLE_EQ(track.normal[0], 1.0);
  EXPECT_DOUBLE_EQ(track.normal[1], 0.0);
  EXPECT_DOUBLE_EQ(track.normal[2], 0.0);
  EXPECT_DOUBLE_EQ(track.normal_angle_error_rad, 0.0);
}

TEST(GateTrackManager, ExcessiveRecentPlaneAxisVariationCannotConfirm)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.1;
  GateTrackManager manager{config};
  const auto normal_at = [](const double angle_rad) {
      return std::array<double, 3>{
      std::cos(angle_rad), std::sin(angle_rad), 0.0};
    };

  manager.update({observation_with_normal(1.0, 0.0, normal_at(0.0))}, 0.0);
  manager.update({observation_with_normal(1.0, 0.1, normal_at(0.08))}, 0.1);
  manager.update({observation_with_normal(1.0, 0.2, normal_at(0.16))}, 0.2);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_NEAR(manager.tracks().front().normal[0], std::cos(0.16), 1.0e-12);
  EXPECT_NEAR(manager.tracks().front().normal[1], std::sin(0.16), 1.0e-12);
  EXPECT_LT(manager.tracks().front().normal_angle_error_rad, 1.0e-12);
}

TEST(GateTrackManager, TinyPlaneAxisVariationDoesNotCollapseToZero)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_normal_angle_rad = 5.0e-13;
  GateTrackManager manager{config};

  manager.update({observation_with_normal(1.0, 0.0, {1.0, 0.0, 0.0})}, 0.0);
  manager.update(
    {observation_with_normal(1.0, 0.1, {1.0, 1.0e-12, 0.0})}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_GT(manager.tracks().front().normal[1], 9.0e-13);
  EXPECT_LT(manager.tracks().front().normal_angle_error_rad, 1.0e-20);
}

TEST(GateTrackManager, MeasurementUncertaintyIsIncludedInPublishedGeometryBounds)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_stable_normal_angle_rad = 0.15;
  GateTrackManager manager{config};
  auto first = observation_with_normal(0.0, 0.0, {1.0, 0.0, 0.0});
  first.center_uncertainty_m = 0.05;
  first.normal_angle_uncertainty_rad = 0.02;
  auto second = observation_with_normal(
    0.1, 0.1, {std::cos(0.04), std::sin(0.04), 0.0});
  second.center_uncertainty_m = 0.05;
  second.normal_angle_uncertainty_rad = 0.02;

  manager.update({first}, 0.0);
  manager.update({second}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  const auto & track = manager.tracks().front();
  EXPECT_TRUE(track.confirmed);
  EXPECT_GE(track.center_error_radius_m, 0.15);
  EXPECT_LT(track.center_error_radius_m, 0.151);
  EXPECT_GT(track.normal_angle_error_rad, 0.082);
  EXPECT_LT(track.normal_angle_error_rad, 0.084);
}

TEST(GateTrackManager, MeasurementUncertaintyCanPreventGeometryConfirmation)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.2;
  GateTrackManager manager{config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.center_uncertainty_m = 0.06;
  auto second = observation(GateShape::Rectangle, 0.1, 0.1);
  second.center_uncertainty_m = 0.06;

  manager.update({first}, 0.0);
  manager.update({second}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
}

TEST(GateTrackManager, NormalMeasurementUncertaintyCanPreventGeometryConfirmation)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.1;
  GateTrackManager manager{config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.normal_angle_uncertainty_rad = 0.06;
  auto second = observation(GateShape::Rectangle, 0.0, 0.1);
  second.normal_angle_uncertainty_rad = 0.06;

  manager.update({first}, 0.0);
  manager.update({second}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_GE(manager.tracks().front().normal_angle_error_rad, 0.06);
}

TEST(GateTrackManager, SingleObservationConfirmationRequiresBoundedUncertainty)
{
  GateTrackConfig config{0.75, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.1;
  config.maximum_stable_normal_angle_rad = 0.1;

  auto center_uncertain = observation(GateShape::Rectangle, 0.0, 0.0);
  center_uncertain.center_uncertainty_m = 0.2;
  GateTrackManager center_manager{config};
  center_manager.update({center_uncertain}, 0.0);
  ASSERT_EQ(center_manager.tracks().size(), 1U);
  EXPECT_FALSE(center_manager.tracks().front().confirmed);
  EXPECT_GE(center_manager.tracks().front().center_error_radius_m, 0.2);

  auto normal_uncertain = observation(GateShape::Rectangle, 0.0, 0.0);
  normal_uncertain.normal_angle_uncertainty_rad = 0.2;
  GateTrackManager normal_manager{config};
  normal_manager.update({normal_uncertain}, 0.0);
  ASSERT_EQ(normal_manager.tracks().size(), 1U);
  EXPECT_FALSE(normal_manager.tracks().front().confirmed);
  EXPECT_GE(normal_manager.tracks().front().normal_angle_error_rad, 0.2);

  auto bounded = observation(GateShape::Rectangle, 0.0, 0.0);
  bounded.center_uncertainty_m = 0.05;
  bounded.normal_angle_uncertainty_rad = 0.04;
  GateTrackManager bounded_manager{config};
  bounded_manager.update({bounded}, 0.0);
  ASSERT_EQ(bounded_manager.tracks().size(), 1U);
  EXPECT_TRUE(bounded_manager.tracks().front().confirmed);
  EXPECT_GE(bounded_manager.tracks().front().center_error_radius_m, 0.05);
  EXPECT_GE(bounded_manager.tracks().front().normal_angle_error_rad, 0.04);
}

TEST(GateTrackManager, FiniteUninformativeNormalUncertaintyRetainsTrackFailClosed)
{
  GateTrackManager manager{{0.75, 1U, 2.0}};
  auto uncertain = observation(GateShape::Rectangle, 0.0, 0.0);
  uncertain.normal_angle_uncertainty_rad = std::acos(-1.0) / 2.0;

  manager.update({uncertain}, 0.0);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_GT(manager.tracks().front().normal_angle_error_rad, 1.5);
}

TEST(GateTrackManager, OutwardRoundedStabilityThresholdFailsClosedAtEquality)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.2;
  GateTrackManager manager{config};

  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  manager.update({observation(GateShape::Rectangle, 0.2, 0.1)}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 0.2);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center_error_radius_m, 0.0);
}

TEST(GateTrackManager, ShapeLabelChangesDoNotCreateASecondPhysicalIdentity)
{
  GateTrackManager manager{{0.5, 1U, 2.0}};

  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  ASSERT_EQ(manager.tracks().size(), 1U);
  const auto id = manager.tracks().front().id;
  manager.update({observation(GateShape::Circle, 0.1, 0.1)}, 0.1);
  manager.update({observation(GateShape::Rectangle, 2.0, 0.2)}, 0.2);

  ASSERT_EQ(manager.tracks().size(), 2U);
  const auto & relabeled = track_near(manager.tracks(), 0.1);
  EXPECT_EQ(relabeled.id, id);
  EXPECT_EQ(relabeled.shape, GateShape::Circle);
  EXPECT_TRUE(relabeled.confirmed);
}

TEST(GateTrackManager, OverlappingCrossShapeFirstObservationsAreAmbiguous)
{
  GateTrackManager manager{{0.5, 1U, 2.0}};

  manager.update(
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        observation(GateShape::Circle, 0.2, 0.0),
      },
    0.0);

  EXPECT_TRUE(manager.tracks().empty());
}

TEST(GateTrackManager, PartialObservationRevokesAndCannotRebuildGeometryAuthority)
{
  GateTrackManager manager{{0.75, 2U, 2.0}};

  manager.update({observation(GateShape::Rectangle, 4.0, 0.0, true)}, 0.0);
  EXPECT_TRUE(manager.tracks().empty());

  manager.update({observation(GateShape::Rectangle, 1.0, 0.1)}, 0.1);
  manager.update({observation(GateShape::Rectangle, 1.1, 0.2, true)}, 0.2);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().observation_count, 2U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 1.1);

  manager.update({observation(GateShape::Rectangle, 1.1, 0.3)}, 0.3);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  manager.update({observation(GateShape::Rectangle, 1.12, 0.35)}, 0.35);
  ASSERT_TRUE(manager.tracks().front().confirmed);
  const auto id = manager.tracks().front().id;
  const auto confirmed_revision = manager.tracks().front().geometry_revision;
  manager.update({observation(GateShape::Rectangle, 1.25, 0.4, true, 0.6)}, 0.4);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().observation_count, 5U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 1.25);
  EXPECT_DOUBLE_EQ(manager.tracks().front().quality, 0.6);
  EXPECT_TRUE(manager.tracks().front().last_observation_partial);
  EXPECT_GT(manager.tracks().front().geometry_revision, confirmed_revision);

  manager.update({observation(GateShape::Rectangle, 1.24, 0.5)}, 0.5);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  manager.update({observation(GateShape::Rectangle, 1.23, 0.6)}, 0.6);
  EXPECT_TRUE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().full_observation_count, 5U);
  EXPECT_FALSE(manager.tracks().front().last_observation_partial);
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

TEST(GateTrackManager, OneObservationMatchingTwoTracksRevokesBothAuthorities)
{
  GateTrackManager ordered{{0.5, 1U, 2.0}};
  GateTrackManager reversed{{0.5, 1U, 2.0}};
  const std::vector<GateObservation> seed{
    observation(GateShape::Rectangle, 0.0, 0.0),
    observation(GateShape::Rectangle, 0.8, 0.0)};
  ordered.update(seed, 0.0);
  reversed.update(seed, 0.0);

  const std::vector<GateObservation> next{
    observation(GateShape::Rectangle, 0.4, 0.1)};
  ordered.update(next, 0.1);
  reversed.update(std::vector<GateObservation>(next.rbegin(), next.rend()), 0.1);

  ASSERT_EQ(ordered.tracks().size(), 2U);
  ASSERT_EQ(reversed.tracks().size(), 2U);
  for (const auto & track : ordered.tracks()) {
    const auto matching_id = std::find_if(
      reversed.tracks().begin(), reversed.tracks().end(),
      [&track](const GateTrack & candidate) {return candidate.id == track.id;});
    ASSERT_NE(matching_id, reversed.tracks().end());
    EXPECT_EQ(track.observation_count, 1U);
    EXPECT_EQ(matching_id->observation_count, 1U);
    EXPECT_EQ(track.center, matching_id->center);
    EXPECT_FALSE(track.confirmed);
    EXPECT_FALSE(matching_id->confirmed);
    EXPECT_EQ(track.geometry_revision, 2U);
    EXPECT_EQ(matching_id->geometry_revision, 2U);
  }
  EXPECT_DOUBLE_EQ(track_near(ordered.tracks(), 0.0).center[0], 0.0);
  EXPECT_DOUBLE_EQ(track_near(ordered.tracks(), 0.8).center[0], 0.8);
}

TEST(GateTrackManager, TwoObservationsMatchingOneTrackCreateNoDuplicateIdentity)
{
  GateTrackManager manager{{0.5, 1U, 2.0}};
  manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  ASSERT_EQ(manager.tracks().size(), 1U);

  manager.update(
      {
        observation(GateShape::Rectangle, -0.2, 0.1),
        observation(GateShape::Rectangle, 0.2, 0.1),
      },
    0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 0.0);
  EXPECT_EQ(manager.tracks().front().observation_count, 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_EQ(manager.tracks().front().geometry_revision, 2U);
}

TEST(GateTrackManager, PossibleUncertainAssociationCannotCreateDuplicateIdentity)
{
  GateTrackConfig config{0.5, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  GateTrackManager manager{config};
  auto seed = observation(GateShape::Rectangle, 0.0, 0.0);
  seed.center_uncertainty_m = 0.1;
  manager.update({seed}, 0.0);
  ASSERT_EQ(manager.tracks().size(), 1U);
  ASSERT_TRUE(manager.tracks().front().confirmed);
  const auto id = manager.tracks().front().id;

  auto uncertain = observation(GateShape::Rectangle, 0.7, 0.1);
  uncertain.center_uncertainty_m = 0.2;
  manager.update({uncertain}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().id, id);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 0.0);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_GE(manager.tracks().front().center_error_radius_m, 0.1);
}

TEST(GateTrackManager, UncertaintyExposingSecondPossibleTrackFailsClosed)
{
  GateTrackConfig config{0.4, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  GateTrackManager manager{config};
  manager.update(
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        observation(GateShape::Rectangle, 1.0, 0.0),
      },
    0.0);
  ASSERT_EQ(manager.tracks().size(), 2U);
  ASSERT_TRUE(manager.tracks()[0].confirmed);
  ASSERT_TRUE(manager.tracks()[1].confirmed);

  auto uncertain = observation(GateShape::Rectangle, 0.2, 0.1);
  uncertain.center_uncertainty_m = 0.5;
  manager.update({uncertain}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 2U);
  for (const auto & track : manager.tracks()) {
    EXPECT_FALSE(track.confirmed);
    EXPECT_EQ(track.observation_count, 1U);
  }
  EXPECT_DOUBLE_EQ(track_near(manager.tracks(), 0.0).center[0], 0.0);
  EXPECT_DOUBLE_EQ(track_near(manager.tracks(), 1.0).center[0], 1.0);
}

TEST(GateTrackManager, UniqueWorstCaseBoundedAssociationCanUpdateTrack)
{
  GateTrackManager manager{{0.5, 1U, 2.0}};
  auto seed = observation(GateShape::Rectangle, 0.0, 0.0);
  seed.center_uncertainty_m = 0.05;
  manager.update({seed}, 0.0);
  auto next = observation(GateShape::Rectangle, 0.1, 0.1);
  next.center_uncertainty_m = 0.05;

  manager.update({next}, 0.1);

  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_EQ(manager.tracks().front().observation_count, 2U);
  EXPECT_DOUBLE_EQ(manager.tracks().front().center[0], 0.1);
}

TEST(GateTrackManager, RevocationRetainsConservativeAssociationEnvelope)
{
  GateTrackConfig config{0.5, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  GateTrackManager manager{config};
  auto seed = observation(GateShape::Rectangle, 0.0, 0.0);
  seed.center_uncertainty_m = 0.1;
  manager.update({seed}, 0.0);
  ASSERT_TRUE(manager.tracks().front().confirmed);

  manager.update(
      {
        observation(GateShape::Rectangle, -0.1, 0.1),
        observation(GateShape::Rectangle, 0.1, 0.1),
      },
    0.1);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_GE(manager.tracks().front().center_error_radius_m, 0.1);

  auto partial = observation(GateShape::Rectangle, 0.1, 0.2, true);
  partial.center_uncertainty_m = 0.15;
  manager.update({partial}, 0.2);
  ASSERT_EQ(manager.tracks().size(), 1U);
  EXPECT_FALSE(manager.tracks().front().confirmed);
  EXPECT_GE(manager.tracks().front().center_error_radius_m, 0.15);
}

TEST(GateTrackManager, NearbyUnassociatedObservationsDoNotCreateDuplicateTracks)
{
  GateTrackManager manager{{0.5, 1U, 2.0}};

  manager.update(
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        observation(GateShape::Rectangle, 0.2, 0.0),
      },
    0.0);

  EXPECT_TRUE(manager.tracks().empty());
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

  GateObservation omitted_uncertainty{};
  omitted_uncertainty.shape = GateShape::Rectangle;
  omitted_uncertainty.center = {0.0, 0.0, 1.0};
  omitted_uncertainty.normal = {1.0, 0.0, 0.0};
  omitted_uncertainty.quality = 0.8;
  auto nan_center = observation(GateShape::Rectangle, 0.0, 0.0);
  nan_center.center[1] = std::numeric_limits<double>::quiet_NaN();
  auto infinite_normal = observation(GateShape::Rectangle, 0.0, 0.0);
  infinite_normal.normal[2] = std::numeric_limits<double>::infinity();
  auto zero_normal = observation(GateShape::Rectangle, 0.0, 0.0);
  zero_normal.normal = {0.0, 0.0, 0.0};
  auto nan_stamp = observation(GateShape::Rectangle, 0.0, 0.0);
  nan_stamp.stamp_s = std::numeric_limits<double>::quiet_NaN();
  auto negative_center_uncertainty = observation(GateShape::Rectangle, 0.0, 0.0);
  negative_center_uncertainty.center_uncertainty_m = -0.1;
  auto infinite_normal_uncertainty = observation(GateShape::Rectangle, 0.0, 0.0);
  infinite_normal_uncertainty.normal_angle_uncertainty_rad =
    std::numeric_limits<double>::infinity();
  manager.update(
      {
        observation(GateShape::Unknown, 0.0, 0.0),
        omitted_uncertainty,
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
        negative_center_uncertainty,
        infinite_normal_uncertainty,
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

  auto negative_center_deviation = GateTrackConfig{1.0, 1U, 1.0};
  negative_center_deviation.maximum_stable_center_deviation_m = -1.0;
  EXPECT_THROW(GateTrackManager{negative_center_deviation}, std::invalid_argument);
  auto infinite_normal_angle = GateTrackConfig{1.0, 1U, 1.0};
  infinite_normal_angle.maximum_stable_normal_angle_rad =
    std::numeric_limits<double>::infinity();
  EXPECT_THROW(GateTrackManager{infinite_normal_angle}, std::invalid_argument);
  auto negative_identity_center = GateTrackConfig{1.0, 1U, 1.0};
  negative_identity_center.maximum_identity_center_deviation_m = -1.0;
  EXPECT_THROW(GateTrackManager{negative_identity_center}, std::invalid_argument);
  auto infinite_identity_normal = GateTrackConfig{1.0, 1U, 1.0};
  infinite_identity_normal.maximum_identity_normal_angle_rad =
    std::numeric_limits<double>::infinity();
  EXPECT_THROW(GateTrackManager{infinite_identity_normal}, std::invalid_argument);
  EXPECT_THROW(GateTrackManager({1.0, 65U, 1.0}), std::invalid_argument);

  GateTrackManager manager{{1.0, 1U, 1.0}};
  EXPECT_THROW(
    manager.update({}, std::numeric_limits<double>::infinity()),
    std::invalid_argument);
}

TEST(GateTrackManager, FailsClosedOutsideTheStrictFloatingPointEnvironment)
{
  GateTrackManager manager{{1.0, 1U, 1.0}};
  const int original_rounding = std::fegetround();
  ASSERT_NE(original_rounding, -1);
  ASSERT_EQ(std::fesetround(FE_DOWNWARD), 0);

  EXPECT_THROW(
    manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0),
    std::runtime_error);

  ASSERT_EQ(std::fesetround(original_rounding), 0);
  EXPECT_TRUE(manager.tracks().empty());
}

TEST(GateTrackManager, FailsClosedWhenOnlySseRoundingModeChanges)
{
#if defined(__SSE__)
  GateTrackManager manager{{1.0, 1U, 1.0}};
  constexpr unsigned int kRoundingControlMask = 3U << 13U;
  constexpr unsigned int kRoundDown = 1U << 13U;
  const unsigned int original_control_status = _mm_getcsr();
  _mm_setcsr(
    (original_control_status & ~kRoundingControlMask) | kRoundDown);

  EXPECT_THROW(
    manager.update({observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0),
    std::runtime_error);

  _mm_setcsr(original_control_status);
  EXPECT_TRUE(manager.tracks().empty());
#else
  GTEST_SKIP() << "gate tracker rejects builds without inspectable SSE control state";
#endif
}

}  // namespace
}  // namespace racing_planning
