#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#if defined(__SSE__)
#include <xmmintrin.h>
#endif

#include "racing_planning/gate_track_manager.hpp"

namespace racing_planning
{
namespace
{

static_assert(!std::is_default_constructible_v<GateTrackSnapshot>);
static_assert(!std::is_aggregate_v<GateTrackSnapshot>);
static_assert(!std::is_copy_assignable_v<GateTrackSnapshot>);
static_assert(!std::is_move_assignable_v<GateTrackSnapshot>);
static_assert(std::is_nothrow_move_constructible_v<GateTrackSnapshot>);
static_assert(std::is_standard_layout_v<GateTrackUpdateDiagnostics>);
static_assert(std::is_trivially_copyable_v<GateTrackUpdateDiagnostics>);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.tracker_source_instance),
  std::uint64_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.world_frame_epoch), std::uint64_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.monotonic_clock_epoch),
  std::uint64_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.batch_revision), std::uint64_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.snapshot_time_s), double >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.input_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.valid_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.invalid_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.associated_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.created_track_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.ambiguous_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.superseded_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(
    GateTrackUpdateDiagnostics{}.unassociated_partial_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.discarded_observation_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.ambiguous_track_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.pruned_track_count),
  std::uint32_t >);
static_assert(
  std::is_same_v <
  decltype(GateTrackUpdateDiagnostics{}.live_track_count_after_update),
  std::uint32_t >);
static_assert(sizeof(GateTrackUpdateDiagnostics) == 88U);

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

GateTrackManagerProvenance tracker_provenance(
  const std::uint64_t source = 1001U,
  const std::uint64_t world_frame_epoch = 11U,
  const std::uint64_t monotonic_clock_epoch = 21U)
{
  return {source, world_frame_epoch, monotonic_clock_epoch};
}

GateObservationBatch observation_batch(
  std::vector<GateObservation> observations, const double snapshot_time_s,
  const std::uint64_t target_tracker_source_instance = 1001U,
  const std::uint64_t world_frame_epoch = 11U,
  const std::uint64_t monotonic_clock_epoch = 21U)
{
  return {
    target_tracker_source_instance, world_frame_epoch, monotonic_clock_epoch,
    snapshot_time_s, std::move(observations)};
}

GateTrackSnapshot update_manager(
  GateTrackManager & manager, std::vector<GateObservation> observations,
  const double snapshot_time_s,
  const std::uint64_t target_tracker_source_instance = 1001U,
  const std::uint64_t world_frame_epoch = 11U,
  const std::uint64_t monotonic_clock_epoch = 21U)
{
  return manager.update(
    observation_batch(
      std::move(observations), snapshot_time_s,
      target_tracker_source_instance, world_frame_epoch,
      monotonic_clock_epoch));
}

GateTrackSnapshot update_center_manager(
  GateTrackManager & manager, std::vector<GateObservation> observations,
  const double snapshot_time_s)
{
  return update_manager(manager, std::move(observations), snapshot_time_s, 1002U);
}

GateTrackSnapshot update_normal_manager(
  GateTrackManager & manager, std::vector<GateObservation> observations,
  const double snapshot_time_s)
{
  return update_manager(manager, std::move(observations), snapshot_time_s, 1003U);
}

GateTrackSnapshot update_bounded_manager(
  GateTrackManager & manager, std::vector<GateObservation> observations,
  const double snapshot_time_s)
{
  return update_manager(manager, std::move(observations), snapshot_time_s, 1004U);
}

GateTrackSnapshot update_ordered_manager(
  GateTrackManager & manager, std::vector<GateObservation> observations,
  const double snapshot_time_s)
{
  return update_manager(manager, std::move(observations), snapshot_time_s, 1005U);
}

GateTrackSnapshot update_reversed_manager(
  GateTrackManager & manager, std::vector<GateObservation> observations,
  const double snapshot_time_s)
{
  return update_manager(manager, std::move(observations), snapshot_time_s, 1006U);
}

void expect_same_diagnostics(
  const GateTrackUpdateDiagnostics & actual,
  const GateTrackUpdateDiagnostics & expected)
{
  EXPECT_EQ(actual.tracker_source_instance, expected.tracker_source_instance);
  EXPECT_EQ(actual.world_frame_epoch, expected.world_frame_epoch);
  EXPECT_EQ(actual.monotonic_clock_epoch, expected.monotonic_clock_epoch);
  EXPECT_EQ(actual.batch_revision, expected.batch_revision);
  EXPECT_DOUBLE_EQ(actual.snapshot_time_s, expected.snapshot_time_s);
  EXPECT_EQ(actual.input_observation_count, expected.input_observation_count);
  EXPECT_EQ(actual.valid_observation_count, expected.valid_observation_count);
  EXPECT_EQ(actual.invalid_observation_count, expected.invalid_observation_count);
  EXPECT_EQ(actual.associated_observation_count, expected.associated_observation_count);
  EXPECT_EQ(actual.created_track_count, expected.created_track_count);
  EXPECT_EQ(actual.ambiguous_observation_count, expected.ambiguous_observation_count);
  EXPECT_EQ(actual.superseded_observation_count, expected.superseded_observation_count);
  EXPECT_EQ(
    actual.unassociated_partial_observation_count,
    expected.unassociated_partial_observation_count);
  EXPECT_EQ(actual.discarded_observation_count, expected.discarded_observation_count);
  EXPECT_EQ(actual.ambiguous_track_count, expected.ambiguous_track_count);
  EXPECT_EQ(actual.pruned_track_count, expected.pruned_track_count);
  EXPECT_EQ(
    actual.live_track_count_after_update,
    expected.live_track_count_after_update);
}

TEST(GateTrackManager, DiagnosticsStartAsAnAllZeroUnstampedRecord)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};

  expect_same_diagnostics(
    manager.last_successful_update_diagnostics(),
    GateTrackUpdateDiagnostics{});
}

TEST(GateTrackManager, SuccessfulUpdatePublishesBoundedScalarDispositionDiagnostics)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  auto invalid = observation(GateShape::Rectangle, 2.0, 0.0);
  invalid.center[1] = std::numeric_limits<double>::quiet_NaN();

  const auto snapshot = update_manager(
    manager,
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        invalid,
        observation(GateShape::Rectangle, 3.0, 0.0, true),
      },
    0.0);
  const auto diagnostics = manager.last_successful_update_diagnostics();

  EXPECT_EQ(
    diagnostics.tracker_source_instance,
    snapshot.tracker_source_instance());
  EXPECT_EQ(diagnostics.world_frame_epoch, snapshot.world_frame_epoch());
  EXPECT_EQ(
    diagnostics.monotonic_clock_epoch,
    snapshot.monotonic_clock_epoch());
  EXPECT_EQ(diagnostics.batch_revision, snapshot.batch_revision());
  EXPECT_DOUBLE_EQ(diagnostics.snapshot_time_s, snapshot.snapshot_time_s());
  EXPECT_EQ(diagnostics.input_observation_count, 3U);
  EXPECT_EQ(diagnostics.valid_observation_count, 2U);
  EXPECT_EQ(diagnostics.invalid_observation_count, 1U);
  EXPECT_EQ(diagnostics.associated_observation_count, 0U);
  EXPECT_EQ(diagnostics.created_track_count, 1U);
  EXPECT_EQ(diagnostics.ambiguous_observation_count, 0U);
  EXPECT_EQ(diagnostics.superseded_observation_count, 0U);
  EXPECT_EQ(diagnostics.unassociated_partial_observation_count, 1U);
  EXPECT_EQ(diagnostics.discarded_observation_count, 2U);
  EXPECT_EQ(diagnostics.ambiguous_track_count, 0U);
  EXPECT_EQ(diagnostics.pruned_track_count, 0U);
  EXPECT_EQ(diagnostics.live_track_count_after_update, 1U);
  EXPECT_EQ(
    diagnostics.input_observation_count,
    diagnostics.associated_observation_count + diagnostics.created_track_count +
    diagnostics.discarded_observation_count);
  EXPECT_EQ(
    diagnostics.valid_observation_count,
    diagnostics.associated_observation_count + diagnostics.created_track_count +
    diagnostics.ambiguous_observation_count +
    diagnostics.superseded_observation_count +
    diagnostics.unassociated_partial_observation_count);
}

TEST(GateTrackManager, DiagnosticsCountAmbiguityAssociationSupersessionAndPruning)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  update_manager(
    manager,
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        observation(GateShape::Rectangle, 1.0, 0.0),
      },
    0.0);

  update_manager(
    manager, {observation(GateShape::Rectangle, 0.5, 0.1)}, 0.1);
  const auto ambiguous = manager.last_successful_update_diagnostics();
  EXPECT_EQ(ambiguous.ambiguous_observation_count, 1U);
  EXPECT_EQ(ambiguous.ambiguous_track_count, 2U);
  EXPECT_EQ(ambiguous.discarded_observation_count, 1U);
  EXPECT_EQ(ambiguous.live_track_count_after_update, 2U);

  update_manager(
    manager, {observation(GateShape::Rectangle, 0.0, 0.2)}, 0.2);
  const auto associated = manager.last_successful_update_diagnostics();
  EXPECT_EQ(associated.associated_observation_count, 1U);
  EXPECT_EQ(associated.discarded_observation_count, 0U);

  update_manager(
    manager, {observation(GateShape::Rectangle, 0.0, 0.2)}, 0.3);
  const auto superseded = manager.last_successful_update_diagnostics();
  EXPECT_EQ(superseded.superseded_observation_count, 1U);
  EXPECT_EQ(superseded.discarded_observation_count, 1U);

  update_manager(manager, {}, 3.0);
  const auto pruned = manager.last_successful_update_diagnostics();
  EXPECT_EQ(pruned.input_observation_count, 0U);
  EXPECT_EQ(pruned.pruned_track_count, 2U);
  EXPECT_EQ(pruned.live_track_count_after_update, 0U);
}

TEST(GateTrackManager, FailedUpdatePreservesLastSuccessfulDiagnostics)
{
  GateTrackConfig config{0.75, 1U, 2.0};
  config.maximum_observations_per_batch = 2U;
  config.maximum_live_tracks = 1U;
  GateTrackManager manager{tracker_provenance(), config};
  update_manager(
    manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  const auto before_failure = manager.last_successful_update_diagnostics();

  EXPECT_THROW(
    update_manager(
      manager,
      {
        observation(GateShape::Rectangle, 0.1, 1.0),
        observation(GateShape::Rectangle, 3.0, 1.0),
      },
      1.0),
    std::length_error);

  expect_same_diagnostics(
    manager.last_successful_update_diagnostics(), before_failure);
}

TEST(GateTrackManager, ClockResetDoesNotManufactureASuccessfulUpdateDiagnostic)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  update_manager(
    manager, {observation(GateShape::Rectangle, 0.0, 1.0)}, 1.0);
  const auto before_reset = manager.last_successful_update_diagnostics();

  manager.reset_for_new_monotonic_clock_epoch(22U);

  expect_same_diagnostics(
    manager.last_successful_update_diagnostics(), before_reset);
  EXPECT_EQ(
    manager.last_successful_update_diagnostics().monotonic_clock_epoch,
    21U);
  const auto next = update_manager(manager, {}, 0.0, 1001U, 11U, 22U);
  const auto after_next_success = manager.last_successful_update_diagnostics();
  EXPECT_EQ(after_next_success.tracker_source_instance, 1001U);
  EXPECT_EQ(after_next_success.world_frame_epoch, 11U);
  EXPECT_EQ(after_next_success.monotonic_clock_epoch, 22U);
  EXPECT_EQ(after_next_success.batch_revision, next.batch_revision());
  EXPECT_DOUBLE_EQ(after_next_success.snapshot_time_s, 0.0);
  EXPECT_EQ(after_next_success.input_observation_count, 0U);
  EXPECT_EQ(after_next_success.live_track_count_after_update, 0U);
}

TEST(GateTrackManager, ConfirmsAfterConfiguredNumberOfFullObservationsWithStableId)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_stable_normal_angle_rad = 0.2;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 1.0, 0.0)}, 0.0);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  const std::uint64_t id = manager.unsafe_tracks_for_diagnostics().front().id;
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 1U);

  update_manager(manager, {observation(GateShape::Rectangle, 1.1, 0.1)}, 0.1);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 1.2, 0.2)}, 0.2);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 3U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().last_seen_s, 0.2);
  EXPECT_NEAR(manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.2, 1.0e-12);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().normal_angle_error_rad, 0.0);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().geometry_revision, 3U);
}

TEST(GateTrackManager, GradualDriftCannotConfirmARecentStabilityWindow)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_identity_center_deviation_m = 2.0;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 0.7, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 1.4, 0.2)}, 0.2);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 3U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.4);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.0);
}

TEST(GateTrackManager, StableRecentSamplesCanRecoverAfterEarlierDrift)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_identity_center_deviation_m = 2.0;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 0.7, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 1.4, 0.2)}, 0.2);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 1.45, 0.3)}, 0.3);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  update_manager(manager, {observation(GateShape::Rectangle, 1.5, 0.4)}, 0.4);

  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_NEAR(manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.1, 1.0e-12);
}

TEST(GateTrackManager, ProvisionalGeometryConvergesBeforeIdentityAnchorIsSealed)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_identity_center_deviation_m = 0.35;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;
  update_manager(manager, {observation(GateShape::Rectangle, 0.6, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 1.2, 0.2)}, 0.2);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 1.21, 0.3)}, 0.3);
  update_manager(manager, {observation(GateShape::Rectangle, 1.22, 0.4)}, 0.4);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 1.60, 0.5)}, 0.5);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  update_manager(manager, {observation(GateShape::Rectangle, 1.22, 0.6)}, 0.6);
  update_manager(manager, {observation(GateShape::Rectangle, 1.22, 0.7)}, 0.7);
  update_manager(manager, {observation(GateShape::Rectangle, 1.22, 0.8)}, 0.8);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, SlowCenterDriftPermanentlyRevokesTheOriginalIdentity)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_identity_center_deviation_m = 0.15;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 0.1, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 0.2, 0.2)}, 0.2);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;

  update_manager(manager, {observation(GateShape::Rectangle, 0.3, 0.3)}, 0.3);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  update_manager(manager, {observation(GateShape::Rectangle, 0.4, 0.4)}, 0.4);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 0.1, 0.5)}, 0.5);
  update_manager(manager, {observation(GateShape::Rectangle, 0.1, 0.6)}, 0.6);
  update_manager(manager, {observation(GateShape::Rectangle, 0.1, 0.7)}, 0.7);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, SlowPlaneRotationPermanentlyRevokesTheOriginalIdentity)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.20;
  config.maximum_identity_normal_angle_rad = 0.18;
  GateTrackManager manager{tracker_provenance(), config};
  const auto normal_at = [](const double angle_rad) {
      return std::array<double, 3>{
      std::cos(angle_rad), std::sin(angle_rad), 0.0};
    };

  update_manager(manager, {observation_with_normal(0.0, 0.0, normal_at(0.00))}, 0.0);
  update_manager(manager, {observation_with_normal(0.0, 0.1, normal_at(0.04))}, 0.1);
  update_manager(manager, {observation_with_normal(0.0, 0.2, normal_at(0.08))}, 0.2);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;

  update_manager(manager, {observation_with_normal(0.0, 0.3, normal_at(0.12))}, 0.3);
  update_manager(manager, {observation_with_normal(0.0, 0.4, normal_at(0.16))}, 0.4);
  update_manager(manager, {observation_with_normal(0.0, 0.5, normal_at(0.20))}, 0.5);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation_with_normal(0.0, 0.6, normal_at(0.00))}, 0.6);
  update_manager(manager, {observation_with_normal(0.0, 0.7, normal_at(0.00))}, 0.7);
  update_manager(manager, {observation_with_normal(0.0, 0.8, normal_at(0.00))}, 0.8);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, ProvisionalIdentityWaitsForInformativeCenterBounds)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.5;
  config.maximum_identity_center_deviation_m = 0.15;
  GateTrackManager manager{tracker_provenance(), config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.center_uncertainty_m = 0.08;
  auto second = observation(GateShape::Rectangle, 0.0, 0.1);
  second.center_uncertainty_m = 0.08;

  update_manager(manager, {first}, 0.0);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;
  update_manager(manager, {second}, 0.1);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.2)}, 0.2);
  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.3)}, 0.3);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, ProvisionalIdentityWaitsForInformativePlaneBounds)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.3;
  config.maximum_identity_normal_angle_rad = 0.15;
  GateTrackManager manager{tracker_provenance(), config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.normal_angle_uncertainty_rad = 0.08;
  auto second = observation(GateShape::Rectangle, 0.0, 0.1);
  second.normal_angle_uncertainty_rad = 0.08;

  update_manager(manager, {first}, 0.0);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;
  update_manager(manager, {second}, 0.1);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.2)}, 0.2);
  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.3)}, 0.3);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, IdentityAnchorCenterThresholdFailsClosedAtEquality)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.3;
  config.maximum_identity_center_deviation_m = 0.25;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;
  update_manager(manager, {observation(GateShape::Rectangle, 0.125, 0.1)}, 0.1);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 0.375, 0.2)}, 0.2);
  ASSERT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  update_manager(manager, {observation(GateShape::Rectangle, 0.125, 0.3)}, 0.3);
  update_manager(manager, {observation(GateShape::Rectangle, 0.125, 0.4)}, 0.4);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, NormalizesPlaneAxesAndTreatsOppositeSignsAsEquivalent)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.05;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation_with_normal(1.0, 0.0, {2.0, 0.0, 0.0})}, 0.0);
  update_manager(manager, {observation_with_normal(1.0, 0.1, {-4.0, 0.0, 0.0})}, 0.1);
  update_manager(manager, {observation_with_normal(1.0, 0.2, {8.0, 0.0, 0.0})}, 0.2);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  const auto & track = manager.unsafe_tracks_for_diagnostics().front();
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
  GateTrackManager manager{tracker_provenance(), config};
  const auto normal_at = [](const double angle_rad) {
      return std::array<double, 3>{
      std::cos(angle_rad), std::sin(angle_rad), 0.0};
    };

  update_manager(manager, {observation_with_normal(1.0, 0.0, normal_at(0.0))}, 0.0);
  update_manager(manager, {observation_with_normal(1.0, 0.1, normal_at(0.08))}, 0.1);
  update_manager(manager, {observation_with_normal(1.0, 0.2, normal_at(0.16))}, 0.2);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_NEAR(manager.unsafe_tracks_for_diagnostics().front().normal[0], std::cos(0.16), 1.0e-12);
  EXPECT_NEAR(manager.unsafe_tracks_for_diagnostics().front().normal[1], std::sin(0.16), 1.0e-12);
  EXPECT_LT(manager.unsafe_tracks_for_diagnostics().front().normal_angle_error_rad, 1.0e-12);
}

TEST(GateTrackManager, TinyPlaneAxisVariationDoesNotCollapseToZero)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_normal_angle_rad = 5.0e-13;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation_with_normal(1.0, 0.0, {1.0, 0.0, 0.0})}, 0.0);
  update_manager(
    manager,
    {observation_with_normal(1.0, 0.1, {1.0, 1.0e-12, 0.0})}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GT(manager.unsafe_tracks_for_diagnostics().front().normal[1], 9.0e-13);
  EXPECT_LT(manager.unsafe_tracks_for_diagnostics().front().normal_angle_error_rad, 1.0e-20);
}

TEST(GateTrackManager, MeasurementUncertaintyIsIncludedInPublishedGeometryBounds)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  config.maximum_stable_normal_angle_rad = 0.15;
  GateTrackManager manager{tracker_provenance(), config};
  auto first = observation_with_normal(0.0, 0.0, {1.0, 0.0, 0.0});
  first.center_uncertainty_m = 0.05;
  first.normal_angle_uncertainty_rad = 0.02;
  auto second = observation_with_normal(
    0.1, 0.1, {std::cos(0.04), std::sin(0.04), 0.0});
  second.center_uncertainty_m = 0.05;
  second.normal_angle_uncertainty_rad = 0.02;

  update_manager(manager, {first}, 0.0);
  update_manager(manager, {second}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  const auto & track = manager.unsafe_tracks_for_diagnostics().front();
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
  GateTrackManager manager{tracker_provenance(), config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.center_uncertainty_m = 0.06;
  auto second = observation(GateShape::Rectangle, 0.1, 0.1);
  second.center_uncertainty_m = 0.06;

  update_manager(manager, {first}, 0.0);
  update_manager(manager, {second}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, NormalMeasurementUncertaintyCanPreventGeometryConfirmation)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_normal_angle_rad = 0.1;
  GateTrackManager manager{tracker_provenance(), config};
  auto first = observation(GateShape::Rectangle, 0.0, 0.0);
  first.normal_angle_uncertainty_rad = 0.06;
  auto second = observation(GateShape::Rectangle, 0.0, 0.1);
  second.normal_angle_uncertainty_rad = 0.06;

  update_manager(manager, {first}, 0.0);
  update_manager(manager, {second}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GE(manager.unsafe_tracks_for_diagnostics().front().normal_angle_error_rad, 0.06);
}

TEST(GateTrackManager, SingleObservationConfirmationRequiresBoundedUncertainty)
{
  GateTrackConfig config{0.75, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.1;
  config.maximum_stable_normal_angle_rad = 0.1;

  auto center_uncertain = observation(GateShape::Rectangle, 0.0, 0.0);
  center_uncertain.center_uncertainty_m = 0.2;
  GateTrackManager center_manager{tracker_provenance(1002U), config};
  update_center_manager(center_manager, {center_uncertain}, 0.0);
  ASSERT_EQ(center_manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(center_manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GE(center_manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.2);

  auto normal_uncertain = observation(GateShape::Rectangle, 0.0, 0.0);
  normal_uncertain.normal_angle_uncertainty_rad = 0.2;
  GateTrackManager normal_manager{tracker_provenance(1003U), config};
  update_normal_manager(normal_manager, {normal_uncertain}, 0.0);
  ASSERT_EQ(normal_manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(normal_manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GE(normal_manager.unsafe_tracks_for_diagnostics().front().normal_angle_error_rad, 0.2);

  auto bounded = observation(GateShape::Rectangle, 0.0, 0.0);
  bounded.center_uncertainty_m = 0.05;
  bounded.normal_angle_uncertainty_rad = 0.04;
  GateTrackManager bounded_manager{tracker_provenance(1004U), config};
  update_bounded_manager(bounded_manager, {bounded}, 0.0);
  ASSERT_EQ(bounded_manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_TRUE(bounded_manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GE(bounded_manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.05);
  EXPECT_GE(bounded_manager.unsafe_tracks_for_diagnostics().front().normal_angle_error_rad, 0.04);
}

TEST(GateTrackManager, FiniteUninformativeNormalUncertaintyRetainsTrackFailClosed)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  auto uncertain = observation(GateShape::Rectangle, 0.0, 0.0);
  uncertain.normal_angle_uncertainty_rad = std::acos(-1.0) / 2.0;

  update_manager(manager, {uncertain}, 0.0);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GT(manager.unsafe_tracks_for_diagnostics().front().normal_angle_error_rad, 1.5);
}

TEST(GateTrackManager, OutwardRoundedStabilityThresholdFailsClosedAtEquality)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.2;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 0.2, 0.1)}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 0.2);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.0);
}

TEST(GateTrackManager, ShapeLabelChangesDoNotCreateASecondPhysicalIdentity)
{
  GateTrackManager manager{tracker_provenance(), {0.5, 1U, 2.0}};

  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;
  update_manager(manager, {observation(GateShape::Circle, 0.1, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 2.0, 0.2)}, 0.2);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 2U);
  const auto & relabeled = track_near(manager.unsafe_tracks_for_diagnostics(), 0.1);
  EXPECT_EQ(relabeled.id, id);
  EXPECT_EQ(relabeled.shape, GateShape::Circle);
  EXPECT_TRUE(relabeled.confirmed);
}

TEST(GateTrackManager, OverlappingCrossShapeFirstObservationsAreAmbiguous)
{
  GateTrackManager manager{tracker_provenance(), {0.5, 1U, 2.0}};

  update_manager(
    manager,
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        observation(GateShape::Circle, 0.2, 0.0),
      },
    0.0);

  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());
}

TEST(GateTrackManager, ConsistentPartialObservationsPreserveFullGeometryEvidence)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 3U, 2.0}};

  update_manager(manager, {observation(GateShape::Rectangle, 4.0, 0.0, true)}, 0.0);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());

  update_manager(manager, {observation(GateShape::Rectangle, 1.0, 0.1)}, 0.1);
  update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.05, 0.2, true, 0.95)}, 0.2);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 2U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.0);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().quality, 0.8);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().full_observation_count, 1U);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().last_observation_partial);

  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.3)}, 0.3);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.04, 0.4, true, 0.90)}, 0.4);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.02);
  update_manager(manager, {observation(GateShape::Rectangle, 1.01, 0.5)}, 0.5);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;
  const auto confirmed_revision = manager.unsafe_tracks_for_diagnostics().front().geometry_revision;
  update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.03, 0.6, true, 0.6)}, 0.6);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 6U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.01);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().quality, 0.8);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().last_observation_partial);
  EXPECT_GT(manager.unsafe_tracks_for_diagnostics().front().geometry_revision, confirmed_revision);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().full_observation_count, 3U);

  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.7)}, 0.7);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().last_observation_partial);
}

TEST(GateTrackManager, InconsistentPartialObservationRevokesGeometryAuthority)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 1.0, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.1)}, 0.1);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.40, 0.2, true, 0.95)}, 0.2);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.40);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().quality, 0.95);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().last_observation_partial);

  update_manager(manager, {observation(GateShape::Rectangle, 1.39, 0.3)}, 0.3);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  update_manager(manager, {observation(GateShape::Rectangle, 1.38, 0.4)}, 0.4);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
}

TEST(GateTrackManager, PartialUncertaintyParticipatesInConsistencyProof)
{
  GateTrackConfig config{0.75, 2U, 2.0};
  config.maximum_stable_center_deviation_m = 0.20;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 1.00, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.1)}, 0.1);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  auto uncertain_partial =
    observation(GateShape::Rectangle, 1.02, 0.2, true, 0.9);
  uncertain_partial.center_uncertainty_m = 0.25;
  update_manager(manager, {uncertain_partial}, 0.2);

  const auto & revoked = manager.unsafe_tracks_for_diagnostics().front();
  EXPECT_FALSE(revoked.confirmed);
  EXPECT_TRUE(revoked.last_observation_partial);
  EXPECT_DOUBLE_EQ(revoked.center_error_radius_m, 0.25);
}

TEST(GateTrackManager, OneBoundedFullOutlierPreservesConfirmedGeometry)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.20;
  config.maximum_consecutive_full_outliers = 1U;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 1.00, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 1.01, 0.2)}, 0.2);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  const auto confirmed_center =
    manager.unsafe_tracks_for_diagnostics().front().center;
  const auto confirmed_quality =
    manager.unsafe_tracks_for_diagnostics().front().quality;

  update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.30, 0.3, false, 0.2)}, 0.3);

  const auto & held = manager.unsafe_tracks_for_diagnostics().front();
  EXPECT_TRUE(held.confirmed);
  EXPECT_TRUE(held.geometry_held_from_prior_full_observation);
  EXPECT_FALSE(held.last_observation_partial);
  EXPECT_EQ(held.center, confirmed_center);
  EXPECT_EQ(held.quality, confirmed_quality);
  EXPECT_EQ(held.full_observation_count, 4U);

  update_manager(manager, {observation(GateShape::Rectangle, 1.03, 0.4)}, 0.4);
  const auto & recovered = manager.unsafe_tracks_for_diagnostics().front();
  EXPECT_TRUE(recovered.confirmed);
  EXPECT_FALSE(recovered.geometry_held_from_prior_full_observation);
  EXPECT_DOUBLE_EQ(recovered.center[0], 1.03);
}

TEST(GateTrackManager, PartialContinuationDoesNotHideARejectedFullOutlier)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.20;
  config.maximum_consecutive_full_outliers = 1U;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 1.00, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 1.01, 0.2)}, 0.2);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 1.30, 0.3)}, 0.3);
  ASSERT_TRUE(
    manager.unsafe_tracks_for_diagnostics().front()
    .geometry_held_from_prior_full_observation);

  update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.02, 0.4, true, 0.9)}, 0.4);
  const auto & partial = manager.unsafe_tracks_for_diagnostics().front();
  EXPECT_TRUE(partial.confirmed);
  EXPECT_TRUE(partial.last_observation_partial);
  EXPECT_TRUE(partial.geometry_held_from_prior_full_observation);

  update_manager(manager, {observation(GateShape::Rectangle, 1.03, 0.5)}, 0.5);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_FALSE(
    manager.unsafe_tracks_for_diagnostics().front()
    .geometry_held_from_prior_full_observation);
}

TEST(GateTrackManager, FullOutlierBudgetExhaustionRevokesGeometryAuthority)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.20;
  config.maximum_consecutive_full_outliers = 1U;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 1.00, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 1.01, 0.2)}, 0.2);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 1.30, 0.3)}, 0.3);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  update_manager(manager, {observation(GateShape::Rectangle, 1.32, 0.4)}, 0.4);

  const auto & revoked = manager.unsafe_tracks_for_diagnostics().front();
  EXPECT_FALSE(revoked.confirmed);
  EXPECT_FALSE(revoked.geometry_held_from_prior_full_observation);
  EXPECT_DOUBLE_EQ(revoked.center[0], 1.32);
}

TEST(GateTrackManager, IdentityViolationCannotUseFullOutlierHysteresis)
{
  GateTrackConfig config{0.75, 3U, 2.0};
  config.maximum_stable_center_deviation_m = 0.20;
  config.maximum_identity_center_deviation_m = 0.25;
  config.maximum_consecutive_full_outliers = 1U;
  GateTrackManager manager{tracker_provenance(), config};

  update_manager(manager, {observation(GateShape::Rectangle, 1.00, 0.0)}, 0.0);
  update_manager(manager, {observation(GateShape::Rectangle, 1.02, 0.1)}, 0.1);
  update_manager(manager, {observation(GateShape::Rectangle, 1.01, 0.2)}, 0.2);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(manager, {observation(GateShape::Rectangle, 1.30, 0.3)}, 0.3);

  const auto & revoked = manager.unsafe_tracks_for_diagnostics().front();
  EXPECT_FALSE(revoked.confirmed);
  EXPECT_FALSE(revoked.geometry_held_from_prior_full_observation);
  EXPECT_DOUBLE_EQ(revoked.center[0], 1.30);
}

TEST(GateTrackManager, RetainsTracksAcrossDropsUntilMaximumAgeIsExceeded)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 1.0}};
  update_manager(manager, {observation(GateShape::Rectangle, 1.0, 10.0)}, 10.0);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;

  update_manager(manager, {}, 10.5);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);

  update_manager(manager, {}, 11.0);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);

  update_manager(manager, {}, 11.0001);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());
}

TEST(GateTrackManager, OneObservationMatchingTwoTracksRevokesBothAuthorities)
{
  GateTrackManager ordered{tracker_provenance(1005U), {0.5, 1U, 2.0}};
  GateTrackManager reversed{tracker_provenance(1006U), {0.5, 1U, 2.0}};
  const std::vector<GateObservation> seed{
    observation(GateShape::Rectangle, 0.0, 0.0),
    observation(GateShape::Rectangle, 0.8, 0.0)};
  update_ordered_manager(ordered, seed, 0.0);
  update_reversed_manager(reversed, seed, 0.0);

  const std::vector<GateObservation> next{
    observation(GateShape::Rectangle, 0.4, 0.1)};
  update_ordered_manager(ordered, next, 0.1);
  update_reversed_manager(reversed, std::vector<GateObservation>(next.rbegin(), next.rend()), 0.1);

  ASSERT_EQ(ordered.unsafe_tracks_for_diagnostics().size(), 2U);
  ASSERT_EQ(reversed.unsafe_tracks_for_diagnostics().size(), 2U);
  for (const auto & track : ordered.unsafe_tracks_for_diagnostics()) {
    const auto matching_id = std::find_if(
      reversed.unsafe_tracks_for_diagnostics().begin(),
      reversed.unsafe_tracks_for_diagnostics().end(),
      [&track](const GateTrack & candidate) {return candidate.id == track.id;});
    ASSERT_NE(matching_id, reversed.unsafe_tracks_for_diagnostics().end());
    EXPECT_EQ(track.observation_count, 1U);
    EXPECT_EQ(matching_id->observation_count, 1U);
    EXPECT_EQ(track.center, matching_id->center);
    EXPECT_FALSE(track.confirmed);
    EXPECT_FALSE(matching_id->confirmed);
    EXPECT_EQ(track.geometry_revision, 2U);
    EXPECT_EQ(matching_id->geometry_revision, 2U);
  }
  EXPECT_DOUBLE_EQ(track_near(ordered.unsafe_tracks_for_diagnostics(), 0.0).center[0], 0.0);
  EXPECT_DOUBLE_EQ(track_near(ordered.unsafe_tracks_for_diagnostics(), 0.8).center[0], 0.8);
}

TEST(GateTrackManager, TwoObservationsMatchingOneTrackCreateNoDuplicateIdentity)
{
  GateTrackManager manager{tracker_provenance(), {0.5, 1U, 2.0}};
  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);

  update_manager(
    manager,
      {
        observation(GateShape::Rectangle, -0.2, 0.1),
        observation(GateShape::Rectangle, 0.2, 0.1),
      },
    0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 0.0);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().geometry_revision, 2U);
}

TEST(GateTrackManager, PossibleUncertainAssociationCannotCreateDuplicateIdentity)
{
  GateTrackConfig config{0.5, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  GateTrackManager manager{tracker_provenance(), config};
  auto seed = observation(GateShape::Rectangle, 0.0, 0.0);
  seed.center_uncertainty_m = 0.1;
  update_manager(manager, {seed}, 0.0);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;

  auto uncertain = observation(GateShape::Rectangle, 0.7, 0.1);
  uncertain.center_uncertainty_m = 0.2;
  update_manager(manager, {uncertain}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 0.0);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GE(manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.1);
}

TEST(GateTrackManager, UncertaintyExposingSecondPossibleTrackFailsClosed)
{
  GateTrackConfig config{0.4, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  GateTrackManager manager{tracker_provenance(), config};
  update_manager(
    manager,
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        observation(GateShape::Rectangle, 1.0, 0.0),
      },
    0.0);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 2U);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics()[0].confirmed);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics()[1].confirmed);

  auto uncertain = observation(GateShape::Rectangle, 0.2, 0.1);
  uncertain.center_uncertainty_m = 0.5;
  update_manager(manager, {uncertain}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 2U);
  for (const auto & track : manager.unsafe_tracks_for_diagnostics()) {
    EXPECT_FALSE(track.confirmed);
    EXPECT_EQ(track.observation_count, 1U);
  }
  EXPECT_DOUBLE_EQ(track_near(manager.unsafe_tracks_for_diagnostics(), 0.0).center[0], 0.0);
  EXPECT_DOUBLE_EQ(track_near(manager.unsafe_tracks_for_diagnostics(), 1.0).center[0], 1.0);
}

TEST(GateTrackManager, UniqueWorstCaseBoundedAssociationCanUpdateTrack)
{
  GateTrackManager manager{tracker_provenance(), {0.5, 1U, 2.0}};
  auto seed = observation(GateShape::Rectangle, 0.0, 0.0);
  seed.center_uncertainty_m = 0.05;
  update_manager(manager, {seed}, 0.0);
  auto next = observation(GateShape::Rectangle, 0.1, 0.1);
  next.center_uncertainty_m = 0.05;

  update_manager(manager, {next}, 0.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 2U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 0.1);
}

TEST(GateTrackManager, RevocationRetainsConservativeAssociationEnvelope)
{
  GateTrackConfig config{0.5, 1U, 2.0};
  config.maximum_stable_center_deviation_m = 0.25;
  GateTrackManager manager{tracker_provenance(), config};
  auto seed = observation(GateShape::Rectangle, 0.0, 0.0);
  seed.center_uncertainty_m = 0.1;
  update_manager(manager, {seed}, 0.0);
  ASSERT_TRUE(manager.unsafe_tracks_for_diagnostics().front().confirmed);

  update_manager(
    manager,
      {
        observation(GateShape::Rectangle, -0.1, 0.1),
        observation(GateShape::Rectangle, 0.1, 0.1),
      },
    0.1);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GE(manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.1);

  auto partial = observation(GateShape::Rectangle, 0.1, 0.2, true);
  partial.center_uncertainty_m = 0.15;
  update_manager(manager, {partial}, 0.2);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_FALSE(manager.unsafe_tracks_for_diagnostics().front().confirmed);
  EXPECT_GE(manager.unsafe_tracks_for_diagnostics().front().center_error_radius_m, 0.15);
}

TEST(GateTrackManager, NearbyUnassociatedObservationsDoNotCreateDuplicateTracks)
{
  GateTrackManager manager{tracker_provenance(), {0.5, 1U, 2.0}};

  update_manager(
    manager,
      {
        observation(GateShape::Rectangle, 0.0, 0.0),
        observation(GateShape::Rectangle, 0.2, 0.0),
      },
    0.0);

  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());
}

TEST(GateTrackManager, NewTrackIdsAreStableWhenFirstBatchOrderChanges)
{
  GateTrackManager ordered{tracker_provenance(1005U), {0.5, 1U, 2.0}};
  GateTrackManager reversed{tracker_provenance(1006U), {0.5, 1U, 2.0}};
  const auto left = observation(GateShape::Rectangle, -1.0, 0.0);
  const auto right = observation(GateShape::Circle, 1.0, 0.0);

  update_ordered_manager(ordered, {left, right}, 0.0);
  update_reversed_manager(reversed, {right, left}, 0.0);

  ASSERT_EQ(ordered.unsafe_tracks_for_diagnostics().size(), 2U);
  ASSERT_EQ(reversed.unsafe_tracks_for_diagnostics().size(), 2U);
  EXPECT_EQ(
    track_near(ordered.unsafe_tracks_for_diagnostics(), -1.0).id,
    track_near(reversed.unsafe_tracks_for_diagnostics(), -1.0).id);
  EXPECT_EQ(
    track_near(ordered.unsafe_tracks_for_diagnostics(), 1.0).id,
    track_near(reversed.unsafe_tracks_for_diagnostics(), 1.0).id);
}

TEST(GateTrackManager, RejectsInvalidObservationFields)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};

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
  update_manager(
    manager,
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

  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());
}

TEST(GateTrackManager, RejectsObservationsFromTheFuture)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};

  update_manager(manager, {observation(GateShape::Rectangle, 1.0, 10.1)}, 10.0);

  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());
}

TEST(GateTrackManager, StaleObservationCannotStealCurrentAssociation)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  update_manager(manager, {observation(GateShape::Rectangle, 0.0, 1.0)}, 1.0);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  const auto id = manager.unsafe_tracks_for_diagnostics().front().id;

  update_manager(
    manager,
      {
        observation(GateShape::Rectangle, 0.0, 0.9),
        observation(GateShape::Rectangle, 0.2, 1.1),
      },
    1.1);

  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, id);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().observation_count, 2U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 0.2);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().last_seen_s, 1.1);
}

TEST(GateTrackManager, RejectsInvalidConfigurationAndUpdateTime)
{
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), {0.0, 1U, 1.0}),
    std::invalid_argument);
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), {1.0, 0U, 1.0}),
    std::invalid_argument);
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), {1.0, 1U, -1.0}),
    std::invalid_argument);

  auto negative_center_deviation = GateTrackConfig{1.0, 1U, 1.0};
  negative_center_deviation.maximum_stable_center_deviation_m = -1.0;
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), negative_center_deviation),
    std::invalid_argument);
  auto infinite_normal_angle = GateTrackConfig{1.0, 1U, 1.0};
  infinite_normal_angle.maximum_stable_normal_angle_rad =
    std::numeric_limits<double>::infinity();
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), infinite_normal_angle),
    std::invalid_argument);
  auto negative_identity_center = GateTrackConfig{1.0, 1U, 1.0};
  negative_identity_center.maximum_identity_center_deviation_m = -1.0;
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), negative_identity_center),
    std::invalid_argument);
  auto infinite_identity_normal = GateTrackConfig{1.0, 1U, 1.0};
  infinite_identity_normal.maximum_identity_normal_angle_rad =
    std::numeric_limits<double>::infinity();
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), infinite_identity_normal),
    std::invalid_argument);
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), {1.0, 65U, 1.0}),
    std::invalid_argument);
  auto excessive_outlier_hysteresis = GateTrackConfig{1.0, 1U, 1.0};
  excessive_outlier_hysteresis.maximum_consecutive_full_outliers = 9U;
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), excessive_outlier_hysteresis),
    std::invalid_argument);

  GateTrackManager manager{tracker_provenance(), {1.0, 1U, 1.0}};
  EXPECT_THROW(
    update_manager(manager, {}, std::numeric_limits<double>::infinity()),
    std::invalid_argument);
}

TEST(GateTrackManager, ReturnsImmutableDeepCopiedSnapshotWithBoundProvenance)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};

  const GateTrackSnapshot first = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.0, 0.0)}, 0.0);
  ASSERT_EQ(first.tracks().size(), 1U);
  EXPECT_EQ(first.tracker_source_instance(), 1001U);
  EXPECT_EQ(first.world_frame_epoch(), 11U);
  EXPECT_EQ(first.monotonic_clock_epoch(), 21U);
  EXPECT_EQ(first.batch_revision(), 1U);
  EXPECT_DOUBLE_EQ(first.snapshot_time_s(), 0.0);
  EXPECT_DOUBLE_EQ(first.tracks().front().center[0], 1.0);

  const GateTrackSnapshot second = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.1, 0.1)}, 0.1);
  EXPECT_EQ(second.batch_revision(), 2U);
  EXPECT_DOUBLE_EQ(second.tracks().front().center[0], 1.1);
  EXPECT_DOUBLE_EQ(first.tracks().front().center[0], 1.0);
}

TEST(GateTrackManager, RejectsMissingOrZeroSnapshotProvenance)
{
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(0U, 1U, 1U)),
    std::invalid_argument);
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(1001U, 0U, 1U)),
    std::invalid_argument);
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(1001U, 1U, 0U)),
    std::invalid_argument);
}

TEST(GateTrackManager, ClockRollbackLatchesEpochUntilExplicitNewEpochReset)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  const auto first = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.0, 1.0)}, 1.0);
  ASSERT_EQ(first.batch_revision(), 1U);

  EXPECT_THROW(
    update_manager(
      manager,
      {observation(GateShape::Rectangle, 1.1, 0.9)}, 0.9),
    std::invalid_argument);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.0);

  EXPECT_THROW(
    update_manager(
      manager,
      {observation(GateShape::Rectangle, 1.2, 2.0)}, 2.0),
    std::runtime_error);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.0);

  manager.reset_for_new_monotonic_clock_epoch(22U);
  const auto second = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.1, 0.0)}, 0.0,
    1001U, 11U, 22U);
  EXPECT_EQ(second.batch_revision(), 2U);
  EXPECT_EQ(second.monotonic_clock_epoch(), 22U);
  EXPECT_DOUBLE_EQ(second.tracks().front().center[0], 1.1);
  EXPECT_GT(second.tracks().front().id, first.tracks().front().id);
}

TEST(GateTrackManager, NewClockEpochClearsTracksWithoutReusingIdsOrRevision)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  const auto before_reset = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.0, 10.0)}, 10.0);
  ASSERT_EQ(before_reset.batch_revision(), 1U);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  const auto old_track_id = manager.unsafe_tracks_for_diagnostics().front().id;

  manager.reset_for_new_monotonic_clock_epoch(22U);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());

  EXPECT_THROW(
    manager.update(
      observation_batch(
        {observation(GateShape::Rectangle, 9.0, 0.0)}, 0.0,
        1001U, 11U, 21U)),
    std::invalid_argument);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());

  const auto after_reset = update_manager(
    manager,
    {observation(GateShape::Rectangle, 2.0, 0.0)}, 0.0,
    1001U, 11U, 22U);
  EXPECT_EQ(after_reset.tracker_source_instance(), 1001U);
  EXPECT_EQ(after_reset.world_frame_epoch(), 11U);
  EXPECT_EQ(after_reset.monotonic_clock_epoch(), 22U);
  EXPECT_EQ(after_reset.batch_revision(), 2U);
  EXPECT_DOUBLE_EQ(after_reset.snapshot_time_s(), 0.0);
  ASSERT_EQ(after_reset.tracks().size(), 1U);
  EXPECT_GT(after_reset.tracks().front().id, old_track_id);
  EXPECT_DOUBLE_EQ(after_reset.tracks().front().center[0], 2.0);
}

TEST(GateTrackManager, WrongBatchSourceOrWorldEpochCannotMutateOrConsumeRevision)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  const auto first = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.0, 0.0)}, 0.0);
  const auto original_id = first.tracks().front().id;

  EXPECT_THROW(
    manager.update(
      observation_batch(
        {observation(GateShape::Rectangle, 1.1, 10.0)}, 10.0,
        9999U, 11U, 21U)),
    std::invalid_argument);
  EXPECT_THROW(
    manager.update(
      observation_batch(
        {observation(GateShape::Rectangle, 1.1, 10.0)}, 10.0,
        1001U, 12U, 21U)),
    std::invalid_argument);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, original_id);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 1.0);

  const auto second = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.1, 0.5)}, 0.5);
  EXPECT_EQ(second.batch_revision(), 2U);
  EXPECT_EQ(second.tracks().front().id, original_id);
  EXPECT_DOUBLE_EQ(second.tracks().front().center[0], 1.1);
}

TEST(GateTrackManager, MoveInvalidatesTheSourceSnapshotFailClosed)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  GateTrackSnapshot source = update_manager(
    manager,
    {observation(GateShape::Rectangle, 1.0, 0.0)}, 0.0);

  GateTrackSnapshot destination{std::move(source)};

  EXPECT_TRUE(destination.valid());
  EXPECT_FALSE(source.valid());
  EXPECT_EQ(source.tracker_source_instance(), 0U);
  EXPECT_EQ(source.world_frame_epoch(), 0U);
  EXPECT_EQ(source.monotonic_clock_epoch(), 0U);
  EXPECT_EQ(source.batch_revision(), 0U);
  EXPECT_FALSE(std::isfinite(source.snapshot_time_s()));
  EXPECT_TRUE(source.tracks().empty());
}

TEST(GateTrackManager, InvalidClockEpochResetLeavesCurrentEpochUsable)
{
  GateTrackManager manager{tracker_provenance(), {0.75, 1U, 2.0}};
  const auto first = update_manager(manager, {}, 1.0);
  ASSERT_EQ(first.batch_revision(), 1U);

  EXPECT_THROW(
    manager.reset_for_new_monotonic_clock_epoch(0U), std::invalid_argument);
  EXPECT_THROW(
    manager.reset_for_new_monotonic_clock_epoch(21U), std::invalid_argument);
  EXPECT_THROW(
    manager.reset_for_new_monotonic_clock_epoch(20U), std::invalid_argument);

  const auto second = update_manager(manager, {}, 1.1);
  EXPECT_EQ(second.monotonic_clock_epoch(), 21U);
  EXPECT_EQ(second.batch_revision(), 2U);
}

TEST(GateTrackManager, OversizedObservationBatchIsTransactional)
{
  GateTrackConfig config{0.75, 1U, 2.0};
  config.maximum_observations_per_batch = 1U;
  config.maximum_live_tracks = 2U;
  GateTrackManager manager{tracker_provenance(), config};
  const auto first = update_manager(
    manager,
    {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  ASSERT_EQ(first.batch_revision(), 1U);

  EXPECT_THROW(
    update_manager(
      manager,
      {
        observation(GateShape::Rectangle, 0.1, 1.0),
        observation(GateShape::Rectangle, 3.0, 1.0),
      },
      1.0),
    std::length_error);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 0.0);

  const auto second = update_manager(
    manager,
    {observation(GateShape::Rectangle, 0.1, 0.5)}, 0.5);
  EXPECT_EQ(second.batch_revision(), 2U);
  EXPECT_DOUBLE_EQ(second.tracks().front().center[0], 0.1);
}

TEST(GateTrackManager, LiveTrackLimitFailureIsTransactional)
{
  GateTrackConfig config{0.75, 1U, 2.0};
  config.maximum_observations_per_batch = 2U;
  config.maximum_live_tracks = 1U;
  GateTrackManager manager{tracker_provenance(), config};
  const auto first = update_manager(
    manager,
    {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0);
  const auto original_id = first.tracks().front().id;

  EXPECT_THROW(
    update_manager(
      manager,
      {
        observation(GateShape::Rectangle, 0.2, 1.0),
        observation(GateShape::Rectangle, 3.0, 1.0),
      },
      1.0),
    std::length_error);
  ASSERT_EQ(manager.unsafe_tracks_for_diagnostics().size(), 1U);
  EXPECT_EQ(manager.unsafe_tracks_for_diagnostics().front().id, original_id);
  EXPECT_DOUBLE_EQ(manager.unsafe_tracks_for_diagnostics().front().center[0], 0.0);

  const auto second = update_manager(
    manager,
    {observation(GateShape::Rectangle, 0.1, 0.5)}, 0.5);
  EXPECT_EQ(second.batch_revision(), 2U);
  EXPECT_EQ(second.tracks().front().id, original_id);
  EXPECT_DOUBLE_EQ(second.tracks().front().center[0], 0.1);
}

TEST(GateTrackManager, RejectsInvalidResourceLimits)
{
  auto zero_batch_limit = GateTrackConfig{};
  zero_batch_limit.maximum_observations_per_batch = 0U;
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), zero_batch_limit),
    std::invalid_argument);

  auto zero_track_limit = GateTrackConfig{};
  zero_track_limit.maximum_live_tracks = 0U;
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), zero_track_limit),
    std::invalid_argument);

  auto unbounded_batch_limit = GateTrackConfig{};
  unbounded_batch_limit.maximum_observations_per_batch =
    std::numeric_limits<std::size_t>::max();
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), unbounded_batch_limit),
    std::invalid_argument);

  auto unbounded_track_limit = GateTrackConfig{};
  unbounded_track_limit.maximum_live_tracks =
    std::numeric_limits<std::size_t>::max();
  EXPECT_THROW(
    GateTrackManager(tracker_provenance(), unbounded_track_limit),
    std::invalid_argument);
}

TEST(GateTrackManager, FailsClosedOutsideTheStrictFloatingPointEnvironment)
{
  GateTrackManager manager{tracker_provenance(), {1.0, 1U, 1.0}};
  const int original_rounding = std::fegetround();
  ASSERT_NE(original_rounding, -1);
  ASSERT_EQ(std::fesetround(FE_DOWNWARD), 0);

  EXPECT_THROW(
    update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0),
    std::runtime_error);

  ASSERT_EQ(std::fesetround(original_rounding), 0);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());
}

TEST(GateTrackManager, FailsClosedWhenOnlySseRoundingModeChanges)
{
#if defined(__SSE__)
  GateTrackManager manager{tracker_provenance(), {1.0, 1U, 1.0}};
  constexpr unsigned int kRoundingControlMask = 3U << 13U;
  constexpr unsigned int kRoundDown = 1U << 13U;
  const unsigned int original_control_status = _mm_getcsr();
  _mm_setcsr(
    (original_control_status & ~kRoundingControlMask) | kRoundDown);

  EXPECT_THROW(
    update_manager(manager, {observation(GateShape::Rectangle, 0.0, 0.0)}, 0.0),
    std::runtime_error);

  _mm_setcsr(original_control_status);
  EXPECT_TRUE(manager.unsafe_tracks_for_diagnostics().empty());
#else
  GTEST_SKIP() << "gate tracker rejects builds without inspectable SSE control state";
#endif
}

}  // namespace
}  // namespace racing_planning
