#include "racing_perception_cpp/gate_contract.hpp"
#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/obs_guidance.hpp"
#include "racing_perception_cpp/obs_tracker.hpp"
#include "racing_perception_cpp/timing_stats.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace racing_perception_cpp {

TEST(GateContract, ParsesLegacyShapeAliasesWithoutInventingAnIdentity) {
  EXPECT_FALSE(parse_expected_gate_shape("").has_value());
  EXPECT_FALSE(parse_expected_gate_shape("unknown").has_value());
  EXPECT_EQ(parse_expected_gate_shape("obs1"), ObstacleKind::SquareFrame);
  EXPECT_EQ(parse_expected_gate_shape("rectangle"), ObstacleKind::SquareFrame);
  EXPECT_EQ(parse_expected_gate_shape("obs2"), ObstacleKind::CircularRing);
  EXPECT_EQ(parse_expected_gate_shape("circle"), ObstacleKind::CircularRing);
  EXPECT_THROW(parse_expected_gate_shape("triangle"), std::invalid_argument);
}

TEST(GateContract, PublishesLegacyShapeNames) {
  EXPECT_EQ(gate_shape_name(ObstacleKind::SquareFrame), "rectangle");
  EXPECT_EQ(gate_shape_name(ObstacleKind::CircularRing), "circle");
}

TEST(GateContract,
     ExpectedShapeFiltersSelectionWithoutDefiningDetectionChannels) {
  EXPECT_TRUE(
      gate_matches_expected_shape(ObstacleKind::SquareFrame, std::nullopt));
  EXPECT_TRUE(
      gate_matches_expected_shape(ObstacleKind::CircularRing, std::nullopt));
  EXPECT_TRUE(gate_matches_expected_shape(ObstacleKind::CircularRing,
                                          ObstacleKind::CircularRing));
  EXPECT_FALSE(gate_matches_expected_shape(ObstacleKind::SquareFrame,
                                           ObstacleKind::CircularRing));
}

TEST(GateContract, ExplicitReleaseClearsTrackerConfirmations) {
  ObsCenterTracker tracker(TrackerConfig{0.35, 0.45, 3, 0.7});
  const Eigen::Vector3d center(0.0, 0.0, 1.0);
  tracker.update(center, 1.0);
  tracker.update(center, 1.1);
  EXPECT_TRUE(tracker.update(center, 1.2).confirmed);

  tracker.reset();

  const auto reacquired = tracker.update(center, 1.3);
  EXPECT_EQ(reacquired.confirmations, 1);
  EXPECT_FALSE(reacquired.confirmed);
}
namespace {

TEST(ObsDetector, LatencyPercentilesExposeTailProcessingCost) {
  const std::vector<double> samples_ms{50.0, 10.0, 30.0, 20.0, 40.0};
  EXPECT_DOUBLE_EQ(latency_percentile_ms(samples_ms, 0.50), 30.0);
  EXPECT_DOUBLE_EQ(latency_percentile_ms(samples_ms, 0.95), 50.0);
}

TEST(ObsDetector, AcceptsCameraFacingFrameMatchingPrior) {
  SquareFrameEstimate estimate;
  estimate.normal = Eigen::Vector3d(0.0, 0.0, -1.0);
  estimate.width = 1.50;
  estimate.height = 0.90;

  DetectorConfig config;
  config.expected_opening_width_m = 1.20;
  config.expected_opening_height_m = 0.70;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.10;
  config.min_facing_normal_z = 0.50;

  const auto [accepted, aspect_error, quality] =
      frame_matches_prior(estimate, config);
  EXPECT_TRUE(accepted);
  EXPECT_LT(aspect_error, config.max_aspect_ratio_log_error);
  EXPECT_GT(quality, 0.0);
}

TEST(ObsDetector, RejectsFrameFacingAwayFromCamera) {
  SquareFrameEstimate estimate;
  estimate.normal = Eigen::Vector3d(0.0, 0.0, 1.0);

  DetectorConfig config;
  config.min_facing_normal_z = 0.50;

  EXPECT_FALSE(std::get<0>(frame_matches_prior(estimate, config)));
}

TEST(ObsDetector, EmptyDepthImageProducesNoDetection) {
  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(24, 32);
  depth.setZero();

  CameraIntrinsics intrinsics{100.0, 100.0, 16.0, 12.0};
  DetectorConfig config;
  config.pixel_stride = 2;
  config.min_cluster_points = 3;

  EXPECT_TRUE(
      detect_obstacles(depth, intrinsics, config, {ObstacleKind::SquareFrame})
          .empty());
}

TEST(ObsDetector, ReportsPipelineStageTimingAndWorkload) {
  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(24, 32);
  depth.setZero();

  CameraIntrinsics intrinsics{100.0, 100.0, 16.0, 12.0};
  DetectorConfig config;
  config.pixel_stride = 2;
  config.min_cluster_points = 3;
  DetectorTiming timing;

  EXPECT_TRUE(detect_obstacles(depth, intrinsics, config,
                               {ObstacleKind::SquareFrame}, &timing)
                  .empty());
  EXPECT_EQ(timing.point_count, 0U);
  EXPECT_EQ(timing.cluster_count, 0U);
  EXPECT_GE(timing.point_cloud_ms, 0.0);
  EXPECT_GE(timing.clustering_ms, 0.0);
  EXPECT_DOUBLE_EQ(timing.square_ms, 0.0);
  EXPECT_DOUBLE_EQ(timing.ring_ms, 0.0);
}

TEST(ObsDetector, SquareLookaheadSharesOneFullFrameDetectionPass) {
  EXPECT_TRUE(use_shared_full_frame_lookahead(
      true, ObstacleKind::SquareFrame, true, true));
  EXPECT_FALSE(use_shared_full_frame_lookahead(
      true, ObstacleKind::SquareFrame, true, false));
  EXPECT_FALSE(use_shared_full_frame_lookahead(
      true, ObstacleKind::CircularRing, true, true));
  EXPECT_FALSE(use_shared_full_frame_lookahead(
      false, std::nullopt, true, true));
}

TEST(ObsDetector, GuidanceUsesAirframeClearance) {
  const PassageEnvelope passage{1.20, 0.70, 0.40, 0.30, 0.05};
  EXPECT_NEAR(passage.safe_half_width_m(), 0.35, 1e-9);
  EXPECT_NEAR(passage.safe_half_height_m(), 0.15, 1e-9);

  const auto centered =
      evaluate_guidance(Eigen::Vector3d(0.10, 0.05, 1.50), 0.0, 0.0, passage);
  EXPECT_TRUE(centered.centered);

  const auto outside =
      evaluate_guidance(Eigen::Vector3d(0.40, 0.00, 1.50), 0.0, 0.0, passage);
  EXPECT_FALSE(outside.centered);
}

TEST(ObsDetector, EffectiveRingRadiusUsesMeasuredValueWithinDetectorBounds) {
  EXPECT_DOUBLE_EQ(
      effective_ring_opening_radius(0.50, 0.75, 0.35, 1.00), 0.75);
  EXPECT_DOUBLE_EQ(
      effective_ring_opening_radius(0.50, 1.10, 0.35, 1.00), 0.50);
  EXPECT_DOUBLE_EQ(
      effective_ring_opening_radius(0.50, 0.20, 0.35, 1.00), 0.50);
  EXPECT_DOUBLE_EQ(
      effective_ring_opening_radius(0.50, std::numeric_limits<double>::quiet_NaN(),
                                    0.35, 1.00),
      0.50);
}

TEST(ObsDetector, MeasuredRingRadiusOnlyWidensTheConfirmedPassageEnvelope) {
  const double airframe_radius = 0.5 * std::hypot(0.4, 0.4);
  const auto nominal = RingPassageEnvelope{
      effective_ring_opening_radius(0.50,
                                    std::numeric_limits<double>::quiet_NaN(),
                                    0.35, 1.00),
      airframe_radius, 0.05};
  const auto measured = RingPassageEnvelope{
      effective_ring_opening_radius(0.50, 0.75, 0.35, 1.00),
      airframe_radius, 0.05};

  const Eigen::Vector3d off_axis(0.30, 0.0, 1.30);
  EXPECT_FALSE(evaluate_ring_guidance(off_axis, 0.0, 0.0, nominal).centered);
  EXPECT_TRUE(evaluate_ring_guidance(off_axis, 0.0, 0.0, measured).centered);
}

TEST(ObsDetector, LostTrackReleasesTargetLockForReacquisition) {
  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 2, 0.5}};
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35}};

  const Eigen::Vector3d first(0.0, 0.0, 1.5);
  auto track = tracker.update(first, 0.0);
  lock.observe(track.center, track.confirmed);
  track = tracker.update(first, 0.1);
  lock.observe(track.center, track.confirmed);
  ASSERT_TRUE(lock.locked());

  ASSERT_TRUE(tracker.miss(0.7));
  lock.reset();
  EXPECT_FALSE(lock.locked());

  const std::vector<Eigen::Vector3d> replacement{
      Eigen::Vector3d(1.0, 0.0, 2.0)};
  ASSERT_TRUE(lock.select_index(replacement).has_value());
  EXPECT_EQ(*lock.select_index(replacement), 0);
}

TEST(ObsDetector, InitialSelectionRejectsLowConfidenceClutterBeforeRanking) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.50}};

  Obstacle near_clutter;
  near_clutter.kind = ObstacleKind::SquareFrame;
  near_clutter.center = Eigen::Vector3d(0.75, 0.45, 1.0);
  near_clutter.quality = 0.35;

  Obstacle stable_gate;
  stable_gate.kind = ObstacleKind::SquareFrame;
  stable_gate.center = Eigen::Vector3d(0.10, 0.05, 1.5);
  stable_gate.quality = 0.75;

  const auto selected =
      lock.select_index(std::vector<Obstacle>{near_clutter, stable_gate});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1);
}

TEST(ObsDetector, InitialSelectionPrefersNearestEligibleForwardGate) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};

  Obstacle nearer_gate;
  nearer_gate.kind = ObstacleKind::SquareFrame;
  nearer_gate.center = Eigen::Vector3d(0.15, 0.05, 1.2);
  nearer_gate.quality = 0.65;

  Obstacle farther_gate;
  farther_gate.kind = ObstacleKind::SquareFrame;
  farther_gate.center = Eigen::Vector3d(0.0, 0.0, 2.4);
  farther_gate.quality = 0.85;

  const auto selected =
      lock.select_index(std::vector<Obstacle>{farther_gate, nearer_gate});

  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1);
}

TEST(ObsDetector, InitialSelectionPrefersFullFrameOverNearerPartialFrame) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};

  Obstacle nearer_partial;
  nearer_partial.kind = ObstacleKind::SquareFrame;
  nearer_partial.center = Eigen::Vector3d(0.0, 0.0, 1.0);
  nearer_partial.quality = 0.90;
  nearer_partial.partial = true;

  Obstacle reliable_full = nearer_partial;
  reliable_full.center.z() = 1.5;
  reliable_full.quality = 0.20;
  reliable_full.partial = false;

  const auto selection =
      lock.select_target({nearer_partial, reliable_full});

  ASSERT_TRUE(selection.has_value());
  EXPECT_EQ(selection->index, 1);
  EXPECT_FALSE(selection->restart_confirmation);
}

TEST(ObsDetector, DefaultTargetLockRejectsPartialFrameFromAcquisition) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};

  Obstacle partial_gate;
  partial_gate.kind = ObstacleKind::SquareFrame;
  partial_gate.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  partial_gate.quality = 0.90;
  partial_gate.partial = true;

  EXPECT_FALSE(lock.select_target({partial_gate}).has_value());
}

TEST(ObsDetector, UnresolvedForegroundFrameBlocksAcquisitionOfRearGate) {
  ObsTargetLock lock;
  Obstacle foreground;
  foreground.center = Eigen::Vector3d(0.0, -0.10, 1.08);
  foreground.width = 1.56;
  foreground.height = 1.02;
  foreground.quality = 0.88;
  foreground.partial = true;
  Obstacle rear;
  rear.center = Eigen::Vector3d(-0.54, -0.23, 2.78);
  rear.width = 1.6;
  rear.height = 1.0;
  rear.quality = 0.6;
  EXPECT_FALSE(lock.select_target({foreground, rear}).has_value());

  // An expired/provisional target must not bypass the same ordering check.
  Obstacle stale = rear;
  stale.center.x() = 2.0;
  lock.observe(stale, false);
  EXPECT_FALSE(lock.select_target({foreground, rear}).has_value());
  lock.reset();
  lock.observe(rear, false);
  EXPECT_FALSE(lock.select_target({foreground, rear}).has_value())
      << "A provisional rear match must not bypass foreground ordering";
}

TEST(ObsDetector, OffAxisPartialDoesNotBlockUnrelatedFullGate) {
  ObsTargetLock lock;
  Obstacle foreground;
  foreground.center = Eigen::Vector3d(1.4, 0.0, 1.0);
  foreground.width = 1.2;
  foreground.height = 0.7;
  foreground.quality = 0.9;
  foreground.partial = true;
  Obstacle rear;
  rear.center = Eigen::Vector3d(0.0, 0.0, 2.5);
  rear.quality = 0.6;
  auto selected = lock.select_target({foreground, rear});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(selected->index, 1);

  // Near-coincident estimates are not two successive gates.
  foreground.center = Eigen::Vector3d(0.0, 0.0, 2.4);
  selected = lock.select_target({foreground, rear});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(selected->index, 1);

  // Low-quality clutter and invalid dimensions cannot veto a valid gate.
  foreground.center.z() = 1.0;
  foreground.quality = 0.05;
  EXPECT_TRUE(lock.select_target({foreground, rear}).has_value());
  foreground.quality = 0.9;
  foreground.width = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(lock.select_target({foreground, rear}).has_value());
}

TEST(ObsDetector, ForegroundOrderingUsesTheMeasuredFramePlane) {
  ObsTargetLock lock;
  Obstacle front;
  front.center = Eigen::Vector3d(0.7, 0.0, 1.5);
  front.normal = Eigen::Vector3d(1.0, 0.0, -1.0).normalized();
  front.axis_x = Eigen::Vector3d(1.0, 0.0, 1.0).normalized();
  front.width = 1.6;
  front.height = 1.0;
  front.quality = 0.9;
  front.partial = true;
  Obstacle rear;
  rear.center = Eigen::Vector3d(0.0, 0.0, 3.0);
  rear.quality = 0.6;
  // The ray intersects the plane at z=.8, but outside its width axis.
  EXPECT_TRUE(lock.select_target({front, rear}).has_value());
  front.center.x() = 0.4;
  EXPECT_FALSE(lock.select_target({front, rear}).has_value());
}

TEST(ObsDetector, PartialFrameTargetLockRequiresExplicitOptIn) {
  ObsTargetLock lock{
      TargetLockConfig{0.35, 0.75, 0.35, 0.18, true}};

  Obstacle partial_gate;
  partial_gate.kind = ObstacleKind::SquareFrame;
  partial_gate.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  partial_gate.quality = 0.90;
  partial_gate.partial = true;

  const auto selection = lock.select_target({partial_gate});
  ASSERT_TRUE(selection.has_value());
  EXPECT_EQ(selection->index, 0);
}

TEST(ObsDetector, ConfirmedTargetLockAcceptsAdmissiblePartialContinuation) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};
  Obstacle target;
  target.kind = ObstacleKind::SquareFrame;
  target.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  target.quality = 0.20;
  lock.observe(target, true);

  Obstacle partial_continuation = target;
  partial_continuation.center.x() = 0.05;
  partial_continuation.partial = true;
  partial_continuation.quality = 0.95;

  const auto selection = lock.select_target({partial_continuation});
  ASSERT_TRUE(selection.has_value());
  EXPECT_EQ(selection->index, 0);
  EXPECT_FALSE(selection->restart_confirmation);
}

TEST(ObsDetector, DetectorQualityCanEnterTargetLockBelowGuidanceThreshold) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};
  Obstacle gate;
  gate.kind = ObstacleKind::SquareFrame;
  gate.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  gate.quality = 0.20;

  EXPECT_TRUE(is_target_candidate_eligible(gate, 0.18));
  EXPECT_FALSE(is_guidance_eligible(gate, 0.30));
  const auto selected = lock.select_index(std::vector<Obstacle>{gate});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 0);

  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 3, 0.7}};
  for (int i = 0; i < 3; ++i) {
    const auto track = tracker.update(gate.center, 0.1 * i);
    lock.observe(gate, track.confirmed);
    if (i < 2)
      EXPECT_FALSE(lock.locked());
  }
  EXPECT_TRUE(lock.locked());

  const auto publication = observation_validity(
      selected.has_value(), lock.locked(), is_guidance_eligible(gate, 0.30));
  EXPECT_TRUE(publication.valid);
  EXPECT_FALSE(publication.guidance_valid);
}

TEST(ObsDetector, DefaultTargetLockQualityMatchesDetectorAcquisitionThreshold) {
  EXPECT_DOUBLE_EQ(TargetLockConfig{}.min_initial_quality, 0.18);
}

TEST(ObsDetector, DetectorQualityBelowTargetLockThresholdIsRejected) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};
  Obstacle noise;
  noise.kind = ObstacleKind::SquareFrame;
  noise.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  noise.quality = 0.17;

  EXPECT_FALSE(is_target_candidate_eligible(noise, 0.18));
  EXPECT_FALSE(lock.select_index(std::vector<Obstacle>{noise}).has_value());
}

TEST(ObsDetector, NearestIneligibleCandidateDoesNotHideEligibleForwardGate) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};
  Obstacle near_noise;
  near_noise.kind = ObstacleKind::SquareFrame;
  near_noise.center = Eigen::Vector3d(0.0, 0.0, 0.8);
  near_noise.quality = 0.17;

  Obstacle eligible_gate = near_noise;
  eligible_gate.center.z() = 1.5;
  eligible_gate.quality = 0.20;

  const auto selected =
      lock.select_index(std::vector<Obstacle>{near_noise, eligible_gate});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1);
}

TEST(ObsDetector, TargetLockRejectsInvalidInitialQualityConfiguration) {
  EXPECT_THROW(ObsTargetLock(TargetLockConfig{0.35, 0.75, 0.35, -0.01}),
               std::invalid_argument);
  EXPECT_THROW(ObsTargetLock(TargetLockConfig{0.35, 0.75, 0.35, 1.01}),
               std::invalid_argument);
}

TEST(ObsDetector, PendingTargetIdentityReassociatesWithoutWaitingForTimeout) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35}};

  Obstacle candidate;
  candidate.kind = ObstacleKind::SquareFrame;
  candidate.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  candidate.quality = 0.70;
  lock.observe(candidate, false);
  ASSERT_FALSE(lock.locked());

  Obstacle unrelated = candidate;
  unrelated.center = Eigen::Vector3d(1.0, -0.8, 1.1);
  unrelated.quality = 0.90;

  const auto selection = lock.select_target({unrelated});
  ASSERT_TRUE(selection.has_value());
  EXPECT_EQ(selection->index, 0);
  EXPECT_TRUE(selection->restart_confirmation);
}

TEST(ObsDetector, ProvisionalReassociationPrefersFullFrameAndRestartsTrack) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};
  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 3, 0.7}};

  Obstacle pending;
  pending.kind = ObstacleKind::SquareFrame;
  pending.center = Eigen::Vector3d(-1.0, 0.0, 1.0);
  pending.quality = 0.70;
  pending.partial = true;
  auto pending_track = tracker.update(pending.center, 0.0);
  lock.observe(pending, pending_track.confirmed);
  pending_track = tracker.update(pending.center, 0.1);
  lock.observe(pending, pending_track.confirmed);
  ASSERT_EQ(pending_track.confirmations, 2);
  ASSERT_FALSE(pending_track.confirmed);

  Obstacle nearer_partial = pending;
  nearer_partial.center = Eigen::Vector3d(0.5, 0.0, 1.0);
  nearer_partial.quality = 0.95;

  Obstacle farther_full = nearer_partial;
  farther_full.center.z() = 1.5;
  farther_full.quality = 0.20;
  farther_full.partial = false;

  const auto selection =
      lock.select_target({nearer_partial, farther_full});
  ASSERT_TRUE(selection.has_value());
  EXPECT_EQ(selection->index, 1);
  EXPECT_TRUE(selection->restart_confirmation);

  if (selection->restart_confirmation)
    tracker.reset();
  const auto restarted_track =
      tracker.update(farther_full.center, 0.2);
  EXPECT_EQ(restarted_track.confirmations, 1);
  EXPECT_FALSE(restarted_track.confirmed);
}

TEST(ObsDetector, ConfirmedTargetLockRejectsSpatialJumpToAnotherCandidate) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};
  Obstacle target;
  target.kind = ObstacleKind::SquareFrame;
  target.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  target.quality = 0.20;
  lock.observe(target, true);

  Obstacle unrelated = target;
  unrelated.center = Eigen::Vector3d(0.8, 0.0, 1.5);
  unrelated.quality = 0.95;
  EXPECT_FALSE(
      lock.select_index(std::vector<Obstacle>{unrelated}).has_value());

  Obstacle continuation = target;
  continuation.center.x() = 0.10;
  const auto selected =
      lock.select_index(std::vector<Obstacle>{unrelated, continuation});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1);
}

TEST(ObsDetector, ConfirmedTrackRejectsTeleportUntilTimeout) {
  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 2, 0.5}};
  const Eigen::Vector3d target(0.0, 0.0, 1.5);
  EXPECT_FALSE(tracker.update(target, 0.0).confirmed);
  ASSERT_TRUE(tracker.update(target, 0.1).confirmed);

  const auto rejected =
      tracker.update(Eigen::Vector3d(0.34, 0.70, 1.80), 0.2);
  EXPECT_TRUE(rejected.confirmed);
  EXPECT_NEAR(rejected.center.x(), target.x(), 1e-9);
  EXPECT_NEAR(rejected.center.y(), target.y(), 1e-9);
  EXPECT_NEAR(rejected.center.z(), target.z(), 1e-9);

  const auto reacquired =
      tracker.update(Eigen::Vector3d(0.34, 0.70, 1.80), 0.7);
  EXPECT_FALSE(reacquired.confirmed);
  EXPECT_EQ(reacquired.confirmations, 1);
}

TEST(ObsDetector, RejectedObservationCannotRenewConfirmedGuidance) {
  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 2, 0.5}};
  const Eigen::Vector3d target(0.0, 0.0, 1.5);
  EXPECT_TRUE(tracker.update(target, 1.0).observation_accepted);
  const auto confirmed = tracker.update(target, 1.1);
  ASSERT_TRUE(confirmed.confirmed);
  ASSERT_TRUE(confirmed.observation_accepted);

  const auto rejected = tracker.update(Eigen::Vector3d(0.0, 0.6, 1.5), 1.2);
  EXPECT_TRUE(rejected.confirmed);  // Keep identity, not fresh evidence.
  EXPECT_FALSE(rejected.observation_accepted);
  EXPECT_EQ(rejected.confirmations, confirmed.confirmations);
  EXPECT_EQ(rejected.center, confirmed.center);
  EXPECT_FALSE(observation_validity(true,
      rejected.confirmed && rejected.observation_accepted, true).guidance_valid);

  const auto recovered = tracker.update(Eigen::Vector3d(0.0, 0.05, 1.5), 1.3);
  EXPECT_TRUE(recovered.confirmed);
  EXPECT_TRUE(recovered.observation_accepted);
  EXPECT_TRUE(observation_validity(true,
      recovered.confirmed && recovered.observation_accepted, true).guidance_valid);
  EXPECT_EQ(recovered.confirmations, confirmed.confirmations + 1);
}

TEST(ObsDetector, LockedTargetKindCannotBeStolenByAnAliasedShape) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35}};

  Obstacle square;
  square.kind = ObstacleKind::SquareFrame;
  square.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  square.quality = 0.70;
  lock.observe(square, true);
  ASSERT_TRUE(lock.locked());

  Obstacle aliased_ring;
  aliased_ring.kind = ObstacleKind::CircularRing;
  aliased_ring.center = square.center;
  aliased_ring.quality = 0.70;
  Obstacle continued_square = square;
  continued_square.center.x() = 0.08;

  const auto selected =
      lock.select_index(std::vector<Obstacle>{aliased_ring, continued_square});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1);

  EXPECT_FALSE(
      lock.select_index(std::vector<Obstacle>{aliased_ring}).has_value());

  lock.reset();
  const auto reacquired =
      lock.select_index(std::vector<Obstacle>{aliased_ring});
  ASSERT_TRUE(reacquired.has_value());
  EXPECT_EQ(*reacquired, 0);
}

TEST(ObsDetector, TrackingTimeoutKeepsGateKindUntilTargetEpochRelease) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35}};

  Obstacle square;
  square.kind = ObstacleKind::SquareFrame;
  square.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  square.quality = 0.70;
  lock.observe(square, true);
  lock.release_tracking_reference();
  ASSERT_FALSE(lock.locked());

  Obstacle aliased_ring = square;
  aliased_ring.kind = ObstacleKind::CircularRing;
  Obstacle reacquired_square = square;
  reacquired_square.center.x() = 0.20;

  const auto selected = lock.select_index(
      std::vector<Obstacle>{aliased_ring, reacquired_square});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1);
}

TEST(ObsDetector, TrackingTimeoutAllowsSpatiallyConsistentFullShapeReclassification) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};

  Obstacle ring;
  ring.kind = ObstacleKind::CircularRing;
  ring.center = Eigen::Vector3d(-0.10, -0.20, 1.20);
  ring.quality = 0.48;
  lock.observe(ring, true);
  lock.release_tracking_reference();
  ASSERT_FALSE(lock.locked());
  ASSERT_EQ(lock.locked_kind(), ObstacleKind::CircularRing);

  // The same physical gate can alternate between a ring and a rectangular
  // frame as range and depth support change.  Once the old observation has
  // timed out, a full, spatially consistent alternate shape may start a new
  // confirmation lifecycle instead of leaving the old kind stuck forever.
  Obstacle rectangle = ring;
  rectangle.kind = ObstacleKind::SquareFrame;
  rectangle.center = Eigen::Vector3d(-0.08, -0.16, 1.18);
  rectangle.quality = 0.83;

  ObsCenterTracker tracker{TrackerConfig{0.35, 0.45, 3, 0.7}};
  for (int i = 0; i < 3; ++i) {
    const auto selection = lock.select_target({rectangle});
    ASSERT_TRUE(selection.has_value());
    EXPECT_EQ(selection->index, 0);
    EXPECT_EQ(selection->restart_confirmation, i == 0);
    if (selection->restart_confirmation) {
      tracker.reset();
      lock.begin_reclassification(rectangle);
    }
    const auto track = tracker.update(rectangle.center, 1.0 + 0.1 * i);
    lock.observe(rectangle, track.confirmed);
  }
  EXPECT_TRUE(lock.locked());
  ASSERT_TRUE(lock.locked_kind().has_value());
  EXPECT_EQ(*lock.locked_kind(), ObstacleKind::SquareFrame);
}

TEST(ObsDetector, TrackingTimeoutRejectsUnsafeShapeReclassification) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18, true}};

  Obstacle ring;
  ring.kind = ObstacleKind::CircularRing;
  ring.center = Eigen::Vector3d(-0.10, -0.20, 1.20);
  ring.quality = 0.48;
  lock.observe(ring, true);
  lock.release_tracking_reference();

  Obstacle rectangle = ring;
  rectangle.kind = ObstacleKind::SquareFrame;
  rectangle.quality = 0.17;
  EXPECT_FALSE(lock.select_target({rectangle}).has_value());

  rectangle.quality = 0.83;
  rectangle.partial = true;
  EXPECT_FALSE(lock.select_target({rectangle}).has_value());

  rectangle.partial = false;
  rectangle.center.x() += 0.36;
  EXPECT_FALSE(lock.select_target({rectangle}).has_value());
}

TEST(ObsDetector, TrackingTimeoutKeepsReferenceForPartialContinuation) {
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18}};

  Obstacle square;
  square.kind = ObstacleKind::SquareFrame;
  square.center = Eigen::Vector3d(0.0, -0.20, 1.5);
  square.quality = 0.20;
  lock.observe(square, true);
  lock.release_tracking_reference();
  ASSERT_FALSE(lock.locked());

  Obstacle nearby_partial = square;
  nearby_partial.center = Eigen::Vector3d(0.05, -0.35, 1.45);
  nearby_partial.quality = 0.90;
  nearby_partial.partial = true;
  const auto continuation = lock.select_target({nearby_partial});
  ASSERT_TRUE(continuation.has_value());
  EXPECT_EQ(continuation->index, 0);

  Obstacle far_partial = nearby_partial;
  far_partial.center = Eigen::Vector3d(0.8, -0.35, 1.45);
  EXPECT_FALSE(lock.select_target({far_partial}).has_value());
}

TEST(ObsDetector, MissionStateTransitionsReleaseStaleTargetIdentity) {
  EXPECT_TRUE(mission_state_requires_target_reset("", "standby"));
  EXPECT_FALSE(mission_state_requires_target_reset("standby", "standby"));
  EXPECT_FALSE(
      mission_state_requires_target_reset("wait_for_arm", "warmup"));
  EXPECT_TRUE(mission_state_requires_target_reset("warmup", "takeoff"));
  EXPECT_FALSE(mission_state_requires_target_reset("takeoff", "takeoff"));
  EXPECT_FALSE(mission_state_requires_target_reset("takeoff", "gate_align"));
  EXPECT_FALSE(
      mission_state_requires_target_reset("gate_align", "gate_search_hold"));
  EXPECT_FALSE(
      mission_state_requires_target_reset("gate_search_hold", "gate_align"));
}

TEST(ObsDetector, LowConfidenceDetectionDoesNotProduceGuidance) {
  Obstacle detection;
  detection.quality = 0.29;
  EXPECT_FALSE(is_guidance_eligible(detection, 0.30));

  detection.quality = 0.30;
  EXPECT_TRUE(is_guidance_eligible(detection, 0.30));
}

TEST(ObsDetector, FullFrameGuidanceConfidenceCombinesFrameAndPriorQuality) {
  EXPECT_NEAR(full_frame_guidance_confidence(0.20, 0.60), 0.40, 1e-9);

  Obstacle full_frame;
  full_frame.kind = ObstacleKind::SquareFrame;
  full_frame.center = Eigen::Vector3d(0.0, 0.0, 1.5);
  full_frame.quality = 0.20;
  full_frame.guidance_confidence =
      full_frame_guidance_confidence(full_frame.quality, 0.60);

  EXPECT_TRUE(is_target_candidate_eligible(full_frame, 0.18));
  EXPECT_TRUE(is_guidance_eligible(full_frame, 0.30));
}

TEST(ObsDetector, PartialFrameGuidanceConfidenceKeepsItsGeometryScore) {
  Obstacle partial_frame;
  partial_frame.partial = true;
  partial_frame.quality = 0.29;

  EXPECT_DOUBLE_EQ(obstacle_guidance_confidence(partial_frame), 0.29);
  EXPECT_FALSE(is_guidance_eligible(partial_frame, 0.30));
}

TEST(ObsDetector, OneDepthClusterCannotCompeteAsTwoObstacleShapes) {
  Obstacle square;
  square.kind = ObstacleKind::SquareFrame;
  square.quality = 0.31;
  square.center = Eigen::Vector3d(0.0, 0.0, 1.5);

  Obstacle aliased_ring = square;
  aliased_ring.kind = ObstacleKind::CircularRing;
  aliased_ring.quality = 0.90;

  const auto selected =
      arbitrate_cluster_hypotheses({aliased_ring, square});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(selected->kind, ObstacleKind::SquareFrame);
}

TEST(ObsDetector, FullSquareHypothesisWinsOverPartialSquareHypothesis) {
  Obstacle partial_square;
  partial_square.kind = ObstacleKind::SquareFrame;
  partial_square.partial = true;
  partial_square.center = Eigen::Vector3d(0.0, 0.0, 1.0);
  partial_square.quality = 0.95;

  Obstacle full_square = partial_square;
  full_square.partial = false;
  full_square.center.z() = 1.1;
  full_square.quality = 0.20;

  const auto selected =
      arbitrate_cluster_hypotheses({partial_square, full_square});
  ASSERT_TRUE(selected.has_value());
  EXPECT_FALSE(selected->partial);
  EXPECT_NEAR(selected->quality, 0.20, 1e-9);
}

TEST(ObsDetector, SameClusterArbitrationRetainsExactRingOnlyForContinuation) {
  Obstacle square;
  square.kind = ObstacleKind::SquareFrame;
  square.center = Eigen::Vector3d(.186811, -.014539, 1.14873);
  square.quality = .79119;
  square.width = 1.59588;
  square.height = .933568;
  Obstacle ring;
  ring.kind = ObstacleKind::CircularRing;
  ring.center = Eigen::Vector3d(.191358, -.070348, 1.149869);
  ring.quality = .402746;
  ring.radius = .733467;
  ring.normal = Eigen::Vector3d(.01, .02, .99975).normalized();
  ring.plane_rms = .018;
  ring.cluster_size = 1234;
  std::optional<Obstacle> continuation;
  const auto selected = arbitrate_cluster_hypotheses({square, ring}, &continuation);
  ASSERT_TRUE(selected);
  EXPECT_EQ(selected->kind, ObstacleKind::SquareFrame);
  ASSERT_TRUE(continuation);
  EXPECT_EQ(continuation->kind, ObstacleKind::CircularRing);
  EXPECT_TRUE(continuation->center.isApprox(ring.center));
  EXPECT_TRUE(continuation->normal.isApprox(ring.normal));
  EXPECT_DOUBLE_EQ(continuation->quality, ring.quality);
  EXPECT_DOUBLE_EQ(continuation->radius, ring.radius);
  EXPECT_DOUBLE_EQ(continuation->plane_rms, ring.plane_rms);
  EXPECT_EQ(continuation->cluster_size, ring.cluster_size);

  // An observation from a previous cluster/frame must never be reused.
  ASSERT_TRUE(arbitrate_cluster_hypotheses({square}, &continuation));
  EXPECT_FALSE(continuation);
  continuation = ring;
  EXPECT_FALSE(arbitrate_cluster_hypotheses({}, &continuation));
  EXPECT_FALSE(continuation);
  square.partial = true;
  ASSERT_TRUE(arbitrate_cluster_hypotheses({square, ring}, &continuation));
  EXPECT_FALSE(continuation);  // The ordinary ring remains the batch winner.
}

TEST(ObsDetector, EmptyDepthClearsPreviousFrameRingContinuations) {
  std::vector<Obstacle> continuations(1);
  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(32, 32);
  depth.setZero();
  const auto detections = detect_obstacles(
      depth, CameraIntrinsics{100., 100., 16., 16.}, DetectorConfig{},
      {ObstacleKind::SquareFrame, ObstacleKind::CircularRing}, nullptr,
      &continuations);
  EXPECT_TRUE(detections.empty());
  EXPECT_TRUE(continuations.empty());
}

TEST(ObsDetector, StrictRingWinsOverPartialSquareOnTheSameCluster) {
  Obstacle partial_square;
  partial_square.kind = ObstacleKind::SquareFrame;
  partial_square.partial = true;
  partial_square.quality = 0.80;

  Obstacle ring;
  ring.kind = ObstacleKind::CircularRing;
  ring.quality = 0.35;

  const auto selected =
      arbitrate_cluster_hypotheses({partial_square, ring});
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(selected->kind, ObstacleKind::CircularRing);
}

TEST(ObsDetector, CrossClusterAliasDoesNotHideARealRearRing) {
  Obstacle square;
  square.kind = ObstacleKind::SquareFrame;
  square.center = Eigen::Vector3d(0.0, 0.0, 1.5);

  Obstacle aliased_ring;
  aliased_ring.kind = ObstacleKind::CircularRing;
  aliased_ring.center = Eigen::Vector3d(0.08, -0.05, 1.58);

  Obstacle rear_ring = aliased_ring;
  rear_ring.center = Eigen::Vector3d(0.02, 0.03, 2.0);

  const auto filtered = suppress_cross_shape_aliases(
      std::vector<Obstacle>{aliased_ring, rear_ring, square}, 0.25, 0.25,
      0.25);
  ASSERT_EQ(filtered.size(), 2U);
  EXPECT_EQ(filtered[0].kind, ObstacleKind::SquareFrame);
  EXPECT_EQ(filtered[1].kind, ObstacleKind::CircularRing);
  EXPECT_NEAR(filtered[1].center.z(), 2.0, 1e-9);
}

TEST(ObsDetector, CircularRingAcceptsFullArc) {
  // A complete annulus on one radius: points spread uniformly around the
  // fitted circle, so the radial-RMS, frame-score and angular-coverage gates
  // must all accept it (mirrors the reference camera-facing-circle test).
  std::vector<Eigen::Vector3d> points;
  const double R = 0.5;
  for (int i = 0; i < 240; ++i) {
    const double th = 2.0 * M_PI * i / 240.0;
    points.emplace_back(R * std::cos(th), R * std::sin(th), 2.0);
  }
  const auto est =
      estimate_circular_ring(points, 20, 0.20, 2.50, 0.65, 0.08, 0.05, 0.55);
  ASSERT_TRUE(est.has_value());
  EXPECT_NEAR(est->radius, R, 1e-3);
  EXPECT_NEAR(est->center.z(), 2.0, 1e-3);
  EXPECT_NEAR(est->normal.z(), -1.0, 1e-6);
  EXPECT_GT(est->frame_score, 0.95);
  EXPECT_GT(est->angular_coverage, 0.55);
}

TEST(ObsDetector, CircularRingRejectsFilledDisc) {
  // A filled disc spans radius 0..R, so its points sit far from the fitted
  // circle and the radial-RMS gate rejects it.
  std::vector<Eigen::Vector3d> points;
  for (int ri = 0; ri < 20; ++ri) {
    const double r = 0.55 * ri / 19.0;
    for (int ai = 0; ai < 72; ++ai) {
      const double th = 2.0 * M_PI * ai / 72.0;
      points.emplace_back(r * std::cos(th), r * std::sin(th), 2.0);
    }
  }
  EXPECT_FALSE(
      estimate_circular_ring(points, 20, 0.20, 2.50, 0.65, 0.08, 0.05, 0.55)
          .has_value());
}

TEST(ObsDetector, CircularRingRejectsPartialArc) {
  // A 90-deg arc fits a circle perfectly (frame_score ~ 1.0) but covers only
  // ~9 of 36 angular bins, so the angular-coverage gate rejects it.
  std::vector<Eigen::Vector3d> points;
  const double R = 0.55;
  for (int i = 0; i < 100; ++i) {
    const double th = (M_PI / 2.0) * i / 99.0;
    points.emplace_back(R * std::cos(th), R * std::sin(th), 2.0);
  }
  EXPECT_FALSE(
      estimate_circular_ring(points, 20, 0.20, 2.50, 0.65, 0.08, 0.05, 0.55)
          .has_value());
}

TEST(ObsDetector, CircularRingRejectsRectangularBorder) {
  // A 1.2 x 0.7 m rectangular border in the plane z = 1.0.  Its points span a
  // wide radius range (0.35..0.695 m), so the radial-RMS gate rejects it even
  // though it roughly outlines a circle.
  std::vector<Eigen::Vector3d> points;
  const double hw = 0.6, hh = 0.35;
  const int per_edge = 60;
  for (int i = 0; i <= per_edge; ++i) {
    const double t = -hw + 2.0 * hw * i / per_edge;
    points.emplace_back(t, hh, 1.0);
    points.emplace_back(t, -hh, 1.0);
  }
  for (int i = 0; i <= per_edge; ++i) {
    const double t = -hh + 2.0 * hh * i / per_edge;
    points.emplace_back(hw, t, 1.0);
    points.emplace_back(-hw, t, 1.0);
  }
  EXPECT_FALSE(
      estimate_circular_ring(points, 20, 0.20, 2.50, 0.65, 0.08, 0.05, 0.55)
          .has_value());
}

TEST(ObsDetector, CircularRingRejectsNearSquareFrame) {
  // A 1.0 x 1.0 m near-square border fits a circle with radial RMS ~0.065 m,
  // which slips through the ring channel's relaxed radial gate (0.15, the real
  // ring config) and its frame-score / angular-coverage gates, but is clearly
  // not a circle.  Its radial-error distribution is flat-topped (four edges at
  // four radii), so its outlier-trimmed excess kurtosis is strongly negative
  // (~-1.1) and the kurtosis gate must reject it.  With the gate disabled (a
  // threshold far below any real kurtosis) every other gate accepts it, so the
  // rejection is attributable to the kurtosis gate alone.
  std::vector<Eigen::Vector3d> points;
  const double hw = 0.5, hh = 0.5;
  const int per_edge = 60;
  for (int i = 0; i <= per_edge; ++i) {
    const double t = -hw + 2.0 * hw * i / per_edge;
    points.emplace_back(t, hh, 1.0);
    points.emplace_back(t, -hh, 1.0);
  }
  for (int i = 0; i <= per_edge; ++i) {
    const double t = -hh + 2.0 * hh * i / per_edge;
    points.emplace_back(hw, t, 1.0);
    points.emplace_back(-hw, t, 1.0);
  }
  EXPECT_TRUE(estimate_circular_ring(points, 20, 0.35, 1.00, 0.25, 0.08, 0.15,
                                     0.50, -10.0)
                  .has_value());
  EXPECT_FALSE(estimate_circular_ring(points, 20, 0.35, 1.00, 0.25, 0.08, 0.15,
                                      0.50, -0.75)
                   .has_value());
}

TEST(ObsDetector, SquareFrameRejectsCircularRing) {
  // A complete annulus on one radius also passes the square-frame priors
  // (thin plane, near-square bounding box, ~62% edge-band occupancy), so the
  // square channel would misclassify it as a frame without the radial check.
  // The circular exclusion fits a circle to the boundary points and rejects
  // the cluster when they sit on a single radius.
  std::vector<Eigen::Vector3d> points;
  const double R = 0.5;
  for (int i = 0; i < 240; ++i) {
    const double th = 2.0 * M_PI * i / 240.0;
    points.emplace_back(R * std::cos(th), R * std::sin(th), 2.0);
  }
  EXPECT_FALSE(estimate_square_frame(points).has_value());
}

std::vector<Eigen::Vector3d> thick_three_sided_course_frame(double width,
                                                          double height) {
  std::vector<Eigen::Vector3d> points;
  const int columns = static_cast<int>(std::lround(width / 0.02));
  const int rows = static_cast<int>(std::lround(height / 0.02));
  for (int row = 0; row <= rows; ++row) {
    const double y = -height / 2.0 + row * 0.02;
    for (int col = 0; col <= columns; ++col) {
      const double x = -width / 2.0 + col * 0.02;
      if (std::abs(x) >= 0.6 - 1e-9 || y <= -0.35 + 1e-9)
        points.emplace_back(x, y, 1.0);
    }
  }
  return points;
}

DetectorConfig rectangular_course_prior() {
  DetectorConfig config;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.10;
  config.min_frame_score = 0.18;
  config.max_ring_radial_rms_m = 0.15;
  return config;
}

TEST(ObsDetector, CoursePriorThreeSidedFramesCannotPublishTraversableRings) {
  const auto config = rectangular_course_prior();
  const double dimensions[][2] = {{1.4, 0.9}, {1.6, 1.0}, {1.6, 1.2}};
  for (const auto &dimension : dimensions) {
    SCOPED_TRACE(::testing::Message()
                 << "outer=" << dimension[0] << "x" << dimension[1]);
    const auto points = thick_three_sided_course_frame(dimension[0], dimension[1]);
    EXPECT_FALSE(estimate_square_frame(
        points, config.min_frame_size_m, config.max_frame_size_m,
        config.min_frame_score, config.max_plane_rms_m).has_value());
    const auto square = detect_square_frame(points, config);
    ASSERT_TRUE(square.has_value());
    EXPECT_TRUE(square->partial);
    EXPECT_GE(square->quality, 0.32);
    EXPECT_FALSE(is_guidance_eligible(*square, 0.30));

    // Verify that these measured structural extents really belong to the
    // configured course; this regression does not cover arbitrary rectangles.
    SquareFrameEstimate extent;
    extent.normal = square->normal;
    extent.width = square->width;
    extent.height = square->height;
    ASSERT_TRUE(std::get<0>(frame_matches_prior(extent, config)))
        << "measured=" << extent.width << "x" << extent.height;

    const auto ring = detect_circular_ring(points, config);
    EXPECT_FALSE(ring.has_value());
    std::vector<Obstacle> hypotheses{*square};
    if (ring)
      hypotheses.push_back(*ring);
    const auto selected = arbitrate_cluster_hypotheses(hypotheses);
    ASSERT_TRUE(selected.has_value());
    EXPECT_EQ(selected->kind, ObstacleKind::SquareFrame);
    EXPECT_TRUE(selected->partial);
    EXPECT_FALSE(is_guidance_eligible(*selected, 0.30))
        << "quality=" << selected->quality;
    ObsTargetLock lock;
    EXPECT_FALSE(lock.select_target({*selected}).has_value());
  }
}

TEST(ObsDetector, CoursePriorKeepsTrueThickRingsIncludingThePartialVetoCounterexample) {
  // The second case defeated the previous unqualified partial/score veto.
  const double cases[][3] = {{0.65, 0.06, 1.0}, {0.9, 0.08, 0.75}};
  for (const auto &parameters : cases) {
    SCOPED_TRACE(::testing::Message()
                 << "radius=" << parameters[0] << " radial_step=" << parameters[1]
                 << " visible_fraction=" << parameters[2]);
    std::vector<Eigen::Vector3d> points;
    const int density[] = {1, 4, 6, 4, 1};
    for (int layer = 0; layer < 5; ++layer) {
      const double radius = parameters[0] + (layer - 2) * parameters[1];
      const int samples = static_cast<int>(120 * density[layer] * parameters[2]);
      for (int i = 0; i < samples; ++i) {
        const double angle = 2.0 * M_PI * parameters[2] *
                             (static_cast<double>(i) / samples - 0.5);
        points.emplace_back(radius * std::cos(angle), radius * std::sin(angle),
                            1.0 + 0.03 * std::cos(7.0 * angle));
      }
    }
    const auto config = rectangular_course_prior();
    const auto raw_ring = estimate_circular_ring(
        points, config.min_ring_points, config.min_ring_radius_m,
        config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
        config.max_ring_radial_rms_m, config.min_ring_angular_coverage,
        config.max_ring_kurtosis);
    ASSERT_TRUE(raw_ring.has_value());
    EXPECT_GT(raw_ring->radial_rms, 0.05);
    EXPECT_GE(raw_ring->angular_coverage, 0.50);

    std::vector<Obstacle> hypotheses;
    for (const auto &detector : detector_registry()) {
      if (const auto obstacle = detector.detect(points, config))
        hypotheses.push_back(*obstacle);
    }
    const auto selected = arbitrate_cluster_hypotheses(hypotheses);
    ASSERT_TRUE(selected.has_value());
    EXPECT_EQ(selected->kind, ObstacleKind::CircularRing);
    EXPECT_NEAR(selected->radius, parameters[0], 0.02);
    EXPECT_TRUE(is_guidance_eligible(*selected, 0.30));
  }
}

std::vector<Eigen::Vector3d> load_recorded_depth_cluster(const char *filename) {
  const std::string path =
      std::string(RACING_PERCEPTION_TEST_DATA_DIR) + "/" + filename;
  std::ifstream input(path);
  if (!input)
    throw std::runtime_error("Cannot open recorded depth fixture: " + path);

  CameraIntrinsics camera;
  bool have_intrinsics = false;
  std::vector<Eigen::Vector3d> points;
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#')
      continue;
    std::istringstream row(line);
    if (!have_intrinsics) {
      if (!(row >> camera.fx >> camera.fy >> camera.cx >> camera.cy) ||
          camera.fx <= 0.0 || camera.fy <= 0.0)
        throw std::runtime_error("Invalid fixture intrinsics: " + path);
      have_intrinsics = true;
      continue;
    }
    int u = 0, v = 0, depth_mm = 0;
    if (!(row >> u >> v >> depth_mm) || depth_mm <= 0)
      throw std::runtime_error("Invalid fixture depth sample: " + path);
    // Identical projection arithmetic to depth_to_point_cloud, preserving
    // the recorded cluster order and every original integer depth sample.
    const double z = static_cast<double>(depth_mm) * 0.001;
    points.emplace_back((static_cast<double>(u) - camera.cx) * z / camera.fx,
                        (static_cast<double>(v) - camera.cy) * z / camera.fy, z);
  }
  return points;
}

TEST(ObsDetector, WellFittedCircularArcRemainsUsableWithLessThanTwoThirdsVisible) {
  // Clipping by itself is not evidence of rectangular shape. This observed
  // 60% circular arc has a narrow, centre-weighted radial thickness, and
  // must retain its actual circular interpretation at the course settings.
  std::vector<Eigen::Vector3d> points;
  const int density[] = {1, 4, 6, 4, 1};
  for (int layer = 0; layer < 5; ++layer) {
    const double radius = 0.75 + (layer - 2) * 0.015;
    const int samples = 72 * density[layer];
    for (int i = 0; i < samples; ++i) {
      const double angle = 2.0 * M_PI * 0.60 *
          (static_cast<double>(i) / (samples - 1) - 0.5);
      points.emplace_back(radius * std::cos(angle), radius * std::sin(angle), 1.2);
    }
  }
  const auto ring = detect_circular_ring(points, rectangular_course_prior());
  ASSERT_TRUE(ring.has_value());
  EXPECT_TRUE(is_guidance_eligible(*ring, 0.30));
  EXPECT_FALSE(ring->has_consistent_angular_radius)
      << "60% visibility must not receive the stronger two-thirds circularity evidence";
  EXPECT_NEAR(ring->radius, 0.75, 0.03);
  EXPECT_NEAR(ring->center.x(), 0.0, 0.03);
  EXPECT_NEAR(ring->center.y(), 0.0, 0.03);
}

TEST(ObsDetector, MeasuredSemicircleCanPassOrdinaryFitWithoutStrongCircularityEvidence) {
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 720; ++i) {
    const double angle = M_PI * (static_cast<double>(i) / 719.0 - 0.5);
    points.emplace_back(0.75 * std::cos(angle), 0.75 * std::sin(angle), 1.2);
  }
  const auto config = rectangular_course_prior();
  const auto estimate = estimate_circular_ring(
      points, config.min_ring_points, config.min_ring_radius_m,
      config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
      config.max_ring_radial_rms_m, config.min_ring_angular_coverage,
      config.max_ring_kurtosis);
  ASSERT_TRUE(estimate.has_value());
  EXPECT_NEAR(estimate->radius, 0.75, 0.01);
  EXPECT_FALSE(estimate->has_consistent_angular_radius);
  EXPECT_TRUE(std::isfinite(estimate->angular_radius_spread_ratio));
  EXPECT_LT(estimate->angular_radius_spread_ratio, 0.05);
  const auto ring = detect_circular_ring(points, config);
  ASSERT_TRUE(ring.has_value());
  EXPECT_TRUE(is_guidance_eligible(*ring, 0.30));
}

TEST(ObsDetector, LessThanHalfAnArcDoesNotClaimMeasuredAngularSpread) {
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 600; ++i) {
    const double angle = (150.0 * M_PI / 180.0) *
        (static_cast<double>(i) / 599.0 - 0.5);
    points.emplace_back(0.75 * std::cos(angle), 0.75 * std::sin(angle), 1.2);
  }
  const auto config = rectangular_course_prior();
  // Relax only the low-level coverage gate to inspect its evidence metadata;
  // the production detector below must retain its normal half-circle floor.
  const auto estimate = estimate_circular_ring(
      points, config.min_ring_points, config.min_ring_radius_m,
      config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
      config.max_ring_radial_rms_m, 0.35, config.max_ring_kurtosis);
  ASSERT_TRUE(estimate.has_value());
  EXPECT_FALSE(estimate->has_consistent_angular_radius);
  EXPECT_TRUE(std::isnan(estimate->angular_radius_spread_ratio));
  EXPECT_FALSE(detect_circular_ring(points, config).has_value());
}

TEST(ObsDetector, RecordedClippedSecondSquareCannotSupplyGuidedCircleAliases) {
  // Largest original depth clusters from the same 20260905 flight: stride=6,
  // depth=.5..3 m, Euclidean tolerance=.08 m, minimum cluster size=25.
  // The recorded geometry has two long straight posts and a mildly bowed
  // lower bar; the upper crossbar is outside the image. Clipping alone does
  // not establish either shape, so do not invent a full square or its centre.
  // It must nevertheless not supply a traversable circular interpretation.
  const std::pair<const char *, std::size_t> frames[] = {
      {"second_square_20260905_t291_837.txt", 1066U},
      {"second_square_20260905_t292_432.txt", 928U},
      {"second_square_20260905_t296_436.txt", 1462U}};
  const auto config = rectangular_course_prior();
  for (const auto &frame : frames) {
    SCOPED_TRACE(frame.first);
    const auto points = load_recorded_depth_cluster(frame.first);
    ASSERT_EQ(points.size(), frame.second);
    const auto ring = detect_circular_ring(points, config);
    if (ring)
      EXPECT_FALSE(is_guidance_eligible(*ring, 0.30))
          << "circle-only channel: centre=" << ring->center.transpose()
          << " radius=" << ring->radius << " quality=" << ring->quality;
    std::vector<Obstacle> hypotheses;
    for (const auto &detector : detector_registry())
      if (const auto obstacle = detector.detect(points, config))
        hypotheses.push_back(*obstacle);
    const auto selected = arbitrate_cluster_hypotheses(hypotheses);
    if (selected && selected->kind == ObstacleKind::CircularRing)
      EXPECT_FALSE(is_guidance_eligible(*selected, 0.30))
          << "shared-shape arbitration must not promote this circle alias";
  }
}

TEST(ObsDetector, RecordedFourthRingRemainsUsableAcrossClippedDepthFrames) {
  // Synchronized IR/depth from gate_alignment_20260905_160317_198769.
  // The foreground is a wide circular band whose upper arc is outside the
  // image; a different, smaller ring remains visible behind it. Fixtures
  // contain only the original foreground cluster, with calibrated pixels
  // and integer depths, so this checks geometry rather than association.
  struct RecordedFrame {
    const char *filename;
    double center_y_m;
    double center_y_tolerance_m;
  };
  const RecordedFrame frames[] = {
      {"fourth_ring_20260905_t345_768.txt", -0.10, 0.25},
      {"fourth_ring_20260905_t351_095.txt", -0.10, 0.25},
      // By 362 s the visible circle has moved distinctly upward. The nearby
      // 360.852 s recorded center is y=-0.320 m; IR at 362.127 s still puts
      // the center roughly 100-140 pixels above cy=248 (fy=426, z~1.2 m).
      // This is a different pose, not a reason to relax every frame's bound.
      {"fourth_ring_20260905_t362_127.txt", -0.35, 0.12}};
  for (const auto &frame : frames) {
    SCOPED_TRACE(frame.filename);
    const auto points = load_recorded_depth_cluster(frame.filename);
    ASSERT_GT(points.size(), 1000U);
    const auto ring = detect_circular_ring(points, rectangular_course_prior());
    EXPECT_TRUE(ring.has_value());
    if (!ring)
      continue;
    EXPECT_EQ(ring->kind, ObstacleKind::CircularRing);
    // Broad physical bounds for this foreground gate, not exact fit output.
    EXPECT_NEAR(ring->center.x(), 0.0, 0.20);
    EXPECT_NEAR(ring->center.y(), frame.center_y_m, frame.center_y_tolerance_m);
    EXPECT_NEAR(ring->center.z(), 1.20, 0.15);
    EXPECT_GT(ring->radius, 0.65);
    EXPECT_LT(ring->radius, 0.85);
    EXPECT_TRUE(is_guidance_eligible(*ring, 0.30));
  }
}

TEST(ObsDetector, RecordedWideRingQualityUsesMeasuredAnnularSupport) {
  const auto config = rectangular_course_prior();
  for (const char *file : {"fourth_ring_20260905_t345_768.txt",
                           "fourth_ring_20260905_t351_095.txt"}) {
    SCOPED_TRACE(file);
    const auto points = load_recorded_depth_cluster(file);
    const auto raw = estimate_circular_ring(
        points, config.min_ring_points, config.min_ring_radius_m, config.max_ring_radius_m,
        config.min_ring_score, config.max_plane_rms_m, config.max_ring_radial_rms_m,
        config.min_ring_angular_coverage, config.max_ring_kurtosis);
    ASSERT_TRUE(raw);
    EXPECT_LT(raw->frame_score, .5);  // Reproduces the thin-band under-scoring.
    const auto ring = detect_circular_ring(points, config);
    ASSERT_TRUE(ring);
    EXPECT_GE(ring->quality, .5);
    EXPECT_NEAR((ring->center - raw->center).norm(), 0., 1e-12);
    EXPECT_DOUBLE_EQ(ring->radius, raw->radius);
    EXPECT_DOUBLE_EQ(ring->plane_rms, raw->plane_rms);
    // Positive shape evidence does not bypass the existing low-level fit gate.
    EXPECT_FALSE(estimate_circular_ring(
        points, config.min_ring_points, config.min_ring_radius_m, config.max_ring_radius_m,
        .65, config.max_plane_rms_m, config.max_ring_radial_rms_m,
        config.min_ring_angular_coverage, config.max_ring_kurtosis));
  }
}

TEST(ObsDetector, CentralClusterReturnPreventsAnnularQualityPromotion) {
  auto points = load_recorded_depth_cluster("fourth_ring_20260905_t345_768.txt");
  const auto config = rectangular_course_prior();
  const auto before = detect_circular_ring(points, config);
  ASSERT_TRUE(before);
  points.push_back(before->center);  // No empty central part in this cluster.
  const auto raw = estimate_circular_ring(
      points, config.min_ring_points, config.min_ring_radius_m, config.max_ring_radius_m,
      config.min_ring_score, config.max_plane_rms_m, config.max_ring_radial_rms_m,
      config.min_ring_angular_coverage, config.max_ring_kurtosis);
  ASSERT_TRUE(raw);
  const auto ring = detect_circular_ring(points, config);
  ASSERT_TRUE(ring);
  EXPECT_DOUBLE_EQ(ring->quality, raw->frame_score);
  EXPECT_LT(ring->quality, .5);
}

TEST(ObsDetector, RecordedFourthRingIsNotReclassifiedBySquareHypothesis) {
  // IR shows the same circular foreground at the depth where the flight
  // detector published a square. Exercise the normal shared-shape channel.
  const auto points =
      load_recorded_depth_cluster("fourth_ring_20260905_t346_678.txt");
  ASSERT_GT(points.size(), 1000U);
  const auto config = rectangular_course_prior();
  std::vector<Obstacle> hypotheses;
  for (const auto &detector : detector_registry()) {
    if (const auto obstacle = detector.detect(points, config))
      hypotheses.push_back(*obstacle);
  }
  const auto selected = arbitrate_cluster_hypotheses(hypotheses);
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(selected->kind, ObstacleKind::CircularRing);
  EXPECT_NEAR(selected->center.z(), 1.20, 0.15);
  EXPECT_GT(selected->radius, 0.65);
  EXPECT_LT(selected->radius, 0.85);
  EXPECT_TRUE(is_guidance_eligible(*selected, 0.30));
}

TEST(ObsDetector, UniformWideCircularBandKeepsItsOpeningWhenClipped) {
  // Sampling a flat band on an image-like Cartesian grid gives broad,
  // approximately uniform radial errors without any non-circular geometry.
  // Include a clipped upper arc, as in the real near-field observation.
  for (const bool clipped : {false, true}) {
    SCOPED_TRACE(clipped ? "upper arc clipped" : "full circular band");
    std::vector<Eigen::Vector3d> points;
    for (int ix = -85; ix <= 85; ++ix) {
      for (int iy = -85; iy <= 85; ++iy) {
        const double x = ix * 0.01, y = iy * 0.01;
        const double radius = std::hypot(x, y);
        if (radius >= 0.65 && radius <= 0.85 && (!clipped || y >= -0.45))
          points.emplace_back(x, y, 1.20);
      }
    }
    const auto ring = detect_circular_ring(points, rectangular_course_prior());
    EXPECT_TRUE(ring.has_value());
    if (!ring)
      continue;
    EXPECT_NEAR(ring->center.x(), 0.0, 0.04);
    EXPECT_NEAR(ring->center.y(), 0.0, 0.04);
    EXPECT_NEAR(ring->center.z(), 1.20, 0.01);
    EXPECT_NEAR(ring->radius, 0.75, 0.03);
    EXPECT_TRUE(is_guidance_eligible(*ring, 0.30));
  }
}

TEST(ObsDetector, CourseRingThresholdsStillRejectSolidPanels) {
  // Keep the actual relaxed course radial threshold in this negative,
  // rather than relying on the much tighter default low-level fit test.
  std::vector<Eigen::Vector3d> points;
  for (int ix = -75; ix <= 75; ++ix)
    for (int iy = -75; iy <= 75; ++iy)
      points.emplace_back(ix * 0.01, iy * 0.01, 1.20);
  EXPECT_FALSE(detect_circular_ring(points, rectangular_course_prior()).has_value());
}

TEST(ObsDetector, UniformWideSquareBandDoesNotBecomeACircularOpening) {
  // A thick, nearly square frame is the competing interpretation most
  // likely to exploit a relaxed circular-band test. Keep both the complete
  // border and its clipped version as negatives at the real ring settings.
  for (const bool clipped : {false, true}) {
    SCOPED_TRACE(clipped ? "upper square edge clipped" : "full square band");
    std::vector<Eigen::Vector3d> points;
    for (int ix = -80; ix <= 80; ++ix) {
      for (int iy = -80; iy <= 80; ++iy) {
        const double x = ix * 0.01, y = iy * 0.01;
        if ((std::abs(x) >= 0.65 || std::abs(y) >= 0.65) &&
            (!clipped || y >= -0.45))
          points.emplace_back(x, y, 1.20);
      }
    }
    EXPECT_FALSE(detect_circular_ring(points, rectangular_course_prior()).has_value());
  }
}

TEST(ObsDetector, CoursePriorKeepsRecordedThirdRingWithClippedNoisyDepth) {
  // Real flight frame at t=141.885239346, with synchronized IR/depth headers.
  // 7f83aa7 incorrectly suppresses the baseline ring as a three-sided square.
  const auto points = load_recorded_depth_cluster("actual_ring_t141_885.txt");
  ASSERT_EQ(points.size(), 2064U);
  const auto config = rectangular_course_prior();
  const Eigen::Vector3d baseline_center(-0.053593059208567523,
                                      0.14118914896889936,
                                      0.87776546701181424);
  const auto raw_ring = estimate_circular_ring(
      points, config.min_ring_points, config.min_ring_radius_m,
      config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
      config.max_ring_radial_rms_m, config.min_ring_angular_coverage,
      config.max_ring_kurtosis);
  ASSERT_TRUE(raw_ring.has_value());
  EXPECT_NEAR((raw_ring->center - baseline_center).norm(), 0.0, 1e-9);
  EXPECT_NEAR(raw_ring->radius, 0.6535537065594148, 1e-9);
  EXPECT_NEAR(raw_ring->radial_rms, 0.07259782901506244, 1e-9);

  // Both the circle-only channel and normal shared-channel arbitration must
  // preserve this actual ring, not demote it to an unusable square partial.
  const auto ring = detect_circular_ring(points, config);
  EXPECT_TRUE(ring.has_value());
  std::vector<Obstacle> hypotheses;
  for (const auto &detector : detector_registry()) {
    if (const auto obstacle = detector.detect(points, config))
      hypotheses.push_back(*obstacle);
  }
  const auto selected = arbitrate_cluster_hypotheses(hypotheses);
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(selected->kind, ObstacleKind::CircularRing);
  EXPECT_FALSE(selected->partial);
  EXPECT_NEAR((selected->center - baseline_center).norm(), 0.0, 1e-9);
  EXPECT_TRUE(is_guidance_eligible(*selected, 0.30));
}

TEST(ObsDetector, RecordedCompleteFirstFrameHasUsableFourSideGeometry) {
  // Synchronized IR shows all four bars, but extreme corner/support depth
  // pushes the old bounding edge away from the actual upper crossbar.
  const auto points = load_recorded_depth_cluster("first_gate_20260903_1353_t3p31.txt");
  ASSERT_EQ(points.size(), 2215U);
  const auto square = detect_square_frame(points, rectangular_course_prior());
  ASSERT_TRUE(square.has_value());
  EXPECT_FALSE(square->partial);
  EXPECT_TRUE(is_guidance_eligible(*square, 0.30));
  // Independent broad aperture bounds from the IR opening and calibrated
  // depth; do not accept the supporting legs as a shifted aperture.
  EXPECT_NEAR(square->center.x(), 0.0, 0.10);
  EXPECT_NEAR(square->center.y(), 0.04, 0.10);
  EXPECT_NEAR(square->center.z(), 1.04, 0.05);
}

TEST(ObsDetector, CornerExtensionsCannotTurnSolidPanelIntoAnAperture) {
  std::vector<Eigen::Vector3d> points;
  for (int ix = 0; ix <= 100; ++ix)
    for (int iy = 0; iy <= 65; ++iy)
      points.emplace_back(-1.0 + ix * .02, -.65 + iy * .02, 2.0);
  for (int ix = 0; ix <= 4; ++ix)
    for (int iy = 0; iy <= 15; ++iy) {
      points.emplace_back(1.0 - ix * .02, .65 + iy * .02, 2.0);
      points.emplace_back(-1.0 + ix * .02, .65 + iy * .02, 2.0);
    }
  const auto square = detect_square_frame(points, rectangular_course_prior());
  if (square) {
    EXPECT_TRUE(square->partial);
    EXPECT_FALSE(is_guidance_eligible(*square, 0.30));
  }
}

TEST(ObsDetector, RecordedCompleteFrameExcludesPostsBeyondBothCrossbars) {
  for (const auto *file : {"first_frame_poles_20260907_1788757211.txt",
                           "first_frame_poles_20260907_1788757215.txt"}) {
    SCOPED_TRACE(file);
    const auto points = load_recorded_depth_cluster(file);
    ASSERT_GT(points.size(), 500U);
    const auto square = detect_square_frame(points, rectangular_course_prior());
    ASSERT_TRUE(square.has_value());
    EXPECT_FALSE(square->partial);
    EXPECT_TRUE(is_guidance_eligible(*square, 0.30));
    // Both crossbars are visible in synchronized IR. Independent diagnostic
    // crops gave an outer width near 1.6 m and height near 1.02 m; the full
    // cloud includes rods beyond the crossbars and must recover the same gate.
    EXPECT_NEAR(square->width, 1.60, 0.10);
    EXPECT_NEAR(square->height, 1.02, 0.10);
    EXPECT_NEAR(square->center.x(), 0.0, 0.10);
    EXPECT_NEAR(square->center.z(), 1.46, 0.08);
  }
}

TEST(ObsDetector, RecoveredThickFrameReportsOuterDimensionsNotBarSpacing) {
  std::vector<Eigen::Vector3d> points;
  for (int ix = 0; ix <= 100; ++ix)
    for (int iy = 0; iy <= 65; ++iy) {
      const double x = -1.0 + ix * .02, y = -.65 + iy * .02;
      if (std::abs(x) > .65 || std::abs(y) > .37)
        points.emplace_back(x, y, 2.0);
    }
  for (int ix = 0; ix <= 4; ++ix)
    for (int iy = 0; iy <= 10; ++iy) {
      points.emplace_back(1.0 - ix * .02, .65 + iy * .02, 2.0);
      points.emplace_back(-1.0 + ix * .02, .65 + iy * .02, 2.0);
    }
  const auto square = detect_square_frame(points, rectangular_course_prior());
  ASSERT_TRUE(square.has_value());
  ASSERT_FALSE(square->partial);
  EXPECT_NEAR(square->width, 2.0, 0.08);
  EXPECT_NEAR(square->height, 1.3, 0.08);
  EXPECT_NEAR(square->center.norm(), 2.0, 0.01);
}

TEST(ObsDetector, ExtendedPostsKeepFourMeasuredBarsUnderRotation) {
  for (double extension : {.10, .20, .25}) {
    for (double roll : {0.0, .35, 1.2}) {
      SCOPED_TRACE(extension);
      SCOPED_TRACE(roll);
      const Eigen::Matrix3d rotation =
          (Eigen::AngleAxisd(.20, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitZ())).toRotationMatrix();
      const Eigen::Vector3d center(.1, -.12, 2.0);
      for (bool upper_bar : {true, false}) {
        std::vector<Eigen::Vector3d> points;
        for (int ix = -40; ix <= 40; ++ix) {
          const double x = ix * .02;
          for (int iy = -50; iy <= 50; ++iy) {
            const double y = iy * .02;
            const bool post = std::abs(x) >= .74 && std::abs(y) <= .5 + extension;
            const bool bar = (y >= .40 && y <= .5) ||
                             (upper_bar && y >= -.5 && y <= -.40);
            if (post || bar)
              points.push_back(center + rotation * Eigen::Vector3d(x, y, 0.0));
          }
        }
        const auto square = detect_square_frame(points, rectangular_course_prior());
        if (upper_bar) {
          ASSERT_TRUE(square.has_value());
          EXPECT_FALSE(square->partial);
          EXPECT_TRUE(is_guidance_eligible(*square, .30));
          EXPECT_NEAR((square->center - center).norm(), 0.0, .04);
          EXPECT_NEAR(square->width, 1.6, .08);
          EXPECT_NEAR(square->height, 1.0, .08);
        } else if (square) {
          EXPECT_TRUE(square->partial) << "Post extensions do not supply the missing bar";
        }
      }
    }
  }
}

TEST(ObsDetector, RecoveredOuterDimensionsKeepOriginalAspectLimit) {
  std::vector<Eigen::Vector3d> points;
  for (int ix = 0; ix <= 120; ++ix)
    for (int iy = 0; iy <= 55; ++iy) {
      const double x = -1.2 + ix * .02, y = -.55 + iy * .02;
      if (std::abs(x) > .60 || std::abs(y) > .35)
        points.emplace_back(x, y, 2.0);
    }
  for (int ix = 0; ix <= 4; ++ix)
    for (int iy = 0; iy <= 15; ++iy) {
      points.emplace_back(1.2 - ix * .02, .55 + iy * .02, 2.0);
      points.emplace_back(-1.2 + ix * .02, .55 + iy * .02, 2.0);
    }
  const auto square = detect_square_frame(points, rectangular_course_prior());
  if (square) {
    EXPECT_TRUE(square->partial);
    EXPECT_FALSE(is_guidance_eligible(*square, 0.30));
  }
}

TEST(ObsDetector, RecordedFirstSquareCannotPublishTraversableRingOrFullFrame) {
  const auto config = rectangular_course_prior();
  const std::pair<const char *, std::size_t> frames[] = {
      {"actual_square_t03_8.txt", 1610U},
      {"actual_square_t18_3.txt", 1746U}};
  for (const auto &frame : frames) {
    SCOPED_TRACE(frame.first);
    const auto points = load_recorded_depth_cluster(frame.first);
    ASSERT_EQ(points.size(), frame.second);
    // These real three-sided square clusters passed the original ring fit;
    // keeping this check ensures the negatives exercise the ambiguity.
    ASSERT_TRUE(estimate_circular_ring(
        points, config.min_ring_points, config.min_ring_radius_m,
        config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
        config.max_ring_radial_rms_m, config.min_ring_angular_coverage,
        config.max_ring_kurtosis).has_value());
    EXPECT_FALSE(estimate_square_frame(
        points, config.min_frame_size_m, config.max_frame_size_m,
        config.min_frame_score, config.max_plane_rms_m).has_value());
    EXPECT_FALSE(detect_circular_ring(points, config).has_value());

    std::vector<Obstacle> hypotheses;
    for (const auto &detector : detector_registry()) {
      if (const auto obstacle = detector.detect(points, config))
        hypotheses.push_back(*obstacle);
    }
    const auto selected = arbitrate_cluster_hypotheses(hypotheses);
    if (selected) {
      EXPECT_EQ(selected->kind, ObstacleKind::SquareFrame);
      EXPECT_TRUE(selected->partial);
      EXPECT_FALSE(is_guidance_eligible(*selected, 0.30));
      ObsTargetLock lock;
      EXPECT_FALSE(lock.select_target({*selected}).has_value());
      Obstacle confirmed = *selected;
      confirmed.partial = false;
      confirmed.guidance_confidence = 1.0;
      lock.observe(confirmed, true);
      EXPECT_FALSE(lock.select_target({*selected}).has_value())
          << "An existing confirmed target must not make an unlocated aperture usable";
    }
  }
}

TEST(ObsDetector, WithoutSquarePriorCircleFitBehaviorIsUnchanged) {
  // Deliberately preserve the existing circle-only interpretation when the
  // caller has supplied no rectangular-course dimensions to disambiguate it.
  const auto points = thick_three_sided_course_frame(1.6, 1.0);
  const DetectorConfig config;
  ASSERT_DOUBLE_EQ(config.expected_opening_width_m, 0.0);
  ASSERT_DOUBLE_EQ(config.expected_opening_height_m, 0.0);
  const auto raw_ring = estimate_circular_ring(
      points, config.min_ring_points, config.min_ring_radius_m,
      config.max_ring_radius_m, config.min_ring_score, config.max_plane_rms_m,
      config.max_ring_radial_rms_m, config.min_ring_angular_coverage,
      config.max_ring_kurtosis);
  ASSERT_TRUE(raw_ring.has_value());
  const auto ring = detect_circular_ring(points, config);
  ASSERT_TRUE(ring.has_value());
  EXPECT_EQ(ring->kind, ObstacleKind::CircularRing);
  EXPECT_NEAR(ring->radius, raw_ring->radius, 1e-9);
  EXPECT_NEAR((ring->center - raw_ring->center).norm(), 0.0, 1e-9);
}

TEST(ObsDetector, CrossbarAndDownwardPostsCannotAcquireAFullGate) {
  // A lower gate crossbar and its support legs bound a 1.6 x 1.0 m region,
  // but there is no bottom crossbar: the region below the bar is not a gate
  // aperture. Its bounding dimensions still satisfy the course priors.
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 160; ++i) {
    const double x = -0.8 + 1.6 * i / 160.0;
    points.emplace_back(x, -0.5, 2.0);
  }
  for (int i = 0; i <= 100; ++i) {
    const double y = -0.5 + 1.0 * i / 100.0;
    points.emplace_back(-0.8, y, 2.0);
    points.emplace_back(0.8, y, 2.0);
  }

  DetectorConfig config;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.10;
  config.min_frame_score = 0.18;

  const auto obstacle = detect_square_frame(points, config);
  if (obstacle) {
    EXPECT_TRUE(obstacle->partial)
        << "Three visible sides do not establish a complete gate aperture";
    ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18, false}};
    EXPECT_FALSE(lock.select_target({*obstacle}).has_value())
        << "Support geometry must not acquire a new gate target";
  }
}

TEST(ObsDetector, FourSidedRectangleCanAcquireAFullGate) {
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 160; ++i) {
    const double x = -0.8 + 1.6 * i / 160.0;
    points.emplace_back(x, -0.5, 2.0);
    points.emplace_back(x, 0.5, 2.0);
  }
  for (int i = 0; i <= 100; ++i) {
    const double y = -0.5 + 1.0 * i / 100.0;
    points.emplace_back(-0.8, y, 2.0);
    points.emplace_back(0.8, y, 2.0);
  }

  DetectorConfig config;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.10;
  config.min_frame_score = 0.18;

  const auto obstacle = detect_square_frame(points, config);
  ASSERT_TRUE(obstacle.has_value());
  EXPECT_FALSE(obstacle->partial);
  EXPECT_NEAR(obstacle->center.x(), 0.0, 0.02);
  EXPECT_NEAR(obstacle->center.y(), 0.0, 0.02);
  EXPECT_NEAR(obstacle->center.z(), 2.0, 1e-6);
  ObsTargetLock lock{TargetLockConfig{0.35, 0.75, 0.35, 0.18, false}};
  EXPECT_TRUE(lock.select_target({*obstacle}).has_value());
}

TEST(ObsDetector, PartialSquareRecoversOpeningCenterFromCrossbarAndTwoPosts) {
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 80; ++i) {
    const double x = -0.6 + 1.2 * i / 80.0;
    points.emplace_back(x, -0.35, 2.0);
  }
  for (int i = 0; i <= 40; ++i) {
    const double y = -0.35 + 0.35 * i / 40.0;
    points.emplace_back(-0.6, y, 2.0);
    points.emplace_back(0.6, y, 2.0);
  }

  const auto estimate =
      estimate_partial_square_frame(points, 1.2, 0.7, 0.08, 0.20, 0.60);
  ASSERT_TRUE(estimate.has_value());
  EXPECT_TRUE(estimate->partial);
  EXPECT_GE(estimate->width, 1.2);
  EXPECT_GE(estimate->height, 0.7);
  EXPECT_NEAR(estimate->center.x(), 0.0, 0.08);
  EXPECT_NEAR(estimate->center.y(), 0.0, 0.08);
  EXPECT_NEAR(estimate->center.z(), 2.0, 1e-6);
  EXPECT_GT(estimate->frame_score, 0.30);
}


TEST(ObsDetector, DetectorFallsBackToPartialSquareGeometry) {
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i <= 80; ++i) {
    const double x = -0.6 + 1.2 * i / 80.0;
    points.emplace_back(x, -0.35, 2.0);
  }
  for (int i = 0; i <= 40; ++i) {
    const double y = -0.35 + 0.35 * i / 40.0;
    points.emplace_back(-0.6, y, 2.0);
    points.emplace_back(0.6, y, 2.0);
  }

  DetectorConfig config;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.10;
  config.min_partial_frame_post_length_m = 0.20;
  config.min_partial_frame_crossbar_coverage = 0.60;

  const auto obstacle = detect_square_frame(points, config);
  ASSERT_TRUE(obstacle.has_value());
  EXPECT_EQ(obstacle->kind, ObstacleKind::SquareFrame);
  EXPECT_TRUE(obstacle->partial);
  EXPECT_GT(obstacle->quality, 0.30);
}

} // namespace
} // namespace racing_perception_cpp
