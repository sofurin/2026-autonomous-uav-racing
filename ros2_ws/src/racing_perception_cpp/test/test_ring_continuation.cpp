#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/obs_guidance.hpp"
#include "racing_perception_cpp/obs_tracker.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>

namespace racing_perception_cpp {
namespace {

Obstacle prior_circle() {
  Obstacle ring;
  ring.kind = ObstacleKind::CircularRing;
  ring.center = Eigen::Vector3d(0.0, 0.0, 2.0);
  ring.normal = Eigen::Vector3d(0.0, 0.0, -1.0);
  ring.radius = 0.61;
  ring.plane_rms = 0.012;
  ring.quality = 0.64;
  ring.cluster_size = 427;
  return ring;
}

Obstacle raw_circle() {
  Obstacle ring = prior_circle();
  ring.center = Eigen::Vector3d(0.04, -0.02, 1.94);
  ring.normal = Eigen::Vector3d(0.02, -0.01, -1.0).normalized();
  return ring;
}

Obstacle winning_square() {
  Obstacle square;
  square.kind = ObstacleKind::SquareFrame;
  square.center = Eigen::Vector3d(0.02, 0.01, 1.99);
  square.normal = Eigen::Vector3d(0.0, 0.0, -1.0);
  square.width = 1.6;
  square.height = 1.1;
  square.plane_rms = 0.021;
  square.quality = 0.91;
  square.guidance_confidence = 0.95;
  square.cluster_size = 427;
  return square;
}

void expect_original_obstacle(const Obstacle &actual, const Obstacle &raw) {
  EXPECT_EQ(actual.kind, raw.kind);
  EXPECT_EQ(actual.partial, raw.partial);
  EXPECT_EQ(actual.cluster_size, raw.cluster_size);
  for (int axis = 0; axis < 3; ++axis) {
    EXPECT_DOUBLE_EQ(actual.center[axis], raw.center[axis]);
    EXPECT_DOUBLE_EQ(actual.normal[axis], raw.normal[axis]);
    EXPECT_DOUBLE_EQ(actual.axis_x[axis], raw.axis_x[axis]);
  }
  EXPECT_DOUBLE_EQ(actual.width, raw.width);
  EXPECT_DOUBLE_EQ(actual.height, raw.height);
  EXPECT_DOUBLE_EQ(actual.radius, raw.radius);
  EXPECT_DOUBLE_EQ(actual.plane_rms, raw.plane_rms);
  EXPECT_DOUBLE_EQ(actual.quality, raw.quality);
  if (std::isnan(raw.guidance_confidence))
    EXPECT_TRUE(std::isnan(actual.guidance_confidence));
  else
    EXPECT_DOUBLE_EQ(actual.guidance_confidence, raw.guidance_confidence);
}

TEST(RingContinuation, FreshOrProvisionalCircleCannotAcquireCompatibilityRing) {
  for (const bool provisional : {false, true}) {
    SCOPED_TRACE(provisional ? "provisional circle" : "fresh lock");
    ObsTargetLock lock;
    if (provisional)
      lock.observe(prior_circle(), false);
    ASSERT_FALSE(lock.locked_kind().has_value());

    const auto square = winning_square();
    const auto candidates =
        target_tracking_obstacles({square}, {raw_circle()}, lock);

    ASSERT_EQ(candidates.size(), 1U);
    expect_original_obstacle(candidates.front(), square);
  }
}

TEST(RingContinuation, ConfirmedSquareDoesNotGainCompatibilityCircle) {
  const auto square = winning_square();
  ObsTargetLock lock;
  lock.observe(square, true);

  const auto candidates =
      target_tracking_obstacles({square}, {raw_circle()}, lock);

  ASSERT_EQ(candidates.size(), 1U);
  expect_original_obstacle(candidates.front(), square);
  EXPECT_EQ(lock.locked_kind(), ObstacleKind::SquareFrame);
}

TEST(RingContinuation, ConfirmedCircleKeepsRawFieldsAndAcceptedGuidance) {
  ObsTargetLock lock;
  ObsCenterTracker tracker;
  const auto prior = prior_circle();
  for (int frame = 0; frame < 3; ++frame) {
    const auto track = tracker.update(prior.center, 0.1 * frame);
    lock.observe(prior, track.confirmed);
  }
  ASSERT_TRUE(lock.locked());

  const auto square = winning_square();
  const auto ring = raw_circle();
  const std::vector<Obstacle> detections{square};
  ASSERT_FALSE(lock.select_target(detections).has_value())
      << "The typed Square winner alone hides the existing Circle identity";

  const auto candidates = target_tracking_obstacles(detections, {ring}, lock);
  const auto selected = lock.select_target(candidates);

  ASSERT_EQ(detections.size(), 1U);
  expect_original_obstacle(detections.front(), square);
  ASSERT_EQ(candidates.size(), 2U);
  ASSERT_TRUE(selected.has_value());
  EXPECT_FALSE(selected->restart_confirmation);
  const auto &continued = candidates.at(selected->index);
  expect_original_obstacle(continued, ring);
  const auto track = tracker.update(continued.center, 0.3);
  EXPECT_TRUE(track.observation_accepted);
  EXPECT_TRUE(track.confirmed);
  EXPECT_EQ(track.confirmations, 4);
  const auto publication = observation_validity(
      true, track.confirmed && track.observation_accepted,
      is_guidance_eligible(continued, 0.30));
  EXPECT_TRUE(publication.valid);
  EXPECT_TRUE(publication.guidance_valid);
  EXPECT_EQ(lock.locked_kind(), ObstacleKind::CircularRing);
}

TEST(RingContinuation, NeighborOutsideAnyAssociationAxisIsNotAdded) {
  ObsTargetLock lock;
  const auto prior = prior_circle();
  lock.observe(prior, true);
  const std::array<double, 3> outside_jump{{0.36, 0.76, 0.36}};
  for (int axis = 0; axis < 3; ++axis) {
    SCOPED_TRACE(axis);
    auto neighbor = prior;
    neighbor.center[axis] += outside_jump[axis];

    const auto candidates =
        target_tracking_obstacles({winning_square()}, {neighbor}, lock);

    ASSERT_EQ(candidates.size(), 1U);
    EXPECT_FALSE(lock.select_target(candidates).has_value());
  }
}

TEST(RingContinuation, TimeoutKeepsNearIdentityButRejectsFarFallback) {
  ObsTargetLock lock;
  ObsCenterTracker tracker;
  const auto prior = prior_circle();
  for (int frame = 0; frame < 3; ++frame) {
    const auto track = tracker.update(prior.center, 0.1 * frame);
    lock.observe(prior, track.confirmed);
  }
  ASSERT_TRUE(tracker.miss(1.0));
  lock.release_tracking_reference();
  ASSERT_FALSE(lock.locked());
  ASSERT_EQ(lock.locked_kind(), ObstacleKind::CircularRing);

  const auto near = target_tracking_obstacles(
      {winning_square()}, {raw_circle()}, lock);
  ASSERT_EQ(near.size(), 2U);
  const auto resumed = lock.select_target(near);
  ASSERT_TRUE(resumed.has_value());
  EXPECT_FALSE(resumed->restart_confirmation);
  expect_original_obstacle(near.at(resumed->index), raw_circle());
  const auto fresh = tracker.update(near.at(resumed->index).center, 1.1);
  EXPECT_EQ(fresh.confirmations, 1);
  EXPECT_FALSE(fresh.confirmed);  // Continuation does not waive re-confirmation.
  lock.observe(near.at(resumed->index), fresh.confirmed);

  auto far_ring = raw_circle();
  far_ring.center.z() = 3.0;
  const auto fallback = lock.select_target({far_ring});
  ASSERT_TRUE(fallback.has_value());
  ASSERT_TRUE(fallback->restart_confirmation);
  const auto far = target_tracking_obstacles(
      {winning_square()}, {far_ring}, lock);
  ASSERT_EQ(far.size(), 1U)
      << "A fallback starts a new lifecycle, not a Circle continuation";
  EXPECT_FALSE(lock.select_target(far).has_value());
}

TEST(RingContinuation, EpochResetDropsCompatibilityCandidate) {
  ObsTargetLock lock;
  lock.observe(prior_circle(), true);
  ASSERT_EQ(target_tracking_obstacles(
                {winning_square()}, {raw_circle()}, lock).size(),
            2U);

  lock.reset();
  const auto candidates = target_tracking_obstacles(
      {winning_square()}, {raw_circle()}, lock);

  ASSERT_FALSE(lock.locked_kind().has_value());
  ASSERT_EQ(candidates.size(), 1U);
  EXPECT_EQ(candidates.front().kind, ObstacleKind::SquareFrame);
  EXPECT_TRUE(std::none_of(candidates.begin(), candidates.end(),
                           [](const auto &candidate) {
    return candidate.kind == ObstacleKind::CircularRing;
  })) << "An expected-Circle filter in a new epoch must not expose this ring";
}

TEST(RingContinuation, MultiGateOrderingCannotAdvanceConfirmedCircleIdentity) {
  ObsTargetLock lock;
  lock.observe(prior_circle(), true);
  auto rectangle = winning_square();
  rectangle.center.z() = 1.3;
  auto side_circle = prior_circle();
  side_circle.center = Eigen::Vector3d(0.9, 0.0, 1.6);
  side_circle.quality = 0.99;
  const std::array<Obstacle, 3> gates{
      {rectangle, winning_square(), side_circle}};
  std::array<int, 3> order{{0, 1, 2}};

  do {
    SCOPED_TRACE(::testing::Message()
                 << order[0] << ',' << order[1] << ',' << order[2]);
    const std::vector<Obstacle> detections{
        gates[order[0]], gates[order[1]], gates[order[2]]};
    for (const bool neighbor_first : {false, true}) {
      const std::vector<Obstacle> continuations = neighbor_first
          ? std::vector<Obstacle>{side_circle, raw_circle()}
          : std::vector<Obstacle>{raw_circle(), side_circle};
      const auto candidates =
          target_tracking_obstacles(detections, continuations, lock);
      ASSERT_EQ(candidates.size(), detections.size() + 1U);
      for (size_t i = 0; i < detections.size(); ++i)
        expect_original_obstacle(candidates[i], detections[i]);
      const auto selected = lock.select_target(candidates);
      ASSERT_TRUE(selected.has_value());
      EXPECT_FALSE(selected->restart_confirmation);
      expect_original_obstacle(candidates.at(selected->index), raw_circle());
    }
  } while (std::next_permutation(order.begin(), order.end()));
}

} // namespace
} // namespace racing_perception_cpp
