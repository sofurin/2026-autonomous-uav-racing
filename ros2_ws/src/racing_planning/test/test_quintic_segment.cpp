#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

#include "racing_planning/quintic_segment.hpp"

namespace racing_planning
{
namespace
{

TEST(QuinticSegment, MatchesPositionVelocityAndAccelerationAtBothEnds)
{
  const TrajectoryState start{
    {1.0, -2.0, 0.5}, {0.4, -0.2, 0.1}, {0.05, 0.0, -0.05}};
  const TrajectoryState finish{
    {4.0, 1.0, -0.5}, {1.2, 0.3, 0.0}, {0.0, -0.1, 0.05}};
  const QuinticSegment segment{start, finish, 2.5};

  const auto first = segment.sample(0.0);
  const auto last = segment.sample(2.5);

  for (std::size_t axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(first.position[axis], start.position[axis], 1e-10);
    EXPECT_NEAR(first.velocity[axis], start.velocity[axis], 1e-10);
    EXPECT_NEAR(first.acceleration[axis], start.acceleration[axis], 1e-10);
    EXPECT_NEAR(last.position[axis], finish.position[axis], 1e-9);
    EXPECT_NEAR(last.velocity[axis], finish.velocity[axis], 1e-9);
    EXPECT_NEAR(last.acceleration[axis], finish.acceleration[axis], 1e-9);
  }
}

TEST(QuinticSegment, PreservesNonzeroForwardVelocityThroughGateEndpoint)
{
  const TrajectoryState start{{0.0, 0.0, -1.0}, {0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  const TrajectoryState finish{{2.0, 0.0, -1.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  const QuinticSegment segment{start, finish, 1.5};

  const auto last = segment.sample(segment.duration());

  EXPECT_NEAR(last.velocity[0], 1.0, 1e-9);
  EXPECT_NEAR(last.velocity[1], 0.0, 1e-9);
  EXPECT_NEAR(last.velocity[2], 0.0, 1e-9);
}

TEST(QuinticSegment, ClampsSamplesToSegmentTimeRange)
{
  const TrajectoryState start{{0.0, 1.0, 2.0}, {}, {}};
  const TrajectoryState finish{{3.0, 4.0, 5.0}, {}, {}};
  const QuinticSegment segment{start, finish, 2.0};

  EXPECT_EQ(segment.sample(-1.0).position, start.position);
  EXPECT_NEAR(segment.sample(9.0).position[0], finish.position[0], 1e-9);
}

TEST(QuinticSegment, RejectsNonpositiveOrNonfiniteDuration)
{
  const TrajectoryState state{};
  EXPECT_THROW(QuinticSegment(state, state, 0.0), std::invalid_argument);
  EXPECT_THROW(
    QuinticSegment(state, state, std::numeric_limits<double>::infinity()),
    std::invalid_argument);
}

}  // namespace
}  // namespace racing_planning
