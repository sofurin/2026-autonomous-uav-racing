#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "racing_perception_cpp/passage_freshness.hpp"

namespace racing_perception_cpp {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInfinity = std::numeric_limits<double>::infinity();

TEST(PassageFreshness, RequiresAnEpochAndAnAcceptedFrame) {
  PassageFreshnessGuard guard(0.5);
  EXPECT_TRUE(guard.expired(10.0));
  EXPECT_FALSE(guard.accept_frame(100.0, 10.0));
  EXPECT_TRUE(guard.set_epoch(0, 100.0));
  EXPECT_TRUE(guard.expired(10.0));
  // A rejected pre-epoch frame must not consume the source stamp.
  EXPECT_TRUE(guard.accept_frame(100.0, 10.0));
  EXPECT_FALSE(guard.expired(10.0));
}

TEST(PassageFreshness, UsesReceiveAgeAndIncludesTheExactTimeoutBoundary) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 100.0));
  ASSERT_TRUE(guard.accept_frame(100.0, 10.0));
  EXPECT_FALSE(guard.expired(10.5));
  EXPECT_TRUE(guard.expired(10.5001));
  EXPECT_TRUE(guard.expired(9.999));
  EXPECT_TRUE(guard.expired(kNaN));
  EXPECT_TRUE(guard.expired(kInfinity));
  EXPECT_TRUE(guard.expired(-kInfinity));
  EXPECT_TRUE(guard.expired(-1.0));
  // Expiry queries are observations, not mutations of the accepted timestamp.
  EXPECT_FALSE(guard.expired(10.25));
}

TEST(PassageFreshness, RepeatedEpochDoesNotRefreshValidityOrChangeItsBoundary) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(7, 100.0));
  ASSERT_TRUE(guard.accept_frame(100.0, 10.0));
  EXPECT_FALSE(guard.set_epoch(7, 1000.0));
  EXPECT_FALSE(guard.expired(10.5));
  EXPECT_TRUE(guard.expired(10.6));
  // The ignored new boundary must not prevent a fresh frame in the same epoch.
  EXPECT_TRUE(guard.accept_frame(101.0, 11.0));
  guard.invalidate();
  EXPECT_FALSE(guard.set_epoch(7, 0.0));
  EXPECT_TRUE(guard.expired(11.0));
}

TEST(PassageFreshness, NewEpochInvalidatesImmediatelyAndRejectsDelayedOldFrames) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 100.0));
  ASSERT_TRUE(guard.accept_frame(101.0, 10.0));
  EXPECT_TRUE(guard.set_epoch(2, 105.0));
  EXPECT_TRUE(guard.expired(10.0));
  EXPECT_FALSE(guard.accept_frame(104.0, 10.1));
  EXPECT_FALSE(guard.accept_frame(105.0, 9.0));
  EXPECT_TRUE(guard.expired(10.1));
  // Source equality with the new epoch boundary is valid. Receive time may tie.
  EXPECT_TRUE(guard.accept_frame(105.0, 10.0));
  EXPECT_FALSE(guard.expired(10.5));
}

TEST(PassageFreshness, EpochChangesPreserveTheGlobalAcceptedSourceOrder) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 100.0));
  ASSERT_TRUE(guard.accept_frame(200.0, 10.0));
  ASSERT_TRUE(guard.set_epoch(2, 150.0));
  EXPECT_FALSE(guard.accept_frame(199.0, 10.1));
  EXPECT_FALSE(guard.accept_frame(200.0, 10.1));
  EXPECT_TRUE(guard.expired(10.1));
  EXPECT_TRUE(guard.accept_frame(201.0, 10.1));
}

TEST(PassageFreshness, AClockRollbackCannotLowerAnEarlierEpochBoundary) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 200.0));
  ASSERT_TRUE(guard.set_epoch(2, 100.0));
  EXPECT_FALSE(guard.accept_frame(150.0, 1.0));
  EXPECT_TRUE(guard.accept_frame(200.0, 1.0));
}

TEST(PassageFreshness, DuplicateAndOutOfOrderFramesCannotRefreshTheTimeout) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 100.0));
  ASSERT_TRUE(guard.accept_frame(101.0, 10.0));
  EXPECT_FALSE(guard.accept_frame(101.0, 10.4));
  EXPECT_FALSE(guard.accept_frame(100.5, 10.45));
  EXPECT_TRUE(guard.expired(10.6));
  EXPECT_TRUE(guard.accept_frame(102.0, 10.6));
  EXPECT_FALSE(guard.expired(11.1));
}

TEST(PassageFreshness, RejectedInputsDoNotConsumeSourceOrReceiveOrdering) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 100.0));
  // A delayed pre-epoch observation must not advance the receive-time floor.
  EXPECT_FALSE(guard.accept_frame(99.0, 1000.0));
  ASSERT_TRUE(guard.accept_frame(100.0, 10.0));
  EXPECT_FALSE(guard.accept_frame(101.0, 9.0));
  EXPECT_TRUE(guard.accept_frame(101.0, 10.0));
  EXPECT_FALSE(guard.accept_frame(102.0, kNaN));
  EXPECT_TRUE(guard.accept_frame(102.0, 10.0));
  EXPECT_FALSE(guard.accept_frame(100.0, 1000.0));
  EXPECT_TRUE(guard.accept_frame(103.0, 10.0));
}

TEST(PassageFreshness, NonFiniteAndNonPositiveSourceFramesNeverBecomeValid) {
  for (double stamp : {-1.0, 0.0, kNaN, kInfinity, -kInfinity}) {
    SCOPED_TRACE(stamp);
    PassageFreshnessGuard guard(0.5);
    ASSERT_TRUE(guard.set_epoch(1, 0.0));
    EXPECT_FALSE(guard.accept_frame(stamp, 0.0));
    EXPECT_TRUE(guard.expired(0.0));
    ASSERT_TRUE(guard.accept_frame(1.0, 0.0));
    EXPECT_FALSE(guard.accept_frame(stamp, 0.4));
    EXPECT_TRUE(guard.expired(0.6));
  }
}

TEST(PassageFreshness, InvalidReceiveTimesNeverRefreshOrConsumeAFrame) {
  for (double receive : {-1.0, kNaN, kInfinity, -kInfinity}) {
    SCOPED_TRACE(receive);
    PassageFreshnessGuard guard(0.5);
    ASSERT_TRUE(guard.set_epoch(1, 0.0));
    ASSERT_TRUE(guard.accept_frame(1.0, 0.0));
    EXPECT_FALSE(guard.accept_frame(2.0, receive));
    EXPECT_TRUE(guard.expired(0.6));
    EXPECT_TRUE(guard.accept_frame(2.0, 0.6));
  }
}

TEST(PassageFreshness, InvalidateRetainsEpochSourceAndReceiveBoundaries) {
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 100.0));
  ASSERT_TRUE(guard.accept_frame(110.0, 10.0));
  guard.invalidate();
  guard.invalidate();
  EXPECT_TRUE(guard.expired(10.0));
  EXPECT_FALSE(guard.accept_frame(99.0, 11.0));
  EXPECT_FALSE(guard.accept_frame(109.0, 11.0));
  EXPECT_FALSE(guard.accept_frame(110.0, 11.0));
  EXPECT_FALSE(guard.accept_frame(111.0, 9.0));
  EXPECT_TRUE(guard.expired(10.0));
  EXPECT_TRUE(guard.accept_frame(111.0, 10.0));
  EXPECT_FALSE(guard.expired(10.5));
}

TEST(PassageFreshness, InvalidConfigurationThrowsWithoutChangingAnActiveEpoch) {
  for (double timeout : {-1.0, 0.0, kNaN, kInfinity, -kInfinity}) {
    EXPECT_THROW({ PassageFreshnessGuard invalid(timeout); }, std::invalid_argument);
  }
  PassageFreshnessGuard guard(0.5);
  ASSERT_TRUE(guard.set_epoch(1, 100.0));
  ASSERT_TRUE(guard.accept_frame(101.0, 10.0));
  for (double boundary : {-1.0, kNaN, kInfinity, -kInfinity}) {
    EXPECT_THROW(guard.set_epoch(1, boundary), std::invalid_argument);
    EXPECT_THROW(guard.set_epoch(2, boundary), std::invalid_argument);
    EXPECT_FALSE(guard.expired(10.0));
  }
  EXPECT_FALSE(guard.set_epoch(1, 100.0));
  EXPECT_TRUE(guard.accept_frame(102.0, 10.1));
}

} // namespace
} // namespace racing_perception_cpp
