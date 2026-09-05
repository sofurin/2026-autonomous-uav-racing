#include "racing_planning_ros/mission_preview_scope.hpp"
#include <gtest/gtest.h>
#include <limits>

using racing_planning_ros::MissionPreviewScope;

TEST(MissionPreviewScope, WaitsForEpochAndDoesNotReuseEarlierImages)
{
  MissionPreviewScope scope(100);
  EXPECT_FALSE(scope.admits(10, 10));
  EXPECT_TRUE(scope.observe_epoch(0, 20));
  EXPECT_EQ(scope.source_instance(), 101U);
  EXPECT_FALSE(scope.admits(19, 21));
  EXPECT_TRUE(scope.admits(20, 21));
  EXPECT_FALSE(scope.admits(22, 21));
}

TEST(MissionPreviewScope, RepeatedEpochPreservesScopeButChangesAndRestartsWithdrawIt)
{
  MissionPreviewScope scope(100);
  ASSERT_TRUE(scope.observe_epoch(0, 20));
  EXPECT_FALSE(scope.observe_epoch(0, 21));
  EXPECT_EQ(scope.source_instance(), 101U);
  EXPECT_EQ(scope.source_floor_ns(), 20);
  EXPECT_TRUE(scope.observe_epoch(1, 30));
  EXPECT_EQ(scope.source_instance(), 102U);
  EXPECT_FALSE(scope.admits(29, 30));
  EXPECT_TRUE(scope.restart(40));
  EXPECT_EQ(scope.source_instance(), 103U);
  EXPECT_FALSE(scope.admits(39, 40));
  EXPECT_TRUE(scope.admits(40, 40));
}

TEST(MissionPreviewScope, ClockRegressionCannotReuseMonotonicEpoch)
{
  MissionPreviewScope scope(100);
  ASSERT_TRUE(scope.observe_epoch(4, 30));
  EXPECT_TRUE(scope.observe_time(29));
  EXPECT_EQ(scope.status(), MissionPreviewScope::Status::ClockInvalid);
  EXPECT_FALSE(scope.admits(31, 31));
  EXPECT_FALSE(scope.observe_epoch(5, 40));
  EXPECT_FALSE(scope.restart(50));
  EXPECT_EQ(scope.source_instance(), 0U);
}

TEST(MissionPreviewScope, SourceNamespaceNeverWrapsAndInitialTakeoffStillWaitsForEpoch)
{
  MissionPreviewScope scope(std::numeric_limits<uint64_t>::max() - 1);
  EXPECT_FALSE(scope.restart(10));
  EXPECT_FALSE(scope.admits(10, 10));
  ASSERT_TRUE(scope.observe_epoch(0, 20));
  EXPECT_EQ(scope.source_instance(), std::numeric_limits<uint64_t>::max());
  EXPECT_TRUE(scope.observe_epoch(1, 30));
  EXPECT_EQ(scope.status(), MissionPreviewScope::Status::SourceExhausted);
  EXPECT_FALSE(scope.admits(30, 30));
  EXPECT_EQ(scope.source_instance(), 0U);
}
