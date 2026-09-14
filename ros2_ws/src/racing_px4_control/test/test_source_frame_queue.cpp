#include <gtest/gtest.h>
#include "racing_px4_control/source_frame_queue.hpp"
#include "racing_px4_control/planner_frame_adapter.hpp"

using namespace racing_px4_control;

TEST(SourceFrameQueue, LateUpperPoseRecoversOriginalSourceExactlyOnce) {
  PlannerFrameAdapter poses(Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity());
  poses.add_local({10.,{0.,0.,0.},0.});
  SourceFrameQueue<int> queue;
  ASSERT_TRUE(queue.push(10.01,10.02,0,poses.generation(),7));
  const auto resolve=[&](double source){return poses.optical_at(source).has_value();};
  EXPECT_TRUE(queue.take_ready(10.02,0,poses.generation(),resolve).empty());
  poses.add_local({10.02,{.02,0.,0.},0.});
  const auto ready=queue.take_ready(10.04,0,poses.generation(),resolve);
  ASSERT_EQ(ready.size(),1U);
  EXPECT_EQ(ready[0].payload,7);
  EXPECT_EQ(queue.counters().recovered,1U);
  EXPECT_DOUBLE_EQ(ready[0].source,10.01);
  EXPECT_DOUBLE_EQ(ready[0].received,10.02);
  EXPECT_NEAR(poses.optical_at(ready[0].source)->translation.x(),.01,1e-9);
  EXPECT_TRUE(queue.take_ready(10.05,0,poses.generation(),resolve).empty());
}

TEST(SourceFrameQueue, DeadlineDoesNotRefreshOldEvidence) {
  SourceFrameQueue<int> queue;
  const auto yes=[](double){return true;};
  EXPECT_FALSE(queue.push(9.8,10.,0,0,1));
  EXPECT_FALSE(queue.push(10.01,10.,0,0,1));
  EXPECT_TRUE(queue.push(9.99,10.,0,0,2));
  EXPECT_TRUE(queue.take_ready(10.041,0,0,yes).empty());
  EXPECT_FALSE(queue.push(9.99,10.05,0,0,2));
}

TEST(SourceFrameQueue, EpochAndPoseResetDiscardPendingEvidence) {
  const auto yes=[](double){return true;};
  SourceFrameQueue<int> queue;
  queue.push(10.,10.01,0,0,1);
  EXPECT_TRUE(queue.take_ready(10.02,1,0,yes).empty());
  queue.push(10.03,10.04,1,0,2);
  EXPECT_TRUE(queue.take_ready(10.05,1,1,yes).empty());
  PlannerFrameAdapter poses(Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity());
  poses.add_local({10.,{0.,0.,0.},0.});
  const auto generation=poses.generation();
  poses.add_local({9.,{0.,0.,0.},0.});
  EXPECT_GT(poses.generation(),generation);
}

TEST(SourceFrameQueue, OrderedBoundedQueueRejectsDuplicatesAndClockRollback) {
  SourceFrameQueue<int> queue;
  for(int i=0;i<20;++i) queue.push(10.+i*.001,10.+i*.001,0,0,i);
  EXPECT_FALSE(queue.push(10.019,10.02,0,0,99));
  const auto ready=queue.take_ready(10.025,0,0,[](double){return true;});
  ASSERT_EQ(ready.size(),8U);
  EXPECT_EQ(ready.front().payload,12);
  EXPECT_EQ(ready.back().payload,19);
  queue.push(10.03,10.03,0,0,20);
  EXPECT_TRUE(queue.take_ready(9.,0,0,[](double){return true;}).empty());
}
