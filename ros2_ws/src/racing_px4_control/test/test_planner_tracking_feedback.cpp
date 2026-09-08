#include "racing_px4_control/planner_tracking_feedback.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace racing_px4_control;
TEST(PlannerTrackingFeedback, CrossTrackCorrectionDoesNotSlowForwardProgress) {
  const auto r=planner_tracking_feedback({0.,.10,-.05},{1.,0.,0.},{},.02,2.,.2,.15);
  ASSERT_TRUE(r); EXPECT_DOUBLE_EQ(r->clock_error_m,0.);
  EXPECT_NEAR(r->transverse_error_m,std::hypot(.10,.05),1e-12);
  EXPECT_GT(r->velocity[1],0.); EXPECT_LT(r->velocity[2],0.);
  EXPECT_DOUBLE_EQ(r->velocity[0],0.);
}
TEST(PlannerTrackingFeedback, OnlyPositiveAlongTrackLagSlowsTheClock) {
  const auto lag=planner_tracking_feedback({.12,0.,0.},{1.,0.,0.},{},.02,2.,.2,.15);
  const auto lead=planner_tracking_feedback({-.12,0.,0.},{1.,0.,0.},{},.02,2.,.2,.15);
  ASSERT_TRUE(lag); ASSERT_TRUE(lead);
  EXPECT_NEAR(lag->clock_error_m,.12,1e-12); EXPECT_DOUBLE_EQ(lead->clock_error_m,0.);
  EXPECT_EQ(lag->velocity,(std::array<double,3>{}));
}
TEST(PlannerTrackingFeedback, FeedbackIsRateLimitedEvenAfterGateDirectionChanges) {
  std::array<double,3> previous{};
  for(int i=0;i<200;++i) {
    const double dt=i%2 ? .02 : .01;
    const auto r=planner_tracking_feedback({.10,.12,-.07},
      i<100 ? std::array<double,3>{1.,0.,0.} : std::array<double,3>{0.,1.,0.},
      previous,dt,2.,.2,.15);
    ASSERT_TRUE(r);
    EXPECT_LE(std::hypot(r->velocity[0],r->velocity[1],r->velocity[2]),.2+1e-12);
    EXPECT_LE(std::hypot(r->acceleration[0],r->acceleration[1],r->acceleration[2]),.15+1e-12);
    for(int k=0;k<3;++k) EXPECT_NEAR(r->velocity[k]-previous[k],dt*r->acceleration[k],1e-12);
    previous=r->velocity;
  }
  EXPECT_GT(std::hypot(previous[0],previous[1],previous[2]),.05);
}
TEST(PlannerTrackingFeedback, ZeroTimePreservesFeedbackAcrossASeam) {
  const std::array<double,3> previous{0.,.08,-.03};
  const auto r=planner_tracking_feedback({.1,0.,0.},{1.,0.,0.},previous,0.,2.,.2,.15);
  ASSERT_TRUE(r); EXPECT_EQ(r->velocity,previous); EXPECT_EQ(r->acceleration,(std::array<double,3>{}));
}
TEST(PlannerTrackingFeedback, RejectsNonfiniteInputsAndInvalidTimeOrDirection) {
  const double nan=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(planner_tracking_feedback({nan,0.,0.},{1.,0.,0.},{},.02,2.,.2,.15));
  EXPECT_FALSE(planner_tracking_feedback({}, {0.,0.,0.},{},.02,2.,.2,.15));
  EXPECT_FALSE(planner_tracking_feedback({}, {1.,0.,0.},{},-.01,2.,.2,.15));
  EXPECT_FALSE(planner_tracking_feedback({}, {1.,0.,0.},{},.21,2.,.2,.15));
  EXPECT_FALSE(planner_tracking_feedback({}, {1.,0.,0.},{},.02,nan,.2,.15));
  EXPECT_FALSE(planner_tracking_feedback({}, {1.,0.,0.},{0.,.3,0.},.02,2.,.2,.15));
}

TEST(PlannerTrackingFeedback, GrowingTransverseErrorReducesRemainingForwardBudget) {
  EXPECT_DOUBLE_EQ(planner_progress_scale(0.,.12,.096,.144),1.);
  EXPECT_DOUBLE_EQ(planner_progress_scale(-.10,.12,.096,.144),1.);
  EXPECT_GT(planner_progress_scale(.10,0.,.096,.144),.9);
  EXPECT_DOUBLE_EQ(planner_progress_scale(.10,.11,.096,.144),0.);
  EXPECT_LT(planner_progress_scale(.07,.11,.096,.144),.3);
}
