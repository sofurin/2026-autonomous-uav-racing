#include <gtest/gtest.h>
#include "racing_px4_control/forward_gate_preview_tracker.hpp"
#include "racing_px4_control/planner_frame_adapter.hpp"
using namespace racing_px4_control;
PreviewDetection detection(double y=0.) {
  PreviewDetection d;d.shape=2;d.quality=.8;d.gate.complete_frame=true;
  d.gate.target={2.,y,0.};d.gate.normal={-1.,0.,0.};return d;
}
TEST(ProductionPreviewContract, FreshIndividualFramesCanAccumulateBeyondPoint15Seconds) {
  ForwardGatePreviewTracker t;
  for(int i=0;i<=5;++i)t.observe(1,{0.,0.,0.},0.,10.+i*.1,10.02+i*.1,{detection(i%2 ? .05 : -.05)},2);
  EXPECT_TRUE(t.confirmed(10.52)); // 0.10 m spread selects the >=0.4 s branch.
}
TEST(ProductionPreviewContract, StaleFramesDoNotCreateEvidence) {
  ForwardGatePreviewTracker t;
  for(int i=0;i<10;++i)t.observe(1,{0.,0.,0.},0.,10.+i*.1,10.151+i*.1,{detection()},2);
  EXPECT_FALSE(t.approach_candidate(11.));EXPECT_FALSE(t.confirmed(11.));
}
TEST(ProductionPreviewContract, WindowAveragingDoesNotOverwriteRawSamples) {
  ForwardGatePreviewTracker t;
  t.observe(1,{0.,0.,0.},0.,10.,10.02,{detection(0.)},2);
  t.observe(1,{0.,0.,0.},0.,10.04,10.06,{detection(.06)},2);
  t.observe(1,{0.,0.,0.},0.,10.08,10.10,{detection(.06)},2);
  auto c=t.approach_candidate(10.10);ASSERT_TRUE(c);EXPECT_NEAR(c->target[1],.04,1e-12);
}
TEST(ProductionPreviewContract, CameraForwardNormalIsHorizontalAfterSourcePoseTransform) {
  PlannerFrameAdapter f(Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity());
  f.add_local({10.,{0.,0.,0.},0.});f.add_local({10.04,{.04,0.,0.},0.});
  auto x=f.optical_at(10.02);ASSERT_TRUE(x);
  Eigen::Vector3d n=x->rotation*Eigen::Vector3d(0.,0.,-1.);
  EXPECT_NEAR(n.x(),-1.,1e-12);EXPECT_NEAR(n.z(),0.,1e-12);
}
TEST(ProductionPreviewContract, RepeatedMissingFramesDoNotRefreshCandidate) {
  ForwardGatePreviewTracker t;
  t.observe(1,{0.,0.,0.},0.,10.,10.02,{detection()},2);
  t.observe(1,{0.,0.,0.},0.,10.04,10.06,{detection()},2);
  for(int i=1;i<10;++i)t.observe(1,{0.,0.,0.},0.,10.04+i*.1,10.06+i*.1,{},2);
  EXPECT_FALSE(t.approach_candidate(10.95));
}
