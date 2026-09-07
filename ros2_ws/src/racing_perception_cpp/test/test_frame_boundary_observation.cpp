#include <gtest/gtest.h>
#include <fstream>
#include "racing_perception_cpp/frame_boundary_observation.hpp"

namespace racing_perception_cpp {
namespace {
const CameraIntrinsics camera{425.87762451171875,425.87762451171875,
                              424.7430114746094,248.15628051757812};
std::vector<Eigen::Vector3d> recorded(const char* name) {
  std::ifstream f(std::string(RACING_PERCEPTION_TEST_DATA_DIR)+"/"+name);
  if(!f) throw std::runtime_error("missing recorded fixture");
  std::vector<Eigen::Vector3d> out;double x,y,z;
  while(f>>x>>y>>z)out.emplace_back(x,y,z);
  return out;
}
TEST(FrameBoundaryObservation, RecordedLowerRightCornerDoesNotRequireAnAperture) {
  const auto a=observe_frame_boundaries(recorded("second_gate_l_20260907.txt"),camera,848,480);
  ASSERT_TRUE(a);
  EXPECT_EQ(a->supported_side_mask,FrameRight|FrameBottom);
  // The measured beam ends at u=30, not at the image edge. Missing support
  // is unknown; the camera alone does not establish why the left post is lost.
  EXPECT_FALSE(a->image_contact_mask&FrameLeft);
  EXPECT_TRUE(a->image_contact_mask&FrameTop);
  EXPECT_LT(a->plane_rms_m,.03);
}
TEST(FrameBoundaryObservation, RecordedUpperBeamKeepsLeftSideUnknown) {
  const auto a=observe_frame_boundaries(recorded("second_gate_u_20260907.txt"),camera,848,480);
  ASSERT_TRUE(a);
  EXPECT_TRUE(a->supported_side_mask&FrameRight);
  EXPECT_TRUE(a->supported_side_mask&FrameTop);
  EXPECT_FALSE(a->supported_side_mask&FrameLeft);
}
TEST(FrameBoundaryObservation, MirroringChangesTheObservedSide) {
  auto points=recorded("second_gate_l_20260907.txt");
  for(auto& p:points)p.x()=-p.x();
  auto c=camera;c.cx=847.-c.cx;
  const auto a=observe_frame_boundaries(points,c,848,480);
  ASSERT_TRUE(a);EXPECT_EQ(a->supported_side_mask,FrameLeft|FrameBottom);
  EXPECT_FALSE(a->image_contact_mask&FrameRight);
}
TEST(FrameBoundaryObservation, RejectsPanelSinglePostAndRing) {
  std::vector<Eigen::Vector3d> panel,post,ring;
  for(double x=-.6;x<=.6;x+=.02)for(double y=-.4;y<=.4;y+=.02) {
    panel.emplace_back(x,y,2.);if(x>.5)post.emplace_back(x,y,2.);
  }
  for(int a=0;a<360;++a)for(int k=0;k<5;++k) {
    const double r=.55+k*.01,t=a*3.141592653589793/180.;
    ring.emplace_back(r*std::cos(t),r*std::sin(t),2.);
  }
  for(const auto& p:{panel,post,ring})EXPECT_FALSE(observe_frame_boundaries(p,camera,848,480));
}
TEST(FrameBoundaryObservation, RejectsInvalidCalibrationAndNonfinitePoints) {
  auto p=recorded("second_gate_l_20260907.txt");auto c=camera;c.fx=0.;
  EXPECT_FALSE(observe_frame_boundaries(p,c,848,480));
  EXPECT_FALSE(observe_frame_boundaries(p,camera,0,480));
  p[0].x()=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(observe_frame_boundaries(p,camera,848,480));
}

std::vector<Eigen::Vector3d> synthetic_frame(double left, double right,
                                           double top, double bottom, double z) {
  std::vector<Eigen::Vector3d> points;
  for (double x=left; x<=right+.001; x+=.0125)
    for (double y=top; y<=bottom+.001; y+=.0125) {
      if (std::min(x-left,right-x)>.075 && std::min(y-top,bottom-y)>.075) continue;
      const double u=400*x/z+400, v=400*y/z+240;
      if (u>=0 && u<=799 && v>=0 && v<=479) points.emplace_back(x,y,z);
    }
  return points;
}

TEST(FrameBoundaryObservation, ActualSensorContactAndAllFourCorners) {
  const CameraIntrinsics c{400.,400.,400.,240.};
  const auto base=synthetic_frame(-1.15,.45,-.8,.4,1.);
  for (int sx : {-1,1}) for (int sy : {-1,1}) {
    auto points=base;
    for (auto& p:points) { p.x()*=sx; p.y()*=sy; }
    auto mirrored=c;
    if(sx<0) mirrored.cx=799-c.cx;
    if(sy<0) mirrored.cy=479-c.cy;
    const auto a=observe_frame_boundaries(points,mirrored,800,480);
    ASSERT_TRUE(a) << sx << ' ' << sy;
    EXPECT_EQ(a->supported_side_mask,
              (sx>0?FrameRight:FrameLeft)|(sy>0?FrameBottom:FrameTop));
    EXPECT_EQ(a->image_contact_mask,
              (sx>0?FrameLeft:FrameRight)|(sy>0?FrameTop:FrameBottom));
  }
}

TEST(FrameBoundaryObservation, FullyVisibleFrameHasFourSidesWithoutContact) {
  const auto points=synthetic_frame(-.6,.6,-.4,.4,2.);
  const auto a=observe_frame_boundaries(points,{400.,400.,400.,240.},800,480);
  ASSERT_TRUE(a);
  EXPECT_EQ(a->supported_side_mask,FrameLeft|FrameRight|FrameTop|FrameBottom);
  EXPECT_EQ(a->image_contact_mask,0u);
  EXPECT_NEAR(a->plane_origin.z(),2.,1e-10);
  EXPECT_LT(a->plane_normal.z(),-.99);
}

TEST(FrameBoundaryObservation, SeparatedGatePlanesCannotBeCombined) {
  auto points=synthetic_frame(-.6,.6,-.4,.4,2.);
  const auto rear=synthetic_frame(-.6,.6,-.4,.4,3.);
  points.insert(points.end(),rear.begin(),rear.end());
  EXPECT_FALSE(observe_frame_boundaries(points,{400.,400.,400.,240.},800,480));
}

TEST(FrameBoundaryObservation, CroppedCircularArcsDoNotBecomeCorners) {
  for (int degrees : {90,180,270}) {
    std::vector<Eigen::Vector3d> arc;
    for (int angle=0;angle<degrees;++angle) for(int k=0;k<5;++k) {
      const double theta=angle*3.141592653589793/180., r=.8+.0125*k;
      arc.emplace_back(r*std::cos(theta),r*std::sin(theta),2.);
    }
    EXPECT_FALSE(observe_frame_boundaries(arc,{400.,400.,400.,240.},800,480)) << degrees;
  }
}
} // namespace
} // namespace racing_perception_cpp
