#include "racing_perception_cpp/depth_frame_proposals.hpp"
#include "racing_perception_cpp/obs_detector.hpp"

#include <gtest/gtest.h>
#include <fstream>

using namespace racing_perception_cpp;
namespace {
using Depth = Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>;
const CameraIntrinsics camera{425.87762451171875,425.87762451171875,
                             424.7430114746094,248.15628051757812};
DetectorConfig config() {
  DetectorConfig c;
  c.pixel_stride=6; c.max_depth_m=4.5; c.min_cluster_points=25;
  c.min_frame_score=.18; c.expected_opening_width_m=1.2;
  c.expected_opening_height_m=.7; c.max_aspect_ratio_log_error=.25;
  c.min_outer_opening_scale=1.1;
  return c;
}
Depth recorded_depth() {
  std::ifstream f(std::string(RACING_PERCEPTION_TEST_DATA_DIR)+
      "/second_rectangle_20260908_0400.bin",std::ios::binary);
  int32_t h=0,w=0; f.read(reinterpret_cast<char*>(&h),4);
  f.read(reinterpret_cast<char*>(&w),4);
  if(!f || h!=480 || w!=848)throw std::runtime_error("missing depth fixture");
  Depth depth(h,w);
  for(int y=0;y<h;++y)for(int x=0;x<w;++x)
    f.read(reinterpret_cast<char*>(&depth(y,x)),2);
  if(!f)throw std::runtime_error("truncated depth fixture");
  return depth;
}
Obstacle rectangle(Eigen::Vector3d center) {
  Obstacle o; o.center=center; o.normal=-Eigen::Vector3d::UnitZ();
  o.axis_x=Eigen::Vector3d::UnitX();o.width=1.6;o.height=1.;o.quality=.8;
  return o;
}
}

TEST(DepthFrameProposals, RecoversRecordedRearRectangleAlongsideOriginalFrontGate) {
  const auto depth=recorded_depth();
  const auto original=detect_obstacles(depth,camera,config());
  ASSERT_EQ(std::count_if(original.begin(),original.end(),[](const auto&o){
    return o.kind==ObstacleKind::SquareFrame && !o.partial;}),1);
  const auto proposals=detect_depth_frame_proposals(depth,camera,config());
  ASSERT_FALSE(proposals.overflow);
  const auto rear=std::find_if(proposals.candidates.begin(),proposals.candidates.end(),
      [](const auto&o){return (o.center-Eigen::Vector3d(-.18,-.75,3.22)).norm()<.15;});
  ASSERT_NE(rear,proposals.candidates.end());
  EXPECT_FALSE(rear->partial);
  EXPECT_GE(rear->quality,.5);
  EXPECT_LT(rear->plane_rms,.08);
  EXPECT_LT(rear->normal.z(),-.5);
  const auto merged=merge_depth_frame_proposals(original,proposals);
  EXPECT_EQ(std::count_if(merged.begin(),merged.end(),[](const auto&o){
    return o.kind==ObstacleKind::SquareFrame && !o.partial;}),2);
  EXPECT_TRUE(std::any_of(merged.begin(),merged.end(),[&](const auto&o){
    return !o.partial && (o.center-original.front().center).norm()<1e-12;}));
}

TEST(DepthFrameProposals, FilledPanelsRingsAndMissingBeamCannotBecomeFullRectangles) {
  for(int kind=0;kind<4;++kind) {
    Depth depth=Depth::Zero(480,848);
    for(int y=0;y<480;++y)for(int x=0;x<848;++x) {
      const double a=(x-camera.cx)*3./camera.fx,b=(y-camera.cy)*3./camera.fy;
      const bool post=std::abs(a)>.68 && std::abs(a)<.8 && std::abs(b)<.5;
      const bool bottom=b>.36 && b<.5 && std::abs(a)<.8;
      const double radius=std::hypot(a,b);
      const bool present=kind==0?(std::abs(a)<.8 && std::abs(b)<.5):
          kind==1?(radius>.45 && radius<.6):kind==2?(post||bottom):radius<.6;
      if(present)depth(y,x)=3000;
    }
    SCOPED_TRACE(kind);
    EXPECT_TRUE(detect_depth_frame_proposals(depth,camera,config()).candidates.empty());
  }
}

TEST(DepthFrameProposals, PreservesExistingFullIdentityAndReplacesSameGatePartial) {
  auto full=rectangle({0.,0.,1.});auto partial=rectangle({0.,0.,3.});partial.partial=true;
  auto duplicate=full;duplicate.center.x()=.02;
  const auto rear=rectangle({0.,0.,3.});
  const auto merged=merge_depth_frame_proposals({full,partial},{{duplicate,rear},false});
  ASSERT_EQ(merged.size(),2u);
  EXPECT_EQ(merged.front().center,full.center);
  EXPECT_FALSE(merged.back().partial);
  EXPECT_EQ(merged.back().center,rear.center);
}

TEST(DepthFrameProposals, OverflowDoesNotPublishASelectedSubset) {
  const auto full=rectangle({0.,0.,1.});
  const auto merged=merge_depth_frame_proposals({full},{{rectangle({0.,0.,3.})},true});
  ASSERT_EQ(merged.size(),1u);EXPECT_EQ(merged.front().center,full.center);
}

TEST(DepthFrameProposals, ConflictingSameImagePlanesDoNotGetHiddenByDeduplication) {
  const auto front=rectangle({0.,0.,1.});
  auto rear=rectangle({0.,0.,3.});auto conflict=rear;
  conflict.axis_x=Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitZ())*rear.axis_x;
  const auto result=merge_depth_frame_proposals({front},{{rear,conflict},false});
  ASSERT_EQ(result.size(),1u);
  EXPECT_EQ(result.front().center,front.center);
}

TEST(DepthFrameProposals, RejectsInvalidCameraAndDepthRange) {
  const Depth depth=Depth::Zero(480,848);auto bad=camera;bad.fx=0.;
  EXPECT_THROW(detect_depth_frame_proposals(depth,bad,config()),std::invalid_argument);
  auto c=config();c.max_depth_m=c.min_depth_m;
  EXPECT_THROW(detect_depth_frame_proposals(depth,camera,c),std::invalid_argument);
}
