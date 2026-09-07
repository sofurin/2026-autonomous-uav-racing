#include "racing_perception_cpp/clipped_ring_geometry.hpp"
#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/obs_tracker.hpp"
#include <gtest/gtest.h>
#include <fstream>

namespace racing_perception_cpp {
namespace {
Obstacle reference() {
  Obstacle r{};r.kind=ObstacleKind::CircularRing;r.center={0.,0.,1.};
  r.normal={0.,0.,-1.};r.radius=.76;r.quality=.75;
  r.has_consistent_angular_radius=true;return r;
}
std::vector<Eigen::Vector3d> arcs(bool straight=false) {
  std::vector<Eigen::Vector3d> p;
  for(double y=-.59;y<=.59;y+=.01)
    for(double thickness=-.09;thickness<=.09;thickness+=.01)
      for(double side:{-1.,1.}) {
        const double x=straight?.76:std::sqrt(.76*.76-y*y);
        p.push_back({side*(x+thickness),y,1.});
      }
  return p;
}
TEST(ClippedRing, TwoOpposedArcsContinueButStraightPostsDoNot) {
  const CameraIntrinsics c{400.,400.,424.,240.};DetectorConfig cfg;
  auto r=continue_clipped_ring(arcs(),reference(),c,848,480,cfg);
  ASSERT_TRUE(r);EXPECT_TRUE(r->partial);EXPECT_NEAR(r->radius,.76,.06);
  EXPECT_NEAR(r->center.norm(),1.,.04);
  EXPECT_FALSE(continue_clipped_ring(arcs(true),reference(),c,848,480,cfg));
}
TEST(ClippedRing, SparseDistantAnnulusKeepsIndependentAngularEvidence) {
  std::vector<Eigen::Vector3d> points;
  for(int sector=0;sector<36;++sector)
    for(int radial=0;radial<7;++radial) {
      const double angle=(sector+.5)*2.*M_PI/36.;
      const double radius=.65+radial*.035;
      points.push_back({radius*std::cos(angle),radius*std::sin(angle),3.4});
    }
  DetectorConfig cfg;cfg.expected_opening_width_m=1.2;cfg.expected_opening_height_m=.7;
  const auto ring=detect_circular_ring(points,cfg);
  ASSERT_TRUE(ring);EXPECT_TRUE(ring->has_consistent_angular_radius);
  EXPECT_GE(ring->quality,2./3.);
}
TEST(ClippedRing, SparseStraightFramesDoNotGainCircularityFromLowerDensity) {
  DetectorConfig cfg;cfg.expected_opening_width_m=1.2;cfg.expected_opening_height_m=.7;
  for(double spacing:{.03,.04,.05}) {
    std::vector<Eigen::Vector3d> points;
    for(double x=-.8;x<=.8;x+=spacing)
      for(double y=-.5;y<=.5;y+=spacing)
        if(std::abs(x)>.69 || std::abs(y)>.39)points.push_back({x,y,3.4});
    EXPECT_FALSE(detect_circular_ring(points,cfg));
  }
}
TEST(ClippedRing, ReferenceIsRequiredAndCannotChangeShapeOrDepth) {
  const CameraIntrinsics c{400.,400.,424.,240.};DetectorConfig cfg;
  auto r=reference();r.partial=true;
  EXPECT_FALSE(continue_clipped_ring(arcs(),r,c,848,480,cfg));
  r=reference();r.kind=ObstacleKind::SquareFrame;
  EXPECT_FALSE(continue_clipped_ring(arcs(),r,c,848,480,cfg));
  r=reference();r.center.z()=2.;
  EXPECT_FALSE(continue_clipped_ring(arcs(),r,c,848,480,cfg));
  auto single=arcs();single.erase(std::remove_if(single.begin(),single.end(),
    [](const auto&p){return p.x()<0.;}),single.end());
  EXPECT_FALSE(continue_clipped_ring(single,reference(),c,848,480,cfg));
  auto invalid=arcs();invalid[0].x()=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(continue_clipped_ring(invalid,reference(),c,848,480,cfg));
}
TEST(ClippedRing, TimeoutAndEpochResetRemoveReferenceAndSmallFitsCannotMoveIt) {
  ObsTargetLock lock;auto r=reference();lock.observe(r,false);
  EXPECT_FALSE(lock.confirmed_ring_reference());
  lock.observe(r,true);ASSERT_TRUE(lock.confirmed_ring_reference());
  auto small=r;small.radius=.47;small.center.x()=.15;small.has_consistent_angular_radius=false;
  EXPECT_FALSE(lock.select_target({small}));
  auto current=r;current.partial=true;current.center.x()=.1;
  current.guidance_confidence=.6;current.has_consistent_angular_radius=false;
  ASSERT_TRUE(lock.select_target({current}));lock.observe(current,true);
  EXPECT_DOUBLE_EQ(lock.confirmed_ring_reference()->radius,r.radius);
  EXPECT_DOUBLE_EQ(lock.confirmed_ring_reference()->center.x(),.1);
  lock.release_tracking_reference();EXPECT_FALSE(lock.confirmed_ring_reference());
  lock.observe(r,true);lock.reset();EXPECT_FALSE(lock.confirmed_ring_reference());
}
TEST(ClippedRing, RecordedTwoSidesRecoverCurrentPoseWithoutRearGatePoints) {
  for(const char* name:{"clipped_ring_1788711893.txt","clipped_ring_1788711898.txt",
                       "clipped_ring_1788711903.txt"}) {
    SCOPED_TRACE(name);
    std::ifstream in(std::string(RACING_PERCEPTION_TEST_DATA_DIR)+"/"+name);
    ASSERT_TRUE(in);CameraIntrinsics c;in>>c.fx>>c.fy>>c.cx>>c.cy;
    Eigen::Matrix<uint16_t,Eigen::Dynamic,Eigen::Dynamic> d(480,848);d.setZero();
    int x,y,z;while(in>>x>>y>>z)d(y,x)=z;
    auto ref=reference();ref.center={-.06,-.04,1.04};
    RingContinuationContext ctx{ref,c,848,480};DetectorConfig cfg;
    cfg.pixel_stride=6;cfg.min_cluster_points=25;cfg.max_depth_m=3.;
    cfg.expected_opening_width_m=1.2;cfg.expected_opening_height_m=.7;
    cfg.min_frame_score=.18;cfg.max_aspect_ratio_log_error=.25;cfg.min_outer_opening_scale=1.1;
    auto found=detect_obstacles(d,c,cfg,{ObstacleKind::SquareFrame,ObstacleKind::CircularRing},
      nullptr,nullptr,nullptr,&ctx);
    found.erase(std::remove_if(found.begin(),found.end(),[](const auto& o){
      return o.center.z()>1.5;}),found.end());
    ASSERT_EQ(found.size(),1U);
    EXPECT_EQ(found[0].kind,ObstacleKind::CircularRing);EXPECT_TRUE(found[0].partial);
    EXPECT_NEAR(found[0].radius,.76,.06);EXPECT_NEAR(found[0].center.z(),1.04,.08);
    EXPECT_LT(std::abs(found[0].center.x()),.2);
  }
}
} // namespace
} // namespace racing_perception_cpp
