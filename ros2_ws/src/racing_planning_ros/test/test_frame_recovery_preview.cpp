#include "racing_planning_ros/frame_recovery_preview.hpp"
#include <gtest/gtest.h>

namespace racing_planning_ros {
namespace {
using D = racing_interfaces::msg::FrameBoundaryDiagnostic;
using namespace racing_perception_cpp;

struct Fixture {
  D diagnostic;
  FrameRecoveryGeometry geometry;
  FrameRecoveryScope expected;
  FrameRecoveryClock clock{1020000000, 2020000000, 2000000000};
  Fixture(double left=-1.15, double right=.45, double top=-.4,
          double bottom=.4, double z=1.) {
    expected = {{1, 1, "camera_depth_optical_frame", "global", "fixture"}, 11, 2};
    geometry.scope = expected;
    geometry.source_ns = geometry.pose_source_ns = 1000000000;
    geometry.source_frame_index = 7; geometry.hypothesis_id = 3;
    geometry.camera = {400.,400.,400.,240.};
    geometry.width = 800; geometry.height = 480;
    geometry.point_error_m = .002; geometry.rotation_error_rad = .005;
    for (double x=left; x<=right+.001; x+=.0125)
      for (double y=top; y<=bottom+.001; y+=.0125) {
        if (std::min(x-left,right-x)>.075 && std::min(y-top,bottom-y)>.075) continue;
        const double u=400*x/z+400, v=400*y/z+240;
        if (u>=0 && u<=799 && v>=0 && v<=479) geometry.optical_support.emplace_back(x,y,z);
      }
    const auto observation = observe_frame_boundaries(
        geometry.optical_support, geometry.camera, 800, 480);
    if (!observation) throw std::runtime_error("invalid fixture boundary");
    diagnostic.header.frame_id = expected.track.camera_frame;
    diagnostic.header.stamp.sec = 1; diagnostic.header.stamp.nanosec = 10000000;
    diagnostic.source_stamp.sec = diagnostic.pose_stamp.sec = 1;
    diagnostic.source_frame_index = 7; diagnostic.hypothesis_id = 3;
    diagnostic.source_instance = 11; diagnostic.scope_generation = 2;
    diagnostic.target_epoch_valid = true; diagnostic.target_epoch = 1;
    diagnostic.world_epoch = 1; diagnostic.world_frame = "global";
    diagnostic.calibration_id = "fixture";
    diagnostic.diagnostic_only = true; diagnostic.status = D::STATUS_OBSERVED;
    diagnostic.observation_count = 1; diagnostic.max_source_age_s = .5;
    diagnostic.supported_side_mask = observation->supported_side_mask;
    diagnostic.unknown_side_mask = 15 ^ observation->supported_side_mask;
    diagnostic.image_contact_mask = observation->image_contact_mask;
    const bool horizontal = diagnostic.unknown_side_mask & 3;
    const bool vertical = diagnostic.unknown_side_mask & 12;
    diagnostic.view_requirement = horizontal && vertical ? D::VIEW_BOTH :
        horizontal ? D::VIEW_HORIZONTAL : vertical ? D::VIEW_VERTICAL : D::VIEW_COMPLETE_BOUNDARY;
  }
  FrameRecoveryPreview run(std::vector<FrameViewpointCandidate> candidates,
                           FrameRecoveryLimits limits={}) const {
    return preview_frame_recovery(diagnostic, geometry, expected, clock, candidates, limits);
  }
};

TEST(FrameRecoveryPreview, MissingLeftUsesMeasuredProjectionToRankLeftOverRight) {
  Fixture f;
  const auto r=f.run({{"left", {-.15,0,0}, .002}, {"right", {.15,0,0}, .002}});
  ASSERT_EQ(r.status, FrameRecoveryStatus::PreviewReady);
  ASSERT_TRUE(r.preferred_index); EXPECT_EQ(*r.preferred_index, 0u);
  EXPECT_GT(r.candidates[0].gain_lower_px, 3.);
  EXPECT_TRUE(r.candidates[0].retains_support);
  EXPECT_FALSE(r.candidates[1].retains_support);
}

TEST(FrameRecoveryPreview, WorldUpIsTransformedIntoOpticalCoordinates) {
  Fixture f(-.6,.6,-.9,.4);
  // Optical X -> world Y, optical Y -> world -Z, optical Z -> world -X.
  Eigen::Matrix3d rotation;
  rotation << 0,0,-1, 1,0,0, 0,-1,0;
  f.geometry.world_from_camera=Eigen::Quaterniond(rotation);
  const auto r=f.run({{"world_up", {0,0,.15}, .002}, {"world_down", {0,0,-.15}, .002}});
  ASSERT_EQ(r.status, FrameRecoveryStatus::PreviewReady);
  EXPECT_EQ(r.preferred_index, 0u);
  EXPECT_FALSE(r.candidates[1].retains_support);
}

TEST(FrameRecoveryPreview, CornerRetreatImprovesBothAxesWithoutInventingHiddenEdges) {
  Fixture f(-1.15,.45,-.8,.4);
  const auto r=f.run({{"back", {0,0,-.2}, .002}});
  ASSERT_EQ(r.status, FrameRecoveryStatus::PreviewReady);
  EXPECT_TRUE(r.candidates[0].retains_support);
  EXPECT_EQ(f.diagnostic.unknown_side_mask, FrameLeft|FrameTop);
}

TEST(FrameRecoveryPreview, IdenticalCandidatesAreAmbiguousIndependentOfInputOrder) {
  Fixture f;
  const auto r=f.run({{"a", {-.15,0,0}, .002}, {"b", {-.15,0,0}, .002}});
  EXPECT_EQ(r.status, FrameRecoveryStatus::Ambiguous);
  EXPECT_FALSE(r.preferred_index);
}

TEST(FrameRecoveryPreview, HoldAndWrongDirectionDoNotManufactureAnImprovement) {
  Fixture f;
  const auto r=f.run({{"hold", {0,0,0}, .002}, {"right", {.15,0,0}, .002}});
  EXPECT_EQ(r.status, FrameRecoveryStatus::NoImprovement);
  EXPECT_FALSE(r.preferred_index);
}

TEST(FrameRecoveryPreview, CompleteAndEveryNonObservedStatusProduceNoCandidateAdvice) {
  Fixture complete(-.6,.6,-.4,.4,2.);
  EXPECT_EQ(complete.run({{"back", {0,0,-.2}, .002}}).status, FrameRecoveryStatus::NotNeeded);
  for (unsigned s=0; s<=D::STATUS_INVALID_INPUT; ++s) {
    if (s==D::STATUS_OBSERVED) continue;
    Fixture f; f.diagnostic.status=s;
    const auto r=f.run({{"left", {-.15,0,0}, .002}});
    EXPECT_EQ(r.status, FrameRecoveryStatus::Unavailable);
    EXPECT_TRUE(r.candidates.empty()); EXPECT_FALSE(r.preferred_index);
  }
}

TEST(FrameRecoveryPreview, ChecksScopeAgainstCurrentMissionAndPairedGeometry) {
  for (int field=0; field<8; ++field) {
    Fixture f;
    switch(field) {
      case 0: ++f.expected.source_instance; break;
      case 1: ++f.expected.generation; break;
      case 2: ++f.expected.track.target_epoch; break;
      case 3: ++f.expected.track.world_epoch; break;
      case 4: f.expected.track.calibration_id="other"; break;
      case 5: f.expected.track.camera_frame="other"; break;
      case 6: f.expected.track.world_frame="other"; break;
      case 7: ++f.geometry.scope.generation; break;
    }
    const auto r=f.run({{"left", {-.15,0,0}, .002}});
    EXPECT_EQ(r.status, FrameRecoveryStatus::OutOfScope); EXPECT_TRUE(r.candidates.empty());
  }
}

TEST(FrameRecoveryPreview, ExactImagePoseFrameIndexAndHypothesisMustMatch) {
  for(int field=0; field<5; ++field) {
    Fixture f;
    switch(field) {
      case 0: ++f.geometry.source_ns; break;
      case 1: ++f.geometry.pose_source_ns; break;
      case 2: ++f.geometry.source_frame_index; break;
      case 3: ++f.geometry.hypothesis_id; break;
      case 4: ++f.diagnostic.pose_stamp.nanosec; break;
    }
    EXPECT_EQ(f.run({{"left", {-.15,0,0}, .002}}).status, FrameRecoveryStatus::InvalidInput);
  }
}

TEST(FrameRecoveryPreview, FutureOldAndPausedSourceClockCannotKeepAdviceFresh) {
  for(int field=0; field<5; ++field) {
    Fixture f;
    switch(field) {
      case 0: f.clock.source_now_ns=999999999; break;
      case 1: f.clock.source_now_ns=1600000000; break;
      case 2: f.clock.steady_now_ns=2600000000; break;
      case 3: f.clock.steady_now_ns=f.clock.received_steady_ns-1; break;
      case 4: f.diagnostic.header.stamp.sec=2; break;
    }
    EXPECT_EQ(f.run({{"left", {-.15,0,0}, .002}}).status, FrameRecoveryStatus::Stale);
  }
}

TEST(FrameRecoveryPreview, MeasuredMasksAndViewRequirementCannotBeForgedIndependently) {
  for(int field=0; field<4; ++field) {
    Fixture f;
    switch(field) {
      case 0: f.diagnostic.supported_side_mask=15; break;
      case 1: f.diagnostic.unknown_side_mask=0; break;
      case 2: f.diagnostic.image_contact_mask=0; break;
      case 3: f.diagnostic.view_requirement=D::VIEW_VERTICAL; break;
    }
    EXPECT_EQ(f.run({{"left", {-.15,0,0}, .002}}).status, FrameRecoveryStatus::InvalidInput);
  }
}

TEST(FrameRecoveryPreview, BadNumbersStepLimitsAndUncertaintyFailWithoutFallback) {
  Fixture f;
  auto invalid=f.run({{"oversize", {-.3,0,0}, .002}});
  EXPECT_EQ(invalid.status, FrameRecoveryStatus::InvalidInput);
  EXPECT_TRUE(invalid.candidates.empty());
  EXPECT_EQ(f.run({{"uncertainty_omitted", {-.15,0,0}, -1.}}).status, FrameRecoveryStatus::InvalidInput);
  f.geometry.world_from_camera.w()=2.;
  EXPECT_EQ(f.run({{"left", {-.15,0,0}, .002}}).status, FrameRecoveryStatus::InvalidInput);
  f.geometry.world_from_camera=Eigen::Quaterniond::Identity();
  f.geometry.optical_support[0].x()=NAN;
  EXPECT_EQ(f.run({{"left", {-.15,0,0}, .002}}).status, FrameRecoveryStatus::InvalidInput);
}

TEST(FrameRecoveryPreview, IncreasingUncertaintyCannotIncreaseGuaranteedGain) {
  Fixture f;
  const auto small=f.run({{"left", {-.15,0,0}, .002}});
  const auto large=f.run({{"left", {-.15,0,0}, .12}});
  ASSERT_EQ(small.candidates.size(), 1u); ASSERT_EQ(large.candidates.size(), 1u);
  EXPECT_LT(large.candidates[0].gain_lower_px, small.candidates[0].gain_lower_px);
  EXPECT_FALSE(large.preferred_index);
}

TEST(FrameRecoveryPreview, IntervalMarginsContainIndependentPerturbedProjections) {
  Fixture f;
  const Eigen::Vector3d move(-.15,0,0);
  const auto r=f.run({{"left", move, .002}});
  ASSERT_EQ(r.candidates.size(), 1u);
  // Independently project corner perturbations of the measured and execution
  // error boxes. This checks signs, perspective division and extrema bounds.
  for (int sx:{-1,1}) for (int sy:{-1,1}) for (int sz:{-1,1}) {
    std::array<double,4> margin{INFINITY,INFINITY,INFINITY,INFINITY};
    for (const auto &point:f.geometry.optical_support) {
      const Eigen::Vector3d p=point-move+Eigen::Vector3d(sx,sy,sz)*.004;
      const double u=400*p.x()/p.z()+400, v=400*p.y()/p.z()+240;
      const std::array<double,4> m{u-8,799-u-8,v-8,479-v-8};
      for (size_t edge=0;edge<4;++edge) margin[edge]=std::min(margin[edge],m[edge]);
    }
    for (size_t edge=0;edge<4;++edge) {
      EXPECT_LE(r.candidates[0].margins.lower[edge], margin[edge]+1e-9);
      EXPECT_GE(r.candidates[0].margins.upper[edge], margin[edge]-1e-9);
    }
  }
}

TEST(FrameRecoveryPreview, ProjectionAtOrBehindCameraIsNotRanked) {
  Fixture f;
  FrameRecoveryLimits limits; limits.maximum_step_m=1.;
  const auto r=f.run({{"at_camera", {0,0,.999}, .002}}, limits);
  ASSERT_EQ(r.candidates.size(),1u);
  EXPECT_FALSE(r.candidates[0].projection_valid);
  EXPECT_EQ(r.status,FrameRecoveryStatus::NoImprovement);
  EXPECT_FALSE(r.preferred_index);
}

TEST(FrameRecoveryPreview, RotationUncertaintyContainsPerturbedWorldUpProjection) {
  Fixture f(-.6,.6,-.9,.4);
  Eigen::Matrix3d rotation;
  rotation << 0,0,-1, 1,0,0, 0,-1,0;
  f.geometry.world_from_camera=Eigen::Quaterniond(rotation);
  f.geometry.rotation_error_rad=.04;
  const Eigen::Vector3d world_move(0,0,.15);
  const auto r=f.run({{"up",world_move,.002}});
  ASSERT_EQ(r.candidates.size(),1u);
  for (const Eigen::Vector3d axis : {Eigen::Vector3d::UnitX().eval(),
                                   Eigen::Vector3d::UnitY().eval(),Eigen::Vector3d::UnitZ().eval()}) {
    for (int sign:{-1,1}) {
      const Eigen::Quaterniond actual=f.geometry.world_from_camera*
          Eigen::Quaterniond(Eigen::AngleAxisd(sign*.04,axis));
      std::array<double,4> margins{INFINITY,INFINITY,INFINITY,INFINITY};
      for (const auto &point:f.geometry.optical_support) {
        const Eigen::Vector3d p=point-actual.conjugate()*world_move;
        const double u=400*p.x()/p.z()+400, v=400*p.y()/p.z()+240;
        const std::array<double,4> m{u-8,799-u-8,v-8,479-v-8};
        for(size_t edge=0;edge<4;++edge) margins[edge]=std::min(margins[edge],m[edge]);
      }
      for(size_t edge=0;edge<4;++edge) {
        EXPECT_LE(r.candidates[0].margins.lower[edge],margins[edge]+1e-9);
        EXPECT_GE(r.candidates[0].margins.upper[edge],margins[edge]-1e-9);
      }
    }
  }
}
} // namespace
} // namespace racing_planning_ros
