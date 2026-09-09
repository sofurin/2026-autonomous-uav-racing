#include <gtest/gtest.h>
#include "racing_px4_control/planner_crossing.hpp"
#include "racing_px4_control/first_gate_crossing.hpp"
#include "racing_px4_control/planner_frame_adapter.hpp"
#include "racing_px4_control/planner_spline_refinement.hpp"
#include "racing_px4_control/planner_execution_clock.hpp"
#include <racing_planning/global_spline_minimum_jerk_candidate.hpp>
#include <limits>

using namespace racing_px4_control;
TEST(PlannerCrossing, ContinuingHeightMotionDoesNotRequireForwardBraking) {
  // PVA at first-clear + 1.492 s in the isolated partial-reacquire run.
  // Guidance is already confirmed, but the old timing family rejects the
  // handoff until +2.165 s. This is an interface fixture, not a flight replay.
  for(double yaw : {0., .4}) for(double height_sign : {1., -1.}) {
    SCOPED_TRACE(yaw);
    SCOPED_TRACE(height_sign);
    const auto rotate=[&](std::array<double,3> v) {
      return std::array<double,3>{std::cos(yaw)*v[0]-std::sin(yaw)*v[1],
        std::sin(yaw)*v[0]+std::cos(yaw)*v[1],height_sign*v[2]};
    };
    PlannerObservation o;o.epoch=1;o.track_id=2;o.source_time_s=10.;o.complete_frame=true;
    o.target=rotate({3.,.2,-1.5});o.normal=rotate({-1.,0.,0.});
    ControllerCrossingEnvelope ref;ref.center=o.target;
    ref.direction=rotate({1.,0.,0.});ref.terminal=rotate({3.8,.2,-1.5});
    racing_planning::TrajectoryState s;
    s.position=rotate({1.90222311,.12386885,-1.31123722});
    s.velocity=rotate({.22504050,.14559090,-.39264208});
    s.acceleration=rotate({-.00893204,-.08300567,.12787318});
    PlannerCrossingPolicy p;p.allow_controller_aligned_trial=true;p.cross_track_feedback=true;
    p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;p.post_distance_m=.8;
    auto result=build_planner_crossing(o,s,yaw,1,10.05,p,&ref,true);
    ASSERT_TRUE(result.witness)<<result.reason;
    const auto& path=result.witness->trajectory();
    const auto first=path.sample_at(0.);ASSERT_TRUE(first);
    for(int i=0;i<3;++i) {
      EXPECT_NEAR(first->translation.position[i],s.position[i],1e-7);
      EXPECT_NEAR(first->translation.velocity[i],s.velocity[i],1e-7);
      EXPECT_NEAR(first->translation.acceleration[i],s.acceleration[i],1e-7);
    }
    EXPECT_LE(result.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8);
    EXPECT_LE(result.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
    const Eigen::Vector3d direction(ref.direction.data()),head(s.position.data()),center(o.target.data());
    bool crossed=false;
    for(double t=0.;t<=path.duration_s();t+=.005) {
      const auto at=path.sample_at(t);ASSERT_TRUE(at);
      EXPECT_GE(Eigen::Vector3d(at->translation.velocity.data()).dot(direction),.18-1e-6);
      if((Eigen::Vector3d(at->translation.position.data())-center).dot(direction)>=0.) {
        crossed=true;break;
      }
    }
    EXPECT_TRUE(crossed);
    // Keep the same controller tube; do not obtain speed by enlarging it.
    const auto u=direction.unitOrthogonal();const Eigen::Vector3d v=direction.cross(u);
    for(const auto& axis : {Eigen::Vector3d(u),v}) for(const auto& cp:path.translation_control_points_m()) {
      const double projection=axis.dot(Eigen::Vector3d(cp.data()));
      EXPECT_GE(projection,std::min(axis.dot(head),axis.dot(center))-.04-1e-7);
      EXPECT_LE(projection,std::max(axis.dot(head),axis.dot(center))+.04+1e-7);
    }
  }
}
namespace {
PlannerObservation gate() {
  PlannerObservation o;
  o.epoch=0; o.track_id=1; o.source_time_s=10.; o.complete_frame=true;
  o.error_region_checked=true; o.error_region_nonempty=true;
  o.center_error_m=.02; o.normal_error_rad=.02; o.in_plane_error_rad=.02;
  o.target={1.,0.,-1.}; o.normal={-1.,0.,0.};
  o.polygon={{1.,-.4,-1.4},{1.,-.4,-.6},{1.,.4,-.6},{1.,.4,-1.4}};
  return o;
}
PlannerCrossingPolicy policy() {
  PlannerCrossingPolicy p; p.geometry_verified=true; return p;
}
racing_planning::TrajectoryState start() {
  racing_planning::TrajectoryState s; s.position={0.,0.,-1.}; return s;
}
TEST(PlannerCrossing, SmallReverseDriftRecoversWithRealPvaAndUnchangedTube) {
  for(double yaw:{0.,.4}) for(double reverse:{-.01,-.03,-.05}) for(double climb:{0.,-.3}) {
    SCOPED_TRACE(yaw);
    SCOPED_TRACE(reverse);
    SCOPED_TRACE(climb);
    auto o=gate();o.target={1.5,0.,-1.};
    auto s=start();s.position={0.,0.,-.65};
    s.velocity={reverse,.025,climb};s.acceleration={-.02,0.,.02};
    auto p=policy();p.allow_controller_aligned_trial=true;p.cross_track_feedback=true;
    p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;p.post_distance_m=.8;
    const auto rotate=[&](std::array<double,3> v) {
      return std::array<double,3>{std::cos(yaw)*v[0]-std::sin(yaw)*v[1],
        std::sin(yaw)*v[0]+std::cos(yaw)*v[1],v[2]};
    };
    const auto local=[&](std::array<double,3> v) {
      return std::array<double,3>{std::cos(yaw)*v[0]+std::sin(yaw)*v[1],
        -std::sin(yaw)*v[0]+std::cos(yaw)*v[1],v[2]};
    };
    o.target=rotate(o.target);o.normal=rotate(o.normal);
    s.position=rotate(s.position);s.velocity=rotate(s.velocity);s.acceleration=rotate(s.acceleration);
    ControllerCrossingEnvelope reference{o.target,rotate({1.,0.,0.}),rotate({2.3,0.,-1.})};
    FirstGateCrossingRequest request;
    request.id=1;request.observation=o;request.start=s;request.yaw=yaw;
    request.requested_s=10.05;request.activation_s=10.15;request.policy=p;request.reference=reference;
    auto r=prepare_first_gate_crossing(request);
    ASSERT_TRUE(r.witness)<<r.reason;
    const auto& path=r.witness->trajectory();const auto initial=path.sample_at(0.);
    ASSERT_TRUE(initial);
    for(int axis=0;axis<3;++axis) {
      EXPECT_NEAR(initial->translation.position[axis],s.position[axis],1e-7);
      EXPECT_NEAR(initial->translation.velocity[axis],s.velocity[axis],1e-7);
      EXPECT_NEAR(initial->translation.acceleration[axis],s.acceleration[axis],1e-7);
    }
    EXPECT_LE(r.witness->bounds().maximum_returned_velocity_field_norm_m_s,.8);
    EXPECT_LE(r.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
    for(const auto& world_point:path.translation_control_points_m()) {
      const auto point=local(world_point);
      EXPECT_GE(point[0],-.05);EXPECT_LE(point[0],2.35);
      EXPECT_GE(point[1],-.04);EXPECT_LE(point[1],.04);
      EXPECT_GE(point[2],-1.04);EXPECT_LE(point[2],-.61);
    }
    for(double t=1.;t<path.duration_s();t+=.01) {
      const auto at=path.sample_at(t);ASSERT_TRUE(at);
      EXPECT_GE(local(at->translation.velocity)[0],-1e-7);
    }
    EXPECT_NEAR(local(path.sample_at(path.duration_s())->translation.position)[0],2.3,1e-7);
  }
}
TEST(PlannerCrossing, FirstGateReverseRecoveryRequiresRoomBeforeTheGatePlane) {
  FirstGateCrossingRequest request;
  request.id=1;request.observation=gate();request.observation.target={.3,0.,-1.};
  request.start=start();request.start.velocity={-.03,0.,0.};
  request.requested_s=10.05;request.activation_s=10.15;
  request.policy=policy();request.policy.allow_controller_aligned_trial=true;
  request.policy.maximum_speed_m_s=1.;request.policy.maximum_acceleration_m_s2=1.5;
  request.reference={request.observation.target,{1.,0.,0.},{.8,0.,-1.}};
  auto result=prepare_first_gate_crossing(request);
  EXPECT_FALSE(result.witness);
  EXPECT_EQ(result.reason,"first_gate_recovery_before_plane_not_proven");
}
TEST(PlannerCrossing, ReverseRecoveryDoesNotAdmitLargeDriftOrInvalidApproach) {
  auto o=gate();auto p=policy();p.allow_controller_aligned_trial=true;
  p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;
  ControllerCrossingEnvelope reference{o.target,{1.,0.,0.},{1.5,0.,-1.}};
  auto s=start();s.velocity={-.2,0.,0.};
  auto r=build_planner_crossing(o,s,0.,0,10.05,p,&reference,true);
  EXPECT_FALSE(r.witness);EXPECT_EQ(r.reason,"continuation_start_outside_limits");
  s.velocity={-.051,0.,0.};
  EXPECT_FALSE(build_planner_crossing(o,s,0.,0,10.05,p,&reference,true).witness);
  s.velocity={-.03,0.,0.};s.position[0]=.8;
  EXPECT_FALSE(build_planner_crossing(o,s,0.,0,10.05,p,&reference,true).witness);
  s.position[0]=1.1;
  EXPECT_FALSE(build_planner_crossing(o,s,0.,0,10.05,p,&reference,true).witness);
  s=start();s.velocity={-.03,0.,0.};s.acceleration={-1.1,0.,0.};
  EXPECT_FALSE(build_planner_crossing(o,s,0.,0,10.05,p,&reference,true).witness);
  // The acceleration is within its start limit, but recovery cannot fit the
  // unchanged rear tube with this strongly rearward acceleration and jerk.
  s.acceleration={-.99,0.,0.};
  EXPECT_FALSE(build_planner_crossing(o,s,0.,0,10.05,p,&reference,true).witness);
}
TEST(PlannerCrossing, RejectsUnverifiedGeometryAndEmptyOrUnknownErrorRegion) {
  auto o=gate(); auto p=policy(); p.geometry_verified=false;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p).witness);
  p=policy(); o.error_region_nonempty=false;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p).witness);
  o=gate(); o.normal_error_rad=-1.;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p).witness);
}
TEST(PlannerCrossing, RejectsStaleFutureWrongEpochAndFourthGate) {
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,0,11.,policy()).witness);
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,0,9.,policy()).witness);
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,1,10.05,policy()).witness);
  auto o=gate(); o.epoch=3;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,3,10.05,policy()).witness);
}
TEST(PlannerCrossing, RejectsInvalidTrackingFractionsBeforeAdmission) {
  auto p=policy();p.tracking_full_speed_fraction=.9;p.tracking_hold_fraction=.8;
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,0,10.05,p).witness);
  p=policy();p.tracking_hold_fraction=1.;
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,0,10.05,p).witness);
  p=policy();p.tracking_full_speed_fraction=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(build_planner_crossing(gate(),start(),0.,0,10.05,p).witness);
}
TEST(PlannerCrossing, RejectsPartialMalformedAndWrongSide) {
  auto o=gate(); o.complete_frame=false;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
  o=gate(); o.target[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
  o=gate(); o.normal={1.,0.,0.};
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
  o=gate(); o.polygon[0][0]=1.1;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,policy()).witness);
}
TEST(PlannerCrossing, RebuildsMincoWithContinuousDynamicsAndCorridorWitness) {
  auto result=build_planner_crossing(gate(),start(),0.,0,10.05,policy());
  ASSERT_TRUE(result.witness) << result.reason;
  const auto & w=*result.witness;
  EXPECT_LE(w.bounds().maximum_returned_velocity_field_norm_m_s,.65);
  EXPECT_LE(w.bounds().maximum_returned_acceleration_field_norm_m_s2,.6);
  auto a=w.trajectory().sample_at(0.);
  auto b=w.trajectory().sample_at(w.trajectory().duration_s());
  ASSERT_TRUE(a); ASSERT_TRUE(b);
  EXPECT_NEAR(a->translation.position[0],0.,1e-8);
  EXPECT_NEAR(b->translation.position[0],1.5,1e-8);
  EXPECT_NEAR(b->translation.velocity[0],0.,1e-8);
  EXPECT_GT(w.trajectory().duration_s(),3.);
}
TEST(PlannerCrossing, RejectsStartOutsideErodedApertureTube) {
  auto s=start(); s.position[1]=.5;
  EXPECT_FALSE(build_planner_crossing(gate(),s,0.,0,10.05,policy()).witness);
}
TEST(PlannerCrossing, ControllerTrialRequiresExplicitModeAndReference) {
  auto p=policy();p.geometry_verified=false;p.allow_controller_aligned_trial=true;
  auto o=gate();o.error_region_nonempty=false;o.normal_error_rad=-1.;o.complete_frame=false;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p).witness);
  ControllerCrossingEnvelope approved;
  approved.center={1.,0.,-1.};approved.direction={1.,0.,0.};approved.terminal={1.5,0.,-1.};
  auto r=build_planner_crossing(o,start(),0.,0,10.05,p,&approved);
  ASSERT_TRUE(r.witness) << r.reason;
  EXPECT_EQ(r.reason,"controller_aligned_trial_ready");
  EXPECT_LE(r.witness->bounds().maximum_returned_velocity_field_norm_m_s,.65);
  o.target[1]=.2;
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p,&approved).witness);
  o=gate();o.normal={0.,1.,0.};
  EXPECT_FALSE(build_planner_crossing(o,start(),0.,0,10.05,p,&approved).witness);
}
TEST(PlannerCrossing, RefinesTheFirstFeasibleDurationWithoutRelaxingLimits) {
  auto p=policy();p.allow_controller_aligned_trial=true;
  p.maximum_speed_m_s=1.;p.maximum_acceleration_m_s2=1.5;
  auto o=gate();o.target[0]=1.35;
  ControllerCrossingEnvelope reference{{1.35,0.,-1.},{1.,0.,0.},{1.85,0.,-1.}};
  auto result=build_planner_crossing(o,start(),0.,0,10.05,p,&reference);
  ASSERT_TRUE(result.witness) << result.reason;
  // The old 20% duration ladder returns 3.83616 s for this fixture.
  EXPECT_LT(result.witness->trajectory().duration_s(),3.7);
  EXPECT_LE(result.witness->bounds().maximum_returned_velocity_field_norm_m_s,1.);
  EXPECT_LE(result.witness->bounds().maximum_returned_acceleration_field_norm_m_s2,1.);
}
TEST(PlannerFrameAdapter, ConvertsArbitraryWorldYawAndOriginThroughSourceCamera) {
  const Eigen::Vector3d offset(.06,.03,-.007),world(3.,-2.,1.);
  const Eigen::Quaterniond mount(Eigen::AngleAxisd(1.1,Eigen::Vector3d::UnitY()));
  const Eigen::Quaterniond q(Eigen::AngleAxisd(2.4,Eigen::Vector3d::UnitZ()));
  PlannerFrameAdapter adapter(offset,mount);
  for(double t:{10.,10.02}) {
    adapter.add_vio({t,world,q});
    adapter.add_local({t,{.4,2.,-1.},1.5});
  }
  const auto tf=adapter.at(10.01);ASSERT_TRUE(tf);
  const Eigen::Vector3d optical(.02,-.08,1.3);
  const Eigen::Vector3d global=world+q*(offset+mount*optical);
  const Eigen::Vector3d expected(.4+1.3*std::cos(1.5)-.02*std::sin(1.5),
    2.+1.3*std::sin(1.5)+.02*std::cos(1.5),-1.08);
  EXPECT_LT((tf->point(global)-expected).norm(),1e-10);
  EXPECT_NEAR(tf->rotation.determinant(),1.,1e-10);
  EXPECT_FALSE(adapter.at(9.99));EXPECT_FALSE(adapter.at(10.03));
  adapter.clear();EXPECT_FALSE(adapter.at(10.01));
}
TEST(PlannerFrameAdapter, RejectsGapsRewindsAndMalformedAttitude) {
  PlannerFrameAdapter adapter(Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity());
  for(double t:{10.,10.1}) {
    adapter.add_vio({t,Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity()});
    adapter.add_local({t,Eigen::Vector3d::Zero(),0.});
  }
  EXPECT_FALSE(adapter.at(10.05));
  adapter.add_vio({9.,Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity()});
  EXPECT_FALSE(adapter.at(10.05));
  adapter.add_vio({10.,Eigen::Vector3d::Zero(),Eigen::Quaterniond(0.,0.,0.,0.)});
  EXPECT_FALSE(adapter.at(10.));
}

TEST(PlannerFrameAdapter, RawOpticalObservationUsesSourcePoseAndClearsOnReset) {
  PlannerFrameAdapter adapter(Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity());
  adapter.add_local({10.,{1.,2.,-1.},0.});
  adapter.add_local({10.04,{1.04,2.,-1.},0.});
  auto frame=adapter.optical_at(10.02);ASSERT_TRUE(frame);
  EXPECT_LT((frame->point({.2,-.5,2.})-Eigen::Vector3d(3.02,2.2,-1.5)).norm(),1e-9);
  EXPECT_FALSE(adapter.optical_at(10.1));
  adapter.clear();EXPECT_FALSE(adapter.optical_at(10.02));
}
TEST(PlannerSplineRefinement, PreservesPositionDerivativesAndYawAcrossNonuniformKnots) {
  racing_planning::MinimumJerkCandidateRequest r;
  r.start.translation.position={.2,-1.,.8};r.start.translation.velocity={.02,-.03,.04};
  r.start.yaw.unwrapped_yaw_rad=1.2;
  r.terminal.translation.position={2.,3.,1.};r.terminal.yaw.unwrapped_yaw_rad=1.5;
  r.interior_positions_m={{.8,.7,1.3},{1.5,2.2,.9}};
  r.interior_yaw_states={r.start.yaw,r.terminal.yaw};r.piece_durations_s={1.8,1.3,2.1};
  auto built=racing_planning::build_uncertified_global_spline_minimum_jerk_candidate(r);
  ASSERT_TRUE(built.candidate);
  const auto& original=built.candidate->trajectory();
  ASSERT_TRUE(refine_planner_spline(original));
  EXPECT_EQ(refine_planner_spline(original)->piece_count(),12U);
  EXPECT_FALSE(refine_planner_spline(original,1));
  EXPECT_FALSE(refine_planner_spline(original,9));
  for(int subdivisions:{2,4,8}) {
    SCOPED_TRACE(subdivisions);
    const auto refined=refine_planner_spline(original,subdivisions);
    ASSERT_TRUE(refined);EXPECT_EQ(refined->piece_count(),3U*subdivisions);
    for(int i=0;i<=520;++i) {
      const double time=original.duration_s()*i/520.;
      const auto a=original.sample_at(time),b=refined->sample_at(time);ASSERT_TRUE(a);ASSERT_TRUE(b);
      for(int j=0;j<3;++j) {
        EXPECT_NEAR(a->translation.position[j],b->translation.position[j],1e-10);
        EXPECT_NEAR(a->translation.velocity[j],b->translation.velocity[j],1e-9);
        EXPECT_NEAR(a->translation.acceleration[j],b->translation.acceleration[j],1e-8);
      }
      EXPECT_NEAR(a->yaw.unwrapped_yaw_rad,b->yaw.unwrapped_yaw_rad,1e-10);
      EXPECT_NEAR(a->yaw.yaw_rate_rad_s,b->yaw.yaw_rate_rad_s,1e-9);
      EXPECT_NEAR(a->yaw.yaw_acceleration_rad_s2,b->yaw.yaw_acceleration_rad_s2,1e-8);
    }
  }
}
TEST(PlannerExecutionClock, IntegratesRampAndZeroFeedforwardHold) {
  auto step=planner_clock_step(.02,1.,0.,.3,false);ASSERT_TRUE(step);
  EXPECT_NEAR(step->scale,.994,1e-12);EXPECT_NEAR(step->advance_s,.01994,1e-12);
  EXPECT_NEAR(step->scale_rate_s,-.3,1e-12);
  step=planner_clock_step(.02,.003,0.,.3,false);ASSERT_TRUE(step);
  EXPECT_NEAR(step->advance_s,.000015,1e-12);EXPECT_EQ(step->scale,0.);
  EXPECT_EQ(step->scale_rate_s,0.);
  step=planner_clock_step(.02,1.,1.,.3,true);ASSERT_TRUE(step);
  EXPECT_EQ(step->advance_s,0.);EXPECT_EQ(step->scale,0.);EXPECT_EQ(step->scale_rate_s,0.);
  EXPECT_FALSE(planner_clock_step(.21,1.,1.,.3,false));
  EXPECT_FALSE(planner_clock_step(.02,1.,1.,0.,false));
}
}
