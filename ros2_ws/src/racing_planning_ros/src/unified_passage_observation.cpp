#include "racing_planning_ros/unified_passage_observation.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace racing_planning_ros {
namespace {
using A=racing_interfaces::msg::PartialPassageAssessment;
std::string model_key(const A & a,uint8_t shape,double radius=0.) {
  std::ostringstream out;out<<std::setprecision(17)<<a.model_profile<<'|'<<int(shape)<<'|'
    <<a.assumed_outer_width_m<<'|'<<a.assumed_opening_width_m<<'|'<<a.assumed_opening_height_m<<'|'
    <<a.assumed_plane_body_width_m<<'|'<<a.assumed_plane_body_height_m<<'|'
    <<a.assumed_pose_error_m<<'|'<<a.assumed_tracking_error_m<<'|'<<a.assumed_safety_margin_m<<'|'
    <<a.max_source_age_s<<'|'<<radius;
  for(double h:a.assumed_outer_heights_m)out<<'|'<<h;
  return out.str();
}
racing_interfaces::msg::NominalApertureBudget nominal_budget(const A& a) {
  racing_interfaces::msg::NominalApertureBudget b;b.version=b.VERSION_EMBEDDED_V1;
  b.body_width_m=a.assumed_plane_body_width_m;b.body_height_m=a.assumed_plane_body_height_m;
  b.tracking_error_m=a.assumed_tracking_error_m;b.safety_margin_m=a.assumed_safety_margin_m;
  return b;
}
void evaluate_position_budget(PassageEvidence & e,double extra) {
  ConditionalPlaneRegion r;r.additional_error_m=extra;
  const auto inverse=e.region.orientation.conjugate();
  for(const auto & v:e.region.polygon) {
    const Eigen::Vector3d local=inverse*(v-e.region.center);r.vertices.push_back({local.x(),local.y()});
  }
  const auto check=intersect_conditional_regions({r});
  e.error_region_checked=check.status!=ConditionalRegionStatus::InvalidInput;
  e.error_region_nonempty=check.status==ConditionalRegionStatus::Nonempty;
  // This is only an extra positional projection diagnostic; negative angular
  // bounds remain unknown and path clearance is never asserted.
}
void choose_target(WorldPassageRegion & r) {
  r.target.setZero();for(const auto & p:r.polygon)r.target+=p;
  r.target/=static_cast<double>(r.polygon.size()); // Convex combination, inside.
}
void constrain_existing_target(WorldPassageRegion & r) {
  // The ingress already validated this target in the partial plane. A full
  // merge can narrow the polygon: retain the target if still inside, otherwise
  // use its nearest point on the new convex boundary. Never enlarge geometry.
  const Eigen::Vector3d normal=r.orientation*Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d target=r.target-normal*normal.dot(r.target-r.center);
  Eigen::Vector3d nearest=target;
  double best=std::numeric_limits<double>::infinity();bool inside=true;
  for(size_t i=0;i<r.polygon.size();++i) {
    const auto& a=r.polygon[i];
    const Eigen::Vector3d edge=r.polygon[(i+1)%r.polygon.size()]-a;
    inside=inside && edge.cross(target-a).dot(normal)>=0.;
    const double t=std::clamp(edge.dot(target-a)/edge.squaredNorm(),0.,1.);
    const Eigen::Vector3d point=a+t*edge;
    const double distance=(point-target).squaredNorm();
    if(distance<best) {best=distance;nearest=point;}
  }
  r.target=inside?target:nearest;
}
racing_interfaces::msg::FullPassageSource full_source(
    const PassageEvidence& e,uint32_t index) {
  racing_interfaces::msg::FullPassageSource s;
  s.version=1;s.header=e.region.header;s.source_frame_index=index;
  s.shape=e.shape;s.model_key=e.model_key;s.nominal_budget=e.nominal_budget;
  const auto point=[](const Eigen::Vector3d& v) {
    geometry_msgs::msg::Point p;p.x=v.x();p.y=v.y();p.z=v.z();return p;
  };
  s.plane_pose.position=point(e.region.center);
  auto& q=s.plane_pose.orientation;
  q.w=e.region.orientation.w();q.x=e.region.orientation.x();
  q.y=e.region.orientation.y();q.z=e.region.orientation.z();
  s.crossing_target=point(e.region.target);
  for(const auto& v:e.region.polygon)s.nominal_region.push_back(point(v));
  for(const auto& v:e.opening_region)s.opening_region.push_back(point(v));
  s.quality=e.quality;s.center_error_m=e.center_error_m;
  s.normal_error_rad=e.normal_error_rad;s.in_plane_error_rad=e.in_plane_error_rad;
  s.error_region_checked=e.error_region_checked;s.error_region_nonempty=e.error_region_nonempty;
  return s;
}
}
std::optional<VerifiedRigidTransformAtBatch> full_passage_event_transform(
    const racing_interfaces::msg::GateDetectionArray & full,
    const SealedOpenVinsEventState & state) {
  if(!state.valid() || ros_event_time_token(full.header.stamp)!=state.exact_camera_event_time_token() ||
      full.header.frame_id!=state.global_from_camera().target_from_source.child_frame_id)return std::nullopt;
  auto transform=state.global_from_camera();
  // Same image/extrinsic/VIO event, separately admitted producer sequence.
  transform.source_frame_index=full.source_frame_index;
  return transform;
}
static PassageObservationResult merge_regions(const A & a,const std::vector<A>& inputs,
    const GateObservationBatchConversionResult & full,const SealedOpenVinsEventState & state) {
  if(!state.valid() || !valid_partial_passage_profile(a) || !a.assessment_only ||
      ros_event_time_token(a.header.stamp)!=state.exact_camera_event_time_token() ||
      a.source_frame_index!=state.source_frame_index() ||
      a.header.frame_id!=state.global_from_camera().target_from_source.child_frame_id)return {};
  std::vector<PassageEvidence> partials;
  for(const auto& input:inputs) {
    if(input.header!=a.header || input.source_frame_index!=a.source_frame_index ||
        input.target_epoch!=a.target_epoch || model_key(input,1)!=model_key(a,1))return {};
    auto geometry=convert_partial_passage_geometry(input,state);if(!geometry)return {};
    PassageEvidence e;e.region=std::move(*geometry);e.shape=1;e.source_mask=2;
    e.model_key=model_key(a,1);e.quality=1.;e.nominal_budget=nominal_budget(a);
    double range=0.;for(const auto & v:input.feasible_polygon)
      range=std::max(range,Eigen::Vector3d(v.x,v.y,v.z).norm());
    const auto & t=state.global_from_camera();
    const double extra=t.translation_uncertainty_m+range*t.rotation_uncertainty_rad;
    e.center_error_m=a.assumed_pose_error_m+extra;
    evaluate_position_budget(e,extra);
    for(const auto& previous:partials)
      if((previous.region.center-e.region.center).norm()<=.3)
        return {PassageObservationStatus::Ambiguous,{}};
    partials.push_back(std::move(e));
  }
  PassageObservationResult result;result.status=PassageObservationStatus::Accepted;
  if(full.accepted()) {
    if(full.exact_event_time_token()!=state.exact_camera_event_time_token() ||
        full.converted_world_frame_id()!=state.world_header().frame_id ||
        full.apertures().size()!=full.batch()->observations.size())return {};
    for(size_t i=0;i<full.apertures().size();++i) {
      const auto & o=full.batch()->observations[i];const auto & g=full.apertures()[i];
      if(o.partial && o.shape!=racing_planning::GateShape::Circle)continue;
      PassageEvidence e;e.shape=static_cast<uint8_t>(o.shape);e.source_mask=o.partial?2:1;e.quality=o.quality;
      e.nominal_budget=nominal_budget(a);
      e.center_error_m=o.center_uncertainty_m;e.normal_error_rad=o.normal_angle_uncertainty_rad;
      e.in_plane_error_rad=e.shape==2?0.:g.in_plane_angle_uncertainty_rad;
      if(o.partial) {
        // The fitted continuation has no calibrated angular/position bound.
        e.center_error_m=e.normal_error_rad=e.in_plane_error_rad=-1.;
      }
      e.region.header=state.world_header();e.region.complete_frame=!o.partial;
      e.region.center=Eigen::Vector3d(o.center.data());
      Eigen::Matrix3d axes;axes.col(0)=Eigen::Vector3d(g.world_width_axis.data());
      axes.col(1)=Eigen::Vector3d(g.world_height_axis.data());axes.col(2)=Eigen::Vector3d(o.normal.data());
      e.region.orientation=Eigen::Quaterniond(axes).normalized();
      const double margin=a.assumed_tracking_error_m+a.assumed_safety_margin_m;
      std::vector<Eigen::Vector3d> local;
      if(e.shape==1) {
        if(std::abs(g.nominal_opening_width_m-a.assumed_opening_width_m)>1e-6 ||
            std::abs(g.nominal_opening_height_m-a.assumed_opening_height_m)>1e-6)return {};
        const double x=.5*(a.assumed_opening_width_m-a.assumed_plane_body_width_m)-margin;
        const double y=.5*(a.assumed_opening_height_m-a.assumed_plane_body_height_m)-margin;
        if(x<=0. || y<=0.)return {};
        local={{-x,-y,0.},{x,-y,0.},{x,y,0.},{-x,y,0.}};e.model_key=model_key(a,1);
      } else if(e.shape==2) {
        const double radius=g.nominal_opening_radius_m-
          .5*std::hypot(a.assumed_plane_body_width_m,a.assumed_plane_body_height_m)-margin;
        if(radius<=0.)continue;
        for(int k=0;k<32;++k) {
          const double angle=2.*3.141592653589793*k/32.;
          local.push_back({radius*std::cos(angle),radius*std::sin(angle),0.});
        }
        e.model_key=model_key(a,2,g.nominal_opening_radius_m);
      } else return {};
      for(const auto & v:local)e.region.polygon.push_back(e.region.center+e.region.orientation*v);
      if(!o.partial) {
        e.opening_region_version=1;
        if(e.shape==1) {
          const double x=.5*a.assumed_opening_width_m,y=.5*a.assumed_opening_height_m;
          for(const Eigen::Vector3d& v:std::vector<Eigen::Vector3d>{{-x,-y,0.},{x,-y,0.},{x,y,0.},{-x,y,0.}})
            e.opening_region.push_back(e.region.center+e.region.orientation*v);
        } else {
          for(int k=0;k<32;++k) {
            const double angle=2.*3.141592653589793*k/32.;
            const Eigen::Vector3d v(g.nominal_opening_radius_m*std::cos(angle),g.nominal_opening_radius_m*std::sin(angle),0.);
            e.opening_region.push_back(e.region.center+e.region.orientation*v);
          }
        }
      }
      choose_target(e.region);
      if(!o.partial)evaluate_position_budget(e,e.center_error_m);
      if(!o.partial && e.quality>=.5)
        e.full_source=full_source(e,full.source_frame_index());
      result.observations.push_back(std::move(e));
    }
  }
  std::vector<int> assignments(partials.size(),-1);
  std::vector<bool> used(result.observations.size(),false);
  for(size_t p=0;p<partials.size();++p) {
    const auto& partial=partials[p];
    int match=-1;
    for(size_t i=0;i<result.observations.size();++i) {
      const auto & e=result.observations[i];
      if((partial.region.center-e.region.center).norm()>.3)continue;
      const Eigen::Quaterniond reverse(0.,0.,0.,1.);
      if(e.shape!=1 || e.model_key!=partial.model_key || e.nominal_budget!=partial.nominal_budget || match>=0 ||
          std::min(partial.region.orientation.angularDistance(e.region.orientation),
            partial.region.orientation.angularDistance(e.region.orientation*reverse))>.2)
        return {PassageObservationStatus::Ambiguous,{}};
      match=static_cast<int>(i);
    }
    if(match>=0 && used[match])return {PassageObservationStatus::Ambiguous,{}};
    assignments[p]=match;if(match>=0)used[match]=true;
  }
  for(size_t p=0;p<partials.size();++p) {
    auto& partial=partials[p];const int match=assignments[p];
    if(match>=0) {
      const auto & e=result.observations[match];
      if(e.quality>=.5) {
        auto common=common_nominal_passage_region(partial.region,e.region);
        if(common.status!=ConditionalRegionStatus::Nonempty || common.vertices.size()>32)
          return {PassageObservationStatus::Ambiguous,{}};
        partial.region.polygon.clear();
        for(const auto & v:common.vertices)partial.region.polygon.push_back(partial.region.center+
          partial.region.orientation*Eigen::Vector3d(v[0],v[1],0.));
        partial.source_mask=3;partial.region.complete_frame=true;
        partial.center_error_m=std::max(partial.center_error_m,e.center_error_m);
        // Preserve the complete source in its own plane, independently of
        // this narrower partial-frame intersection and its unknown angles.
        partial.full_source=e.full_source;
        // A full observation cannot supply the missing partial angular bound.
        evaluate_position_budget(partial,partial.center_error_m);
        constrain_existing_target(partial.region);
      }
    }
  }
  std::vector<PassageEvidence> merged;
  for(size_t i=0;i<result.observations.size();++i)
    if(!used[i])merged.push_back(std::move(result.observations[i]));
  for(auto& partial:partials)merged.push_back(std::move(partial));
  result.observations=std::move(merged);
  if(result.observations.size()>8)return {};
  return result;
}
PassageObservationResult merge_passage_observations(const A& a,
    const GateObservationBatchConversionResult& full,const SealedOpenVinsEventState& state) {
  if(a.status==A::STATUS_AMBIGUOUS)return {PassageObservationStatus::Ambiguous,{}};
  if(a.status==A::STATUS_CONDITIONAL_REGION)return merge_regions(a,{a},full,state);
  if(!valid_partial_passage_absence(a))return {};
  return merge_regions(a,{},full,state);
}
PassageObservationResult merge_passage_observations(
    const racing_interfaces::msg::PartialPassageAssessmentBatch& batch,
    const GateObservationBatchConversionResult& full,const SealedOpenVinsEventState& state) {
  const auto& a=batch.context;
  if(!valid_partial_passage_absence(a) || batch.region_candidate_count!=batch.regions.size() ||
      batch.regions.size()>8)return {};
  return merge_regions(a,{batch.regions.begin(),batch.regions.end()},full,state);
}
} // namespace racing_planning_ros
