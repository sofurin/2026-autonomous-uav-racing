#pragma once
#include "racing_perception_cpp/partial_passage_geometry.hpp"
#include <racing_interfaces/msg/partial_passage_assessment_batch.hpp>
namespace racing_perception_cpp {
struct PartialPassageProducts {
  racing_interfaces::msg::PartialPassageAssessment scalar;
  racing_interfaces::msg::PartialPassageAssessmentBatch batch;
};
inline PartialPassageProducts make_partial_passage_products(
    const racing_interfaces::msg::PartialPassageAssessment& context,
    const std::vector<ConditionalPassageGeometry>& candidates,bool scalar_rectangle_allowed) {
  using A=racing_interfaces::msg::PartialPassageAssessment;
  PartialPassageProducts out;out.scalar=context;out.batch.context=context;
  if(context.status!=A::STATUS_NO_REGION)return out;
  out.batch.region_candidate_count=static_cast<uint32_t>(candidates.size());
  if(candidates.size()>8)out.batch.context.status=A::STATUS_AMBIGUOUS;
  else for(const auto& region:candidates) {
    A message=context;message.status=A::STATUS_CONDITIONAL_REGION;message.region_candidate_count=1;
    const auto point=[](const Eigen::Vector3d& p) {
      geometry_msgs::msg::Point result;result.x=p.x();result.y=p.y();result.z=p.z();return result;
    };
    message.plane_pose.position=point(region.reference.center);
    Eigen::Matrix3d rotation;
    rotation.col(0)=region.reference.axis_x.normalized();
    rotation.col(2)=region.reference.normal.normalized();
    rotation.col(1)=rotation.col(2).cross(rotation.col(0)).normalized();
    const Eigen::Quaterniond q(rotation);
    message.plane_pose.orientation.x=q.x();message.plane_pose.orientation.y=q.y();
    message.plane_pose.orientation.z=q.z();message.plane_pose.orientation.w=q.w();
    for(const auto& vertex:region.polygon)message.feasible_polygon.push_back(point(vertex));
    message.preferred_point=point(region.preferred);message.target_point=point(region.target);
    out.batch.regions.push_back(std::move(message));
  }
  if(scalar_rectangle_allowed) {
    out.scalar.region_candidate_count=out.batch.region_candidate_count;
    if(candidates.size()==1)out.scalar=out.batch.regions.front();
    else if(candidates.size()>1)out.scalar.status=A::STATUS_AMBIGUOUS;
  }
  return out;
}
}
