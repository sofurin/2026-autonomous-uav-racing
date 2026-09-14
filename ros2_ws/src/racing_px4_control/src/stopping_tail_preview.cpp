#include "racing_px4_control/stopping_tail_preview.hpp"
#include "racing_px4_control/two_gate_preview.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <limits>
namespace racing_px4_control {
StoppingTailPreview prepare_stopping_tail_preview(
  const racing_planning::GlobalSplineContinuousWitness& active,
  const PlannerObservation& current, const PlannerObservation& next,
  double elapsed, double lead, double now, const PlannerCrossingPolicy& policy,bool approach_only)
{
  StoppingTailPreview out;
  const auto reject=[&](const char* reason) {out.reason=reason;return out;};
  if(!valid_planner_policy(policy) || !explicit_planner_route(policy) ||
    !std::isfinite(elapsed) || !std::isfinite(lead) || !std::isfinite(now) ||
    elapsed<0. || lead<.02 || lead>.6 || elapsed+lead>=active.trajectory().duration_s())
    return reject("invalid_tail_preview_request");
  if(current.epoch==std::numeric_limits<std::uint32_t>::max() || next.epoch!=current.epoch+1 || next.epoch>=policy.maximum_gate_count || !current.track_id || !next.track_id ||
    current.track_id==next.track_id ||
    (!next.complete_frame && (!approach_only || !valid_partial_approach_observation(next,now))))
    return reject("invalid_tail_gate_identity");
  using V=Eigen::Vector3d;
  const V center(current.target.data()),normal(current.normal.data());
  if(!center.allFinite() || !normal.allFinite() || std::abs(normal.norm()-1.)>1e-6)
    return reject("invalid_current_gate_geometry");
  out.seam_elapsed_s=elapsed+lead;
  const auto seam=active.trajectory().sample_at(out.seam_elapsed_s);
  if(!seam) return reject("tail_seam_unavailable");
  const auto& state=seam->translation;
  const V delta=V(state.position.data())-center;
  const double along=delta.dot(-normal);
  if(along<.25 || along>policy.post_distance_m ||
    (delta+along*normal).norm()>.12 || V(state.velocity.data()).dot(-normal)<.1)
    return reject("seam_not_on_cleared_moving_tail");
  const double yaw=seam->yaw.unwrapped_yaw_rad;
  if(std::abs(seam->yaw.yaw_rate_rad_s)>1e-7 ||
    std::abs(seam->yaw.yaw_acceleration_rad_s2)>1e-7)
    return reject("rotating_seam_unsupported");
  const V next_normal(next.normal.data());
  if(!next_normal.allFinite() || (-next_normal).dot(V(std::cos(yaw),std::sin(yaw),0.))<std::cos(.20))
    return reject("unsupported_tail_turn");
  auto candidate=approach_only ? build_candidate_gate_approach(current,next,state,yaw,now,policy) :
    build_forward_gate_preview(next,state,yaw,now,policy);
  if(candidate.witness) {
    // Convex-hull floating-point screen: the suffix must stay beyond the
    // first gate's clearance plane. This is not a physical aperture proof.
    for(const auto& point:candidate.witness->trajectory().translation_control_points_m())
      if((V(point.data())-center).dot(-normal)<.25-1e-10)
        return reject("suffix_reenters_current_gate_clearance");
  }
  out.crossing=std::move(candidate.crossing);
  out.witness=std::move(candidate.witness);
  out.reason=out.witness ? (approach_only ? "candidate_gate_approach_ready" : "stopping_tail_preview_ready") : candidate.reason;
  // Full-speed prediction of the direct-observation age limit. Remembered
  // target activation has separate bounded persistence and admission checks;
  // no observation is refreshed here.
  out.observation_age_at_seam_s=now+lead-next.source_time_s;
  out.observation_fresh_at_seam=std::isfinite(out.observation_age_at_seam_s) &&
    out.observation_age_at_seam_s>=0. && out.observation_age_at_seam_s<=policy.maximum_age_s;
  return out;
}
}
