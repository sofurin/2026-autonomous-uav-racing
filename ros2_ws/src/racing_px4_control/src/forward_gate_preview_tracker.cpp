#include "racing_px4_control/forward_gate_preview_tracker.hpp"
#include <cmath>
#include <limits>
namespace racing_px4_control {
namespace {using V=Eigen::Vector3d;V vec(const std::array<double,3>& a) {return V(a.data());}}
void ForwardGatePreviewTracker::observe(std::uint32_t epoch,const std::array<double,3>& center,
  double yaw,double source,double now,const std::vector<PreviewDetection>& batch,unsigned expected_shape)
{
  if(!std::isfinite(source) || !std::isfinite(now) || source>now || now-source>.15 ||
    !std::isfinite(yaw) || !vec(center).allFinite() || batch.size()>32) return;
  if(epoch==std::numeric_limits<std::uint32_t>::max() ||
    (expected_shape!=1 && expected_shape!=2)) return;
  if(epoch!=epoch_ || expected_shape!=expected_shape_) {
    reset(last_source_);epoch_=epoch;expected_shape_=expected_shape;
  }
  if(source<=last_source_) return;
  last_source_=source;
  if(confirmed_ && source-confirmed_->source_time_s>.8) confirmed_.reset();
  while(!samples_.empty() && source-samples_.front().source_time_s>.6) samples_.pop_front();
  const V forward(std::cos(yaw),std::sin(yaw),0.);
  std::optional<PlannerObservation> selected;
  for(const auto& d:batch) {
    const auto& g=d.gate;const V n=vec(g.normal),target=vec(g.target);
    if(d.shape!=expected_shape_ || d.partial || !g.complete_frame || !std::isfinite(d.quality) ||
      d.quality<.6 || d.quality>1. || !target.allFinite() || !n.allFinite() ||
      std::abs(n.norm()-1.)>1e-6 || (-n).dot(forward)<std::cos(.35)) continue;
    const V delta=target-vec(center);const double along=delta.dot(forward);
    if(along<1. || along>4. || (delta-along*forward).norm()>1.) continue;
    if(selected) {samples_.clear();confirmed_.reset();candidate_.reset();anchor_.reset();partial_samples_.clear();partial_candidate_.reset();return;} // Ambiguous frame.
    selected=g;
  }
  if(!selected) return; // Missing/partial observations cannot refresh evidence.
  selected->source_time_s=source;selected->epoch=epoch+1;
  bool consistent=!confirmed_ || ((vec(selected->target)-vec(confirmed_->target)).norm()<=.15 &&
    vec(selected->normal).dot(vec(confirmed_->normal))>=std::cos(.20));
  if(anchor_ && source-anchor_->source_time_s<=2. &&
    ((vec(selected->target)-vec(anchor_->target)).norm()>.15 ||
    vec(selected->normal).dot(vec(anchor_->normal))<std::cos(.20))) consistent=false;
  for(const auto& old:samples_) if((vec(selected->target)-vec(old.target)).norm()>.15 ||
    vec(selected->normal).dot(vec(old.normal))<std::cos(.20)) consistent=false;
  if(!consistent) {samples_.clear();confirmed_.reset();candidate_.reset();anchor_.reset();partial_samples_.clear();partial_candidate_.reset();}
  // Identity belongs to the surviving consistent evidence, not to the tighter
  // approach-candidate admission result. A temporary precision failure must not
  // relabel the same track when its longer confirmation window succeeds.
  selected->track_id=!samples_.empty() ? samples_.back().track_id :
    confirmed_ ? confirmed_->track_id : next_id_++;
  samples_.push_back(*selected);
  // Keep the window's oldest anchor even when the image rate exceeds 80 Hz;
  // otherwise a 32-element FIFO can never span the required 0.4 seconds.
  if(samples_.size()>32) samples_.erase(samples_.begin()+1);
  bool tight=samples_.size()>=2 && source-samples_.front().source_time_s>=.03;
  for(std::size_t i=0;i<samples_.size() && tight;++i)
    for(std::size_t j=0;j<i;++j)
      if((vec(samples_[i].target)-vec(samples_[j].target)).norm()>.08 ||
        vec(samples_[i].normal).dot(vec(samples_[j].normal))<std::cos(.10)) tight=false;
  if(tight) {
    auto cue=*selected;V point=V::Zero(),normal=V::Zero();
    for(const auto& g:samples_) {point+=vec(g.target);normal+=vec(g.normal);}
    point/=samples_.size();normal.normalize();
    cue.target={point.x(),point.y(),point.z()};cue.normal={normal.x(),normal.y(),normal.z()};
    cue.polygon.clear();cue.error_region_checked=false;cue.error_region_nonempty=false;
    cue.center_error_m=-1.;cue.normal_error_rad=-1.;cue.in_plane_error_rad=-1.;
    candidate_=std::move(cue);
    anchor_=candidate_;partial_samples_.clear();partial_candidate_.reset();
  } else candidate_.reset();
  if(samples_.size()<4) return;
  const double span=source-samples_.front().source_time_s;
  if(span<.4) {
    // A brief view between gates can contain enough distinct observations but
    // disappear before 0.4 s. Admit a 0.2 s window only with tighter pairwise
    // geometry; retain the original longer window for noisier observations.
    if(span<.2) return;
    for(std::size_t i=0;i<samples_.size();++i)
      for(std::size_t j=0;j<i;++j)
        if((vec(samples_[i].target)-vec(samples_[j].target)).norm()>.08 ||
          vec(samples_[i].normal).dot(vec(samples_[j].normal))<std::cos(.10)) return;
  }
  V point=V::Zero(),normal=V::Zero();
  for(const auto& g:samples_) {point+=vec(g.target);normal+=vec(g.normal);}
  point/=samples_.size();normal.normalize();
  selected->target={point.x(),point.y(),point.z()};
  selected->normal={normal.x(),normal.y(),normal.z()};
  // Averaging a point/normal does not manufacture a physical opening or pose
  // error certificate. The downstream preview never treats this as authority.
  selected->polygon.clear();selected->error_region_checked=false;selected->error_region_nonempty=false;
  selected->center_error_m=-1.;selected->normal_error_rad=-1.;selected->in_plane_error_rad=-1.;
  confirmed_=*selected;anchor_=confirmed_;
}

bool valid_partial_approach_observation(const PlannerObservation& o,double now) {
  if(o.complete_frame || !o.approach_anchor || o.epoch==0 || !o.track_id ||
    !o.error_region_checked || !std::isfinite(o.center_error_m) || o.center_error_m<0. ||
    o.center_error_m>.15 || !std::isfinite(now) || !std::isfinite(o.source_time_s) ||
    now<o.source_time_s || now-o.source_time_s>.2) return false;
  const auto& a=*o.approach_anchor;
  return std::isfinite(a.source_time_s) && a.source_time_s<=o.source_time_s &&
    now-a.source_time_s<=2. && vec(o.target).allFinite() && vec(o.normal).allFinite() &&
    vec(a.target).allFinite() && vec(a.normal).allFinite() &&
    std::abs(vec(o.normal).norm()-1.)<=1e-6 && std::abs(vec(a.normal).norm()-1.)<=1e-6 &&
    (vec(o.target)-vec(a.target)).norm()<=.25 && vec(o.normal).dot(vec(a.normal))>=std::cos(.10);
}
void ForwardGatePreviewTracker::observe_partial(const PlannerObservation& observation,double now) {
  if(!anchor_ || expected_shape_!=1 || observation.epoch!=anchor_->epoch || !std::isfinite(now) || !std::isfinite(observation.source_time_s) ||
    observation.source_time_s>now || now-observation.source_time_s>.2 ||
    observation.source_time_s<=last_partial_source_) return;
  last_partial_source_=observation.source_time_s;
  auto cue=observation;
  cue.track_id=anchor_->track_id;
  cue.approach_anchor=ApproachAnchor{anchor_->source_time_s,anchor_->target,anchor_->normal};
  if(!valid_partial_approach_observation(cue,now)) {
    partial_samples_.clear();partial_candidate_.reset();return;
  }
  bool consistent=partial_samples_.empty() ||
    cue.source_time_s-partial_samples_.back().source_time_s<=.3;
  for(const auto& old:partial_samples_) if((vec(cue.target)-vec(old.target)).norm()>.08 ||
    vec(cue.normal).dot(vec(old.normal))<std::cos(.10)) consistent=false;
  if(!consistent) {partial_samples_.clear();partial_candidate_.reset();}
  partial_samples_.push_back(cue);
  while(partial_samples_.size()>16) partial_samples_.erase(partial_samples_.begin()+1);
  if(partial_samples_.size()>=2 && cue.source_time_s-partial_samples_.front().source_time_s>=.03) {
    // Keep the original source stamp and partial classification. This refreshes
    // neither the full anchor nor confirmed(), and never grants gate passage.
    partial_candidate_=std::move(cue);
    partial_samples_.clear();partial_samples_.push_back(*partial_candidate_);
  }
}
std::optional<PlannerObservation> ForwardGatePreviewTracker::confirmed(double now) const {
  if(!confirmed_ || !std::isfinite(now) || now<confirmed_->source_time_s ||
    now-confirmed_->source_time_s>.8) return {};
  return confirmed_;
}
std::optional<PlannerObservation> ForwardGatePreviewTracker::approach_candidate(double now) const {
  if(partial_candidate_ && valid_partial_approach_observation(*partial_candidate_,now)) return partial_candidate_;
  if(!candidate_ || !std::isfinite(now) || now<candidate_->source_time_s ||
    now-candidate_->source_time_s>.8) return {};
  return candidate_;
}
}
