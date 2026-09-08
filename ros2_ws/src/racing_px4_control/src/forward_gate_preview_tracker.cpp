#include "racing_px4_control/forward_gate_preview_tracker.hpp"
#include <cmath>
namespace racing_px4_control {
namespace {using V=Eigen::Vector3d;V vec(const std::array<double,3>& a) {return V(a.data());}}
void ForwardGatePreviewTracker::observe(std::uint32_t epoch,const std::array<double,3>& center,
  double yaw,double source,double now,const std::vector<PreviewDetection>& batch)
{
  if(!std::isfinite(source) || !std::isfinite(now) || source>now || now-source>.15 ||
    !std::isfinite(yaw) || !vec(center).allFinite() || batch.size()>32) return;
  if(epoch!=epoch_) {reset(source);epoch_=epoch;return;}
  if(epoch!=0 || source<=last_source_) return;
  last_source_=source;
  if(confirmed_ && source-confirmed_->source_time_s>.8) confirmed_.reset();
  while(!samples_.empty() && source-samples_.front().source_time_s>.6) samples_.pop_front();
  const V forward(std::cos(yaw),std::sin(yaw),0.);
  std::optional<PlannerObservation> selected;
  for(const auto& d:batch) {
    const auto& g=d.gate;const V n=vec(g.normal),target=vec(g.target);
    if(d.shape!=1 || d.partial || !g.complete_frame || !std::isfinite(d.quality) ||
      d.quality<.6 || d.quality>1. || !target.allFinite() || !n.allFinite() ||
      std::abs(n.norm()-1.)>1e-6 || (-n).dot(forward)<std::cos(.35)) continue;
    const V delta=target-vec(center);const double along=delta.dot(forward);
    if(along<1. || along>4. || (delta-along*forward).norm()>1.) continue;
    if(selected) {samples_.clear();confirmed_.reset();candidate_.reset();return;} // Ambiguous frame.
    selected=g;
  }
  if(!selected) return; // Missing/partial observations cannot refresh evidence.
  selected->source_time_s=source;selected->epoch=epoch+1;
  bool consistent=!confirmed_ || ((vec(selected->target)-vec(confirmed_->target)).norm()<=.15 &&
    vec(selected->normal).dot(vec(confirmed_->normal))>=std::cos(.20));
  for(const auto& old:samples_) if((vec(selected->target)-vec(old.target)).norm()>.15 ||
    vec(selected->normal).dot(vec(old.normal))<std::cos(.20)) consistent=false;
  if(!consistent) {samples_.clear();confirmed_.reset();candidate_.reset();}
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
    cue.track_id=candidate_ ? candidate_->track_id : next_id_++;
    cue.polygon.clear();cue.error_region_checked=false;cue.error_region_nonempty=false;
    cue.center_error_m=-1.;cue.normal_error_rad=-1.;cue.in_plane_error_rad=-1.;
    candidate_=std::move(cue);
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
  selected->track_id=confirmed_ ? confirmed_->track_id : candidate_ ? candidate_->track_id : next_id_++;
  // Averaging a point/normal does not manufacture a physical opening or pose
  // error certificate. The downstream preview never treats this as authority.
  selected->polygon.clear();selected->error_region_checked=false;selected->error_region_nonempty=false;
  selected->center_error_m=-1.;selected->normal_error_rad=-1.;selected->in_plane_error_rad=-1.;
  confirmed_=*selected;
}
std::optional<PlannerObservation> ForwardGatePreviewTracker::confirmed(double now) const {
  if(!confirmed_ || !std::isfinite(now) || now<confirmed_->source_time_s ||
    now-confirmed_->source_time_s>.8) return {};
  return confirmed_;
}
std::optional<PlannerObservation> ForwardGatePreviewTracker::approach_candidate(double now) const {
  if(!candidate_ || !std::isfinite(now) || now<candidate_->source_time_s ||
    now-candidate_->source_time_s>.8) return {};
  return candidate_;
}
}
