#include "racing_planning_ros/unified_passage_store.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace racing_planning_ros {
namespace {
constexpr int64_t kFullMemoryMaximumAgeNs=500000000;
constexpr double kFullMemoryMaximumAgeS=.5;
// Camera cadence can put nine frame intervals just beyond 300 ms. This
// confirmation gap remains shorter than the independent full-source expiry.
constexpr double kConfirmationMaximumGapS=.35;
}
bool valid_passage_opening(const PassageEvidence& e) {
  if(e.opening_region_version==0)return e.opening_region.empty();
  if(e.opening_region_version!=1 || !e.region.complete_frame || e.source_mask!=1)return false;
  auto opening=e.region;opening.polygon=e.opening_region;
  if(common_nominal_passage_region(opening,opening).status!=ConditionalRegionStatus::Nonempty)return false;
  const auto n=e.region.orientation*Eigen::Vector3d::UnitZ();
  for(size_t i=0;i<opening.polygon.size();++i) {
    const auto& a=opening.polygon[i];const Eigen::Vector3d edge=opening.polygon[(i+1)%opening.polygon.size()]-a;
    for(const auto& v:e.region.polygon)if(edge.cross(v-a).dot(n)<-1e-8)return false;
  }
  return true;
}
bool valid_nominal_aperture_budget(const racing_interfaces::msg::NominalApertureBudget& b) {
  if(b.version==0)return b.body_width_m==0. && b.body_height_m==0. &&
    b.tracking_error_m==0. && b.safety_margin_m==0.;
  return b.version==1 && std::isfinite(b.body_width_m) && b.body_width_m>0. &&
    std::isfinite(b.body_height_m) && b.body_height_m>0. &&
    std::isfinite(b.tracking_error_m) && b.tracking_error_m>=0. &&
    std::isfinite(b.safety_margin_m) && b.safety_margin_m>=0.;
}
bool valid_full_passage_source(const PassageEvidence& e) {
  using Source=racing_interfaces::msg::FullPassageSource;
  const auto& s=e.full_source;
  if(s.version==0)return s==Source{};
  const bool remembered=s.version==2;
  const int64_t age_ns=(int64_t(e.region.header.stamp.sec)-int64_t(s.header.stamp.sec))*1000000000LL+
    int64_t(e.region.header.stamp.nanosec)-int64_t(s.header.stamp.nanosec);
  if((s.version!=1 && !remembered) || !ros_event_time_token(s.header.stamp) ||
      !ros_event_time_token(e.region.header.stamp) || s.header.frame_id!=e.region.header.frame_id ||
      (remembered?(e.source_mask!=2 || e.region.complete_frame || age_ns<=0 || age_ns>kFullMemoryMaximumAgeNs):
        (!(e.source_mask&1) || !e.region.complete_frame || s.header!=e.region.header)) ||
      s.shape!=e.shape || s.model_key!=e.model_key || s.nominal_budget!=e.nominal_budget ||
      (s.shape!=1 && s.shape!=2) || s.model_key.empty() || s.model_key.size()>2048 ||
      s.nominal_budget.version!=1 || !valid_nominal_aperture_budget(s.nominal_budget) ||
      !std::isfinite(s.quality) || s.quality<.5 || s.quality>1. ||
      !std::isfinite(s.center_error_m) || s.center_error_m<0. ||
      !std::isfinite(s.normal_error_rad) || s.normal_error_rad<0. ||
      !std::isfinite(s.in_plane_error_rad) ||
      (s.error_region_nonempty && !s.error_region_checked))return false;
  const auto vector=[](const geometry_msgs::msg::Point& p) {return Eigen::Vector3d(p.x,p.y,p.z);};
  PassageEvidence full;full.region.header=s.header;full.region.complete_frame=true;
  full.source_mask=1;full.opening_region_version=1;
  full.region.center=vector(s.plane_pose.position);full.region.target=vector(s.crossing_target);
  const auto& q=s.plane_pose.orientation;
  full.region.orientation=Eigen::Quaterniond(q.w,q.x,q.y,q.z);
  for(const auto& p:s.nominal_region)full.region.polygon.push_back(vector(p));
  for(const auto& p:s.opening_region)full.opening_region.push_back(vector(p));
  if(e.source_mask==1) {
    // With no partial merge the parent IS this full source, not a second
    // nearby pose that can be substituted while retaining its identity.
    if((e.region.center.array()!=full.region.center.array()).any() ||
        (e.region.target.array()!=full.region.target.array()).any() ||
        (e.region.orientation.coeffs().array()!=full.region.orientation.coeffs().array()).any() ||
        e.opening_region_version!=1 || e.region.polygon!=full.region.polygon ||
        e.opening_region!=full.opening_region || e.quality!=s.quality ||
        e.center_error_m!=s.center_error_m || e.normal_error_rad!=s.normal_error_rad ||
        e.in_plane_error_rad!=s.in_plane_error_rad ||
        e.error_region_checked!=s.error_region_checked ||
        e.error_region_nonempty!=s.error_region_nonempty)return false;
  }
  if(!valid_passage_opening(full) ||
      common_nominal_passage_region(full.region,full.region).status!=ConditionalRegionStatus::Nonempty ||
      common_nominal_passage_region(e.region,full.region).status!=ConditionalRegionStatus::Nonempty)
    return false;
  // Projection along the combined region's crossing lines. The retained
  // source must contain the combined nominal polygon; it cannot widen it.
  const auto contains=[&](const Eigen::Vector3d& point,const Eigen::Vector3d& normal) {
    for(size_t i=0;i<full.region.polygon.size();++i) {
      const auto& a=full.region.polygon[i];
      const Eigen::Vector3d edge=full.region.polygon[(i+1)%full.region.polygon.size()]-a;
      if(edge.cross(point-a).dot(normal)<-1e-8)return false;
    }
    return true;
  };
  const Eigen::Vector3d full_normal=full.region.orientation*Eigen::Vector3d::UnitZ();
  if(std::abs((full.region.target-full.region.center).dot(full_normal))>1e-7 ||
      !contains(full.region.target,full_normal))return false;
  if(remembered) {
    // Conditional association only: a new partial region may extend beyond an
    // old nominal region. Retaining both does not certify their intersection.
    const Eigen::Quaterniond reverse(0.,0.,0.,1.);
    if(e.shape==1 && std::min(e.region.orientation.angularDistance(full.region.orientation),
        e.region.orientation.angularDistance(full.region.orientation*reverse))>.2)return false;
  } else {
    const Eigen::Vector3d normal=e.region.orientation*Eigen::Vector3d::UnitZ();
    for(const auto& p:e.region.polygon)if(!contains(p,normal))return false;
  }
  return true;
}
namespace {
double seconds(const std_msgs::msg::Header & h) {return h.stamp.sec+h.stamp.nanosec*1e-9;}
Eigen::Vector3d normal(const PassageEvidence & e) {return e.region.orientation*Eigen::Vector3d::UnitZ();}
bool nearby(const PassageEvidence & a,const PassageEvidence & b) {
  return (a.region.center-b.region.center).norm()<=.3;
}
bool compatible(const PassageEvidence & a,const PassageEvidence & b) {
  if(!nearby(a,b) || a.shape!=b.shape || a.model_key!=b.model_key || a.nominal_budget!=b.nominal_budget ||
      normal(a).dot(normal(b))<std::cos(.2)) return false;
  if(a.shape==2)return true;
  const Eigen::Quaterniond reverse(0.,0.,0.,1.);
  return std::min(a.region.orientation.angularDistance(b.region.orientation),
    a.region.orientation.angularDistance(b.region.orientation*reverse))<=.2;
}
bool valid(const PassageEvidence & e,const std_msgs::msg::Header & h) {
  if(!valid_full_passage_source(e) || !valid_passage_opening(e) || !valid_nominal_aperture_budget(e.nominal_budget) || e.region.header!=h || (e.shape!=1 && e.shape!=2) || e.source_mask<1 || e.source_mask>3 ||
      e.model_key.empty() || e.model_key.size()>2048 || !std::isfinite(e.quality) ||
      e.quality<0. || e.quality>1. || !std::isfinite(e.center_error_m) ||
      !std::isfinite(e.normal_error_rad) || !std::isfinite(e.in_plane_error_rad) ||
      (e.error_region_nonempty && !e.error_region_checked))return false;
  return common_nominal_passage_region(e.region,e.region).status==ConditionalRegionStatus::Nonempty;
}
}
struct UnifiedPassageStore::Impl {
  struct Track {
    uint64_t id;
    PassageEvidence anchor,latest;
    unsigned count=0;
    double first=0.,last=0.,steady=0.,last_seen=0.;
    bool current=false,confirmed=false,seen=false;
    racing_interfaces::msg::FullPassageSource full_memory{};
    double full_memory_steady=0.;
  };
  std::vector<Track> tracks;
  std::optional<uint32_t> epoch;
  uint64_t token=0,next_id=1,target=0;
  uint32_t index=0;
  double last_source=0.,last_steady=0.;
  std::string frame;
  PassageStoreResult result;
  PassageStoreResult withdraw(PassageStoreStatus status,bool clear_support=false) {
    for(auto & t:tracks) {
      t.current=false;t.seen=false;
      if(clear_support){t.count=0;t.confirmed=false;}
      if(clear_support || status==PassageStoreStatus::Ambiguous ||
          (status==PassageStoreStatus::Missing && t.id==target))
        t.full_memory=racing_interfaces::msg::FullPassageSource{};
    }
    result={status,target,tracks.size(),{}};return result;
  }
  void expire_full_memory(double now,double steady) {
    for(auto& t:tracks) {
      if(t.full_memory.version && (now-seconds(t.full_memory.header)>kFullMemoryMaximumAgeS+1e-9 ||
          steady-t.full_memory_steady>kFullMemoryMaximumAgeS+1e-9))t.full_memory=racing_interfaces::msg::FullPassageSource{};
      if(!t.full_memory.version && t.latest.full_source.version==2)t.latest.full_source=racing_interfaces::msg::FullPassageSource{};
    }
    // A fresh current gate does not renew the validity of a retained future.
    for(size_t i=1;i<result.prefix.size();++i) {
      const auto& view=result.prefix[i];
      const auto t=std::find_if(tracks.begin(),tracks.end(),[&](const auto& t){return t.id==view.id;});
      if(t==tracks.end() || now-seconds(view.evidence.region.header)>kFullMemoryMaximumAgeS+1e-9 ||
          steady-t->steady>kFullMemoryMaximumAgeS+1e-9) {
        result.prefix.resize(i);break;
      }
    }
    for(auto& view:result.prefix)if(view.evidence.full_source.version==2) {
      const auto t=std::find_if(tracks.begin(),tracks.end(),[&](const auto& t){return t.id==view.id;});
      if(t==tracks.end() || !t->full_memory.version)view.evidence.full_source=racing_interfaces::msg::FullPassageSource{};
    }
  }
};
UnifiedPassageStore::UnifiedPassageStore():impl_(std::make_unique<Impl>()) {}
UnifiedPassageStore::~UnifiedPassageStore()=default;
void UnifiedPassageStore::reset(uint32_t epoch) {
  auto & s=*impl_;s.epoch=epoch;s.tracks.clear();s.target=0;s.frame.clear();
  s.result={}; // Exact source ordering and ID allocation survive mission resets.
}
void UnifiedPassageStore::advance_epoch(uint32_t epoch) {
  auto& s=*impl_;
  const auto active=std::find_if(s.tracks.begin(),s.tracks.end(),[&](const auto& t){return t.id==s.target;});
  if(!s.epoch || *s.epoch==std::numeric_limits<uint32_t>::max() || epoch!=*s.epoch+1 || active==s.tracks.end()) {
    reset(epoch);return;
  }
  const auto origin=active->latest.region.center;
  const Eigen::Vector3d forward=-normal(active->latest);
  s.tracks.erase(std::remove_if(s.tracks.begin(),s.tracks.end(),[&](const auto& t){
    const Eigen::Vector3d delta=t.latest.region.center-origin;
    const double along=delta.dot(forward);
    return t.id==s.target || along<.75 || along>8. ||
      (delta-along*forward).norm()>along || -forward.dot(normal(t.latest))<std::cos(.2);
  }),s.tracks.end());
  s.epoch=epoch;s.target=0;s.result={};
}
void UnifiedPassageStore::invalidate() {impl_->withdraw(PassageStoreStatus::InvalidInput,true);}
PassageStoreResult UnifiedPassageStore::observe(const std_msgs::msg::Header & header,
    uint32_t index,uint32_t epoch,const std::vector<PassageEvidence> & observations,
    const Eigen::Vector3d & head,double now,double steady,uint8_t expected_shape,const std::vector<uint8_t>& expected_prefix) {
  auto & s=*impl_;
  if(expected_prefix.size()>12 || std::any_of(expected_prefix.begin(),expected_prefix.end(),[](auto shape){return shape!=1 && shape!=2;}))
    return s.withdraw(PassageStoreStatus::InvalidInput,true);
  if(!expected_prefix.empty()) {
    if(expected_shape && expected_shape!=expected_prefix.front())
      return s.withdraw(PassageStoreStatus::InvalidInput,true);
    expected_shape=expected_prefix.front();
  }
  const auto token=ros_event_time_token(header.stamp);const double source=seconds(header);
  if(!s.epoch || epoch!=*s.epoch || !token || token<=s.token || index<=s.index ||
      header.frame_id.empty() || (!s.frame.empty() && s.frame!=header.frame_id) ||
      !head.allFinite() || !std::isfinite(now) || !std::isfinite(steady) || steady<0. ||
      (s.token && steady<s.last_steady) || now<source || now-source>.5 ||
      observations.size()>8 || expected_shape>2)
    return s.withdraw(PassageStoreStatus::InvalidInput,true);
  s.token=token;s.index=index;s.last_source=source;s.last_steady=steady;s.frame=header.frame_id;
  s.expire_full_memory(now,steady);
  for(auto & t:s.tracks){t.current=false;t.seen=false;}
  // Memory can only be attached after this store resolves the current identity.
  for(const auto & e:observations)if(e.full_source.version==2 || !valid(e,header))
    return s.withdraw(PassageStoreStatus::InvalidInput,true);
  // Retain the active identity until explicit mission reset. Expired
  // background hypotheses must not permanently consume the eight slots.
  s.tracks.erase(std::remove_if(s.tracks.begin(),s.tracks.end(),[&](const auto& t){
    return t.id!=s.target && source-t.last_seen>.5+1e-9;
  }),s.tracks.end());
  // Resolve every assignment before mutating records. Near duplicates/conflicts
  // cannot be turned into a nearest-match or a second same-image confirmation.
  std::vector<int> assignments(observations.size(),-1);
  std::vector<std::vector<size_t>> matches(observations.size());
  std::vector<unsigned> uses(s.tracks.size(),0);
  std::vector<bool> conflict(observations.size(),false);
  for(size_t i=0;i<observations.size();++i) {
    const auto& e=observations[i];
    for(size_t j=0;j<i;++j)if(nearby(e,observations[j]))conflict[i]=conflict[j]=true;
    for(size_t j=0;j<s.tracks.size();++j)if(nearby(e,s.tracks[j].anchor)) {
      matches[i].push_back(j);++uses[j];
      if(!compatible(e,s.tracks[j].anchor))conflict[i]=true;
    }
    if(matches[i].size()>1)conflict[i]=true;
  }
  for(size_t i=0;i<observations.size();++i)
    for(size_t j:matches[i])if(uses[j]>1)conflict[i]=true;
  if(std::any_of(conflict.begin(),conflict.end(),[](bool value){return value;})) {
    // Reject the whole ambiguous image, but invalidate only implicated full-source memories.
    // Unrelated gates retain their original evidence and timestamps; none of
    // this image's observations may refresh memory or add confirmation support.
    for(size_t i=0;i<observations.size();++i)if(conflict[i])for(size_t j:matches[i]) {
      auto& t=s.tracks[j];
      t.full_memory=racing_interfaces::msg::FullPassageSource{};
      if(t.latest.full_source.version==2)t.latest.full_source=racing_interfaces::msg::FullPassageSource{};
    }
    s.result={PassageStoreStatus::Ambiguous,s.target,s.tracks.size(),{}};
    return s.result;
  }
  for(size_t i=0;i<observations.size();++i) {
    if(!matches[i].empty())assignments[i]=static_cast<int>(matches[i].front());
    else if(observations[i].shape==2 && !observations[i].region.complete_frame)assignments[i]=-2;
  }
  size_t new_count=std::count(assignments.begin(),assignments.end(),-1);
  // At this small hard cap, reject overflow instead of silently evicting IDs.
  if(s.tracks.size()+new_count>8 || s.next_id>std::numeric_limits<uint64_t>::max()-new_count)
    return s.withdraw(PassageStoreStatus::InvalidInput,true);
  for(size_t i=0;i<observations.size();++i) {
    const auto & e=observations[i];
    if(assignments[i]==-2)continue;
    if(assignments[i]<0) {
      assignments[i]=static_cast<int>(s.tracks.size());
      s.tracks.push_back({s.next_id++,e,e});
    }
    auto & t=s.tracks[assignments[i]];
    t.latest=e;t.seen=true;t.last_seen=source;
    if(e.quality<.5) {t.full_memory=racing_interfaces::msg::FullPassageSource{};continue;}
    if(source-t.last>kConfirmationMaximumGapS+1e-9 || steady-t.steady>.5 || now-t.last>.5) {
      t.count=0;t.confirmed=false;
      t.full_memory=racing_interfaces::msg::FullPassageSource{};
    }
    if(e.full_source.version==1) {t.full_memory=e.full_source;t.full_memory_steady=steady;}
    else if(e.source_mask!=2)t.full_memory=racing_interfaces::msg::FullPassageSource{};
    if(e.shape==2 && !e.region.complete_frame && !t.confirmed)continue;
    if(t.count==0)t.first=source;
    t.latest=e;t.last=source;t.steady=steady;t.current=true;
    t.count=std::min(64U,t.count+1);
    t.confirmed=t.count>=3 && source-t.first>=.15;
    if(t.confirmed && e.source_mask==2 && t.full_memory.version==1) {
      auto remembered=e;remembered.full_source=t.full_memory;remembered.full_source.version=2;
      if(valid_full_passage_source(remembered))t.latest=std::move(remembered);
      else t.full_memory=racing_interfaces::msg::FullPassageSource{};
    }
  }
  std::vector<size_t> current;
  for(size_t i=0;i<s.tracks.size();++i)if(s.tracks[i].current && s.tracks[i].confirmed)
    current.push_back(i);
  if(!s.target) {
    std::vector<std::pair<double,size_t>> eligible;
    for(size_t i=0;i<s.tracks.size();++i)if(s.tracks[i].seen) {
      const auto & e=s.tracks[i].latest;
      if((!expected_shape || expected_shape==e.shape) && normal(e).dot(head-e.region.center)>1e-6)
        eligible.push_back({(e.region.center-head).norm(),i});
    }
    std::sort(eligible.begin(),eligible.end());
    if(eligible.empty())return s.withdraw(PassageStoreStatus::Waiting);
    if(eligible.size()>1 && eligible[1].first-eligible[0].first<.3)
      return s.withdraw(PassageStoreStatus::Ambiguous);
    if(!s.tracks[eligible.front().second].confirmed || !s.tracks[eligible.front().second].current)
      return s.withdraw(PassageStoreStatus::Waiting);
    s.target=s.tracks[eligible.front().second].id;
  }
  auto active=std::find_if(current.begin(),current.end(),[&](size_t i){return s.tracks[i].id==s.target;});
  if(active==current.end())return s.withdraw(PassageStoreStatus::Missing);
  const auto & first=s.tracks[*active].latest;
  if((expected_shape && expected_shape!=first.shape) || normal(first).dot(head-first.region.center)<=1e-6)
    return s.withdraw(PassageStoreStatus::Missing);
  std::vector<size_t> prefix{*active};
  const Eigen::Vector3d forward=-normal(first);
  const Eigen::Vector3d origin=first.region.center;
  // Historical future gates retain their original source time and geometry.
  // Only independently complete evidence can survive an absent current image.
  const auto recent_full=[&](const auto& t) {
    return t.confirmed && t.latest.source_mask==1 && t.latest.full_source.version==1 &&
      t.full_memory.version==1 && t.latest.quality>=.5 &&
      source-t.last<=.5+1e-9 && now-t.last<=.5+1e-9 && steady-t.steady<=.5+1e-9;
  };
  std::vector<std::pair<double,size_t>> following;
  for(size_t i=0;i<s.tracks.size();++i)if(i!=*active && (s.tracks[i].seen || recent_full(s.tracks[i]))) {
    const auto & e=s.tracks[i].latest;const Eigen::Vector3d delta=e.region.center-origin;
    const double along=delta.dot(forward);
    if(along>=.75 && along<=8. && (delta-along*forward).norm()<=along &&
        normal(first).dot(normal(e))>=std::cos(.2))following.push_back({along,i});
  }
  std::sort(following.begin(),following.end());
  double previous=0.;
  for(size_t i=0;i<following.size() && prefix.size()<3;++i) {
    const double along=following[i].first;
    if(!expected_prefix.empty() && (prefix.size()>=expected_prefix.size() ||
        s.tracks[following[i].second].latest.shape!=expected_prefix[prefix.size()]))break;
    if(!s.tracks[following[i].second].confirmed ||
        (!s.tracks[following[i].second].current && !recent_full(s.tracks[following[i].second])) ||
        along-previous<.75 || along-previous>4. ||
        (i+1<following.size() && following[i+1].first-along<.75))break;
    prefix.push_back(following[i].second);previous=along;
  }
  s.result={PassageStoreStatus::Ready,s.target,s.tracks.size(),{}};
  for(size_t i:prefix) {
    const auto & t=s.tracks[i];s.result.prefix.push_back({t.id,t.count,t.latest});
  }
  return s.result;
}
PassageStoreResult UnifiedPassageStore::poll(double now,double steady) {
  auto & s=*impl_;
  if(!s.token || !std::isfinite(now) || !std::isfinite(steady) || now<s.last_source ||
      steady<s.last_steady || now-s.last_source>.5 || steady-s.last_steady>.5)
    return s.withdraw(PassageStoreStatus::Stale,true);
  s.expire_full_memory(now,steady);
  return s.result;
}
} // namespace racing_planning_ros
