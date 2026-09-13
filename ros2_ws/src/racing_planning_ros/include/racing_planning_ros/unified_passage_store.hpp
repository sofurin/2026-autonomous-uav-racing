#pragma once
#include "racing_planning_ros/world_passage_region.hpp"
#include <memory>
#include <racing_interfaces/msg/nominal_aperture_budget.hpp>
#include <racing_interfaces/msg/full_passage_source.hpp>
#include <string>

namespace racing_planning_ros {
struct PassageEvidence {
  WorldPassageRegion region;
  uint8_t shape=0,source_mask=0; // shape 1 rectangle / 2 circle; mask 1 full / 2 partial
  std::string model_key;
  double quality=0.;
  double center_error_m=-1.,normal_error_rad=-1.,in_plane_error_rad=-1.;
  bool error_region_checked=false,error_region_nonempty=false;
  racing_interfaces::msg::NominalApertureBudget nominal_budget;
  uint8_t opening_region_version=0;
  std::vector<Eigen::Vector3d> opening_region;
  racing_interfaces::msg::FullPassageSource full_source;
};
bool valid_full_passage_source(const PassageEvidence& evidence);
bool valid_passage_opening(const PassageEvidence& evidence);
// Unknown all-zero ledgers may remain shadow diagnostics, but grant no credit.
bool valid_nominal_aperture_budget(const racing_interfaces::msg::NominalApertureBudget& budget);
struct PassageTrackView {
  uint64_t id=0;
  unsigned support_samples=0;
  PassageEvidence evidence;
};
enum class PassageStoreStatus { Waiting, Ready, Missing, Ambiguous, InvalidInput, Stale };
struct PassageStoreResult {
  PassageStoreStatus status=PassageStoreStatus::Waiting;
  uint64_t target_id=0;
  size_t tracked_obstacles=0;
  std::vector<PassageTrackView> prefix;
};
// Conditional identities and support only; never a certified GateTrack or
// crossing receipt. Inputs are merged once per exact image by the ingress.
class UnifiedPassageStore {
public:
  UnifiedPassageStore();
  ~UnifiedPassageStore();
  void reset(uint32_t epoch);
  void advance_epoch(uint32_t epoch); // Sequential crossing; localization resets still use reset.
  void invalidate(); // Withdraw current output/support; retain identity anchors.
  PassageStoreResult observe(const std_msgs::msg::Header & header,uint32_t index,uint32_t epoch,
      const std::vector<PassageEvidence> & observations,const Eigen::Vector3d & head,
      double now_source,double now_steady,uint8_t expected_shape=0,const std::vector<uint8_t>& expected_prefix={});
  PassageStoreResult poll(double now_source,double now_steady);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace racing_planning_ros
