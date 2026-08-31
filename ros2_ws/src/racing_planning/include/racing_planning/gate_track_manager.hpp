#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace racing_planning
{

enum class GateShape : std::uint8_t
{
  Unknown = 0U,
  Rectangle = 1U,
  Circle = 2U,
};

// The caller must express every center and normal passed to one manager in the
// same fixed world frame and supply timestamps in the same clock domain as
// update(now_s). This core does not transform frames, subscribe to ROS topics,
// or command the vehicle.
struct GateObservation
{
  GateShape shape{GateShape::Unknown};
  std::array<double, 3> center{};
  // Finite, nonzero world-frame plane-normal direction.
  std::array<double, 3> normal{};
  // Observation quality in [0, 1].
  double quality{0.0};
  bool partial{false};
  double stamp_s{0.0};
  // Conservative measurement-plus-transform bounds for the true gate geometry.
  // Both must be finite and nonnegative. The plane-axis angle is sign-invariant
  // because n and -n name the same plane.
  // Negative defaults make an omitted bound invalid instead of silently
  // claiming perfect perception and transform accuracy.
  double center_uncertainty_m{-1.0};
  double normal_angle_uncertainty_rad{-1.0};
};

struct GateTrack
{
  // Source-local association identity only. It is not permanent proof of one
  // physical gate: later selector locking must still bound ID rebinding in
  // world geometry and revoke on tracker/frame namespace changes.
  std::uint64_t id{0U};
  // Latest detector classification only. Shape is deliberately not part of
  // physical identity because a classifier can relabel one gate over time.
  GateShape shape{GateShape::Unknown};
  std::array<double, 3> center{};
  std::array<double, 3> normal{};
  double quality{0.0};
  bool last_observation_partial{false};
  double last_seen_s{0.0};
  std::size_t observation_count{0U};
  std::size_t full_observation_count{0U};
  // Geometry authority exists only while the most recent consecutive full
  // observations satisfy the configured stability window. Partial or
  // association-ambiguous updates revoke it without deleting the track.
  bool confirmed{false};
  // Outward-rounded association envelopes about the published center/normal.
  // They remain conservative when confirmation is revoked; consumers must
  // still require confirmed before treating the geometry as planning authority.
  double center_error_radius_m{0.0};
  double normal_angle_error_rad{0.0};
  // Starts at one and changes whenever published geometry or its confirmation
  // authority changes. Zero is never emitted by a live track.
  std::uint64_t geometry_revision{0U};
};

struct GateTrackConfig
{
  double association_distance_m{0.75};
  // Also sizes the recent stability window. The implementation applies a hard
  // cap so a configuration cannot request unbounded per-track history.
  std::size_t confirmations_required{3U};
  double max_age_s{2.0};
  // Maximum pairwise separation admitted inside the recent consecutive-full
  // stability window. The implementation uses a conservative outward-rounded
  // L1 upper bound that encloses Euclidean separation, so diagonal cases may
  // be rejected.
  double maximum_stable_center_deviation_m{0.25};
  // Plane axes are canonically unit-normalized and n/-n are equivalent. This is the
  // maximum sign-invariant pairwise angle admitted by the stability window.
  double maximum_stable_normal_angle_rad{0.20};
  // Non-rolling identity bounds relative to the first full observation. The
  // comparison includes both anchor and current observation uncertainties.
  // Once either bound is exceeded, that track ID can never regain confirmed
  // authority; it must expire before a new identity can be established.
  double maximum_identity_center_deviation_m{0.75};
  double maximum_identity_normal_angle_rad{0.35};
};

class GateTrackManager
{
public:
  // Throws when the translation unit or current process does not provide the
  // strict binary64 round-to-nearest, gradual-underflow profile required by
  // the conservative association and stability bounds.
  explicit GateTrackManager(GateTrackConfig config = {});

  // Associates one batch of world-frame observations and then removes tracks
  // older than max_age_s. Invalid observations are ignored so one corrupt
  // detector candidate cannot discard the rest of a frame.
  void update(const std::vector<GateObservation> & observations, double now_s);

  const std::vector<GateTrack> & tracks() const noexcept;

private:
  struct GeometrySample
  {
    std::array<double, 3> center{};
    std::array<double, 3> plane_axis{};
    double center_uncertainty_m{0.0};
    double normal_angle_uncertainty_rad{0.0};
  };

  struct StabilityWindow
  {
    std::vector<GeometrySample> consecutive_full_samples{};
    GeometrySample identity_anchor{};
    bool identity_anchor_set{false};
    bool identity_authority_revoked{false};
  };

  void prune_expired(double now_s);

  GateTrackConfig config_{};
  std::vector<GateTrack> tracks_{};
  std::vector<StabilityWindow> stability_windows_{};
  std::uint64_t next_track_id_{1U};
};

}  // namespace racing_planning
