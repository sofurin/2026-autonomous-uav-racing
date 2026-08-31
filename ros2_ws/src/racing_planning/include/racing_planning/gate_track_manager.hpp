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
// the enclosing GateObservationBatch. This core does not transform frames,
// subscribe to ROS topics, or command the vehicle.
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

// Untrusted ingress envelope for exactly one detector batch. The target
// tracker instance and both epochs must match the receiving manager, preventing
// delayed old-frame or old-clock observations from being relabeled by a newer
// snapshot namespace.
struct GateObservationBatch
{
  std::uint64_t target_tracker_source_instance{0U};
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_clock_epoch{0U};
  double snapshot_time_s{0.0};
  std::vector<GateObservation> observations{};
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
  // Per-update and live-state resource budgets. Both are validated against
  // implementation hard caps at construction, then enforced before any
  // externally visible state or revision changes.
  std::size_t maximum_observations_per_batch{64U};
  std::size_t maximum_live_tracks{32U};
};

// The caller owns these namespace identities. tracker_source_instance must be
// allocated by one external boot-persistent authority and never reused when a
// tracker is recreated; this manager can validate nonzero but cannot establish
// cross-process uniqueness. Epoch zero is invalid. A world-frame reset requires
// a new manager; a clock reset uses reset_for_new_monotonic_clock_epoch().
struct GateTrackManagerProvenance
{
  std::uint64_t tracker_source_instance{0U};
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_clock_epoch{0U};
};

class GateTrackManager;

// Immutable, deep-copied planning input. Its private construction prevents
// callers from manufacturing provenance around an arbitrary track vector.
class GateTrackSnapshot final
{
public:
  GateTrackSnapshot(const GateTrackSnapshot &) = default;
  GateTrackSnapshot(GateTrackSnapshot && source) noexcept;
  GateTrackSnapshot & operator=(const GateTrackSnapshot &) = delete;
  GateTrackSnapshot & operator=(GateTrackSnapshot &&) = delete;

  // A moved-from snapshot is explicitly invalid and must be rejected by every
  // admission boundary before inspecting its contents.
  bool valid() const noexcept;
  std::uint64_t tracker_source_instance() const noexcept;
  std::uint64_t world_frame_epoch() const noexcept;
  std::uint64_t monotonic_clock_epoch() const noexcept;
  std::uint64_t batch_revision() const noexcept;
  double snapshot_time_s() const noexcept;
  const std::vector<GateTrack> & tracks() const noexcept;

private:
  friend class GateTrackManager;

  GateTrackSnapshot(
    std::uint64_t tracker_source_instance, std::uint64_t world_frame_epoch,
    std::uint64_t monotonic_clock_epoch, std::uint64_t batch_revision,
    double snapshot_time_s, std::vector<GateTrack> tracks);

  std::uint64_t tracker_source_instance_;
  std::uint64_t world_frame_epoch_;
  std::uint64_t monotonic_clock_epoch_;
  std::uint64_t batch_revision_;
  double snapshot_time_s_;
  std::vector<GateTrack> tracks_;
};

class GateTrackManager
{
public:
  // Throws when the translation unit or current process does not provide the
  // strict binary64 round-to-nearest, gradual-underflow profile required by
  // the conservative association and stability bounds.
  explicit GateTrackManager(
    GateTrackManagerProvenance provenance, GateTrackConfig config = {});

  // Associates one batch of world-frame observations and then removes tracks
  // older than max_age_s. Invalid observations are ignored so one corrupt
  // detector candidate cannot discard the rest of a frame. The returned
  // snapshot is a deep copy. Any exception leaves tracks, IDs, timestamps, and
  // batch revision unchanged; detecting time regression only latches the
  // current clock epoch as compromised until explicit reset.
  GateTrackSnapshot update(const GateObservationBatch & batch);

  // Explicitly starts a distinct monotonic-clock namespace. This clears every
  // live track and permits timestamps to restart from an earlier numeric value.
  // Track IDs and batch revisions continue increasing within the same source
  // instance. The new epoch must be strictly greater so a prior snapshot
  // namespace can never be reused.
  void reset_for_new_monotonic_clock_epoch(std::uint64_t new_epoch);

  // Test/diagnostic visibility only. This vector has no provenance stamp and
  // must never be accepted as planning authority; use update()'s snapshot.
  const std::vector<GateTrack> & unsafe_tracks_for_diagnostics() const noexcept;

private:
  GateTrackManager(const GateTrackManager &) = default;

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

  void update_in_place(
    const std::vector<GateObservation> & observations, double now_s);
  void prune_expired(double now_s);

  GateTrackManagerProvenance provenance_{};
  GateTrackConfig config_{};
  std::vector<GateTrack> tracks_{};
  std::vector<StabilityWindow> stability_windows_{};
  std::uint64_t next_track_id_{1U};
  std::uint64_t batch_revision_{0U};
  double last_update_time_s_{0.0};
  bool has_last_update_time_{false};
  bool clock_epoch_compromised_{false};
};

}  // namespace racing_planning
