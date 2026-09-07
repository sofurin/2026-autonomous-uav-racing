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
  // Geometry authority exists only after a stable full-observation window has
  // sealed a non-rolling identity anchor. A geometrically consistent partial
  // update preserves that full geometry/evidence while remaining marked
  // partial; an inconsistent partial or association ambiguity revokes it.
  bool confirmed{false};
  // Outward-rounded association envelopes about the published center/normal.
  // They remain conservative when confirmation is revoked; consumers must
  // still require confirmed before treating the geometry as planning authority.
  double center_error_radius_m{0.0};
  double normal_angle_error_rad{0.0};
  // Starts at one and changes whenever published geometry or its confirmation
  // authority changes. Zero is never emitted by a live track.
  std::uint64_t geometry_revision{0U};
  // True only when a bounded, inconsistent full observation was rejected and
  // the last confirmed full geometry was retained for continuity. Consumers
  // must not use such a track for new acquisition; an already locked
  // incremental target may apply its own fail-closed continuation policy.
  bool geometry_held_from_prior_full_observation{false};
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
  // Non-rolling identity bounds relative to the first stable confirmed
  // full-observation window. The comparison includes both anchor and current
  // observation uncertainties. Once either bound is exceeded after the anchor
  // is sealed, that track ID can never regain confirmed authority; it must
  // expire before a new identity can be established.
  double maximum_identity_center_deviation_m{0.75};
  double maximum_identity_normal_angle_rad{0.35};
  // Per-update and live-state resource budgets. Both are validated against
  // implementation hard caps at construction, then enforced before any
  // externally visible state or revision changes.
  std::size_t maximum_observations_per_batch{64U};
  std::size_t maximum_live_tracks{32U};
  // Bounded hysteresis for an already confirmed track. Zero preserves the
  // original fail-closed behavior. A retained outlier does not enter the
  // stability window and is explicitly exposed on GateTrack.
  std::size_t maximum_consecutive_full_outliers{0U};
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

// Bounded scalar telemetry for exactly one successful update. Provenance and
// time make the record self-contained for operational correlation, but it has
// no track identity, geometry, or snapshot contents and is never planning or
// control authority. All stamp fields are zero until the first successful
// update.
// Resource-limit failures throw and leave the previous successful record
// unchanged; they are deliberately not converted into a diagnostic success.
// Every published record satisfies:
//   input = valid + invalid = associated + created + discarded
//   discarded = invalid + ambiguous + superseded + unassociated-partial
struct GateTrackUpdateDiagnostics final
{
  std::uint64_t tracker_source_instance{0U};
  std::uint64_t world_frame_epoch{0U};
  std::uint64_t monotonic_clock_epoch{0U};
  std::uint64_t batch_revision{0U};
  double snapshot_time_s{0.0};
  std::uint32_t input_observation_count{0U};
  // Valid means the observation passed field, plane-axis, and batch-relative
  // time-window validation and entered canonical association processing.
  std::uint32_t valid_observation_count{0U};
  std::uint32_t invalid_observation_count{0U};
  std::uint32_t associated_observation_count{0U};
  std::uint32_t created_track_count{0U};
  // Disjoint final discard reasons, after giving an existing-track association
  // precedence. Ambiguous also includes mutually overlapping unassociated full
  // observations for which creating a new identity is suppressed.
  std::uint32_t ambiguous_observation_count{0U};
  std::uint32_t superseded_observation_count{0U};
  std::uint32_t unassociated_partial_observation_count{0U};
  // Includes invalid observations and every disjoint discard reason above.
  std::uint32_t discarded_observation_count{0U};
  // Existing tracks whose geometry authority was cleared by association
  // ambiguity in this successful batch.
  std::uint32_t ambiguous_track_count{0U};
  std::uint32_t pruned_track_count{0U};
  std::uint32_t live_track_count_after_update{0U};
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

  // Returns a value copy, never a reference to live tracker state. A clock
  // reset is not an update and therefore retains the previous successful
  // record until the next update succeeds.
  GateTrackUpdateDiagnostics last_successful_update_diagnostics() const noexcept;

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
    std::size_t consecutive_full_outlier_count{0U};
  };

  GateTrackUpdateDiagnostics update_in_place(
    const std::vector<GateObservation> & observations, double now_s);
  std::size_t prune_expired(double now_s);

  GateTrackManagerProvenance provenance_{};
  GateTrackConfig config_{};
  std::vector<GateTrack> tracks_{};
  std::vector<StabilityWindow> stability_windows_{};
  std::uint64_t next_track_id_{1U};
  std::uint64_t batch_revision_{0U};
  double last_update_time_s_{0.0};
  bool has_last_update_time_{false};
  bool clock_epoch_compromised_{false};
  GateTrackUpdateDiagnostics last_successful_update_diagnostics_{};
};

}  // namespace racing_planning
