#pragma once

#include "racing_planning/global_spline_continuous_witness.hpp"
#include "racing_planning/turnaround_evidence.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace racing_planning
{

class GlobalTrajectoryContentId final
{
public:
  GlobalTrajectoryContentId(const GlobalTrajectoryContentId &) = default;
  GlobalTrajectoryContentId & operator=(const GlobalTrajectoryContentId &) =
  default;
  GlobalTrajectoryContentId(GlobalTrajectoryContentId &&) noexcept = default;
  GlobalTrajectoryContentId & operator=(GlobalTrajectoryContentId &&) noexcept =
  default;
  // The out-of-line destructor deliberately prevents trivial cross-type
  // relabeling with std::bit_cast while preserving ordinary value semantics.
  ~GlobalTrajectoryContentId() noexcept;

  const std::array<std::uint8_t, 32> & bytes() const noexcept;
  std::string hex() const;

  bool operator==(const GlobalTrajectoryContentId & other) const noexcept;
  bool operator!=(const GlobalTrajectoryContentId & other) const noexcept;

private:
  friend std::optional<GlobalTrajectoryContentId>
  compute_global_trajectory_content_id(
    const GlobalQuinticBsplineTrajectory & trajectory) noexcept;

  explicit GlobalTrajectoryContentId(
    std::array<std::uint8_t, 32> bytes) noexcept;

  std::array<std::uint8_t, 32> bytes_{};
};

class GlobalSplineContinuousWitnessContentId final
{
public:
  GlobalSplineContinuousWitnessContentId(
    const GlobalSplineContinuousWitnessContentId &) = default;
  GlobalSplineContinuousWitnessContentId & operator=(
    const GlobalSplineContinuousWitnessContentId &) = default;
  GlobalSplineContinuousWitnessContentId(
    GlobalSplineContinuousWitnessContentId &&) noexcept = default;
  GlobalSplineContinuousWitnessContentId & operator=(
    GlobalSplineContinuousWitnessContentId &&) noexcept = default;
  ~GlobalSplineContinuousWitnessContentId() noexcept;

  const std::array<std::uint8_t, 32> & bytes() const noexcept;
  std::string hex() const;

  bool operator==(
    const GlobalSplineContinuousWitnessContentId & other) const noexcept;
  bool operator!=(
    const GlobalSplineContinuousWitnessContentId & other) const noexcept;

private:
  friend std::optional<GlobalSplineContinuousWitnessContentId>
  compute_global_spline_continuous_witness_content_id(
    const GlobalSplineContinuousWitness & witness) noexcept;

  explicit GlobalSplineContinuousWitnessContentId(
    std::array<std::uint8_t, 32> bytes) noexcept;

  std::array<std::uint8_t, 32> bytes_{};
};

class BaseEvidenceSnapshotContentId final
{
public:
  BaseEvidenceSnapshotContentId(const BaseEvidenceSnapshotContentId &) =
  default;
  BaseEvidenceSnapshotContentId & operator=(
    const BaseEvidenceSnapshotContentId &) = default;
  BaseEvidenceSnapshotContentId(BaseEvidenceSnapshotContentId &&) noexcept =
    default;
  BaseEvidenceSnapshotContentId & operator=(
    BaseEvidenceSnapshotContentId &&) noexcept = default;
  ~BaseEvidenceSnapshotContentId() noexcept;

  const std::array<std::uint8_t, 32> & bytes() const noexcept;
  std::string hex() const;

  bool operator==(const BaseEvidenceSnapshotContentId & other) const noexcept;
  bool operator!=(const BaseEvidenceSnapshotContentId & other) const noexcept;

private:
  friend std::optional<BaseEvidenceSnapshotContentId>
  compute_base_evidence_snapshot_content_id(
    const AdmittedBaseTurnaroundEvidence & admitted) noexcept;

  explicit BaseEvidenceSnapshotContentId(
    std::array<std::uint8_t, 32> bytes) noexcept;

  std::array<std::uint8_t, 32> bytes_{};
};

class DirectionalEvidenceSnapshotContentId final
{
public:
  DirectionalEvidenceSnapshotContentId(
    const DirectionalEvidenceSnapshotContentId &) = default;
  DirectionalEvidenceSnapshotContentId & operator=(
    const DirectionalEvidenceSnapshotContentId &) = default;
  DirectionalEvidenceSnapshotContentId(
    DirectionalEvidenceSnapshotContentId &&) noexcept = default;
  DirectionalEvidenceSnapshotContentId & operator=(
    DirectionalEvidenceSnapshotContentId &&) noexcept = default;
  ~DirectionalEvidenceSnapshotContentId() noexcept;

  const std::array<std::uint8_t, 32> & bytes() const noexcept;
  std::string hex() const;

  bool operator==(
    const DirectionalEvidenceSnapshotContentId & other) const noexcept;
  bool operator!=(
    const DirectionalEvidenceSnapshotContentId & other) const noexcept;

private:
  friend std::optional<DirectionalEvidenceSnapshotContentId>
  compute_directional_evidence_snapshot_content_id(
    const AdmittedDirectionalTurnaroundEvidence & admitted) noexcept;

  explicit DirectionalEvidenceSnapshotContentId(
    std::array<std::uint8_t, 32> bytes) noexcept;

  std::array<std::uint8_t, 32> bytes_{};
};

// These SHA-256 content identifiers bind canonical bytes only. Global
// trajectory and continuous-witness identities use schema v1; base and
// directional evidence identities use schema v2, which includes the explicit
// braking model. Every schema hashes a fixed magic, a distinct object domain,
// and its version before the declaration-ordered fields. Counts/integers are
// u64 big-endian and finite IEEE-754 binary64 fields use their raw big-endian
// bit patterns (including signed zero); no struct storage or padding is hashed.
// They are not a mathematical proof, signature, freshness check, execution
// lease, or motion authorization. A non-finite binary64 field fails closed
// with std::nullopt.
std::optional<GlobalTrajectoryContentId>
compute_global_trajectory_content_id(
  const GlobalQuinticBsplineTrajectory & trajectory) noexcept;

std::optional<GlobalSplineContinuousWitnessContentId>
compute_global_spline_continuous_witness_content_id(
  const GlobalSplineContinuousWitness & witness) noexcept;

std::optional<BaseEvidenceSnapshotContentId>
compute_base_evidence_snapshot_content_id(
  const AdmittedBaseTurnaroundEvidence & admitted) noexcept;

std::optional<DirectionalEvidenceSnapshotContentId>
compute_directional_evidence_snapshot_content_id(
  const AdmittedDirectionalTurnaroundEvidence & admitted) noexcept;

}  // namespace racing_planning
