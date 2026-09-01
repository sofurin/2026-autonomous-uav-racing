#pragma once

#include "racing_planning_ros/gate_observation_adapter.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <racing_planning/piecewise_quintic_trajectory.hpp>
#include <std_msgs/msg/header.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>

namespace racing_planning_ros
{

// Frozen, reviewed inputs for the event-time OpenVINS interpolation boundary.
// The transform direction is encoded by the field name: camera coordinates are
// transformed into the IMU frame. Its calibration ID must identify the exact
// extrinsic and timing calibration used to populate this object.
struct OpenVinsEventStateParserConfig final
{
  geometry_msgs::msg::Transform imu_from_camera_depth_optical{};
  std::string calibration_id{};
  double camera_to_imu_offset_s{
    std::numeric_limits<double>::quiet_NaN()};
  double maximum_bracket_gap_s{-1.0};
  // Audited, strictly positive combined VIO/interpolation/timing/extrinsic
  // bounds copied into VerifiedRigidTransformAtBatch. The parser does not
  // derive or silently replace these bounds.
  double transform_translation_uncertainty_m{-1.0};
  double transform_rotation_uncertainty_rad{-1.0};
  std::size_t maximum_buffered_odometry_samples{0U};
};

enum class OpenVinsOdometryIngestStatus : std::uint8_t
{
  Accepted = 0U,
  InvalidConfiguration = 1U,
  ParserCompromised = 2U,
  InvalidTimestamp = 3U,
  FrameMismatch = 4U,
  InvalidNumericState = 5U,
  InvalidQuaternion = 6U,
  TimestampReplay = 7U,
  TimestampRollback = 8U,
  TimestampConflict = 9U,
};

enum class OpenVinsEventStateRejectionReason : std::uint8_t
{
  None = 0U,
  InvalidConfiguration = 1U,
  ParserCompromised = 2U,
  InvalidDetectionHeader = 3U,
  FrameMismatch = 4U,
  SourceEventReplay = 5U,
  SourceEventRollback = 6U,
  SourceEventConflict = 7U,
  NoOdometry = 8U,
  ExtrapolationForbidden = 9U,
  BracketGapExceeded = 10U,
  InternalFailure = 11U,
};

struct OpenVinsInterpolationBracket final
{
  builtin_interfaces::msg::Time lower_odom_stamp{};
  builtin_interfaces::msg::Time upper_odom_stamp{};
  double camera_to_imu_offset_s{
    std::numeric_limits<double>::quiet_NaN()};
  double interpolation_fraction{-1.0};
  double bracket_gap_s{-1.0};
  bool exact_sample{false};
};

class OpenVinsEventStateParser;

// One camera event, its event-time world transform, and its OpenVINS planning
// head are sealed together. This is shadow-planning input only: zero
// acceleration/yaw-rate/yaw-acceleration are an explicit convention caused by
// absent trusted derivatives, not measurements or a motion certificate.
class SealedOpenVinsEventState final
{
public:
  SealedOpenVinsEventState(const SealedOpenVinsEventState &) = delete;
  SealedOpenVinsEventState & operator=(
    const SealedOpenVinsEventState &) = delete;
  SealedOpenVinsEventState(SealedOpenVinsEventState && source) noexcept;
  SealedOpenVinsEventState & operator=(SealedOpenVinsEventState &&) = delete;

  bool valid() const noexcept;
  const std_msgs::msg::Header & world_header() const noexcept;
  std::uint64_t exact_camera_event_time_token() const noexcept;
  std::uint32_t source_frame_index() const noexcept;
  const VerifiedRigidTransformAtBatch & global_from_camera() const noexcept;
  const racing_planning::QuinticKnot & shadow_head() const noexcept;
  // OpenVINS /odomimu publishes v_IinI in the IMU/local frame. Each admitted
  // sample is first rotated by its Hamilton I-to-global orientation; those
  // global velocities are then linearly interpolated for the event state.
  const std::array<double, 3> &
  openvins_linear_velocity_global_m_s() const noexcept;
  const std::string & calibration_id() const noexcept;
  const OpenVinsInterpolationBracket & interpolation_bracket() const noexcept;

private:
  friend class OpenVinsEventStateParser;

  SealedOpenVinsEventState(
    std_msgs::msg::Header world_header,
    std::uint64_t exact_camera_event_time_token,
    std::uint32_t source_frame_index,
    VerifiedRigidTransformAtBatch global_from_camera,
    racing_planning::QuinticKnot shadow_head,
    std::array<double, 3> openvins_linear_velocity_global_m_s,
    std::string calibration_id,
    OpenVinsInterpolationBracket interpolation_bracket);

  std_msgs::msg::Header world_header_{};
  std::uint64_t exact_camera_event_time_token_{0U};
  std::uint32_t source_frame_index_{0U};
  VerifiedRigidTransformAtBatch global_from_camera_{};
  racing_planning::QuinticKnot shadow_head_{};
  std::array<double, 3> openvins_linear_velocity_global_m_s_{};
  std::string calibration_id_{};
  OpenVinsInterpolationBracket interpolation_bracket_{};
};

struct OpenVinsEventStateBuildResult final
{
  OpenVinsEventStateBuildResult() = default;
  OpenVinsEventStateBuildResult(
    const OpenVinsEventStateBuildResult &) = delete;
  OpenVinsEventStateBuildResult & operator=(
    const OpenVinsEventStateBuildResult &) = delete;
  OpenVinsEventStateBuildResult(
    OpenVinsEventStateBuildResult &&) noexcept = default;
  OpenVinsEventStateBuildResult & operator=(
    OpenVinsEventStateBuildResult &&) = delete;

  OpenVinsEventStateRejectionReason rejection_reason{
    OpenVinsEventStateRejectionReason::InternalFailure};
  std::optional<SealedOpenVinsEventState> event_state{};

  bool accepted() const noexcept
  {
    return rejection_reason == OpenVinsEventStateRejectionReason::None &&
           event_state.has_value() && event_state->valid();
  }
};

// Single-publisher, fixed-frame ingress for /ov_msckf/odomimu and camera event
// queries. Accepted odometry stamps advance strictly. Rollback or a same-stamp
// conflict permanently compromises this instance. The fixed array hard cap
// prevents configuration from turning replay into unbounded memory growth.
class OpenVinsEventStateParser final
{
public:
  static constexpr std::size_t kOdometryBufferHardCap = 256U;

  explicit OpenVinsEventStateParser(OpenVinsEventStateParserConfig config);
  ~OpenVinsEventStateParser();
  OpenVinsEventStateParser(const OpenVinsEventStateParser &) = delete;
  OpenVinsEventStateParser & operator=(
    const OpenVinsEventStateParser &) = delete;
  OpenVinsEventStateParser(OpenVinsEventStateParser &&) = delete;
  OpenVinsEventStateParser & operator=(OpenVinsEventStateParser &&) = delete;

  [[nodiscard]] OpenVinsOdometryIngestStatus ingest_openvins_odometry(
    const nav_msgs::msg::Odometry & odometry) noexcept;

  // The query time is t_imu = detection_header.stamp +
  // camera_to_imu_offset_s. Exact samples are accepted; otherwise two samples
  // must strictly bracket t_imu and satisfy maximum_bracket_gap_s. There is no
  // extrapolation, latest-transform lookup, or identity fallback.
  [[nodiscard]] OpenVinsEventStateBuildResult try_make_event_state(
    const std_msgs::msg::Header & detection_header,
    std::uint32_t source_frame_index) noexcept;

  std::size_t buffered_odometry_count() const noexcept;
  bool compromised() const noexcept;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace racing_planning_ros
