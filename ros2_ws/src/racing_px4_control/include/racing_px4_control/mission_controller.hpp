#pragma once
#include "racing_px4_control/first_gate_crossing.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "racing_planning/quintic_segment.hpp"
#include "racing_px4_control/planner_crossing.hpp"
#include "racing_px4_control/compact_u_turn.hpp"
#include "racing_px4_control/forward_gate_preview_tracker.hpp"
#include "racing_px4_control/stopping_tail_preview.hpp"
#include "racing_px4_control/joint_aperture_execution.hpp"

namespace racing_px4_control
{

enum class GateShape
{
  Unknown,
  Rectangle,
  Circle,
};

GateShape gate_shape_from_string(const std::string & value);
const char * gate_shape_name(GateShape shape);
std::vector<GateShape> parse_gate_task_sequence(const std::string & value);

struct EstimatorResetCounters
{
  std::uint8_t xy{0};
  std::uint8_t z{0};
  std::uint8_t vxy{0};
  std::uint8_t vz{0};
  std::uint8_t heading{0};
};

class RelocalizationTracker
{
public:
  void update(const EstimatorResetCounters & counters, bool in_flight);
  void reset_count();
  std::uint32_t count() const;

private:
  bool initialized_{false};
  EstimatorResetCounters previous_{};
  std::uint32_t count_{0};
};

class RcLandingSwitch
{
public:
  RcLandingSwitch(double trigger_below, double reset_above);
  bool update(double value, bool signal_valid, bool in_flight);

private:
  double trigger_below_{0.0};
  double reset_above_{0.0};
  bool safe_position_seen_{false};
  bool low_latched_{false};
};

enum class MissionState
{
  Standby,
  WaitForPosition,
  Warmup,
  WaitForOffboard,
  WaitForArm,
  Takeoff,
  PostGateAcquire,
  GateSearchHold,
  Hover,
  GateApproach,
  GateCross,
  GateAlign,
  SoftDescent,
  Forward,
  Return,
  Landing,
  Complete,
  AbortLanding,
  Aborted,
  RowBrake,
  RowShift,
  RowTurn,
  FirstGateApproach,
};

struct ArenaVertex
{
  double forward_m{0.0};
  double right_m{0.0};
};

struct GateWorldCenter
{
  double x_m{0.0};
  double y_m{0.0};
};

struct GateTargetMemory
{
  bool observation_seen{false};
  bool candidate_valid{false};
  bool last_observation_likely_completed{false};
  GateWorldCenter candidate_center{};
  double last_observation_heading_rad{0.0};
  double last_observation_s{0.0};
  std::size_t epoch{0};
  std::size_t observation_count{0};
};

std::vector<ArenaVertex> parse_arena_polygon(const std::vector<double> & coordinates);
std::vector<ArenaVertex> parse_arena_polygon(const std::string & coordinates);

struct MissionConfig
{
  bool allow_mission_start{false};
  bool allow_arming_command{false};
  double takeoff_altitude_m{1.0};
  double forward_distance_m{1.0};
  double hover_duration_s{5.0};
  double warmup_duration_s{1.0};
  double preflight_stable_s{2.0};
  double preflight_max_speed_m_s{0.15};
  double preflight_max_drift_m{0.15};
  double position_timeout_s{1.0};
  double phase_timeout_s{20.0};
  double target_tolerance_m{0.25};
  double max_altitude_m{2.0};
  double max_horizontal_distance_m{3.0};
  std::vector<ArenaVertex> arena_polygon{};
  bool enable_gate_crossing{false};
  bool enable_planner_three_gate{false};
  bool enable_planner_gate_sequence{false};
  bool planner_joint_execution{false};
  bool planner_continuous_handoff{false};
  bool planner_remembered_handoff{false};
  bool planner_candidate_approach{false};
  bool next_gate_search_hint{false};
  double next_gate_hint_vertical_rate_m_s{.30};
  double planner_handoff_clearance_m{.30};
  PlannerCrossingPolicy planner_policy{};
  bool enable_gate_alignment{false};
  bool gate_search_hold_mode{false};
  bool smooth_first_gate_capture{false};
  bool planner_first_gate_handoff{false};
  bool planner_first_gate_approach{false};
  std::size_t gate_count{1};
  std::vector<GateShape> task_sequence{};
  double inter_gate_settle_s{0.5};
  double post_gate_forward_acquire_s{1.5};
  double post_gate_forward_continue_m{0.0};
  double post_gate_local_search_amplitude_rad{0.25};
  double gate_search_min_altitude_m{0.30};
  double gate_search_timeout_s{8.0};
  bool gate_search_full_rotation{false};
  double gate_search_yaw_amplitude_rad{1.5707963267948966};
  double gate_search_yaw_rate_rad_s{0.35};
  double gate_search_vertical_min_altitude_m{0.0};
  double gate_search_vertical_rate_m_s{0.0};
  // Opt-in gate 1 -> 2 lateral sweep in an operator-established open area.
  double second_gate_lateral_search_half_span_m{0.0};
  double second_gate_lateral_search_speed_m_s{0.1};
  double second_gate_lateral_search_delay_s{3.0};
  // During acquisition, coarse vertical corrections move the vehicle into the
  // gate's height band before the anchored GateAlign controller takes over.
  double gate_search_align_vertical_band_m{0.35};
  double gate_search_vertical_step_m{0.10};
  double gate_acquire_hold_s{0.0};
  double gate_acquire_dropout_grace_s{0.15};
  double gate_acquire_evidence_window_s{0.0};
  std::size_t gate_acquire_min_observations{0};
  double gate_acquire_max_center_drift_m{0.0};
  double gate_alignment_reacquire_timeout_s{0.0};
  double gate_reacquire_vertical_half_span_m{0.25};
  double vio_search_slowdown_ratio{0.5};
  double vio_search_hold_ratio{0.8};
  double vio_prediction_error_timeout_s{0.5};
  double gate_guidance_timeout_s{0.5};
  double completed_gate_exclusion_radius_m{0.0};
  double active_gate_lock_radius_m{0.8};
  bool enable_per_gate_heading{false};
  // Keep the camera heading fixed without disabling gate-normal geometry.
  bool hold_takeoff_yaw{false};
  // Optional 3+3 course: right shift and reverse the locked heading after gate 3.
  bool enable_three_plus_three{false};
  double row_shift_right_m{2.1};
  bool enable_compact_u_turn{false};
  double row_u_turn_standoff_m{1.2};
  double row_u_turn_bulge_m{0.45};
  double row_u_turn_max_forward_m{1.6};
  double row_u_turn_speed_m_s{0.65};
  double row_u_turn_acceleration_m_s2{0.60};
  double row_shift_speed_m_s{0.40};
  double row_turn_yaw_rate_rad_s{0.50};
  double row_gate_extra_clearance_m{0.30};
  // Additional transfer-only limits; do not relax the VIO bridge's hard gate.
  double row_max_position_variance_m2{0.04};
  double row_max_tracking_error_m{0.35};
  double row_cross_max_speed_m_s{0.90};
  double row_cross_max_acceleration_m_s2{0.60};
  bool enable_gate_normal_path{true};
  double gate_normal_timeout_s{0.5};
  double max_gate_heading_step_rad{0.35};
  double initial_alignment_guidance_dropout_grace_s{0.0};
  double post_approach_guidance_dropout_grace_s{0.5};
  double alignment_gain{0.7};
  double gate_approach_standoff_m{1.0};
  double gate_approach_tolerance_m{0.10};
  double gate_cross_clearance_m{0.50};
  double gate_cross_max_distance_m{2.20};
  double gate_cross_tolerance_m{0.10};
  double gate_cross_max_horizontal_error_m{0.20};
  double gate_cross_max_vertical_error_m{0.08};
  double gate_cross_max_horizontal_speed_m_s{0.15};
  double gate_cross_max_vertical_speed_m_s{0.10};
  double gate_cross_visual_servo_min_distance_m{0.65};
  bool enable_continuous_gate_trajectory{false};
  double gate_trajectory_nominal_speed_m_s{1.0};
  double gate_trajectory_crossing_speed_m_s{0.4};
  double gate_trajectory_min_segment_s{0.5};
  double gate_trajectory_max_speed_m_s{1.0};
  double gate_trajectory_max_acceleration_m_s2{1.5};
  double vio_trajectory_slowdown_ratio{0.5};
  double vio_trajectory_hold_ratio{0.8};
  double vio_trajectory_min_speed_scale{0.25};
  double max_alignment_horizontal_step_m{0.25};
  double max_alignment_vertical_step_m{0.35};
  double max_alignment_horizontal_target_speed_m_s{0.0};
  double max_alignment_vertical_target_speed_m_s{0.0};
  double alignment_hold_s{2.0};
  double alignment_centered_dropout_grace_s{0.2};
  double alignment_evidence_window_s{0.0};
  std::size_t alignment_evidence_min_observations{0U};
  double alignment_evidence_max_horizontal_error_m{0.30};
  double alignment_evidence_max_vertical_error_m{0.12};
  double planned_descent_rate_m_s{0.15};
  double land_handoff_height_m{0.10};
  bool use_landing_target{false};
  double landing_forward_offset_m{0.0};
  double landing_right_offset_m{0.0};
};

struct Telemetry
{
  bool position_valid{false};
  bool armed{false};
  bool offboard{false};
  bool landed{true};
  bool preflight_checks_pass{false};
  bool failsafe{false};
  bool vio_sanity_ok{false};
  bool estimator_healthy{false};
  bool velocity_valid{false};
  bool heading_good_for_control{false};
  bool dead_reckoning{true};
  double vio_prediction_error_ratio{0.0};
  double vio_prediction_error_age_s{0.0};
  // Max of the three strictly positive raw VIO position covariance diagonals.
  // Age is measured from the source stamp, not merely the callback receipt.
  // Missing/uninitialized data must not authorize a row transfer.
  double vio_position_variance_m2{std::numeric_limits<double>::quiet_NaN()};
  double vio_position_covariance_age_s{std::numeric_limits<double>::infinity()};
  double position_age_s{0.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double heading{0.0};
  double vx{0.0};
  double vy{0.0};
  double vz{0.0};
  bool gate_guidance_valid{false};
  // Monotonic event identity for valid guidance vectors.  This preserves a
  // short valid observation even if a later invalid frame updates the Bool
  // topic before the slower mission timer samples telemetry.
  std::uint64_t gate_guidance_observation_sequence{0};
  GateShape gate_guidance_observation_shape{GateShape::Unknown};
  bool gate_centered{false};
  double gate_forward_distance_m{0.0};
  double gate_guidance_age_s{0.0};
  double gate_horizontal_error_m{0.0};
  double gate_vertical_error_m{0.0};
  bool gate_normal_valid{false};
  double gate_normal_age_s{0.0};
  double gate_normal_forward{1.0};
  double gate_normal_right{0.0};
  double gate_normal_down{0.0};
  GateShape gate_shape{GateShape::Unknown};
};

struct NextGateSearchHint
{
  bool valid{false};
  double source_time_s{-1.};
  std::array<double,3> center{};
  std::uint32_t observations{0};
};

struct MissionOutput
{
  bool publish_setpoint{false};
  bool publish_kinematic_feedforward{false};
  bool request_offboard{false};
  bool request_arm{false};
  bool request_land{false};
  bool continuous_trajectory_active{false};
  bool planner_trajectory_active{false};
  double continuous_trajectory_speed_scale{0.0};
  // Signed along error, transverse norm, total norm, feedback Vxyz, feedback Axyz.
  std::array<double,9> planner_tracking_diagnostics{};
  double target_x{0.0};
  double target_y{0.0};
  double target_z{0.0};
  double target_yaw{0.0};
  std::array<double, 3> target_velocity{};
  std::array<double, 3> target_acceleration{};
};

struct RememberedHandoffRequest {
  std::uint64_t id;
  racing_planning::GlobalSplineContinuousWitness active;
  PlannerObservation current, next;
  double elapsed_s, lead_s, now_s;
  PlannerCrossingPolicy policy;
  bool approach_only{false};
};

class MissionController
{
public:
  explicit MissionController(MissionConfig config);

  bool start(double now_s);
  MissionOutput update(double now_s, const Telemetry & telemetry);
  MissionOutput abort(double now_s, const Telemetry & telemetry);
  MissionOutput request_operator_land(double now_s, const Telemetry & telemetry);

  MissionState state() const;
  const std::string & reason() const;
  GateShape expected_gate_shape() const;
  std::size_t target_epoch() const;
  GateTargetMemory target_memory() const;
  void set_planner_observation(std::optional<PlannerObservation> observation);
  void submit_joint_plan(JointApertureResult result);
  std::optional<JointExtensionStart> joint_extension_start(double lead_s=.08) const;
  std::optional<FirstGateCrossingRequest> take_first_gate_request(double now_s, const Telemetry& telemetry);
  void submit_first_gate_result(std::uint64_t id, PlannerCrossingResult result);
  void invalidate_first_gate_plan();
  GateShape next_gate_preview_shape() const;
  void observe_next_gate_hint(double source_s, double now_s, const Telemetry & view);
  void invalidate_next_gate_hint(double now_s);
  void observe_partial_approach(double now_s, const PlannerObservation& observation, const Telemetry& telemetry);
  void observe_forward_gates(double source_s, double now_s,
    const std::vector<PreviewDetection>& batch, const Telemetry& telemetry);
  std::optional<RememberedHandoffRequest> take_remembered_handoff_request(double now_s, const Telemetry& telemetry);
  void submit_remembered_handoff(std::uint64_t id, StoppingTailPreview result);
  NextGateSearchHint next_gate_hint() const { return next_gate_hint_; }
  const std::string & planner_status() const { return planner_status_; }
  const std::string & last_candidate_approach_evidence() const { return candidate_approach_evidence_; }
  bool within_flight_boundary(const Telemetry & telemetry) const;
  static const char * state_name(MissionState state);

private:
  std::optional<JointAperturePlan> joint_pending_,joint_active_;
  std::size_t joint_gate_index_{0};
  std::uint64_t joint_generation_{0};
  std::optional<racing_planning::TrajectoryState> joint_splice_tracking_reference_;
  bool joint_frame_invalid_{false};
  bool try_joint_plan(double now_s,const Telemetry&);
  void select_joint_gate();
  bool joint_gate_cleared(const Telemetry&) const;
  std::optional<FirstGateCrossingRequest> first_gate_request_;
  std::optional<PlannerCrossingResult> first_gate_result_;
  std::uint64_t first_gate_request_id_{0};
  double first_gate_last_request_s_{-1.};
  std::optional<std::uint32_t> preview_current_epoch() const;
  std::optional<PlannerObservation> first_gate_evidence_anchor_;
  std::deque<double> first_gate_evidence_times_;
  std::optional<std::array<double,3>> first_gate_guidance_center_;
  double first_gate_guidance_source_s_{-1.};
  bool first_gate_confirmed_{false};
  bool first_gate_fallback_approach_{false};
  // A stopping restriction, not an authorization to cross using stale vision.
  std::optional<double> first_gate_stop_ceiling_m_;
  std::optional<PlannerObservation> first_gate_height_anchor_;
  std::uint64_t first_gate_guidance_sequence_{0};
  bool first_gate_approach_frame_invalid_{false};
  void clear_first_gate_evidence();
  void update_first_gate_evidence(double now, const Telemetry& telemetry, bool legacy_confirmed);
  bool first_gate_preview_state() const;
  bool try_first_gate_handoff(double now_s, const Telemetry& telemetry);
  ForwardGatePreviewTracker forward_gate_tracker_;
  std::optional<RememberedHandoffRequest> remembered_request_;
  std::optional<StoppingTailPreview> remembered_result_;
  std::uint64_t remembered_request_id_{0};
  double remembered_last_source_s_{-1.};
  unsigned remembered_recovery_requests_{0};
  bool candidate_approach_active_{false};
  std::string candidate_approach_evidence_{"none"};
  bool try_remembered_handoff(double now_s, const Telemetry& telemetry);
  void commit_planner_handoff(racing_planning::GlobalSplineContinuousWitness witness,
    const ControllerCrossingEnvelope& reference, const racing_planning::CanonicalTrajectorySample& seam,
    double elapsed_s, double now_s,const ApertureCrossingSelection* selection=nullptr);
  NextGateSearchHint next_gate_hint_{};
  double next_gate_hint_not_before_s_{-1.};
  bool use_next_gate_hint(double now_s, const Telemetry & telemetry);
  bool begin_planner_crossing(double now_s, const Telemetry & telemetry);
  bool planner_gate_cleared(const Telemetry & telemetry) const;
  bool try_planner_handoff(double now_s, const Telemetry & telemetry);
  std::optional<PlannerObservation> planner_observation_;
  std::optional<racing_planning::GlobalSplineContinuousWitness> planner_witness_;
  double planner_elapsed_s_{0.}, planner_last_update_s_{0.};
  double planner_speed_scale_{1.};
  std::array<double,3> planner_feedback_velocity_{}, planner_feedback_acceleration_{};
  std::string planner_status_{"disabled"};
  bool position_is_fresh(const Telemetry & telemetry) const;
  bool target_reached(const Telemetry & telemetry, double x, double y, double z) const;
  bool gate_approach_reached(const Telemetry & telemetry) const;
  bool gate_cross_reached(const Telemetry & telemetry) const;
  bool gate_cross_is_ready(const Telemetry & telemetry) const;
  void begin_takeoff_trajectory(const Telemetry & telemetry, double now_s);
  bool begin_first_gate_capture(const Telemetry & telemetry, double now_s);
  std::optional<double> observe_first_gate_height(const Telemetry & telemetry, double now_s);
  const char * update_takeoff_tracking(const Telemetry & telemetry, double now_s);
  void apply_takeoff_trajectory(
    double now_s, const Telemetry & telemetry, MissionOutput & output);
  bool gate_trajectory_can_start(const Telemetry & telemetry) const;
  void begin_gate_trajectory(const Telemetry & telemetry, double now_s);
  void apply_gate_trajectory(
    double now_s, const Telemetry & telemetry, MissionOutput & output);
  bool vio_trajectory_allows_gate_cross(const Telemetry & telemetry) const;
  double vio_trajectory_speed_scale(const Telemetry & telemetry) const;
  void update_gate_cross_visual_target(const Telemetry & telemetry);
  void update_gate_approach_visual_target(const Telemetry & telemetry, double dt_s);
  void update_active_gate_heading(
    const Telemetry & telemetry, double maximum_yaw_delta_rad, double now_s);
  double vio_search_rate_scale(const Telemetry & telemetry) const;
  bool gate_normal_is_fresh(const Telemetry & telemetry, double now_s) const;
  bool gate_vertical_error_within_search_band(const Telemetry & telemetry) const;
  void update_gate_search_horizontal_target(
    const Telemetry & telemetry, double dt_s);
  void update_gate_search_vertical_target(const Telemetry & telemetry);
  void update_search_heading(double now_s, const Telemetry & telemetry);
  bool row_target_is_tracked(const Telemetry & telemetry) const;
  const char * row_transfer_fault(const Telemetry & telemetry) const;
  const char * row_reference_fault(const Telemetry & telemetry, double x, double y, double z) const;
  bool row_crossing() const;
  MissionOutput row_cross_output(double now_s, const Telemetry & telemetry, MissionOutput output);
  bool row_is_settled(const Telemetry & telemetry, double now_s);
  bool row_shift_within_boundary() const;
  bool prepare_compact_u_turn();
  void finish_row_transfer(const Telemetry & telemetry, double now_s);
  double effective_gate_cross_clearance() const;
  bool flight_boundary_exceeded(const Telemetry & telemetry) const;
  bool target_within_flight_boundary(double x, double y, double z) const;
  double landing_target_x() const;
  double landing_target_y() const;
  bool gate_guidance_is_fresh(
    const Telemetry & telemetry, double now_s,
    bool include_unseen_observation = false);
  bool gate_acquisition_confirmed(const Telemetry & telemetry, double now_s);
  bool guidance_world_center(
    const Telemetry & telemetry, GateWorldCenter & center) const;
  bool guidance_matches_active_gate(const Telemetry & telemetry) const;
  bool guidance_matches_completed_gate(const Telemetry & telemetry) const;
  std::size_t effective_gate_count() const;
  bool phase_timed_out(double now_s) const;
  bool state_requires_offboard() const;
  bool gate_preflight_is_healthy(const Telemetry & telemetry) const;
  bool flight_is_healthy(const Telemetry & telemetry) const;
  bool gate_preflight_drift_is_stable(const Telemetry & telemetry) const;
  void begin_gate_alignment(
    const Telemetry & telemetry, double now_s, bool post_approach = false);
  void begin_gate_reacquisition(const Telemetry & telemetry, double now_s);
  void reset_preflight_stability();
  void capture_home(const Telemetry & telemetry);
  void transition(MissionState next, double now_s);
  MissionOutput output_for_state() const;
  MissionOutput fail(double now_s, const Telemetry & telemetry, const std::string & reason);

  MissionConfig config_;
  MissionState state_{MissionState::Standby};
  std::string reason_;
  double phase_started_s_{0.0};
  bool home_captured_{false};
  double home_x_{0.0};
  double home_y_{0.0};
  double home_z_{0.0};
  double home_heading_{0.0};
  // Unlike home_heading_, this may reverse once for the optional second row.
  double gate_reference_heading_{0.0};
  double row_start_x_{0.0};
  double row_start_y_{0.0};
  double row_progress_m_{0.0};
  double row_turn_progress_rad_{0.0};
  double row_turn_elapsed_s_{0.0};
  std::optional<CompactUTurn> row_u_turn_{};
  double row_u_turn_start_forward_m_{0.0};
  double row_updated_s_{0.0};
  double row_settled_since_s_{-1.0};
  std::optional<racing_planning::QuinticSegment> row_cross_trajectory_{};
  double row_cross_elapsed_s_{0.0};
  double row_cross_updated_s_{0.0};
  double gate_guidance_not_before_s_{-1.0};
  double active_gate_heading_{0.0};
  bool active_gate_normal_valid_{false};
  double active_gate_direction_x_{1.0};
  double active_gate_direction_y_{0.0};
  double active_gate_direction_z_{0.0};
  double search_center_heading_{0.0};
  double search_heading_{0.0};
  double search_progress_rad_{0.0};
  double search_last_update_s_{0.0};
  double search_vertical_direction_{1.0};
  double search_lateral_anchor_x_{0.0};
  double search_lateral_anchor_y_{0.0};
  double search_lateral_direction_{-1.0};
  bool search_is_reacquisition_{false};
  double search_vertical_min_altitude_m_{0.0};
  double search_vertical_max_altitude_m_{0.0};
  bool gate_acquire_started_{false};
  // Result of the most recent acquisition evaluation.  This distinguishes a
  // currently accepted visual sample from a brief/stale dropout without
  // re-evaluating the sample (which would count its evidence twice).
  bool gate_acquisition_guidance_fresh_{false};
  double gate_acquire_started_s_{0.0};
  GateWorldCenter gate_acquire_anchor_{};
  bool gate_acquire_anchor_valid_{false};
  double gate_acquire_last_observation_s_{-1.0};
  std::uint64_t last_gate_guidance_observation_sequence_{0};
  // Receipt of another gate's guidance must not renew this target's lifetime.
  double last_accepted_gate_guidance_s_{-1.0};
  std::deque<double> gate_acquire_observation_times_s_{};
  bool preserve_gate_lock_during_acquisition_{false};
  bool preflight_stability_started_{false};
  double preflight_stable_since_s_{0.0};
  double preflight_anchor_x_{0.0};
  double preflight_anchor_y_{0.0};
  double preflight_anchor_z_{0.0};
  double alignment_anchor_x_{0.0};
  double alignment_anchor_y_{0.0};
  double alignment_anchor_z_{0.0};
  double alignment_target_x_{0.0};
  double gate_approach_target_x_{0.0};
  double gate_approach_target_y_{0.0};
  double gate_approach_target_z_{0.0};
  double gate_approach_start_x_{0.0};
  double gate_approach_start_y_{0.0};
  double gate_approach_start_z_{0.0};
  double gate_approach_distance_m_{0.0};
  double gate_approach_target_updated_s_{0.0};
  double gate_cross_target_x_{0.0};
  double gate_cross_target_y_{0.0};
  double gate_cross_target_z_{0.0};
  double gate_cross_start_x_{0.0};
  double gate_cross_start_y_{0.0};
  double gate_cross_start_z_{0.0};
  double gate_cross_distance_m_{0.0};
  bool takeoff_trajectory_active_{false};
  bool first_gate_capture_active_{false};
  bool takeoff_tracking_brake_active_{false};
  std::array<double, 3> takeoff_tracking_resume_target_{};
  std::deque<std::pair<double, double>> first_gate_height_samples_{};
  double first_gate_height_observation_s_{-1.0};
  double first_gate_height_acquire_started_s_{-1.0};
  std::uint64_t first_gate_height_sequence_{0};
  bool takeoff_gate_hold_active_{false};
  double takeoff_gate_hold_z_{0.0};
  double takeoff_trajectory_elapsed_s_{0.0};
  double takeoff_trajectory_last_update_s_{0.0};
  std::optional<racing_planning::QuinticSegment> takeoff_trajectory_{};
  bool gate_trajectory_active_{false};
  double gate_trajectory_elapsed_s_{0.0};
  double gate_trajectory_last_update_s_{0.0};
  double gate_trajectory_entry_duration_s_{0.0};
  std::optional<racing_planning::QuinticSegment> gate_entry_trajectory_{};
  std::optional<racing_planning::QuinticSegment> gate_exit_trajectory_{};
  GateWorldCenter active_gate_center_{};
  double active_gate_center_z_{0.0};
  std::array<double,3> active_gate_route_point_{};
  double active_gate_body_clearance_m_{0.};
  double planner_gate_clearance() const {
    return config_.planner_policy.aperture_body_envelope && active_gate_body_clearance_m_>config_.planner_handoff_clearance_m?
      active_gate_body_clearance_m_:config_.planner_handoff_clearance_m;
  }
  GateWorldCenter active_gate_lock_center_{};
  bool active_gate_lock_valid_{false};
  GateTargetMemory target_memory_{};
  std::vector<GateWorldCenter> completed_gate_centers_{};
  double alignment_target_y_{0.0};
  double alignment_target_z_{0.0};
  double alignment_target_updated_s_{0.0};
  bool alignment_centered_{false};
  bool alignment_centered_dropout_active_{false};
  bool post_approach_alignment_{false};
  double alignment_centered_since_s_{0.0};
  double alignment_centered_dropout_since_s_{0.0};
  double alignment_evidence_last_observation_s_{-1.0};
  std::deque<double> alignment_evidence_observation_times_s_{};
  double last_gate_vertical_error_m_{0.0};
  std::size_t completed_gate_count_{0};
  double inter_gate_ready_s_{0.0};
  double gate_search_hold_x_{0.0};
  double gate_search_hold_y_{0.0};
  double gate_search_hold_z_{0.0};
  double soft_descent_x_{0.0};
  double soft_descent_y_{0.0};
  double soft_descent_start_z_{0.0};
  double soft_descent_target_z_{0.0};
  double soft_descent_handoff_z_{0.0};
  double soft_descent_yaw_{0.0};
};

}  // namespace racing_px4_control
