#pragma once

#include <limits>
#include <string>

namespace uav_controller
{

enum class MissionState
{
  Standby,
  WaitForPosition,
  Warmup,
  WaitForOffboard,
  WaitForArm,
  Takeoff,
  ObsSearchHold,
  Hover,
  ObsApproach,
  ObsCross,
  ObsAlign,
  SoftDescent,
  Forward,
  Return,
  Landing,
  Complete,
  AbortLanding,
  Aborted,
};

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
  double target_max_speed_m_s{0.20};
  double max_altitude_m{2.0};
  double max_horizontal_distance_m{3.0};
  bool enable_obs_crossing{false};
  bool enable_obs_alignment{false};
  bool obs_search_hold_mode{false};
  double obs_search_min_altitude_m{0.30};
  double obs_search_timeout_s{8.0};
  double obs_guidance_timeout_s{0.5};
  double alignment_gain{0.7};
  double obs_approach_standoff_m{1.0};
  double obs_approach_tolerance_m{0.10};
  double obs_cross_clearance_m{0.50};
  double obs_cross_max_distance_m{2.20};
  double obs_cross_tolerance_m{0.10};
  double obs_cross_max_horizontal_error_m{0.20};
  double obs_cross_max_vertical_error_m{0.08};
  double obs_cross_max_horizontal_speed_m_s{0.15};
  double obs_cross_max_vertical_speed_m_s{0.10};
  double obs_cross_visual_servo_min_distance_m{0.65};
  double max_alignment_horizontal_step_m{0.25};
  double max_alignment_vertical_step_m{0.35};
  double alignment_hold_s{2.0};
  double planned_descent_rate_m_s{0.15};
  double land_handoff_height_m{0.10};
  double landed_timeout_s{1.5};
};

struct Telemetry
{
  bool position_valid{false};
  bool armed{false};
  bool offboard{false};
  bool landed{true};
  double landed_age_s{std::numeric_limits<double>::infinity()};
  bool preflight_checks_pass{false};
  bool failsafe{false};
  bool vio_sanity_ok{false};
  bool estimator_healthy{false};
  bool velocity_valid{false};
  bool heading_good_for_control{false};
  bool dead_reckoning{true};
  double position_age_s{0.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double heading{0.0};
  double vx{0.0};
  double vy{0.0};
  double vz{0.0};
  bool obs_guidance_valid{false};
  bool obs_centered{false};
  double obs_forward_distance_m{0.0};
  double obs_guidance_age_s{0.0};
  double obs_horizontal_error_m{0.0};
  double obs_vertical_error_m{0.0};
};

struct MissionOutput
{
  bool publish_setpoint{false};
  bool request_offboard{false};
  bool request_arm{false};
  bool request_land{false};
  double target_x{0.0};
  double target_y{0.0};
  double target_z{0.0};
  double target_yaw{0.0};
};

enum class VehicleCommandRequest
{
  None,
  Offboard,
  Arm,
  Land,
};

class CommandRetryPolicy
{
public:
  explicit CommandRetryPolicy(double retry_s);

  void set_retry_s(double retry_s);
  VehicleCommandRequest next_request(double now_s, const MissionOutput & output) const;
  void mark_sent(VehicleCommandRequest request, double now_s);

private:
  double retry_s_{1.0};
  double last_normal_command_s_{-std::numeric_limits<double>::infinity()};
  double last_land_command_s_{-std::numeric_limits<double>::infinity()};
};

class MissionController
{
public:
  explicit MissionController(MissionConfig config);

  bool start(double now_s);
  MissionOutput update(double now_s, const Telemetry & telemetry);
  MissionOutput abort(double now_s, const Telemetry & telemetry);

  MissionState state() const;
  const std::string & reason() const;
  static const char * state_name(MissionState state);

private:
  bool position_is_fresh(const Telemetry & telemetry) const;
  bool target_reached(const Telemetry & telemetry, double x, double y, double z) const;
  bool obs_approach_reached(const Telemetry & telemetry) const;
  bool obs_cross_reached(const Telemetry & telemetry) const;
  bool obs_cross_is_ready(const Telemetry & telemetry) const;
  void update_obs_cross_visual_target(const Telemetry & telemetry);
  void update_obs_approach_visual_target(const Telemetry & telemetry);
  bool flight_boundary_exceeded(const Telemetry & telemetry) const;
  bool obs_guidance_is_fresh(const Telemetry & telemetry) const;
  bool landed_is_fresh(const Telemetry & telemetry) const;
  bool phase_timed_out(double now_s) const;
  bool state_requires_offboard() const;
  bool state_requires_armed() const;
  bool ground_preflight_is_healthy(const Telemetry & telemetry) const;
  bool flight_is_healthy(const Telemetry & telemetry) const;
  bool obs_preflight_drift_is_stable(const Telemetry & telemetry) const;
  void begin_obs_alignment(const Telemetry & telemetry, double now_s);
  void begin_soft_descent(
    const Telemetry & telemetry, double now_s, double target_x, double target_y);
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
  bool preflight_stability_started_{false};
  double preflight_stable_since_s_{0.0};
  double preflight_anchor_x_{0.0};
  double preflight_anchor_y_{0.0};
  double preflight_anchor_z_{0.0};
  double alignment_anchor_x_{0.0};
  double alignment_anchor_y_{0.0};
  double alignment_anchor_z_{0.0};
  double alignment_target_x_{0.0};
  double obs_approach_target_x_{0.0};
  double obs_approach_target_y_{0.0};
  double obs_approach_target_z_{0.0};
  double obs_approach_start_x_{0.0};
  double obs_approach_start_y_{0.0};
  double obs_approach_distance_m_{0.0};
  double obs_cross_target_x_{0.0};
  double obs_cross_target_y_{0.0};
  double obs_cross_target_z_{0.0};
  double obs_cross_start_x_{0.0};
  double obs_cross_start_y_{0.0};
  double obs_cross_distance_m_{0.0};
  double alignment_target_y_{0.0};
  double alignment_target_z_{0.0};
  bool alignment_centered_{false};
  double alignment_centered_since_s_{0.0};
  double obs_search_hold_z_{0.0};
  double soft_descent_x_{0.0};
  double soft_descent_y_{0.0};
  double soft_descent_start_z_{0.0};
  double soft_descent_target_z_{0.0};
  double soft_descent_handoff_z_{0.0};
};

}  // namespace uav_controller
