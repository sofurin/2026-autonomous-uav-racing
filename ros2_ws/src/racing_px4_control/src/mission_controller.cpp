#include "racing_px4_control/trial_gate_geometry.hpp"
#include "racing_px4_control/aperture_region_crossing.hpp"
#include "racing_px4_control/planner_tracking_feedback.hpp"
#include "racing_px4_control/mission_controller.hpp"
#include "racing_px4_control/planner_execution_clock.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace racing_px4_control
{

namespace
{

std::string normalized_token(std::string value)
{
  value.erase(
    std::remove_if(value.begin(), value.end(), [](const unsigned char character) {
      return std::isspace(character) != 0;
    }),
    value.end());
  std::transform(value.begin(), value.end(), value.begin(), [](const unsigned char character) {
    return static_cast<char>(std::tolower(character));
  });
  return value;
}

double wrapped_angle(const double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// Call only after the existing finite-position/VIO/hard-error checks.
// POSITION-only tracking needs some lag; keep a soft lead budget separate
// from the much tighter final-position settle tolerance.
double row_tracking_advance_s(
  const double error, const double hard_limit, const double max_speed, const double dt_s,
  const bool aligned_crossing_lag = false)
{
  const double full_rate_error = (aligned_crossing_lag ? 0.50 : 0.25) * hard_limit;
  const double hold_error = (aligned_crossing_lag ? 0.90 : 0.75) * hard_limit;
  const double scale = std::clamp(
    (hold_error - error) / (hold_error - full_rate_error), 0.0, 1.0);
  // The triangle inequality bounds new error by old error + path travel.
  return std::min(dt_s * scale, std::max(0.0, hold_error - error) / max_speed);
}

double moved_towards(
  const double current, const double target, const double maximum_delta)
{
  return current + std::clamp(target - current, -maximum_delta, maximum_delta);
}

double moved_angle_towards(
  const double current, const double target, const double maximum_delta)
{
  const double error = wrapped_angle(target - current);
  return wrapped_angle(
    current + std::clamp(error, -maximum_delta, maximum_delta));
}

bool point_is_inside_polygon(
  const double forward_m, const double right_m,
  const std::vector<ArenaVertex> & polygon)
{
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto & a = polygon[i];
    const auto & b = polygon[j];
    const bool crosses = (a.right_m > right_m) != (b.right_m > right_m);
    if (crosses) {
      const double edge_forward =
        (b.forward_m - a.forward_m) * (right_m - a.right_m) /
        (b.right_m - a.right_m) + a.forward_m;
      if (forward_m < edge_forward) {
        inside = !inside;
      }
    }
  }
  return inside;
}

std::uint8_t reset_counter_delta(
  const std::uint8_t current, const std::uint8_t previous)
{
  return static_cast<std::uint8_t>(current - previous);
}

}  // namespace

void RelocalizationTracker::update(
  const EstimatorResetCounters & counters, const bool in_flight)
{
  if (initialized_ && in_flight) {
    const auto events = std::max({
      reset_counter_delta(counters.xy, previous_.xy),
      reset_counter_delta(counters.z, previous_.z),
      reset_counter_delta(counters.vxy, previous_.vxy),
      reset_counter_delta(counters.vz, previous_.vz),
      reset_counter_delta(counters.heading, previous_.heading)});
    count_ += events;
  }
  previous_ = counters;
  initialized_ = true;
}

std::uint32_t RelocalizationTracker::count() const
{
  return count_;
}

void RelocalizationTracker::reset_count()
{
  count_ = 0;
}

RcLandingSwitch::RcLandingSwitch(
  const double trigger_below, const double reset_above)
: trigger_below_(trigger_below), reset_above_(reset_above)
{
  if (!std::isfinite(trigger_below_) || !std::isfinite(reset_above_) ||
    trigger_below_ >= reset_above_)
  {
    throw std::invalid_argument("RC landing trigger value must be below reset value");
  }
}

bool RcLandingSwitch::update(
  const double value, const bool signal_valid, const bool in_flight)
{
  if (!signal_valid || !std::isfinite(value)) {
    return false;
  }
  if (value >= reset_above_) {
    safe_position_seen_ = true;
    low_latched_ = false;
    return false;
  }
  if (value > trigger_below_) {
    return false;
  }

  const bool falling_edge = !low_latched_;
  low_latched_ = true;
  return safe_position_seen_ && falling_edge && in_flight;
}

GateShape gate_shape_from_string(const std::string & value)
{
  const auto token = normalized_token(value);
  if (token.empty() || token == "unknown") {
    return GateShape::Unknown;
  }
  if (token == "obs1" || token == "rectangle") {
    return GateShape::Rectangle;
  }
  if (token == "obs2" || token == "circle") {
    return GateShape::Circle;
  }
  throw std::invalid_argument("unsupported qualification task shape: " + value);
}

const char * gate_shape_name(const GateShape shape)
{
  switch (shape) {
    case GateShape::Rectangle: return "rectangle";
    case GateShape::Circle: return "circle";
    case GateShape::Unknown: return "";
  }
  return "";
}

std::vector<GateShape> parse_gate_task_sequence(const std::string & value)
{
  std::vector<GateShape> sequence;
  std::stringstream stream{value};
  std::string token;
  while (std::getline(stream, token, ',')) {
    if (normalized_token(token).empty()) {
      continue;
    }
    const auto shape = gate_shape_from_string(token);
    if (shape == GateShape::Unknown) {
      throw std::invalid_argument("task sequence entries cannot be unknown");
    }
    sequence.push_back(shape);
  }
  return sequence;
}

std::vector<ArenaVertex> parse_arena_polygon(const std::vector<double> & coordinates)
{
  if (coordinates.empty()) {
    return {};
  }
  if (coordinates.size() < 6 || coordinates.size() % 2 != 0) {
    throw std::invalid_argument(
            "arena_polygon_forward_right_m must contain at least three forward/right pairs");
  }
  std::vector<ArenaVertex> polygon;
  polygon.reserve(coordinates.size() / 2);
  for (std::size_t i = 0; i < coordinates.size(); i += 2) {
    if (!std::isfinite(coordinates[i]) || !std::isfinite(coordinates[i + 1])) {
      throw std::invalid_argument("arena polygon coordinates must be finite");
    }
    polygon.push_back(ArenaVertex{coordinates[i], coordinates[i + 1]});
  }
  return polygon;
}

std::vector<ArenaVertex> parse_arena_polygon(const std::string & coordinates)
{
  std::string normalized = coordinates;
  for (char & character : normalized) {
    if (character == '[' || character == ']' || character == ',') {
      character = ' ';
    }
  }
  std::istringstream stream{normalized};
  std::vector<double> values;
  double value = 0.0;
  while (stream >> value) {
    values.push_back(value);
  }
  stream >> std::ws;
  if (!stream.eof()) {
    throw std::invalid_argument("arena polygon contains a non-numeric coordinate");
  }
  return parse_arena_polygon(values);
}

MissionController::MissionController(MissionConfig config)
: config_(std::move(config))
{
  if(config_.planner_joint_execution &&
      ((!config_.enable_planner_three_gate && !config_.enable_planner_gate_sequence) ||
       !config_.planner_policy.independent_aperture ||
       !config_.planner_policy.geometry_verified || !config_.gate_search_hold_mode ||
       config_.planner_policy.cross_track_feedback))
    throw std::invalid_argument("joint execution requires independent verified aperture, gate-search mission and no cross-track feedback");
  if(config_.enable_planner_gate_sequence) {
    if(config_.gate_count<2 || config_.gate_count>64 ||
      config_.task_sequence.size()!=config_.gate_count ||
      std::any_of(config_.task_sequence.begin(),config_.task_sequence.end(),[](GateShape shape) {
        return shape!=GateShape::Rectangle && shape!=GateShape::Circle;
      })) throw std::invalid_argument("planner sequence requires 2..64 explicitly ordered rectangle/circle gates");
    config_.enable_planner_three_gate=true;
    config_.planner_policy.maximum_gate_count=static_cast<std::uint32_t>(config_.gate_count);
  }
  if(config_.planner_candidate_approach && !config_.planner_remembered_handoff)
    throw std::invalid_argument("candidate approach requires the explicit remembered forward-gate trial");
  if(config_.next_gate_search_hint &&
    (!config_.planner_continuous_handoff || !explicit_planner_route(config_.planner_policy) ||
    !std::isfinite(config_.next_gate_hint_vertical_rate_m_s) ||
    config_.next_gate_hint_vertical_rate_m_s<=0. || config_.next_gate_hint_vertical_rate_m_s>.30))
    throw std::invalid_argument("next-gate search hint requires aligned continuous trial and rate in (0, .30]");
  if(config_.planner_remembered_handoff && (!config_.planner_continuous_handoff ||
    !explicit_planner_route(config_.planner_policy) || !config_.planner_policy.cross_track_feedback ||
    config_.task_sequence.size()<2 ||
    std::any_of(config_.task_sequence.begin(),config_.task_sequence.end(),[](GateShape shape) {
      return shape!=GateShape::Rectangle && shape!=GateShape::Circle;
    })))
    throw std::invalid_argument("remembered handoff requires explicit gate sequence trial with feedback");
  if (config_.planner_continuous_handoff &&
    (!config_.enable_planner_three_gate || !explicit_planner_route(config_.planner_policy) ||
    !std::isfinite(config_.planner_handoff_clearance_m) ||
    config_.planner_handoff_clearance_m<.25 ||
    config_.planner_handoff_clearance_m>=config_.planner_policy.post_distance_m))
    throw std::invalid_argument("planner handoff requires explicit trial and clearance inside the stopping tail");
  if(config_.planner_first_gate_handoff && (!config_.enable_planner_three_gate ||
    !explicit_planner_route(config_.planner_policy) || !config_.gate_search_hold_mode ||
    config_.smooth_first_gate_capture || config_.task_sequence.empty() ||
    (config_.task_sequence.front()!=GateShape::Rectangle && config_.task_sequence.front()!=GateShape::Circle)))
    throw std::invalid_argument("first gate handoff requires explicit known-shape trial without height capture");
  if(config_.planner_first_gate_approach && (!config_.planner_first_gate_handoff ||
    config_.planner_policy.tracking_allowance_m>=.90))
    throw std::invalid_argument("first gate approach requires handoff and tracking budget smaller than standoff");
  if (config_.enable_planner_three_gate) {
    if(!valid_planner_policy(config_.planner_policy))
      throw std::invalid_argument("invalid planner dynamics or tracking limits");
    if ((!config_.enable_planner_gate_sequence && (config_.gate_count!=3U || effective_gate_count()!=3U)) ||
      config_.enable_three_plus_three || config_.enable_compact_u_turn ||
      config_.enable_continuous_gate_trajectory || !config_.enable_gate_crossing ||
      !config_.enable_gate_alignment || config_.allow_arming_command || config_.use_landing_target)
      throw std::invalid_argument("planner trial requires configured gates, manual arm, alignment and terminal landing");
    // Do not infer convexity from arbitrary user polygons.
    if (!config_.arena_polygon.empty())
      throw std::invalid_argument("planner trial currently supports the convex radius/altitude boundary only");
    planner_status_="waiting_for_verified_observation";
  }
  if (config_.enable_compact_u_turn) {
    if (!config_.enable_three_plus_three) {
      throw std::invalid_argument("compact U-turn requires the 3+3 mission");
    }
    for (double value : {config_.row_u_turn_standoff_m, config_.row_u_turn_bulge_m,
      config_.row_u_turn_max_forward_m, config_.row_u_turn_speed_m_s,
      config_.row_u_turn_acceleration_m_s2})
    {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("compact U-turn geometry and rates must be positive");
      }
    }
  }
  if (config_.enable_three_plus_three) {
    if (config_.gate_count != 6U || effective_gate_count() != 6U ||
      !config_.enable_gate_alignment || !config_.enable_gate_crossing ||
      !config_.hold_takeoff_yaw)
    {
      throw std::invalid_argument("3+3 requires six gates, alignment, crossing and locked yaw");
    }
    for (const double value : {config_.row_shift_right_m, config_.row_shift_speed_m_s,
      config_.row_max_position_variance_m2, config_.row_max_tracking_error_m,
      config_.row_cross_max_speed_m_s, config_.row_cross_max_acceleration_m_s2,
      config_.row_turn_yaw_rate_rad_s, config_.gate_cross_tolerance_m,
      config_.preflight_max_speed_m_s, config_.phase_timeout_s})
    {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("3+3 distance, rates, tolerances and timeout must be positive");
      }
    }
    if (!std::isfinite(config_.inter_gate_settle_s) || config_.inter_gate_settle_s < 0.0) {
      throw std::invalid_argument("3+3 settle duration must be finite and nonnegative");
    }
    if (!std::isfinite(config_.row_gate_extra_clearance_m) ||
      config_.row_gate_extra_clearance_m < 0.0)
    {
      throw std::invalid_argument("3+3 extra gate clearance must be finite and nonnegative");
    }
  }
  if (!std::isfinite(config_.post_gate_forward_acquire_s) ||
    config_.post_gate_forward_acquire_s < 0.0)
  {
    throw std::invalid_argument("post-gate forward acquire duration cannot be negative");
  }
  if (!std::isfinite(config_.post_gate_forward_continue_m) ||
    config_.post_gate_forward_continue_m < 0.0)
  {
    throw std::invalid_argument("post-gate forward continuation cannot be negative");
  }
  if (!std::isfinite(config_.post_gate_local_search_amplitude_rad) ||
    config_.post_gate_local_search_amplitude_rad < 0.0)
  {
    throw std::invalid_argument("post-gate local search amplitude cannot be negative");
  }
  if (!std::isfinite(config_.second_gate_lateral_search_half_span_m) ||
    !std::isfinite(config_.second_gate_lateral_search_speed_m_s) ||
    !std::isfinite(config_.second_gate_lateral_search_delay_s) ||
    config_.second_gate_lateral_search_half_span_m < 0.0 ||
    config_.second_gate_lateral_search_half_span_m > 1.0 ||
    config_.second_gate_lateral_search_speed_m_s <= 0.0 ||
    config_.second_gate_lateral_search_speed_m_s > 0.3 ||
    config_.second_gate_lateral_search_delay_s < 0.0 ||
    (config_.second_gate_lateral_search_half_span_m > 0.0 &&
    (!config_.hold_takeoff_yaw || !config_.gate_search_hold_mode ||
    config_.second_gate_lateral_search_delay_s >= config_.gate_search_timeout_s)))
  {
    throw std::invalid_argument("second-gate lateral search configuration is invalid");
  }
  if (!std::isfinite(config_.gate_search_vertical_min_altitude_m) ||
    !std::isfinite(config_.gate_search_vertical_rate_m_s) ||
    !std::isfinite(config_.gate_search_align_vertical_band_m) ||
    !std::isfinite(config_.gate_search_vertical_step_m) ||
    !std::isfinite(config_.gate_acquire_hold_s) ||
    !std::isfinite(config_.gate_acquire_dropout_grace_s) ||
    !std::isfinite(config_.gate_acquire_evidence_window_s) ||
    !std::isfinite(config_.gate_acquire_max_center_drift_m) ||
    !std::isfinite(config_.gate_alignment_reacquire_timeout_s) ||
    !std::isfinite(config_.gate_reacquire_vertical_half_span_m) ||
    config_.gate_search_vertical_min_altitude_m < 0.0 ||
    config_.gate_search_vertical_rate_m_s < 0.0 ||
    config_.gate_search_align_vertical_band_m < 0.0 ||
    config_.gate_search_vertical_step_m < 0.0 ||
    config_.gate_acquire_hold_s < 0.0 ||
    config_.gate_acquire_dropout_grace_s < 0.0 ||
    config_.gate_acquire_evidence_window_s < 0.0 ||
    config_.gate_acquire_max_center_drift_m < 0.0 ||
    config_.gate_alignment_reacquire_timeout_s < 0.0 ||
    config_.gate_reacquire_vertical_half_span_m < 0.0 ||
    config_.gate_search_vertical_min_altitude_m > config_.max_altitude_m)
  {
    throw std::invalid_argument("vertical gate search configuration is invalid");
  }
  if (!std::isfinite(config_.vio_search_slowdown_ratio) ||
    !std::isfinite(config_.vio_search_hold_ratio) ||
    !std::isfinite(config_.vio_prediction_error_timeout_s) ||
    config_.vio_search_slowdown_ratio < 0.0 ||
    config_.vio_search_hold_ratio <= config_.vio_search_slowdown_ratio ||
    config_.vio_prediction_error_timeout_s <= 0.0)
  {
    throw std::invalid_argument("VIO-aware search thresholds are invalid");
  }
  if (!std::isfinite(config_.gate_normal_timeout_s) ||
    config_.gate_normal_timeout_s <= 0.0)
  {
    throw std::invalid_argument("gate normal timeout must be positive");
  }
  if (config_.smooth_first_gate_capture &&
    (!std::isfinite(config_.gate_search_min_altitude_m) ||
    !std::isfinite(config_.max_altitude_m) ||
    config_.gate_search_min_altitude_m < 0.0 ||
    config_.gate_search_min_altitude_m >= config_.max_altitude_m ||
    !std::isfinite(config_.max_alignment_vertical_step_m) ||
    config_.max_alignment_vertical_step_m <= 0.0 ||
    !std::isfinite(config_.max_alignment_horizontal_step_m) ||
    config_.max_alignment_horizontal_step_m <= 0.0))
  {
    throw std::invalid_argument("first gate capture bounds are invalid");
  }
  if ((config_.enable_continuous_gate_trajectory || config_.smooth_first_gate_capture) &&
    (!std::isfinite(config_.gate_trajectory_nominal_speed_m_s) ||
    !std::isfinite(config_.gate_trajectory_crossing_speed_m_s) ||
    !std::isfinite(config_.gate_trajectory_min_segment_s) ||
    !std::isfinite(config_.gate_trajectory_max_speed_m_s) ||
    !std::isfinite(config_.gate_trajectory_max_acceleration_m_s2) ||
    config_.gate_trajectory_nominal_speed_m_s <= 0.0 ||
    config_.gate_trajectory_crossing_speed_m_s <= 0.0 ||
    config_.gate_trajectory_min_segment_s <
    racing_planning::kMinimumQuinticDurationS ||
    config_.gate_trajectory_max_speed_m_s <= 0.0 ||
    config_.gate_trajectory_max_acceleration_m_s2 <= 0.0 ||
    config_.gate_trajectory_crossing_speed_m_s > config_.gate_trajectory_max_speed_m_s ||
    !std::isfinite(config_.vio_trajectory_slowdown_ratio) ||
    !std::isfinite(config_.vio_trajectory_hold_ratio) ||
    !std::isfinite(config_.vio_trajectory_min_speed_scale) ||
    config_.vio_trajectory_slowdown_ratio < 0.0 ||
    config_.vio_trajectory_hold_ratio <= config_.vio_trajectory_slowdown_ratio ||
    config_.vio_trajectory_min_speed_scale <= 0.0 ||
    config_.vio_trajectory_min_speed_scale > 1.0))
  {
    throw std::invalid_argument("continuous gate trajectory configuration is invalid");
  }
  const bool has_post_gate_search =
    std::max(config_.gate_count, config_.task_sequence.size()) > 1U;
  const double post_gate_search_delay_s = has_post_gate_search ?
    2.0 * std::acos(-1.0) * config_.post_gate_local_search_amplitude_rad /
    std::max(1e-9, config_.gate_search_yaw_rate_rad_s) : 0.0;
  if (config_.gate_search_full_rotation &&
    (!std::isfinite(config_.gate_search_timeout_s) ||
    !std::isfinite(config_.gate_search_yaw_rate_rad_s) ||
    config_.gate_search_timeout_s <= 0.0 ||
    config_.gate_search_yaw_rate_rad_s <= 0.0 ||
    (config_.gate_search_timeout_s - post_gate_search_delay_s) *
    config_.gate_search_yaw_rate_rad_s <
    2.0 * std::acos(-1.0)))
  {
    throw std::invalid_argument(
            "full-rotation gate search must cover at least one turn before timeout");
  }
  if (!std::isfinite(config_.completed_gate_exclusion_radius_m) ||
    config_.completed_gate_exclusion_radius_m < 0.0)
  {
    throw std::invalid_argument("completed gate exclusion radius cannot be negative");
  }
  if (!config_.arena_polygon.empty() && config_.arena_polygon.size() < 3) {
    throw std::invalid_argument("arena polygon must contain at least three vertices");
  }
  if (config_.arena_polygon.size() >= 3 &&
    !point_is_inside_polygon(0.0, 0.0, config_.arena_polygon))
  {
    throw std::invalid_argument("arena polygon must contain the takeoff origin");
  }
  if (config_.use_landing_target && config_.arena_polygon.size() >= 3 &&
    !point_is_inside_polygon(
      config_.landing_forward_offset_m, config_.landing_right_offset_m,
      config_.arena_polygon))
  {
    throw std::invalid_argument("landing target must be inside the arena polygon");
  }
}

bool MissionController::start(const double now_s)
{
  if (!config_.allow_mission_start ||
    (state_ != MissionState::Standby && state_ != MissionState::Complete &&
    state_ != MissionState::Aborted))
  {
    return false;
  }

  reason_.clear();
  first_gate_approach_frame_invalid_=false;
  first_gate_stop_ceiling_m_.reset();first_gate_height_anchor_.reset();
  invalidate_first_gate_plan();clear_first_gate_evidence();first_gate_last_request_s_=-1.;
  home_captured_ = false;
  alignment_centered_ = false;
  alignment_centered_dropout_active_ = false;
  alignment_evidence_last_observation_s_ = -1.0;
  alignment_evidence_observation_times_s_.clear();
  post_approach_alignment_ = false;
  completed_gate_count_ = 0;
  gate_guidance_not_before_s_ = -1.0;
  row_progress_m_ = 0.0;
  row_turn_progress_rad_ = 0.0;
  row_turn_elapsed_s_ = 0.0;
  row_u_turn_.reset();
  row_u_turn_start_forward_m_ = 0.0;
  row_settled_since_s_ = -1.0;
  row_cross_trajectory_.reset();
  row_cross_elapsed_s_ = 0.0;
  last_accepted_gate_guidance_s_ = -1.0;
  active_gate_lock_valid_ = false;
  gate_acquire_started_ = false;
  gate_acquisition_guidance_fresh_ = false;
  gate_acquire_anchor_valid_ = false;
  gate_acquire_last_observation_s_ = -1.0;
  gate_acquire_observation_times_s_.clear();
  target_memory_ = GateTargetMemory{};
  invalidate_next_gate_hint(now_s);
  completed_gate_centers_.clear();
  inter_gate_ready_s_ = 0.0;
  gate_cross_start_x_ = 0.0;
  gate_cross_start_y_ = 0.0;
  gate_cross_distance_m_ = 0.0;
  takeoff_trajectory_active_ = false;
  takeoff_trajectory_.reset();
  first_gate_capture_active_ = false;
  takeoff_tracking_brake_active_ = false;
  first_gate_height_samples_.clear();
  first_gate_height_observation_s_ = first_gate_height_acquire_started_s_ = -1.0;
  first_gate_height_sequence_ = 0;
  takeoff_gate_hold_active_ = false;
  gate_trajectory_active_ = false;
  gate_entry_trajectory_.reset();
  gate_exit_trajectory_.reset();
  gate_search_hold_z_ = 0.0;
  search_is_reacquisition_ = false;
  reset_preflight_stability();
  transition(MissionState::WaitForPosition, now_s);
  return true;
}

MissionOutput MissionController::update(const double now_s, const Telemetry & telemetry)
{
  if(config_.planner_remembered_handoff && remembered_request_ && planner_speed_scale_<1.-1e-9) {
    remembered_request_.reset();remembered_result_.reset();++remembered_request_id_;
  }
  if(config_.planner_remembered_handoff && (!position_is_fresh(telemetry) ||
    !telemetry.vio_sanity_ok || !telemetry.heading_good_for_control || telemetry.dead_reckoning))
    invalidate_next_gate_hint(now_s);
  if(next_gate_hint_.valid && (!std::isfinite(now_s) ||
    now_s<next_gate_hint_.source_time_s || now_s-next_gate_hint_.source_time_s>7. ||
    !position_is_fresh(telemetry) || !telemetry.vio_sanity_ok ||
    !telemetry.heading_good_for_control || telemetry.dead_reckoning))
    invalidate_next_gate_hint(now_s);
  if (state_ == MissionState::Standby || state_ == MissionState::Complete ||
    state_ == MissionState::Aborted)
  {
    return output_for_state();
  }

  if (state_ == MissionState::WaitForPosition) {
    if (!position_is_fresh(telemetry) || !std::isfinite(telemetry.heading)) {
      return output_for_state();
    }
    capture_home(telemetry);
    const bool manual_gate_mission =
      config_.enable_gate_alignment || config_.gate_search_hold_mode;
    transition(manual_gate_mission ? MissionState::WaitForArm : MissionState::Warmup, now_s);
    return output_for_state();
  }

  const bool manual_gate_mission =
    config_.enable_gate_alignment || config_.gate_search_hold_mode;
  if (manual_gate_mission && state_ == MissionState::WaitForArm) {
    if (!telemetry.armed) {
      reset_preflight_stability();
      return output_for_state();
    }
    if (!gate_preflight_is_healthy(telemetry)) {
      reset_preflight_stability();
      return output_for_state();
    }
    if (!preflight_stability_started_) {
      preflight_stability_started_ = true;
      preflight_stable_since_s_ = now_s;
      preflight_anchor_x_ = telemetry.x;
      preflight_anchor_y_ = telemetry.y;
      preflight_anchor_z_ = telemetry.z;
    } else if (!gate_preflight_drift_is_stable(telemetry)) {
      reset_preflight_stability();
      return output_for_state();
    }
    if (now_s - preflight_stable_since_s_ >= config_.preflight_stable_s) {
      capture_home(telemetry);
      reset_preflight_stability();
      transition(MissionState::Warmup, now_s);
    }
    return output_for_state();
  }
  if (!position_is_fresh(telemetry)) {
    return fail(now_s, telemetry, "PX4 local position became invalid or stale");
  }
  if (telemetry.armed && !flight_is_healthy(telemetry)) {
    return fail(now_s, telemetry, "flight health check failed");
  }
  if (telemetry.armed && flight_boundary_exceeded(telemetry)) {
    return fail(now_s, telemetry, "mission safety boundary exceeded");
  }
  if (telemetry.armed && state_requires_offboard() && !telemetry.offboard) {
    return fail(now_s, telemetry, "Offboard mode was lost during flight");
  }
  const bool waiting_for_manual_gate_arm =
    manual_gate_mission && state_ == MissionState::WaitForArm;
  if (phase_timed_out(now_s) && !waiting_for_manual_gate_arm && state_ != MissionState::Hover &&
    state_ != MissionState::GateSearchHold &&
    state_ != MissionState::Landing && state_ != MissionState::AbortLanding)
  {
    return fail(now_s, telemetry, "mission phase timed out");
  }

  // Check the old reference before a completion/handoff can replace it.
  // Otherwise a position jump could both count a gate and erase the fault.
  if (planner_witness_) {
    if(joint_active_ && joint_frame_invalid_)
      return fail(now_s,telemetry,"joint trajectory localization frame invalidated");
    if(joint_active_ && now_s>joint_active_->valid_until_s)
      return fail(now_s,telemetry,"joint aperture temporal coverage expired");
    const auto sample=planner_witness_->trajectory().sample_at(planner_elapsed_s_);
    if (!sample) return fail(now_s,telemetry,"planner sampling failed");
    const auto& p=sample->translation.position;
    const double error=std::hypot(p[0]-telemetry.x,p[1]-telemetry.y,p[2]-telemetry.z);
    if (!std::isfinite(error) || error>config_.planner_policy.tracking_allowance_m)
      return fail(now_s,telemetry,"planner tracking error exceeded admitted allowance");
    const double dt=now_s-planner_last_update_s_;
    if (!std::isfinite(dt) || dt<0. || dt>.2)
      return fail(now_s,telemetry,"planner command clock discontinuity");
  }
  // Capture tracking budgets apply only after a verified gate-height seam.
  // Basic lift-off has motor/position response lag and keeps its existing controller.
  if (state_ == MissionState::Takeoff && config_.smooth_first_gate_capture &&
    first_gate_capture_active_ && takeoff_trajectory_active_ && takeoff_trajectory_)
  {
    if (const auto fault = update_takeoff_tracking(telemetry, now_s)) {
      return fail(now_s, telemetry, fault);
    }
  }
  if(state_==MissionState::FirstGateApproach && first_gate_approach_frame_invalid_)
    return fail(now_s,telemetry,"first gate approach localization frame reset");
  if(config_.planner_joint_execution)try_joint_plan(now_s,telemetry);
  else if(config_.planner_first_gate_handoff) try_first_gate_handoff(now_s,telemetry);
  switch (state_) {
    case MissionState::Warmup:
      if (now_s - phase_started_s_ >= config_.warmup_duration_s) {
        transition(MissionState::WaitForOffboard, now_s);
      }
      break;
    case MissionState::WaitForOffboard:
      if (telemetry.offboard) {
        transition(
          manual_gate_mission ? MissionState::Takeoff : MissionState::WaitForArm,
          now_s);
      }
      break;
    case MissionState::WaitForArm:
      if (!manual_gate_mission && !telemetry.offboard) {
        transition(MissionState::WaitForOffboard, now_s);
      } else if (!manual_gate_mission && telemetry.armed) {
        transition(MissionState::Takeoff, now_s);
      }
      break;
    case MissionState::Takeoff:
      if (config_.gate_search_hold_mode) {
        const double altitude = home_z_ - telemetry.z;
        const double search_altitude = std::min(
          std::min(config_.takeoff_altitude_m, config_.max_altitude_m),
          first_gate_stop_ceiling_m_.value_or(config_.max_altitude_m));
        const double horizontal_error =
          std::hypot(telemetry.x - home_x_, telemetry.y - home_y_);
        const double cap_tolerance = std::min(
          0.05, std::max(0.0, config_.target_tolerance_m));
        const bool search_cap_reached =
          altitude >= search_altitude - cap_tolerance &&
          horizontal_error <= std::max(0.0, config_.target_tolerance_m);
        if(config_.planner_first_gate_handoff || config_.planner_joint_execution) {
          // Evidence and planning are concurrent with ordinary lift-off. No
          // candidate-height hold or capture polynomial can interrupt it.
          if(search_cap_reached) {
            gate_search_hold_x_=home_x_;gate_search_hold_y_=home_y_;
            gate_search_hold_z_=home_z_-search_altitude;
            search_is_reacquisition_=false;
            transition(MissionState::GateSearchHold,now_s);
          }
          break;
        }
        bool acquisition_confirmed = false;
        if (!telemetry.landed && altitude >= config_.gate_search_min_altitude_m) {
          acquisition_confirmed = gate_acquisition_confirmed(telemetry, now_s);
        } else {
          gate_acquisition_guidance_fresh_ = false;
        }
        auto capture_view = telemetry;
        const auto capture_height = config_.smooth_first_gate_capture ?
          observe_first_gate_height(telemetry, now_s) : std::optional<double>{};
        if (capture_height) {
          capture_view.gate_vertical_error_m = *capture_height - telemetry.z;
        }
        if (takeoff_tracking_brake_active_) {break;}
        const bool vertical_ready = gate_vertical_error_within_search_band(capture_view);
        const bool preserve_candidate_view = !telemetry.landed &&
          altitude >= config_.gate_search_min_altitude_m &&
          altitude <= config_.max_altitude_m && gate_acquire_started_ &&
          target_memory_.candidate_valid &&
          (gate_acquisition_guidance_fresh_ ? vertical_ready : takeoff_gate_hold_active_);
        if (config_.smooth_first_gate_capture && preserve_candidate_view &&
          gate_acquisition_guidance_fresh_ && !first_gate_capture_active_)
        {
          if (capture_height) {
            first_gate_capture_active_ = begin_first_gate_capture(capture_view, now_s);
          }
        }
        // Accumulate height evidence while following the existing climb.
        // Neither one frame nor a failed moving seam may cause a position-only
        // hold. Once the original climb has stopped, legacy search is available.
        if (config_.smooth_first_gate_capture && !first_gate_capture_active_ &&
          gate_acquisition_guidance_fresh_ && gate_acquire_started_ &&
          (!capture_height || vertical_ready) && !search_cap_reached &&
          (!takeoff_trajectory_ ||
          takeoff_trajectory_elapsed_s_ < takeoff_trajectory_->duration()))
        {
          break;
        }
        if (first_gate_capture_active_) {
          // Confirmation must not truncate an in-flight capture trajectory.
          // A lost candidate cannot authorize crossing or restart the climb:
          // finish this bounded, frozen-height motion, then search from there.
          const auto finish = takeoff_trajectory_->sample(takeoff_trajectory_->duration());
          const bool finished =
            takeoff_trajectory_elapsed_s_ >= takeoff_trajectory_->duration();
          const bool settled = telemetry.velocity_valid &&
            std::hypot(telemetry.vx, telemetry.vy, telemetry.vz) <=
            config_.preflight_max_speed_m_s &&
            std::hypot(telemetry.x - finish.position[0],
            telemetry.y - finish.position[1], telemetry.z - finish.position[2]) <=
            std::min(0.12, config_.target_tolerance_m);
          if (finished && settled) {
            if (acquisition_confirmed && vertical_ready) {
              begin_gate_alignment(telemetry, now_s);
              // Preserve the stopped reference across the state change.
              alignment_target_x_ = alignment_anchor_x_ = finish.position[0];
              alignment_target_y_ = alignment_anchor_y_ = finish.position[1];
              alignment_target_z_ = alignment_anchor_z_ = finish.position[2];
            } else if (!gate_acquire_started_ || !vertical_ready) {
              gate_search_hold_x_ = finish.position[0];
              gate_search_hold_y_ = finish.position[1];
              gate_search_hold_z_ = finish.position[2];
              search_center_heading_ = search_heading_ = telemetry.heading;
              search_is_reacquisition_ = false;
              transition(MissionState::GateSearchHold, now_s);
            }
          }
          break;
        }
        if (!telemetry.landed && acquisition_confirmed && vertical_ready) {
          begin_gate_alignment(telemetry, now_s);
        } else if (!telemetry.landed && gate_acquisition_guidance_fresh_ &&
          gate_acquire_started_ && !vertical_ready)
        {
          // A visible but vertically distant gate must be approached in the
          // search/hold state first.  GateAlign is anchored to the current
          // vehicle pose and intentionally only makes fine corrections.
          gate_search_hold_x_ = home_x_;
          gate_search_hold_y_ = home_y_;
          search_center_heading_ = telemetry.heading;
          search_heading_ = telemetry.heading;
          search_is_reacquisition_ = false;
          update_gate_search_vertical_target(telemetry);
          search_last_update_s_ = now_s;
          transition(MissionState::GateSearchHold, now_s);
        } else if (search_cap_reached &&
          !(takeoff_gate_hold_active_ && preserve_candidate_view))
        {
          gate_search_hold_x_ = home_x_;
          gate_search_hold_y_ = home_y_;
          gate_search_hold_z_ = home_z_ - search_altitude;
          search_is_reacquisition_ = false;
          transition(MissionState::GateSearchHold, now_s);
        }
        // Keep a credible first view in frame while the unchanged acquisition
        // evidence matures. A brief dropout retains this target only while
        // gate_acquisition_confirmed() retains its candidate. The existing
        // Takeoff phase timeout bounds even continuously drifting candidates.
        const bool hold_candidate = state_ == MissionState::Takeoff && preserve_candidate_view;
        if (hold_candidate && !takeoff_gate_hold_active_) {
          takeoff_gate_hold_z_ = telemetry.z;
          // Do not let the smooth takeoff reference override the hold or
          // later resume a stale polynomial. Release rebuilds from telemetry.
          takeoff_trajectory_active_ = false;
          takeoff_trajectory_.reset();
        }
        takeoff_gate_hold_active_ = hold_candidate;
      } else if (target_reached(
          telemetry, home_x_, home_y_, home_z_ - config_.takeoff_altitude_m))
      {
        transition(MissionState::Hover, now_s);
      }
      break;
    case MissionState::FirstGateApproach:
      if(!planner_witness_) return fail(now_s,telemetry,"first gate approach reference missing");
      if(planner_elapsed_s_>=planner_witness_->trajectory().duration_s() &&
        std::hypot(telemetry.x-gate_cross_target_x_,telemetry.y-gate_cross_target_y_,
          telemetry.z-gate_cross_target_z_)<=.08 &&
        std::hypot(telemetry.vx,telemetry.vy,telemetry.vz)<=.10) {
        gate_search_hold_x_=gate_cross_target_x_;gate_search_hold_y_=gate_cross_target_y_;
        gate_search_hold_z_=gate_cross_target_z_;
        search_center_heading_=search_heading_=active_gate_heading_;search_is_reacquisition_=false;
        clear_first_gate_evidence();
        transition(MissionState::GateSearchHold,now_s);
        planner_status_="first_gate_approach_stopped_awaiting_confirmation";
      }
      break;
    case MissionState::PostGateAcquire:
      if(joint_active_ && joint_gate_index_==joint_active_->gates.size()) {
        if(planner_elapsed_s_>=planner_witness_->trajectory().duration_s())
          transition(MissionState::GateSearchHold,now_s);
        break;
      }
      {
        if (planner_witness_ && config_.planner_continuous_handoff) {
          if(try_remembered_handoff(now_s,telemetry)) {
            if(!candidate_approach_active_) transition(MissionState::GateCross,now_s);
            break;
          }
          const bool acquired=gate_acquisition_confirmed(telemetry,now_s);
          if (acquired && gate_acquisition_guidance_fresh_ && try_planner_handoff(now_s,telemetry)) {
            transition(MissionState::GateCross,now_s);
          } else if (planner_elapsed_s_>=planner_witness_->trajectory().duration_s()) {
            // No admissible continuation arrived before the certified
            // stopping tail finished. Normal visual search starts here.
            if(acquired && gate_vertical_error_within_search_band(telemetry))
              begin_gate_alignment(telemetry,now_s);
            else transition(MissionState::GateSearchHold,now_s);
          }
          break;
        }
        bool acquisition_confirmed = false;
        if (now_s >= inter_gate_ready_s_) {
          acquisition_confirmed = gate_acquisition_confirmed(telemetry, now_s);
        } else {
          gate_acquisition_guidance_fresh_ = false;
        }
        const bool vertical_ready = gate_vertical_error_within_search_band(telemetry);
        if (acquisition_confirmed && vertical_ready) {
          begin_gate_alignment(telemetry, now_s);
        } else if (now_s >= inter_gate_ready_s_ &&
          gate_acquisition_guidance_fresh_ && gate_acquire_started_)
        {
          const double search_target_dt_s = std::clamp(
            now_s - search_last_update_s_, 0.0, 0.5);
          search_center_heading_ = telemetry.heading;
          search_heading_ = telemetry.heading;
          search_is_reacquisition_ = false;
          update_gate_search_horizontal_target(telemetry, search_target_dt_s);
          search_last_update_s_ = now_s;
          if (!vertical_ready) {
            // Keep the post-gate position/yaw continuous while coarse
            // altitude correction runs in GateSearchHold.
            update_gate_search_vertical_target(telemetry);
            transition(MissionState::GateSearchHold, now_s);
          } else if (now_s - phase_started_s_ >=
            std::max(0.0, config_.post_gate_forward_acquire_s))
          {
            transition(MissionState::GateSearchHold, now_s);
          }
        } else if (now_s - phase_started_s_ >=
          std::max(0.0, config_.post_gate_forward_acquire_s))
        {
          search_is_reacquisition_ = false;
          transition(MissionState::GateSearchHold, now_s);
        }
      }
      break;
    case MissionState::RowBrake:
    case MissionState::RowShift:
    case MissionState::RowTurn: {
      if (const auto fault = row_transfer_fault(telemetry)) {
        return fail(now_s, telemetry, fault);
      }
      if (!std::isfinite(telemetry.heading) || !std::isfinite(now_s)) {
        return fail(now_s, telemetry, "row transition heading is invalid");
      }
      const double dt_s = std::clamp(now_s - row_updated_s_, 0.0, 0.2);
      row_updated_s_ = now_s;
      if (state_ == MissionState::RowBrake) {
        if (row_is_settled(telemetry, now_s)) {
          transition(MissionState::RowTurn, now_s);
        }
      } else if (state_ == MissionState::RowTurn && row_u_turn_) {
        const double error = std::hypot(telemetry.x - gate_search_hold_x_,
          telemetry.y - gate_search_hold_y_, telemetry.z - gate_search_hold_z_);
        if (std::abs(wrapped_angle(telemetry.heading - search_heading_)) <= 0.10) {
          row_turn_elapsed_s_ = std::min(row_u_turn_->duration(), row_turn_elapsed_s_ +
            row_tracking_advance_s(error, config_.row_max_tracking_error_m,
            config_.row_u_turn_speed_m_s, dt_s) * vio_search_rate_scale(telemetry));
        }
        const auto point = row_u_turn_->sample(row_turn_elapsed_s_);
        const double forward = point.forward - row_u_turn_start_forward_m_;
        gate_search_hold_x_ = row_start_x_ + forward * std::cos(home_heading_) -
          point.right * std::sin(home_heading_);
        gate_search_hold_y_ = row_start_y_ + forward * std::sin(home_heading_) +
          point.right * std::cos(home_heading_);
        search_heading_ = wrapped_angle(home_heading_ + point.yaw);
        if (const auto fault = row_transfer_fault(telemetry)) {
          return fail(now_s, telemetry, fault);
        }
        if (row_turn_elapsed_s_ >= row_u_turn_->duration() && row_is_settled(telemetry, now_s)) {
          finish_row_transfer(telemetry, now_s);
        }
      } else if (state_ == MissionState::RowShift) {
        // Allow bounded lag only along the rightward path. Forward/height
        // misalignment and yaw still stop translation; final settle is unchanged.
        const double dx = telemetry.x - gate_search_hold_x_;
        const double dy = telemetry.y - gate_search_hold_y_;
        const double dz = telemetry.z - gate_search_hold_z_;
        const double forward_error = dx * std::cos(home_heading_) + dy * std::sin(home_heading_);
        if (std::hypot(forward_error, dz) <= config_.gate_cross_tolerance_m &&
          std::abs(wrapped_angle(telemetry.heading - search_heading_)) <= 0.10)
        {
          const double advance_s = row_tracking_advance_s(
            std::hypot(dx, dy, dz), config_.row_max_tracking_error_m,
            config_.row_shift_speed_m_s, dt_s);
          row_progress_m_ = std::min(config_.row_shift_right_m,
            row_progress_m_ + config_.row_shift_speed_m_s * advance_s *
            vio_search_rate_scale(telemetry));
          // Right relative to the completed half-turn, not takeoff-body right.
          gate_search_hold_x_ = row_start_x_ + std::sin(home_heading_) * row_progress_m_;
          gate_search_hold_y_ = row_start_y_ - std::cos(home_heading_) * row_progress_m_;
        }
        if (row_progress_m_ >= config_.row_shift_right_m && row_is_settled(telemetry, now_s)) {
          finish_row_transfer(telemetry, now_s);
        }
      } else {
        const double half_turn = std::acos(-1.0);
        if (row_target_is_tracked(telemetry)) {
          // Cosine velocity ramps: continuous yaw rate and acceleration at
          // start/stop. Keep the existing tracking/VIO pause and position hold.
          const double rate = config_.row_turn_yaw_rate_rad_s;
          const double ramp_s = std::min(1.0, half_turn / rate);
          const double duration_s = half_turn / rate + ramp_s;
          row_turn_elapsed_s_ = std::min(duration_s,
            row_turn_elapsed_s_ + dt_s * vio_search_rate_scale(telemetry));
          const auto ramp_angle = [rate, ramp_s, half_turn](const double t) {
              return 0.5 * rate * (t - ramp_s / half_turn *
                std::sin(half_turn * t / ramp_s));
            };
          if (row_turn_elapsed_s_ < ramp_s) {
            row_turn_progress_rad_ = ramp_angle(row_turn_elapsed_s_);
          } else if (row_turn_elapsed_s_ <= duration_s - ramp_s) {
            row_turn_progress_rad_ = rate * (row_turn_elapsed_s_ - 0.5 * ramp_s);
          } else {
            row_turn_progress_rad_ = half_turn - ramp_angle(duration_s - row_turn_elapsed_s_);
          }
          search_heading_ = wrapped_angle(home_heading_ + row_turn_progress_rad_);
        }
        if (row_turn_progress_rad_ >= half_turn && row_is_settled(telemetry, now_s)) {
          transition(MissionState::RowShift, now_s);
        }
      }
      break;
    }
    case MissionState::GateSearchHold: {
      if(config_.planner_joint_execution) {
        if(now_s-phase_started_s_>config_.gate_search_timeout_s)
          return fail(now_s,telemetry,"joint trajectory acquisition timed out");
        break;
      }
      // gate_acquisition_confirmed records whether the latest sample was
      // fresh.  Reset the scratch flag before calling it so a delayed
      // inter-gate observation cannot be mistaken for a current one.
      gate_acquisition_guidance_fresh_ = false;
      bool acquisition_confirmed = false;
      if (now_s >= inter_gate_ready_s_) {
        acquisition_confirmed = gate_acquisition_confirmed(telemetry, now_s);
      }
      const bool vertical_ready = gate_vertical_error_within_search_band(telemetry);
      if (acquisition_confirmed && vertical_ready) {
        begin_gate_alignment(telemetry, now_s);
      } else if (now_s - phase_started_s_ > std::max(0.0, config_.gate_search_timeout_s)) {
        return fail(now_s, telemetry, "gate search timed out without valid guidance");
      } else if (gate_acquisition_guidance_fresh_ && gate_acquire_started_) {
        // A fresh candidate keeps the search pointed at the current target.
        // Use bounded lateral/vertical coarse corrections to keep a sparse
        // provisional target in view before enough evidence exists to hand
        // off to the anchored GateAlign controller.  Forward position remains
        // fixed and no correction is integrated during a guidance dropout.
        const double search_target_dt_s = std::clamp(
          now_s - search_last_update_s_, 0.0, 0.5);
        search_heading_ = telemetry.heading;
        update_gate_search_horizontal_target(telemetry, search_target_dt_s);
        if (vertical_ready) {
          gate_search_hold_z_ = telemetry.z;
        } else {
          update_gate_search_vertical_target(telemetry);
        }
        search_last_update_s_ = now_s;
      } else if (gate_acquire_started_) {
        // Brief guidance dropout: preserve both the active heading and the
        // last safe coarse Z target.  gate_acquisition_confirmed() will clear
        // gate_acquire_started_ after its configured grace expires.
        // Discard the paused interval so neither scanning nor fresh coarse
        // guidance integrates it as catch-up motion on the next update.
        search_last_update_s_ = now_s;
      } else {
        update_search_heading(now_s, telemetry);
      }
      break;
    }
    case MissionState::Hover:
      if (now_s - phase_started_s_ >= config_.hover_duration_s) {
        if (config_.enable_gate_alignment) {
          alignment_anchor_x_ = telemetry.x;
          alignment_anchor_y_ = telemetry.y;
          alignment_anchor_z_ = telemetry.z;
          alignment_target_x_ = alignment_anchor_x_;
          alignment_target_y_ = alignment_anchor_y_;
          alignment_target_z_ = alignment_anchor_z_;
          alignment_target_updated_s_ = now_s;
          alignment_centered_ = false;
          alignment_centered_dropout_active_ = false;
          alignment_evidence_last_observation_s_ = -1.0;
          alignment_evidence_observation_times_s_.clear();
          transition(MissionState::GateAlign, now_s);
        } else {
          transition(MissionState::Forward, now_s);
        }
      }
      break;
    case MissionState::GateAlign: {
      const double alignment_target_dt_s =
        std::max(0.0, now_s - alignment_target_updated_s_);
      alignment_target_updated_s_ = now_s;
      if (gate_guidance_is_fresh(telemetry, now_s)) {
        last_gate_vertical_error_m_ = telemetry.gate_vertical_error_m;
        const double maximum_yaw_delta_rad =
          std::max(0.0, config_.gate_search_yaw_rate_rad_s) *
          vio_search_rate_scale(telemetry) *
          std::clamp(alignment_target_dt_s, 0.0, 0.5);
        update_active_gate_heading(telemetry, maximum_yaw_delta_rad, now_s);
        const double right_x = -std::sin(active_gate_heading_);
        const double right_y = std::cos(active_gate_heading_);
        const double current_horizontal_offset =
          (telemetry.x - alignment_anchor_x_) * right_x +
          (telemetry.y - alignment_anchor_y_) * right_y;
        const double horizontal_offset = std::clamp(
          current_horizontal_offset +
          config_.alignment_gain * telemetry.gate_horizontal_error_m,
          -config_.max_alignment_horizontal_step_m,
          config_.max_alignment_horizontal_step_m);
        const double current_vertical_offset = telemetry.z - alignment_anchor_z_;
        const double vertical_offset = std::clamp(
          current_vertical_offset +
          config_.alignment_gain * telemetry.gate_vertical_error_m,
          -config_.max_alignment_vertical_step_m,
          config_.max_alignment_vertical_step_m);
        const double desired_target_x =
          alignment_anchor_x_ + right_x * horizontal_offset;
        const double desired_target_y =
          alignment_anchor_y_ + right_y * horizontal_offset;
        const double desired_target_z = std::clamp(
          alignment_anchor_z_ + vertical_offset,
          home_z_ - config_.max_altitude_m,
          home_z_ + 0.5);
        const double horizontal_target_speed =
          std::max(0.0, config_.max_alignment_horizontal_target_speed_m_s);
        if (horizontal_target_speed > 0.0) {
          const double dx = desired_target_x - alignment_target_x_;
          const double dy = desired_target_y - alignment_target_y_;
          const double distance = std::hypot(dx, dy);
          const double maximum_delta = horizontal_target_speed * alignment_target_dt_s;
          const double scale = distance > maximum_delta && distance > 1e-9 ?
            maximum_delta / distance : 1.0;
          alignment_target_x_ += dx * scale;
          alignment_target_y_ += dy * scale;
        } else {
          alignment_target_x_ = desired_target_x;
          alignment_target_y_ = desired_target_y;
        }
        const double vertical_target_speed =
          std::max(0.0, config_.max_alignment_vertical_target_speed_m_s);
        alignment_target_z_ = vertical_target_speed > 0.0 ?
          moved_towards(
            alignment_target_z_, desired_target_z,
            vertical_target_speed * alignment_target_dt_s) : desired_target_z;

        bool centered_for_phase = telemetry.gate_centered &&
          (!config_.enable_gate_crossing || gate_cross_is_ready(telemetry));
        const bool evidence_mode = config_.enable_gate_crossing &&
          config_.alignment_evidence_window_s > 0.0 &&
          config_.alignment_evidence_min_observations > 0U;
        if (evidence_mode) {
          const double evidence_window_s =
            std::max(0.0, config_.alignment_evidence_window_s);
          while (!alignment_evidence_observation_times_s_.empty() &&
            now_s - alignment_evidence_observation_times_s_.front() > evidence_window_s)
          {
            alignment_evidence_observation_times_s_.pop_front();
          }

          const double horizontal_speed = std::hypot(telemetry.vx, telemetry.vy);
          const bool finite_evidence = std::isfinite(horizontal_speed) &&
            std::isfinite(telemetry.vz) &&
            std::isfinite(telemetry.gate_horizontal_error_m) &&
            std::isfinite(telemetry.gate_vertical_error_m);
          const bool within_evidence_error = finite_evidence &&
            std::abs(telemetry.gate_horizontal_error_m) <=
            std::max(0.0, config_.alignment_evidence_max_horizontal_error_m) &&
            std::abs(telemetry.gate_vertical_error_m) <=
            std::max(0.0, config_.alignment_evidence_max_vertical_error_m);
          const bool clearly_unsafe_error = !finite_evidence ||
            std::abs(telemetry.gate_horizontal_error_m) >
            2.0 * std::max(0.0, config_.alignment_evidence_max_horizontal_error_m) ||
            std::abs(telemetry.gate_vertical_error_m) >
            2.0 * std::max(0.0, config_.alignment_evidence_max_vertical_error_m);
          const bool settled_for_crossing = finite_evidence &&
            horizontal_speed <=
            std::max(0.0, config_.gate_cross_max_horizontal_speed_m_s) &&
            std::abs(telemetry.vz) <=
            std::max(0.0, config_.gate_cross_max_vertical_speed_m_s);

          if (clearly_unsafe_error || !settled_for_crossing) {
            alignment_evidence_observation_times_s_.clear();
          } else if (telemetry.gate_centered && within_evidence_error) {
            const double observation_s = now_s - telemetry.gate_guidance_age_s;
            if (std::isfinite(observation_s) &&
              now_s - observation_s <= evidence_window_s &&
              observation_s > alignment_evidence_last_observation_s_ + 1e-4)
            {
              alignment_evidence_observation_times_s_.push_back(observation_s);
              alignment_evidence_last_observation_s_ = observation_s;
            }
          }

          if (telemetry.gate_centered && within_evidence_error && settled_for_crossing &&
            alignment_evidence_observation_times_s_.size() >=
            config_.alignment_evidence_min_observations)
          {
            centered_for_phase = true;
            alignment_centered_ = true;
            alignment_centered_since_s_ = now_s - std::max(0.0, config_.alignment_hold_s);
          }
        }
        if (centered_for_phase) {
          if (alignment_centered_dropout_active_) {
            const double centered_dropout_duration_s =
              now_s - alignment_centered_dropout_since_s_;
            if (centered_dropout_duration_s <=
              std::max(0.0, config_.alignment_centered_dropout_grace_s))
            {
              alignment_centered_since_s_ += centered_dropout_duration_s;
            } else {
              alignment_centered_ = false;
            }
            alignment_centered_dropout_active_ = false;
          }
          if (!alignment_centered_) {
            alignment_centered_ = true;
            alignment_centered_since_s_ = now_s;
          } else if (now_s - alignment_centered_since_s_ >= config_.alignment_hold_s) {
            if (config_.enable_gate_crossing &&
              config_.enable_continuous_gate_trajectory &&
              !vio_trajectory_allows_gate_cross(telemetry))
            {
              alignment_centered_since_s_ = now_s;
              break;
            }
            if (config_.enable_gate_crossing) {
              const double standoff = std::max(0.0, config_.gate_approach_standoff_m);
              const double approach_tolerance =
                std::max(0.0, config_.gate_approach_tolerance_m);
              if (telemetry.gate_forward_distance_m > standoff + approach_tolerance) {
                gate_approach_start_x_ = telemetry.x;
                gate_approach_start_y_ = telemetry.y;
                gate_approach_start_z_ = telemetry.z;
                if (active_gate_normal_valid_) {
                  GateWorldCenter center{};
                  guidance_world_center(telemetry, center);
                  active_gate_center_ = center;
                  active_gate_center_z_ = telemetry.z + telemetry.gate_vertical_error_m;
                  gate_approach_target_x_ = center.x_m -
                    standoff * active_gate_direction_x_;
                  gate_approach_target_y_ = center.y_m -
                    standoff * active_gate_direction_y_;
                  gate_approach_target_z_ = std::clamp(
                    active_gate_center_z_ - standoff * active_gate_direction_z_,
                    home_z_ - config_.max_altitude_m, home_z_ + 0.5);
                  gate_approach_distance_m_ = std::sqrt(
                    std::pow(gate_approach_target_x_ - gate_approach_start_x_, 2) +
                    std::pow(gate_approach_target_y_ - gate_approach_start_y_, 2) +
                    std::pow(gate_approach_target_z_ - gate_approach_start_z_, 2));
                } else {
                  gate_approach_distance_m_ = telemetry.gate_forward_distance_m - standoff;
                  gate_approach_target_x_ = gate_approach_start_x_ +
                    gate_approach_distance_m_ * std::cos(active_gate_heading_);
                  gate_approach_target_y_ = gate_approach_start_y_ +
                    gate_approach_distance_m_ * std::sin(active_gate_heading_);
                  gate_approach_target_z_ = alignment_target_z_;
                }
                gate_approach_target_updated_s_ = now_s;
                transition(MissionState::GateApproach, now_s);
                break;
              }
              const double clearance = effective_gate_cross_clearance();
              const double maximum = std::max(0.0, config_.gate_cross_max_distance_m);
              const double cross_distance = telemetry.gate_forward_distance_m + clearance;
              if (!std::isfinite(cross_distance) || cross_distance > maximum) {
                return fail(
                  now_s, telemetry,
                  "requested gate crossing distance exceeds configured maximum");
              }
              gate_cross_start_x_ = telemetry.x;
              gate_cross_start_y_ = telemetry.y;
              gate_cross_start_z_ = telemetry.z;
              active_gate_center_.x_m =
                telemetry.x +
                telemetry.gate_forward_distance_m * std::cos(telemetry.heading) -
                telemetry.gate_horizontal_error_m * std::sin(telemetry.heading);
              active_gate_center_.y_m =
                telemetry.y +
                telemetry.gate_forward_distance_m * std::sin(telemetry.heading) +
                telemetry.gate_horizontal_error_m * std::cos(telemetry.heading);
              active_gate_center_z_ = telemetry.z + telemetry.gate_vertical_error_m;
              if (active_gate_normal_valid_) {
                gate_cross_target_x_ = active_gate_center_.x_m +
                  clearance * active_gate_direction_x_;
                gate_cross_target_y_ = active_gate_center_.y_m +
                  clearance * active_gate_direction_y_;
                gate_cross_target_z_ = std::clamp(
                  active_gate_center_z_ + clearance * active_gate_direction_z_,
                  home_z_ - config_.max_altitude_m, home_z_ + 0.5);
                gate_cross_distance_m_ =
                  (gate_cross_target_x_ - gate_cross_start_x_) * active_gate_direction_x_ +
                  (gate_cross_target_y_ - gate_cross_start_y_) * active_gate_direction_y_ +
                  (gate_cross_target_z_ - gate_cross_start_z_) * active_gate_direction_z_;
                if (!std::isfinite(gate_cross_distance_m_) ||
                  gate_cross_distance_m_ <= 0.0 || gate_cross_distance_m_ > maximum)
                {
                  return fail(
                    now_s, telemetry,
                    "gate-normal crossing distance exceeds configured maximum");
                }
              } else {
                gate_cross_distance_m_ = cross_distance;
                gate_cross_target_x_ =
                  gate_cross_start_x_ + cross_distance * std::cos(active_gate_heading_);
                gate_cross_target_y_ =
                  gate_cross_start_y_ + cross_distance * std::sin(active_gate_heading_);
                gate_cross_target_z_ = alignment_target_z_;
              }
              if (!target_within_flight_boundary(
                  gate_cross_target_x_, gate_cross_target_y_, gate_cross_target_z_))
              {
                return fail(
                  now_s, telemetry,
                  "gate crossing target exceeds mission safety boundary");
              }
              if (config_.enable_planner_three_gate && !begin_planner_crossing(now_s,telemetry)) {
                // Keep the aligned hold output. Never silently execute the
                // legacy crossing and count it as a planner takeover.
                break;
              }
              transition(MissionState::GateCross, now_s);
            } else {
              soft_descent_x_ = alignment_target_x_;
              soft_descent_y_ = alignment_target_y_;
              soft_descent_start_z_ = alignment_target_z_;
              soft_descent_target_z_ = soft_descent_start_z_;
              soft_descent_handoff_z_ =
                home_z_ - std::max(0.0, config_.land_handoff_height_m);
              soft_descent_yaw_ = home_heading_;
              transition(MissionState::SoftDescent, now_s);
            }
          }
        } else {
          const double centered_dropout_grace_s =
            std::max(0.0, config_.alignment_centered_dropout_grace_s);
          const bool safe_centered_dropout = config_.enable_gate_crossing &&
            alignment_centered_ && centered_dropout_grace_s > 0.0 &&
            gate_cross_is_ready(telemetry);
          if (safe_centered_dropout) {
            if (!alignment_centered_dropout_active_) {
              alignment_centered_dropout_active_ = true;
              alignment_centered_dropout_since_s_ = now_s;
            } else if (
              now_s - alignment_centered_dropout_since_s_ > centered_dropout_grace_s)
            {
              alignment_centered_ = false;
              alignment_centered_dropout_active_ = false;
            }
          } else {
            alignment_centered_ = false;
            alignment_centered_dropout_active_ = false;
          }
        }
      } else {
        const double configured_dropout_grace_s = post_approach_alignment_ ?
          config_.post_approach_guidance_dropout_grace_s :
          config_.initial_alignment_guidance_dropout_grace_s;
        // The node's age tracks any received guidance, including observations
        // rejected by the active-target identity check. Only accepted current-
        // target observations can postpone recovery; repeated rear-gate data
        // must not leave the vehicle holding GateAlign indefinitely.
        const double accepted_reference_s = last_accepted_gate_guidance_s_ >= 0.0 ?
          last_accepted_gate_guidance_s_ : phase_started_s_;
        const bool raw_guidance_age_valid =
          std::isfinite(telemetry.gate_guidance_age_s) &&
          telemetry.gate_guidance_age_s >= 0.0;
        const double accepted_guidance_age_s = now_s - accepted_reference_s;
        const double current_target_guidance_age_s = raw_guidance_age_valid ?
          std::max(telemetry.gate_guidance_age_s, accepted_guidance_age_s) :
          accepted_guidance_age_s;
        const double dropout_grace_s = std::max(
          config_.gate_guidance_timeout_s, configured_dropout_grace_s);
        const bool strict_initial_alignment =
          config_.enable_gate_crossing && !post_approach_alignment_ &&
          configured_dropout_grace_s <= 0.0;
        const bool dropout_expired = strict_initial_alignment ||
          !raw_guidance_age_valid ||
          !std::isfinite(current_target_guidance_age_s) ||
          current_target_guidance_age_s < 0.0 ||
          current_target_guidance_age_s > dropout_grace_s;
        if (dropout_expired) {
          alignment_centered_ = false;
          alignment_centered_dropout_active_ = false;
          alignment_evidence_observation_times_s_.clear();
        }
        const double reacquire_timeout_s =
          std::max(0.0, config_.gate_alignment_reacquire_timeout_s);
        // First let the configured guidance grace preserve usable alignment
        // evidence, then keep the confirmed target identity and safe position
        // target for one additional lifecycle timeout.  Treating these as
        // overlapping timers made a 1.6 s gap release a target configured with
        // 1.5 s guidance grace and 1.0 s reassociation hysteresis.
        const double reacquire_after_s = dropout_grace_s + reacquire_timeout_s;
        if (config_.gate_search_hold_mode && reacquire_timeout_s > 0.0 &&
          std::isfinite(current_target_guidance_age_s) &&
          current_target_guidance_age_s > reacquire_after_s &&
          now_s - phase_started_s_ > reacquire_after_s)
        {
          begin_gate_reacquisition(telemetry, now_s);
        }
      }
      break;
    }
    case MissionState::GateApproach:
      {
        const double approach_target_dt_s = std::max(
          0.0, now_s - gate_approach_target_updated_s_);
        gate_approach_target_updated_s_ = now_s;
        const bool guidance_fresh = gate_guidance_is_fresh(telemetry, now_s);
        if (!guidance_fresh) {
          // Never continue chasing a target derived from stale visual data.
          // Re-anchor alignment at the measured vehicle position so a later
          // detection can safely reacquire the same gate.
          gate_approach_target_x_ = telemetry.x;
          gate_approach_target_y_ = telemetry.y;
          gate_approach_target_z_ = telemetry.z;
          begin_gate_alignment(telemetry, now_s, true);
          break;
        }
        if (telemetry.gate_forward_distance_m >
          std::max(0.0, config_.gate_cross_visual_servo_min_distance_m))
        {
          update_gate_approach_visual_target(telemetry, approach_target_dt_s);
        }
        if (gate_approach_reached(telemetry)) {
          begin_gate_alignment(telemetry, now_s, true);
        }
      }
      break;
    case MissionState::GateCross:
      if(joint_active_) {
        if(!joint_gate_cleared(telemetry))break;
        if(joint_gate_index_+1<joint_active_->gates.size() ||
            (completed_gate_count_+1<effective_gate_count() &&
             !(config_.enable_three_plus_three && completed_gate_count_+1==3))) {
          completed_gate_centers_.push_back(active_gate_center_);
          ++completed_gate_count_;++joint_gate_index_;
          target_memory_=GateTargetMemory{};target_memory_.epoch=completed_gate_count_;
          phase_started_s_=now_s;
          if(joint_gate_index_<joint_active_->gates.size())select_joint_gate();
          else {
            gate_search_hold_x_=gate_cross_target_x_;gate_search_hold_y_=gate_cross_target_y_;
            gate_search_hold_z_=gate_cross_target_z_;
            transition(MissionState::PostGateAcquire,now_s);
          }
          // Same trajectory, clock, P/V/A and flight state across interior gates.
          break;
        }
        if(planner_elapsed_s_<planner_witness_->trajectory().duration_s())break;
        joint_active_.reset(); // Existing terminal/row/landing state handles the final gate.
      }
      {
        const double dx = telemetry.x - gate_cross_start_x_;
        const double dy = telemetry.y - gate_cross_start_y_;
        const double dz = telemetry.z - gate_cross_start_z_;
        const double forward_progress = active_gate_normal_valid_ ?
          dx * active_gate_direction_x_ + dy * active_gate_direction_y_ +
          dz * active_gate_direction_z_ :
          dx * std::cos(active_gate_heading_) + dy * std::sin(active_gate_heading_);
        const double gate_plane_progress = std::max(
          0.0, gate_cross_distance_m_ - effective_gate_cross_clearance());
      // A continuous trajectory captures P_post when it starts.  Keep the
      // completion target identical to that frozen endpoint; otherwise a
      // newly visible next gate can move gate_cross_target_ while the vehicle
      // is still following the old trajectory and GateCross never completes.
      if (!planner_witness_ && !gate_trajectory_active_ && !row_cross_trajectory_ &&
        gate_guidance_is_fresh(telemetry, now_s) &&
        telemetry.gate_forward_distance_m >
        std::max(0.0, config_.gate_cross_visual_servo_min_distance_m) &&
        forward_progress < gate_plane_progress)
      {
        update_gate_cross_visual_target(telemetry);
      }
      }
      if (planner_gate_cleared(telemetry) || (gate_cross_reached(telemetry) &&
        (!planner_witness_ || planner_elapsed_s_ >= planner_witness_->trajectory().duration_s()) && (!row_crossing() ||
        (row_cross_trajectory_ && row_cross_elapsed_s_ >= row_cross_trajectory_->duration()))))
      {
        completed_gate_centers_.push_back(active_gate_center_);
        ++completed_gate_count_;
        target_memory_ = GateTargetMemory{};
        target_memory_.epoch = completed_gate_count_;
        if (config_.enable_three_plus_three && completed_gate_count_ == 3U) {
          // Stop at the existing post-gate endpoint before any lateral move.
          gate_search_hold_x_ = gate_cross_target_x_;
          gate_search_hold_y_ = gate_cross_target_y_;
          gate_search_hold_z_ = gate_cross_target_z_;
          row_start_x_ = gate_search_hold_x_;
          row_start_y_ = gate_search_hold_y_;
          row_cross_trajectory_.reset();
          row_progress_m_ = 0.0;
          row_turn_progress_rad_ = 0.0;
          search_heading_ = gate_reference_heading_;
          gate_trajectory_active_ = false;
          row_u_turn_.reset();
          if (config_.enable_compact_u_turn && !prepare_compact_u_turn()) {
            return fail(now_s, telemetry, "compact U-turn geometry, forward limit or boundary invalid");
          }
          if (!config_.enable_compact_u_turn && !row_shift_within_boundary()) {
            return fail(now_s, telemetry, "row shift leaves configured flight boundary");
          }
          transition(MissionState::RowBrake, now_s);
        } else if (completed_gate_count_ < effective_gate_count()) {
          // Keep the commanded post-gate waypoint continuous across the state
          // transition.  Capturing the measured position here makes the
          // setpoint jump backwards while the vehicle still has crossing
          // speed, which causes an avoidable overshoot-and-return manoeuvre.
          gate_search_hold_x_ = gate_cross_target_x_;
          gate_search_hold_y_ = gate_cross_target_y_;
          gate_search_hold_z_ = gate_cross_target_z_;
          const double continuation_m = planner_witness_ && config_.planner_continuous_handoff ?
            0. : std::max(0.0, config_.post_gate_forward_continue_m);
          const double continuation_x = gate_cross_target_x_ + continuation_m *
            (active_gate_normal_valid_ ?
            active_gate_direction_x_ : std::cos(active_gate_heading_));
          const double continuation_y = gate_cross_target_y_ + continuation_m *
            (active_gate_normal_valid_ ?
            active_gate_direction_y_ : std::sin(active_gate_heading_));
          const double continuation_z = gate_cross_target_z_ + continuation_m *
            (active_gate_normal_valid_ ? active_gate_direction_z_ : 0.0);
          if (target_within_flight_boundary(
              continuation_x, continuation_y, continuation_z))
          {
            gate_search_hold_x_ = continuation_x;
            gate_search_hold_y_ = continuation_y;
            gate_search_hold_z_ = continuation_z;
          }
          inter_gate_ready_s_ = now_s + std::max(0.0, config_.inter_gate_settle_s);
          alignment_centered_ = false;
          alignment_centered_dropout_active_ = false;
          post_approach_alignment_ = false;
          active_gate_lock_valid_ = false;
          search_center_heading_ = active_gate_heading_;
          search_heading_ = search_center_heading_;
          search_last_update_s_ = now_s;
          if (planner_witness_ && config_.planner_continuous_handoff) {
            inter_gate_ready_s_=now_s;
            if(config_.next_gate_search_hint) search_is_reacquisition_=false;
            planner_observation_.reset();
            gate_guidance_not_before_s_=now_s;
            last_gate_guidance_observation_sequence_=telemetry.gate_guidance_observation_sequence;
            gate_acquire_started_=false;
            gate_acquisition_guidance_fresh_=false;
            gate_acquire_anchor_valid_=false;
            gate_acquire_last_observation_s_=-1.;
            gate_acquire_observation_times_s_.clear();
            preserve_gate_lock_during_acquisition_=false;
            planner_status_="acquiring_next_gate_on_stopping_tail";
          }
          transition(MissionState::PostGateAcquire, now_s);
          // A prepared continuation may reach its seam in this same update.
          // Try it before advancing the old trajectory by another command tick.
          // The existing clearance, freshness, tracking and P/V/A checks apply.
          if (try_remembered_handoff(now_s, telemetry) && !candidate_approach_active_) {
            transition(MissionState::GateCross, now_s);
          }
        } else {
          if (config_.use_landing_target) {
            transition(MissionState::Return, now_s);
          } else {
            soft_descent_x_ = gate_cross_target_x_;
            soft_descent_y_ = gate_cross_target_y_;
            soft_descent_start_z_ = gate_cross_target_z_;
            soft_descent_target_z_ = soft_descent_start_z_;
            soft_descent_handoff_z_ =
              home_z_ - std::max(0.0, config_.land_handoff_height_m);
            soft_descent_yaw_ = gate_reference_heading_;
            transition(MissionState::SoftDescent, now_s);
          }
        }
      }
      break;
    case MissionState::SoftDescent:
      soft_descent_target_z_ = std::min(
        soft_descent_start_z_ +
        std::max(0.01, config_.planned_descent_rate_m_s) * (now_s - phase_started_s_),
        soft_descent_handoff_z_);
      if (soft_descent_target_z_ >= soft_descent_handoff_z_ &&
        telemetry.z >= soft_descent_handoff_z_ - 0.05)
      {
        transition(MissionState::Landing, now_s);
      }
      break;
    case MissionState::Forward:
      if (target_reached(
          telemetry,
          home_x_ + config_.forward_distance_m * std::cos(home_heading_),
          home_y_ + config_.forward_distance_m * std::sin(home_heading_),
          home_z_ - config_.takeoff_altitude_m))
      {
        transition(MissionState::Return, now_s);
      }
      break;
    case MissionState::Return:
      if (target_reached(
          telemetry, landing_target_x(), landing_target_y(),
          home_z_ - config_.takeoff_altitude_m))
      {
        if (config_.use_landing_target) {
          soft_descent_x_ = landing_target_x();
          soft_descent_y_ = landing_target_y();
          soft_descent_start_z_ = telemetry.z;
          soft_descent_target_z_ = soft_descent_start_z_;
          soft_descent_handoff_z_ =
            home_z_ - std::max(0.0, config_.land_handoff_height_m);
          soft_descent_yaw_ = home_heading_;
          transition(MissionState::SoftDescent, now_s);
        } else {
          transition(MissionState::Landing, now_s);
        }
      }
      break;
    case MissionState::Landing:
      if (telemetry.landed) {
        transition(MissionState::Complete, now_s);
      }
      break;
    case MissionState::AbortLanding:
      if (telemetry.landed) {
        transition(MissionState::Aborted, now_s);
      }
      break;
    default:
      break;
  }

  if (state_ != MissionState::Takeoff) {
    takeoff_gate_hold_active_ = false;
    first_gate_capture_active_ = false;
    takeoff_tracking_brake_active_ = false;
  }
  if (state_ == MissionState::Takeoff && !takeoff_gate_hold_active_ &&
    config_.enable_continuous_gate_trajectory && !takeoff_trajectory_active_)
  {
    try {
      begin_takeoff_trajectory(telemetry, now_s);
    } catch (const std::invalid_argument &) {
      return fail(now_s, telemetry, "takeoff trajectory boundary invalid");
    } catch (const std::overflow_error &) {
      return fail(now_s, telemetry, "takeoff trajectory numerical overflow");
    }
  }
  if (state_ == MissionState::GateCross && !planner_witness_ && !row_crossing() && gate_trajectory_can_start(telemetry)) {
    begin_gate_trajectory(telemetry, now_s);
  }
  auto output = output_for_state();
  if(first_gate_stop_ceiling_m_ && completed_gate_count_==0 && !planner_witness_ &&
    (state_==MissionState::Takeoff || state_==MissionState::GateSearchHold))
    output.target_z=std::max(output.target_z,home_z_-*first_gate_stop_ceiling_m_);
  if ((state_ == MissionState::GateCross || state_ == MissionState::PostGateAcquire ||
    state_ == MissionState::FirstGateApproach) && planner_witness_) {
    const auto & path=planner_witness_->trajectory();
    auto current=path.sample_at(planner_elapsed_s_);
    if (!current) return fail(now_s,telemetry,"planner sampling failed");
    const auto p=joint_splice_tracking_reference_?
      joint_splice_tracking_reference_->position:current->translation.position;
    joint_splice_tracking_reference_.reset();
    const double error=std::sqrt(std::pow(p[0]-telemetry.x,2)+
      std::pow(p[1]-telemetry.y,2)+std::pow(p[2]-telemetry.z,2));
    if (!std::isfinite(error) || error>config_.planner_policy.tracking_allowance_m)
      return fail(now_s,telemetry,"planner tracking error exceeded admitted allowance");
    const double dt=now_s-planner_last_update_s_;
    if (!std::isfinite(dt) || dt<0. || dt>.2)
      return fail(now_s,telemetry,"planner command clock discontinuity");
    // Tracking error is a correction budget, not a position-only speed lever.
    // The soft thresholds are configurable independently of the hard budget.
    // Defaults preserve the original 3/6/8 cm behavior.
    const double budget=config_.planner_policy.tracking_allowance_m;
    const double full=config_.planner_policy.tracking_full_speed_fraction*budget;
    const double stop=config_.planner_policy.tracking_hold_fraction*budget;
    double clock_error=error;
    PlannerTrackingFeedback feedback;
    feedback.along_error_m=(p[0]-telemetry.x)*active_gate_direction_x_+
      (p[1]-telemetry.y)*active_gate_direction_y_+(p[2]-telemetry.z)*active_gate_direction_z_;
    feedback.transverse_error_m=std::sqrt(std::max(0.,error*error-
      feedback.along_error_m*feedback.along_error_m));
    if(config_.planner_policy.cross_track_feedback) {
      const auto correction=planner_tracking_feedback(
        {p[0]-telemetry.x,p[1]-telemetry.y,p[2]-telemetry.z},
        {active_gate_direction_x_,active_gate_direction_y_,active_gate_direction_z_},
        planner_feedback_velocity_,dt,config_.planner_policy.cross_track_gain_s_inv,
        planner_feedback_speed_reserve(config_.planner_policy),
        planner_feedback_acceleration_reserve(config_.planner_policy));
      if(!correction) return fail(now_s,telemetry,"invalid planner tracking feedback");
      feedback=*correction;
      if(dt==0.) feedback.acceleration=planner_feedback_acceleration_;
      clock_error=feedback.clock_error_m;
    }
    const double tracking_scale=config_.planner_policy.cross_track_feedback ?
      planner_progress_scale(feedback.along_error_m,feedback.transverse_error_m,full,stop) :
      std::clamp((stop-clock_error)/(stop-full),0.,1.);
    const bool hold=!vio_trajectory_allows_gate_cross(telemetry);
    const double desired=std::min(tracking_scale,vio_trajectory_speed_scale(telemetry));
    const auto& bounds=planner_witness_->bounds();
    const double speed_bound=std::max(bounds.maximum_returned_velocity_field_norm_m_s,
      bounds.maximum_ideal_velocity_field_norm_m_s);
    const double acceleration_bound=std::max(bounds.maximum_returned_acceleration_field_norm_m_s2,
      bounds.maximum_ideal_acceleration_field_norm_m_s2);
    const double maximum_rate=.999*(config_.planner_policy.maximum_acceleration_m_s2-
      acceleration_bound-planner_feedback_acceleration_reserve(config_.planner_policy))/
      std::max(1e-9,speed_bound);
    const auto step=planner_clock_step(dt,planner_speed_scale_,desired,maximum_rate,hold);
    if(!step) return fail(now_s,telemetry,"invalid planner execution clock");
    planner_elapsed_s_=std::min(path.duration_s(),planner_elapsed_s_+step->advance_s);
    planner_speed_scale_=step->scale;
    planner_last_update_s_=now_s;
    current=path.sample_at(planner_elapsed_s_);
    if (!current) return fail(now_s,telemetry,"planner sampling failed");
    output.target_x=current->translation.position[0];
    output.target_y=current->translation.position[1];
    output.target_z=current->translation.position[2];
    output.target_yaw=current->yaw.unwrapped_yaw_rad;
    output.publish_kinematic_feedforward=true;
    for(std::size_t axis=0;axis<3;++axis) {
      output.target_velocity[axis]=current->translation.velocity[axis]*step->scale;
      // Chain rule for p(tau(t)): a = p'' * tau_dot^2 + p' * tau_ddot.
      // Emergency VIO hold explicitly sends zero velocity/acceleration;
      // its braking response is handled by PX4, not the nominal spline bound.
      output.target_acceleration[axis]=current->translation.acceleration[axis]*step->scale*step->scale+
        current->translation.velocity[axis]*step->scale_rate_s;
    }
    // This bounded velocity feedback is an execution correction, not a
    // derivative of the certified nominal path. The path and hard tracking
    // check remain unchanged; reserved capacity bounds the complete command.
    if(hold) {feedback.velocity={};feedback.acceleration={};}
    for(std::size_t axis=0;axis<3;++axis) {
      output.target_velocity[axis]+=feedback.velocity[axis];
      output.target_acceleration[axis]+=feedback.acceleration[axis];
    }
    planner_feedback_velocity_=feedback.velocity;
    planner_feedback_acceleration_=feedback.acceleration;
    output.planner_tracking_diagnostics={feedback.along_error_m,feedback.transverse_error_m,error,
      feedback.velocity[0],feedback.velocity[1],feedback.velocity[2],
      feedback.acceleration[0],feedback.acceleration[1],feedback.acceleration[2]};
    output.continuous_trajectory_active=true;
    output.planner_trajectory_active=true;
    output.continuous_trajectory_speed_scale=step->scale;
    return output;
  }
  if (row_crossing()) {
    return row_cross_output(now_s, telemetry, output);
  }
  // Also gate the first RowBrake output on the GateCross completion tick.
  if (state_ == MissionState::RowBrake || state_ == MissionState::RowShift ||
    state_ == MissionState::RowTurn)
  {
    if (const auto fault = row_transfer_fault(telemetry)) {
      return fail(now_s, telemetry, fault);
    }
  }
  if (state_ == MissionState::Takeoff && first_gate_capture_active_) {
    apply_takeoff_trajectory(now_s, telemetry, output);
  } else if (state_ == MissionState::Takeoff && takeoff_gate_hold_active_) {
    output.target_x = home_x_;
    output.target_y = home_y_;
    output.target_z = takeoff_gate_hold_z_;
  } else if (state_ == MissionState::Takeoff && takeoff_trajectory_active_) {
    apply_takeoff_trajectory(now_s, telemetry, output);
  } else if (state_ == MissionState::GateCross && gate_trajectory_active_) {
    apply_gate_trajectory(now_s, telemetry, output);
  }
  return output;
}

MissionOutput MissionController::abort(const double now_s, const Telemetry & telemetry)
{
  if (state_ == MissionState::Standby || state_ == MissionState::Complete ||
    state_ == MissionState::Aborted)
  {
    return output_for_state();
  }
  return fail(now_s, telemetry, "abort requested");
}

MissionOutput MissionController::request_operator_land(
  const double now_s, const Telemetry & telemetry)
{
  if (!telemetry.armed || telemetry.landed) {
    // A pending RC request can race with status/land-detection callbacks.
    // In particular, the generic GateCross output is the distant endpoint,
    // not the gradual third-gate reference: never publish it on this bypass.
    if (planner_witness_ || row_crossing() || state_ == MissionState::RowBrake ||
      state_ == MissionState::RowShift || state_ == MissionState::RowTurn)
    {
      return MissionOutput{};
    }
    return output_for_state();
  }

  if (state_ == MissionState::SoftDescent || state_ == MissionState::Landing ||
    state_ == MissionState::AbortLanding)
  {
    return output_for_state();
  }

  const bool active_flight_state =
    state_ == MissionState::Takeoff || state_ == MissionState::PostGateAcquire ||
    state_ == MissionState::GateSearchHold ||
    state_ == MissionState::Hover || state_ == MissionState::GateApproach ||
    state_ == MissionState::GateCross || state_ == MissionState::GateAlign ||
    state_ == MissionState::RowBrake || state_ == MissionState::RowShift ||
    state_ == MissionState::RowTurn ||
    state_ == MissionState::Forward || state_ == MissionState::Return;
  if (!active_flight_state) {
    return output_for_state();
  }

  if (!position_is_fresh(telemetry) || !std::isfinite(telemetry.heading)) {
    return fail(now_s, telemetry, "operator landing requested without valid local position");
  }
  if (row_crossing() && row_cross_trajectory_) {
    const auto reference = row_cross_trajectory_->sample(row_cross_elapsed_s_).position;
    if (const auto fault = row_reference_fault(telemetry, reference[0], reference[1], reference[2])) {
      return fail(now_s, telemetry, fault);
    }
  }
  if (state_ == MissionState::RowBrake || state_ == MissionState::RowShift ||
    state_ == MissionState::RowTurn)
  {
    if (const auto fault = row_transfer_fault(telemetry)) {
      return fail(now_s, telemetry, fault);
    }
  }

  soft_descent_x_ = telemetry.x;
  soft_descent_y_ = telemetry.y;
  soft_descent_start_z_ = telemetry.z;
  soft_descent_target_z_ = telemetry.z;
  soft_descent_handoff_z_ = home_z_ - std::max(0.0, config_.land_handoff_height_m);
  soft_descent_yaw_ = telemetry.heading;
  transition(MissionState::SoftDescent, now_s);
  return output_for_state();
}

MissionState MissionController::state() const
{
  return state_;
}

const std::string & MissionController::reason() const
{
  return reason_;
}

GateShape MissionController::expected_gate_shape() const
{
  if (config_.task_sequence.empty() || completed_gate_count_ >= config_.task_sequence.size()) {
    return GateShape::Unknown;
  }
  return config_.task_sequence[completed_gate_count_];
}

std::size_t MissionController::target_epoch() const
{
  return completed_gate_count_;
}

GateTargetMemory MissionController::target_memory() const
{
  return target_memory_;
}

bool MissionController::within_flight_boundary(const Telemetry & telemetry) const
{
  return !flight_boundary_exceeded(telemetry);
}

const char * MissionController::state_name(const MissionState state)
{
  switch (state) {
    case MissionState::Standby: return "standby";
    case MissionState::WaitForPosition: return "wait_for_position";
    case MissionState::Warmup: return "warmup";
    case MissionState::WaitForOffboard: return "wait_for_offboard";
    case MissionState::WaitForArm: return "wait_for_arm";
    case MissionState::Takeoff: return "takeoff";
    case MissionState::PostGateAcquire: return "post_gate_acquire";
    case MissionState::GateSearchHold: return "gate_search_hold";
    case MissionState::Hover: return "hover";
    case MissionState::GateAlign: return "gate_align";
    case MissionState::GateApproach: return "gate_approach";
    case MissionState::GateCross: return "gate_cross";
    case MissionState::FirstGateApproach: return "first_gate_approach";
    case MissionState::SoftDescent: return "soft_descent";
    case MissionState::Forward: return "forward";
    case MissionState::Return: return "return";
    case MissionState::Landing: return "landing";
    case MissionState::Complete: return "complete";
    case MissionState::AbortLanding: return "abort_landing";
    case MissionState::Aborted: return "aborted";
    case MissionState::RowBrake: return "row_brake";
    case MissionState::RowShift: return "row_shift";
    case MissionState::RowTurn: return "row_turn";
  }
  return "unknown";
}

bool MissionController::position_is_fresh(const Telemetry & telemetry) const
{
  return telemetry.position_valid && telemetry.position_age_s <= config_.position_timeout_s &&
         std::isfinite(telemetry.x) && std::isfinite(telemetry.y) &&
         std::isfinite(telemetry.z);
}

bool MissionController::target_reached(
  const Telemetry & telemetry, const double x, const double y, const double z) const
{
  const double dx = telemetry.x - x;
  const double dy = telemetry.y - y;
  const double dz = telemetry.z - z;
  return std::sqrt(dx * dx + dy * dy + dz * dz) <= config_.target_tolerance_m;
}

bool MissionController::gate_cross_reached(const Telemetry & telemetry) const
{
  const double tolerance = std::max(0.0, config_.gate_cross_tolerance_m);
  if (active_gate_normal_valid_) {
    const double dx = telemetry.x - gate_cross_start_x_;
    const double dy = telemetry.y - gate_cross_start_y_;
    const double dz = telemetry.z - gate_cross_start_z_;
    const double progress =
      dx * active_gate_direction_x_ + dy * active_gate_direction_y_ +
      dz * active_gate_direction_z_;
    const double target_dx = telemetry.x - gate_cross_target_x_;
    const double target_dy = telemetry.y - gate_cross_target_y_;
    const double target_dz = telemetry.z - gate_cross_target_z_;
    const double along_error =
      target_dx * active_gate_direction_x_ +
      target_dy * active_gate_direction_y_ +
      target_dz * active_gate_direction_z_;
    const double perpendicular_error = std::sqrt(std::max(
      0.0,
      target_dx * target_dx + target_dy * target_dy + target_dz * target_dz -
      along_error * along_error));
    return progress >= gate_cross_distance_m_ - tolerance &&
           perpendicular_error <= tolerance;
  }
  const double forward_x = std::cos(active_gate_heading_);
  const double forward_y = std::sin(active_gate_heading_);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double dx = telemetry.x - gate_cross_start_x_;
  const double dy = telemetry.y - gate_cross_start_y_;
  const double forward_progress = dx * forward_x + dy * forward_y;
  const double target_dx = telemetry.x - gate_cross_target_x_;
  const double target_dy = telemetry.y - gate_cross_target_y_;
  const double lateral_error = target_dx * right_x + target_dy * right_y;
  const double vertical_error = telemetry.z - gate_cross_target_z_;
  return forward_progress >= gate_cross_distance_m_ - tolerance &&
         std::abs(lateral_error) <= tolerance &&
         std::abs(vertical_error) <= tolerance;
}

bool MissionController::gate_approach_reached(const Telemetry & telemetry) const
{
  const double tolerance = std::max(0.0, config_.gate_approach_tolerance_m);
  if (active_gate_normal_valid_) {
    return std::sqrt(
      std::pow(telemetry.x - gate_approach_target_x_, 2) +
      std::pow(telemetry.y - gate_approach_target_y_, 2) +
      std::pow(telemetry.z - gate_approach_target_z_, 2)) <= tolerance;
  }
  const double forward_x = std::cos(active_gate_heading_);
  const double forward_y = std::sin(active_gate_heading_);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double dx = telemetry.x - gate_approach_start_x_;
  const double dy = telemetry.y - gate_approach_start_y_;
  const double forward_progress = dx * forward_x + dy * forward_y;
  const double target_dx = telemetry.x - gate_approach_target_x_;
  const double target_dy = telemetry.y - gate_approach_target_y_;
  const double lateral_error = target_dx * right_x + target_dy * right_y;
  const double vertical_error = telemetry.z - gate_approach_target_z_;
  return forward_progress >= gate_approach_distance_m_ - tolerance &&
         std::abs(lateral_error) <= tolerance &&
         std::abs(vertical_error) <= tolerance;
}

bool MissionController::gate_cross_is_ready(const Telemetry & telemetry) const
{
  const double horizontal_speed = std::hypot(telemetry.vx, telemetry.vy);
  return std::isfinite(horizontal_speed) && std::isfinite(telemetry.vz) &&
         std::abs(telemetry.gate_horizontal_error_m) <=
         std::max(0.0, config_.gate_cross_max_horizontal_error_m) &&
         std::abs(telemetry.gate_vertical_error_m) <=
         std::max(0.0, config_.gate_cross_max_vertical_error_m) &&
         horizontal_speed <= std::max(0.0, config_.gate_cross_max_horizontal_speed_m_s) &&
         std::abs(telemetry.vz) <= std::max(0.0, config_.gate_cross_max_vertical_speed_m_s);
}

bool MissionController::gate_trajectory_can_start(const Telemetry & telemetry) const
{
  return config_.enable_continuous_gate_trajectory && !gate_trajectory_active_ &&
         telemetry.gate_guidance_valid &&
         std::isfinite(telemetry.gate_guidance_age_s) &&
         telemetry.gate_guidance_age_s >= 0.0 &&
         telemetry.gate_guidance_age_s <= config_.gate_guidance_timeout_s;
}

bool MissionController::first_gate_preview_state() const {
  return config_.planner_first_gate_handoff && completed_gate_count_==0 && home_captured_ &&
    (state_==MissionState::WaitForArm || state_==MissionState::Warmup ||
    state_==MissionState::WaitForOffboard || state_==MissionState::Takeoff ||
    state_==MissionState::GateSearchHold || state_==MissionState::GateAlign ||
    state_==MissionState::FirstGateApproach);
}
void MissionController::invalidate_first_gate_plan() {
  first_gate_request_.reset();first_gate_result_.reset();++first_gate_request_id_;
}
std::optional<FirstGateCrossingRequest> MissionController::take_first_gate_request(
  double now, const Telemetry& t) {
  if(!first_gate_preview_state() || !planner_observation_ || !std::isfinite(now) ||
    !position_is_fresh(t) || !t.velocity_valid || !t.vio_sanity_ok ||
    !t.heading_good_for_control || t.dead_reckoning) return {};
  if(first_gate_request_ && now>first_gate_request_->activation_s+.06) invalidate_first_gate_plan();
  if(first_gate_request_ || now-first_gate_last_request_s_<.10) return {};
  const auto& o=*planner_observation_;
  if(o.epoch!=0 || !o.track_id || !o.complete_frame || !std::isfinite(o.source_time_s) ||
    now<o.source_time_s || now+.10-o.source_time_s>.50) return {};
  const bool on_approach=state_==MissionState::FirstGateApproach;
  const bool approach_only=config_.planner_first_gate_approach &&
    (!first_gate_confirmed_ || (!on_approach && first_gate_fallback_approach_));
  if(on_approach && (approach_only || !planner_witness_ || planner_speed_scale_<1.-1e-9)) return {};
  if(approach_only && expected_gate_shape()==GateShape::Rectangle && o.measured_center && !o.minimum_view_standoff_m) {
    planner_status_="first_gate_approach_waiting_for_measured_view";return {};
  }
  FirstGateCrossingRequest r;
  r.approach_only=approach_only;
  r.id=++first_gate_request_id_;r.observation=o;r.requested_s=now;r.activation_s=now+.10;
  r.start.position={t.x+.10*t.vx,t.y+.10*t.vy,t.z+.10*t.vz};
  r.start.velocity={t.vx,t.vy,t.vz};r.yaw=t.heading;r.policy=config_.planner_policy;
  r.policy.maximum_age_s=.50;
  if(on_approach) {
    // Request dispatch follows update(); both clocks must name the same seam.
    r.activation_s=planner_last_update_s_+.10;
    if(now>r.activation_s) return {};
    r.active_seam_s=planner_elapsed_s_+.10;
    const auto seam=planner_witness_->trajectory().sample_at(r.active_seam_s);
    if(!seam) return {};
    r.start=seam->translation;r.yaw=seam->yaw.unwrapped_yaw_rad;
  }
  r.reference.center=o.target;
  double norm=0.;
  for(int i=0;i<3;++i) {
    if(!std::isfinite(o.target[i]) || !std::isfinite(o.normal[i]) ||
      !std::isfinite(r.start.position[i]) || !std::isfinite(r.start.velocity[i])) return {};
    norm+=o.normal[i]*o.normal[i];
    r.reference.direction[i]=-o.normal[i];
    r.reference.terminal[i]=o.target[i]-r.policy.post_distance_m*o.normal[i];
  }
  if(std::abs(norm-1.)>1e-6 || !std::isfinite(r.yaw) ||
    !target_within_flight_boundary(o.target[0],o.target[1],o.target[2])) return {};
  first_gate_request_=r;first_gate_last_request_s_=now;
  planner_status_="first_gate_planning_in_background";
  return r;
}
void MissionController::submit_first_gate_result(std::uint64_t id, PlannerCrossingResult result) {
  if(!first_gate_request_ || first_gate_request_->id!=id) return;
  if(!result.witness) {
    // Retry a stopping approach even after confirmation. Confirmed geometry
    // does not imply that a direct crossing is dynamically feasible.
    first_gate_fallback_approach_=!first_gate_request_->approach_only;
    planner_status_="first_gate_plan_rejected:"+result.reason;
    invalidate_first_gate_plan();return;
  }
  first_gate_result_=std::move(result);
  planner_status_="first_gate_plan_waiting_for_activation";
}
bool MissionController::try_first_gate_handoff(double now, const Telemetry& t) {
  if(!first_gate_preview_state() ||
    (state_!=MissionState::Takeoff && state_!=MissionState::GateSearchHold &&
    state_!=MissionState::GateAlign && state_!=MissionState::FirstGateApproach) ||
    !t.armed || !t.offboard || t.landed || home_z_-t.z<config_.gate_search_min_altitude_m) return false;
  const bool confirmed=gate_acquisition_confirmed(t,now);
  update_first_gate_evidence(now,t,confirmed);
  if(!first_gate_request_ || !first_gate_result_) return false;
  const auto reject=[&](const char* reason) {
    planner_status_=std::string("first_gate_plan_discarded:")+reason;
    invalidate_first_gate_plan();return false;
  };
  const auto& r=*first_gate_request_;
  if(now<r.activation_s-1e-9) return false;
  if(now>r.activation_s+.06 || !planner_observation_) return reject("expired");
  const auto& live=*planner_observation_;
  if(live.epoch!=0 || live.track_id!=r.observation.track_id || !live.complete_frame ||
    !std::isfinite(live.source_time_s) || now<live.source_time_s ||
    now-live.source_time_s>.50 ||
    now-r.observation.source_time_s>.50)
    return reject("target_expired_or_changed");
  if((!r.approach_only && !first_gate_confirmed_) || !first_gate_guidance_center_ ||
    now-first_gate_guidance_source_s_>.50 ||
    (t.gate_shape!=GateShape::Unknown && t.gate_shape!=expected_gate_shape()) ||
    !vio_trajectory_allows_gate_cross(t) || vio_trajectory_speed_scale(t)<1.-1e-9 ||
    !position_is_fresh(t) || !t.velocity_valid || !t.heading_good_for_control || t.dead_reckoning)
    return reject("live_admission_not_ready");
  const auto guided=*first_gate_guidance_center_;
  double drift=0.,normal_dot=0.,position_error=0.,velocity_error=0.;
  const auto seam=first_gate_result_->witness->trajectory().sample_at(0.);
  if(!seam) return reject("start_unavailable");
  for(int i=0;i<3;++i) {
    const double pos=i==0?t.x:i==1?t.y:t.z,vel=i==0?t.vx:i==1?t.vy:t.vz;
    drift+=std::pow(live.target[i]-r.observation.target[i],2);
    normal_dot+=live.normal[i]*r.observation.normal[i];
    position_error+=std::pow(pos-seam->translation.position[i],2);
    const double feedback=state_==MissionState::FirstGateApproach ? planner_feedback_velocity_[i] : 0.;
    velocity_error+=std::pow(vel-seam->translation.velocity[i]-feedback,2);
  }
  if(!std::isfinite(drift) || !std::isfinite(normal_dot) || drift>.01 || normal_dot<std::cos(.10) ||
    std::hypot(guided[0]-live.target[0],guided[1]-live.target[1],
    guided[2]-live.target[2])>.10) return reject("guidance_target_disagreement");
  if(r.approach_only && expected_gate_shape()==GateShape::Rectangle && live.measured_center) {
    if(!live.minimum_view_standoff_m || !std::isfinite(*live.minimum_view_standoff_m))
      return reject("live_measured_view_unavailable");
    const auto& endpoint=first_gate_result_->witness->trajectory().realized_terminal_knot().translation.position;
    double distance=0.;for(int i=0;i<3;++i)distance+=(endpoint[i]-live.target[i])*live.normal[i];
    if(!std::isfinite(distance) || distance+1e-6<*live.minimum_view_standoff_m)
      return reject("live_view_excludes_approach_endpoint");
  }
  if(!r.approach_only && config_.planner_policy.independent_aperture) {
    if(!first_gate_result_->crossing || !aperture_path_admitted(live,config_.planner_policy,first_gate_result_->witness->trajectory()))
      return reject("live_aperture_excludes_crossing");
  } else if(!r.approach_only && live.measured_center && !controller_trial_gate_target(live,r.reference))
    return reject("live_region_excludes_crossing");
  const double tolerance=std::min(.08,config_.planner_policy.tracking_full_speed_fraction*
    config_.planner_policy.tracking_allowance_m);
  if(!std::isfinite(position_error) || !std::isfinite(velocity_error) ||
    position_error>tolerance*tolerance || velocity_error>.01 ||
    std::abs(wrapped_angle(t.heading-r.yaw))>.08) return reject("measured_start_changed");
  const double facing=r.reference.direction[0]*std::cos(t.heading)+
    r.reference.direction[1]*std::sin(t.heading);
  if(facing<std::cos(config_.max_gate_heading_step_rad)) return reject("gate_heading_not_ready");
  for(const auto& point:first_gate_result_->witness->trajectory().translation_control_points_m())
    if(!target_within_flight_boundary(point[0],point[1],point[2]) || point[2]>home_z_-.05)
      return reject("path_outside_boundary");
  const bool on_approach=state_==MissionState::FirstGateApproach;
  double suffix_elapsed=0.;
  if(on_approach) {
    if(r.approach_only || !planner_witness_ || planner_speed_scale_<1.-1e-9 || r.active_seam_s<0.)
      return reject("approach_reference_changed");
    const double dt=now-planner_last_update_s_;
    if(!std::isfinite(dt) || dt<0. || dt>.2 || planner_elapsed_s_>r.active_seam_s+1e-9)
      return reject("missed_approach_seam");
    if(planner_elapsed_s_+dt<r.active_seam_s-1e-9) return false;
    const auto old=planner_witness_->trajectory().sample_at(r.active_seam_s);
    if(!old) return reject("approach_seam_unavailable");
    for(int i=0;i<3;++i)
      if(std::abs(old->translation.position[i]-seam->translation.position[i])>1e-7 ||
        std::abs(old->translation.velocity[i]-seam->translation.velocity[i])>1e-7 ||
        std::abs(old->translation.acceleration[i]-seam->translation.acceleration[i])>1e-7)
        return reject("approach_seam_changed");
    if(std::abs(old->yaw.unwrapped_yaw_rad-seam->yaw.unwrapped_yaw_rad)>1e-7)
      return reject("approach_yaw_changed");
    suffix_elapsed=planner_elapsed_s_+dt-r.active_seam_s;
  }
  const bool approach_only=r.approach_only;
  const auto selection=first_gate_result_->crossing;
  auto reference=selection ? aperture_execution_envelope(*selection) : r.reference;
  auto witness=std::move(*first_gate_result_->witness);
  if(approach_only) reference.terminal=witness.trajectory().realized_terminal_knot().translation.position;
  invalidate_first_gate_plan();
  commit_planner_handoff(std::move(witness),reference,*seam,suffix_elapsed,now,selection ? &*selection : nullptr);
  if(!on_approach) {planner_feedback_velocity_={};planner_feedback_acceleration_={};}
  transition(approach_only ? MissionState::FirstGateApproach : MissionState::GateCross,now);
  planner_status_=approach_only ? "first_gate_candidate_approach_executing" : "first_gate_planned_crossing_executing";
  return true;
}

void MissionController::clear_first_gate_evidence() {
  invalidate_first_gate_plan();
  first_gate_evidence_anchor_.reset();first_gate_evidence_times_.clear();
  first_gate_guidance_center_.reset();first_gate_guidance_source_s_=-1.;
  first_gate_confirmed_=false;first_gate_fallback_approach_=false;
  first_gate_guidance_sequence_=0;
}
void MissionController::update_first_gate_evidence(double now,const Telemetry& t,bool /*legacy_confirmed*/) {
  if(t.gate_shape!=GateShape::Unknown && t.gate_shape!=expected_gate_shape()) {
    first_gate_stop_ceiling_m_.reset();first_gate_height_anchor_.reset();
    clear_first_gate_evidence();return;
  }
  if(!planner_observation_ || !planner_observation_->complete_frame ||
    !std::isfinite(now) || now<planner_observation_->source_time_s ||
    now-planner_observation_->source_time_s>.50) {clear_first_gate_evidence();return;}
  const auto& o=*planner_observation_;
  const bool guidance_event=t.gate_guidance_observation_sequence>0 &&
    t.gate_guidance_observation_shape==expected_gate_shape();
  if((t.gate_guidance_valid || guidance_event) && std::isfinite(t.gate_guidance_age_s) &&
    t.gate_guidance_age_s>=0. && t.gate_guidance_age_s<=.15 &&
    (!first_gate_guidance_center_ || (t.gate_guidance_observation_sequence ?
      t.gate_guidance_observation_sequence!=first_gate_guidance_sequence_ :
      now-t.gate_guidance_age_s>first_gate_guidance_source_s_+1e-4))) {
    GateWorldCenter center;
    if(guidance_world_center(t,center) && std::isfinite(t.gate_vertical_error_m)) {
      std::array<double,3> point{center.x_m,center.y_m,t.z+t.gate_vertical_error_m};
      if(std::hypot(point[0]-o.target[0],point[1]-o.target[1],point[2]-o.target[2])>.10) {
        clear_first_gate_evidence();return;
      }
      first_gate_guidance_center_=point;first_gate_guidance_source_s_=now-t.gate_guidance_age_s;
      first_gate_guidance_sequence_=t.gate_guidance_observation_sequence;
    }
  }
  while(!first_gate_evidence_times_.empty() && now-first_gate_evidence_times_.front()>.60)
    first_gate_evidence_times_.pop_front();
  const bool consistent=first_gate_evidence_times_.size()>=2 &&
    first_gate_evidence_times_.back()-first_gate_evidence_times_.front()>=.03;
  if(first_gate_guidance_center_ && now-first_gate_guidance_source_s_<=.50 &&
    consistent) first_gate_confirmed_=true;
  if(config_.planner_first_gate_approach && first_gate_confirmed_ &&
    (state_==MissionState::Takeoff || state_==MissionState::GateSearchHold) &&
    t.armed && !t.landed && position_is_fresh(t) && t.velocity_valid &&
    t.heading_good_for_control && !t.dead_reckoning && vio_trajectory_allows_gate_cross(t) &&
    std::isfinite(t.vz) && home_z_-t.z>=config_.gate_search_min_altitude_m) {
    const double up=std::max(0.,-t.vz);
    const double brake=std::min(1.,config_.planner_policy.maximum_acceleration_m_s2);
    const double ceiling=std::max(home_z_-o.target[2]+.10,
      home_z_-t.z+up*.10+up*up/(2.*brake));
    if(std::isfinite(ceiling) && ceiling>=config_.gate_search_min_altitude_m &&
      target_within_flight_boundary(o.target[0],o.target[1],o.target[2])) {
      first_gate_stop_ceiling_m_=std::min(first_gate_stop_ceiling_m_.value_or(config_.takeoff_altitude_m),
        std::min(ceiling,config_.takeoff_altitude_m));
      first_gate_height_anchor_=o;
    }
  }
}
void MissionController::set_planner_observation(std::optional<PlannerObservation> observation)
{
  if(config_.planner_joint_execution && !observation) {
    joint_pending_.reset();++joint_generation_;
    joint_frame_invalid_=joint_active_.has_value();
  }
  if(config_.planner_policy.independent_aperture && observation && observation->complete_frame &&
     !anchor_first_gate_geometry(*observation))observation.reset();
  if(config_.planner_first_gate_handoff && completed_gate_count_==0) {
    if(observation && observation->complete_frame && observation->measured_center &&
       !anchor_first_gate_geometry(*observation)) observation.reset();
    bool valid=observation && observation->epoch==0 && observation->track_id &&
      observation->complete_frame && std::isfinite(observation->source_time_s);
    if(valid) for(int i=0;i<3;++i)
      valid=valid && std::isfinite(observation->target[i]) && std::isfinite(observation->normal[i]);
    if(!valid) clear_first_gate_evidence();
    else {
      if(first_gate_height_anchor_) {
        const auto& a=*first_gate_height_anchor_;const auto& o=*observation;
        double delta=0.,dot=0.;for(int i=0;i<3;++i) {
          delta+=std::pow(o.target[i]-a.target[i],2);dot+=o.normal[i]*a.normal[i];
        }
        if(o.track_id!=a.track_id || delta>.01 || dot<std::cos(.10) || o.source_time_s<a.source_time_s) {
          first_gate_stop_ceiling_m_.reset();first_gate_height_anchor_.reset();
        }
      }
      if(first_gate_evidence_anchor_) {
        const auto& a=*first_gate_evidence_anchor_;const auto& o=*observation;
        double delta=0.,dot=0.;for(int i=0;i<3;++i) {delta+=std::pow(o.target[i]-a.target[i],2);dot+=o.normal[i]*a.normal[i];}
        if(o.track_id!=a.track_id || delta>.01 || dot<std::cos(.10) ||
          (!first_gate_evidence_times_.empty() && (o.source_time_s<first_gate_evidence_times_.back() ||
          o.source_time_s-first_gate_evidence_times_.back()>.50))) clear_first_gate_evidence();
      }
      if(!first_gate_evidence_anchor_) first_gate_evidence_anchor_=observation;
      if(first_gate_evidence_times_.empty() || observation->source_time_s>first_gate_evidence_times_.back()+1e-4)
        first_gate_evidence_times_.push_back(observation->source_time_s);
      while(first_gate_evidence_times_.size()>32) first_gate_evidence_times_.pop_front();
    }
  }
  planner_observation_=std::move(observation);
}

std::optional<std::uint32_t> MissionController::preview_current_epoch() const {
  if(state_==MissionState::GateCross && completed_gate_count_+1<effective_gate_count())
    return static_cast<std::uint32_t>(completed_gate_count_);
  if(state_==MissionState::PostGateAcquire && completed_gate_count_>0 && completed_gate_count_<effective_gate_count())
    return static_cast<std::uint32_t>(completed_gate_count_-1);
  return {};
}
GateShape MissionController::next_gate_preview_shape() const {
  const auto epoch=preview_current_epoch();
  if(!epoch || *epoch+1>=config_.task_sequence.size()) return GateShape::Unknown;
  return config_.task_sequence[*epoch+1];
}

void MissionController::observe_forward_gates(double source,double now,
  const std::vector<PreviewDetection>& batch,const Telemetry& t)
{
  const auto current=preview_current_epoch();
  if(!config_.planner_remembered_handoff || !planner_witness_ || !current ||
    source<=next_gate_hint_not_before_s_ || !position_is_fresh(t) || !t.vio_sanity_ok ||
    !t.heading_good_for_control || t.dead_reckoning) return;
  forward_gate_tracker_.observe(*current,{active_gate_center_.x_m,active_gate_center_.y_m,active_gate_center_z_},
    active_gate_heading_,source,now,batch,static_cast<unsigned>(next_gate_preview_shape()));
}

void MissionController::observe_partial_approach(double now,const PlannerObservation& o,const Telemetry& t)
{
  const auto current=preview_current_epoch();
  if(!config_.planner_candidate_approach || !config_.planner_remembered_handoff ||
    !planner_witness_ || !current || o.epoch!=*current+1 || next_gate_preview_shape()!=GateShape::Rectangle || o.source_time_s<=next_gate_hint_not_before_s_ ||
    !position_is_fresh(t) || !t.vio_sanity_ok || !t.heading_good_for_control || t.dead_reckoning) return;
  forward_gate_tracker_.observe_partial(o,now);
}

std::optional<RememberedHandoffRequest> MissionController::take_remembered_handoff_request(
  double now,const Telemetry& t)
{
  const auto current_epoch=preview_current_epoch();
  if(!current_epoch) return {};
  const auto confirmed=forward_gate_tracker_.confirmed(now);
  const bool confirmed_for_crossing=confirmed && (!config_.planner_policy.independent_aperture ||
    aperture_region_admitted(*confirmed,config_.planner_policy));
  // Fresh full confirmation can supersede an unadopted approach proposal.
  // Its in-flight worker result is ignored using the unchanged request-id check.
  if(remembered_request_ && remembered_request_->approach_only && confirmed_for_crossing &&
      state_==MissionState::GateCross) {
    remembered_request_.reset();remembered_result_.reset();++remembered_request_id_;
  }
  const bool recovering=state_==MissionState::PostGateAcquire && completed_gate_count_==*current_epoch+1 &&
    !candidate_approach_active_;
  if(!config_.planner_remembered_handoff || remembered_request_ || !planner_witness_ ||
    (state_!=MissionState::GateCross && !recovering) || !position_is_fresh(t) ||
    !vio_trajectory_allows_gate_cross(t) || vio_trajectory_speed_scale(t)<1.-1e-9 ||
    planner_speed_scale_<1.-1e-9) return {};
  const bool approach_only=!confirmed_for_crossing && config_.planner_candidate_approach;
  const auto next=confirmed_for_crossing ? confirmed : approach_only ?
    (confirmed ? confirmed : forward_gate_tracker_.approach_candidate(now)) : std::optional<PlannerObservation>{};
  // A missed future seam does not invalidate its observed gate. Rebuild from
  // the live tail, retaining the original source stamp and the existing 0.8 s
  // activation deadline. Only bounded recovery can reuse the same observation.
  const double maximum_age=recovering && next && next->complete_frame ? .8 : config_.planner_policy.maximum_age_s;
  if(!next || next->epoch!=*current_epoch+1 || next->source_time_s<remembered_last_source_s_ ||
    (!recovering && next->source_time_s==remembered_last_source_s_) ||
    now-next->source_time_s>maximum_age ||
    (recovering && next->source_time_s==remembered_last_source_s_ && remembered_recovery_requests_>=3)) return {};
  PlannerObservation current;current.epoch=*current_epoch;current.track_id=static_cast<std::uint64_t>(*current_epoch)+1;
  current.target=config_.planner_policy.independent_aperture ? active_gate_route_point_ :
    std::array<double,3>{active_gate_center_.x_m,active_gate_center_.y_m,active_gate_center_z_};
  current.normal={-active_gate_direction_x_,-active_gate_direction_y_,-active_gate_direction_z_};
  // Repeated recovery requests can otherwise choose a seam earlier than the
  // worker can finish, then miss it again. Give full-evidence retries a bounded
  // extra lead; partial observations retain their separate freshness horizon.
  const unsigned retries=next->source_time_s>remembered_last_source_s_ ?
    0U : std::min(remembered_recovery_requests_,2U);
  const double minimum_lead=recovering && next->complete_frame ? .10+.10*retries : .10;
  for(double lead=minimum_lead;lead<=.60;lead+=.02) {
    const auto seam=planner_witness_->trajectory().sample_at(planner_elapsed_s_+lead);
    if(!seam) break;
    double along=0.;for(int i=0;i<3;++i)along+=(seam->translation.position[i]-current.target[i])*(-current.normal[i]);
    if(along<planner_gate_clearance()+.04) continue;
    // Partial evidence must still be fresh at activation, including one
    // 20 ms mission tick. Wait for a newer image instead of launching a
    // proposal already destined to expire while its worker runs.
    if(!next->complete_frame && now+lead+.02-next->source_time_s>.2) return {};
    if(next->source_time_s>remembered_last_source_s_) remembered_recovery_requests_=0;
    remembered_last_source_s_=next->source_time_s;
    remembered_request_=RememberedHandoffRequest{++remembered_request_id_,*planner_witness_,
      current,*next,planner_elapsed_s_,lead,now,config_.planner_policy,approach_only};
    if(recovering) {
      ++remembered_recovery_requests_;
      remembered_request_->policy.maximum_age_s=maximum_age;
    }
    planner_status_=approach_only ? "candidate_approach_preparing" : "remembered_handoff_preparing";
    return remembered_request_;
  }
  return {};
}

void MissionController::submit_remembered_handoff(std::uint64_t id,StoppingTailPreview result)
{
  if(!remembered_request_ || remembered_request_->id!=id) return;
  if(!result.witness || !std::isfinite(result.seam_elapsed_s) ||
    std::abs(result.seam_elapsed_s-remembered_request_->elapsed_s-remembered_request_->lead_s)>1e-7) {
    planner_status_="remembered_handoff_rejected:"+result.reason;
    remembered_request_.reset();return;
  }
  remembered_result_=std::move(result);
}

bool MissionController::try_remembered_handoff(double now,const Telemetry& t)
{
  if(!config_.planner_remembered_handoff || !remembered_request_ || !remembered_result_ ||
    !planner_witness_ || state_!=MissionState::PostGateAcquire ||
    completed_gate_count_>=effective_gate_count() ||
    completed_gate_count_!=remembered_request_->current.epoch+1 ||
    remembered_request_->next.epoch!=completed_gate_count_) return false;
  const auto reject=[&](const char* reason) {
    planner_status_=std::string("remembered_handoff_discarded:")+reason;
    remembered_request_.reset();remembered_result_.reset();return false;
  };
  const bool approach_only=remembered_request_->approach_only;
  const auto fresh=approach_only ? forward_gate_tracker_.approach_candidate(now) : forward_gate_tracker_.confirmed(now);
  const auto& target=remembered_request_->next;
  if(!fresh || fresh->epoch!=target.epoch || fresh->track_id!=target.track_id || fresh->source_time_s<target.source_time_s ||
    now<target.source_time_s || now-target.source_time_s>(target.complete_frame ? .8 : .2) ||
    (!target.complete_frame && !valid_partial_approach_observation(target,now))) return reject("target_expired_or_changed");
  double drift=0.,normal_dot=0.;for(int i=0;i<3;++i) {
    drift+=std::pow(fresh->target[i]-target.target[i],2);normal_dot+=fresh->normal[i]*target.normal[i];
  }
  if(drift>.01 || normal_dot<std::cos(.10)) return reject("target_geometry_changed");
  if(!position_is_fresh(t) || !t.heading_good_for_control || t.dead_reckoning ||
    !vio_trajectory_allows_gate_cross(t) || vio_trajectory_speed_scale(t)<1.-1e-9 ||
    planner_speed_scale_<1.-1e-9) return reject("clock_or_localization_changed");
  const double seam_time=remembered_result_->seam_elapsed_s,dt=now-planner_last_update_s_;
  if(!std::isfinite(dt) || dt<0. || dt>.2 || planner_elapsed_s_>seam_time+1e-9)
    return reject("missed_seam");
  if(planner_elapsed_s_+dt<seam_time) return false;
  const auto before=planner_witness_->trajectory().sample_at(planner_elapsed_s_);
  const auto seam=planner_witness_->trajectory().sample_at(seam_time);
  const auto next_start=remembered_result_->witness->trajectory().sample_at(0.);
  if(!before || !seam || !next_start) return reject("reference_unavailable");
  const double budget=config_.planner_policy.tracking_full_speed_fraction*config_.planner_policy.tracking_allowance_m;
  if(std::hypot(before->translation.position[0]-t.x,before->translation.position[1]-t.y,
    before->translation.position[2]-t.z)>budget) return reject("tracking_not_ready");
  const double along=(t.x-active_gate_center_.x_m)*active_gate_direction_x_+
    (t.y-active_gate_center_.y_m)*active_gate_direction_y_+(t.z-active_gate_center_z_)*active_gate_direction_z_;
  if(along<planner_gate_clearance()) return reject("current_gate_not_cleared");
  for(int i=0;i<3;++i) if(std::abs(seam->translation.position[i]-next_start->translation.position[i])>1e-7 ||
    std::abs(seam->translation.velocity[i]-next_start->translation.velocity[i])>1e-7 ||
    std::abs(seam->translation.acceleration[i]-next_start->translation.acceleration[i])>1e-7)
    return reject("reference_seam_changed");
  if(std::abs(seam->yaw.unwrapped_yaw_rad-next_start->yaw.unwrapped_yaw_rad)>1e-7)
    return reject("yaw_seam_changed");
  for(const auto& v:remembered_result_->witness->trajectory().translation_control_points_m())
  {
    if(!target_within_flight_boundary(v[0],v[1],v[2])) return reject("path_outside_boundary");
    if(approach_only) {
      double before_candidate=0.;
      for(int i=0;i<3;++i) before_candidate+=(v[i]-target.target[i])*target.normal[i];
      if(before_candidate<.90-1e-10) return reject("candidate_standoff_not_preserved");
    }
  }
  ControllerCrossingEnvelope reference;reference.center=target.target;
  for(int i=0;i<3;++i) {reference.direction[i]=-target.normal[i];
    reference.terminal[i]=target.target[i]-config_.planner_policy.post_distance_m*target.normal[i];}
  const auto selection=remembered_result_->crossing;
  if(!approach_only && config_.planner_policy.independent_aperture) {
    if(!selection || !aperture_path_admitted(*fresh,config_.planner_policy,remembered_result_->witness->trajectory()))
      return reject("live_aperture_excludes_crossing");
    reference=aperture_execution_envelope(*selection);
  }
  const double suffix_elapsed=planner_elapsed_s_+dt-seam_time;
  auto witness=std::move(*remembered_result_->witness);
  if(approach_only) {
    const auto end=witness.trajectory().realized_terminal_knot().translation.position;
    planner_witness_=std::move(witness);planner_elapsed_s_=suffix_elapsed;
    planner_last_update_s_=now;planner_speed_scale_=1.;candidate_approach_active_=true;
    // Keep the current gate lock and epoch. This is still acquisition; the
    // normal fresh-guidance confirmation path is the only passage admission.
    // If no evidence arrives, search must start at this new stopping point.
    gate_search_hold_x_=end[0];gate_search_hold_y_=end[1];gate_search_hold_z_=end[2];
    candidate_approach_evidence_=std::string(target.complete_frame ? "full" : "partial")+
      " source_s="+std::to_string(target.source_time_s)+" anchor_s="+
      std::to_string(target.approach_anchor ? target.approach_anchor->source_time_s : target.source_time_s);
    remembered_request_.reset();remembered_result_.reset();++remembered_request_id_;
    planner_status_="candidate_approach_executing_gate_"+std::to_string(completed_gate_count_+1);
    return true;
  }
  commit_planner_handoff(std::move(witness),reference,*seam,suffix_elapsed,now,selection ? &*selection : nullptr);
  invalidate_next_gate_hint(now);
  planner_status_="remembered_handoff_executing_gate_"+std::to_string(completed_gate_count_+1);
  return true;
}

void MissionController::observe_next_gate_hint(
  const double source_s, const double now_s, const Telemetry & view)
{
  // A weak search cue, not an admitted gate. The selected-guidance channel
  // only proves the current shape: limit this first slice to rectangle 1 -> 2.
  if (!config_.next_gate_search_hint || !config_.planner_continuous_handoff ||
    !explicit_planner_route(config_.planner_policy) || !planner_witness_ ||
    state_!=MissionState::GateCross || completed_gate_count_!=0U || effective_gate_count()<2U ||
    (!config_.task_sequence.empty() && (config_.task_sequence[0]!=GateShape::Rectangle ||
    config_.task_sequence[1]!=GateShape::Rectangle)) ||
    view.gate_guidance_observation_shape!=GateShape::Rectangle ||
    !std::isfinite(source_s) || !std::isfinite(now_s) || source_s>now_s ||
    now_s-source_s>.10 || source_s<=phase_started_s_ ||
    source_s<=next_gate_hint_not_before_s_ ||
    !position_is_fresh(view) || !std::isfinite(view.position_age_s) ||
    view.position_age_s<0. || view.position_age_s>.10 ||
    !view.vio_sanity_ok || !view.heading_good_for_control || view.dead_reckoning ||
    !std::isfinite(view.z) || !std::isfinite(view.gate_vertical_error_m) ||
    view.gate_forward_distance_m<=.25 || view.gate_forward_distance_m>4.) return;
  GateWorldCenter center{};
  if(!guidance_world_center(view,center)) return;
  const double z=view.z+view.gate_vertical_error_m;
  if(z>home_z_-std::max(0.,config_.gate_search_vertical_min_altitude_m)) return;
  const double dx=center.x_m-active_gate_center_.x_m;
  const double dy=center.y_m-active_gate_center_.y_m;
  const double c=std::cos(active_gate_heading_), sn=std::sin(active_gate_heading_);
  // Exclude the active gate and off-row detections without changing its lock.
  if(dx*c+dy*sn<1. || std::abs(-dx*sn+dy*c)>1. ||
    std::abs(z-active_gate_center_z_)>1. ||
    !target_within_flight_boundary(center.x_m,center.y_m,z) ||
    source_s<=next_gate_hint_.source_time_s) return;
  if(next_gate_hint_.valid && now_s-next_gate_hint_.source_time_s<=7. &&
    std::hypot(center.x_m-next_gate_hint_.center[0],center.y_m-next_gate_hint_.center[1],
      z-next_gate_hint_.center[2])>.30) {
    // Contradictory far observations must not pick an arbitrary search height.
    invalidate_next_gate_hint(now_s);
    return;
  }
  if(!next_gate_hint_.valid || now_s-next_gate_hint_.source_time_s>7.)
    next_gate_hint_={};
  next_gate_hint_.valid=true;
  next_gate_hint_.source_time_s=source_s;
  next_gate_hint_.center={center.x_m,center.y_m,z};
  ++next_gate_hint_.observations;
}

void MissionController::invalidate_next_gate_hint(const double now_s)
{
  first_gate_stop_ceiling_m_.reset();first_gate_height_anchor_.reset();
  if(state_==MissionState::FirstGateApproach) first_gate_approach_frame_invalid_=true;
  invalidate_first_gate_plan();clear_first_gate_evidence();
  next_gate_hint_={};
  next_gate_hint_not_before_s_=now_s;
  forward_gate_tracker_.reset(now_s);remembered_request_.reset();remembered_result_.reset();
  ++remembered_request_id_;remembered_last_source_s_=now_s;remembered_recovery_requests_=0;
}

bool MissionController::use_next_gate_hint(const double now_s, const Telemetry & telemetry)
{
  if(!config_.next_gate_search_hint || !next_gate_hint_.valid ||
    completed_gate_count_!=1U || state_!=MissionState::GateSearchHold ||
    search_is_reacquisition_ || planner_witness_) return false;
  const double age=now_s-next_gate_hint_.source_time_s;
  const double dt=now_s-search_last_update_s_;
  const auto& center=next_gate_hint_.center;
  const double ahead=(center[0]-telemetry.x)*std::cos(gate_reference_heading_)+
    (center[1]-telemetry.y)*std::sin(gate_reference_heading_);
  if(!std::isfinite(age) || age<0. || age>7. || !std::isfinite(dt) || dt<0. ||
    ahead<=.25 || !target_within_flight_boundary(center[0],center[1],center[2])) {
    invalidate_next_gate_hint(now_s);return false;
  }
  const double step=config_.next_gate_hint_vertical_rate_m_s*
    std::clamp(vio_search_rate_scale(telemetry),0.,1.)*std::min(dt,.1);
  const double next=moved_towards(gate_search_hold_z_,center[2],step);
  if(!target_within_flight_boundary(gate_search_hold_x_,gate_search_hold_y_,next)) {
    invalidate_next_gate_hint(now_s);return false;
  }
  gate_search_hold_z_=next;
  search_last_update_s_=now_s;
  // Keep horizontal position and heading; no candidate or alignment evidence
  // is synthesized. Fresh guidance still owns all passage admission.
  return true;
}

bool MissionController::planner_gate_cleared(const Telemetry& telemetry) const
{
  if (!config_.planner_continuous_handoff || !planner_witness_ ||
    completed_gate_count_+1>=effective_gate_count()) return false;
  const auto sample=planner_witness_->trajectory().sample_at(planner_elapsed_s_);
  if(!sample) return false;
  const auto crossing=config_.planner_policy.independent_aperture ? active_gate_route_point_ :
    std::array<double,3>{active_gate_center_.x_m,active_gate_center_.y_m,active_gate_center_z_};
  const auto cleared=[&](double x,double y,double z) {
    const double dx=x-crossing[0],dy=y-crossing[1];
    const double dz=z-crossing[2];
    const double along=dx*active_gate_direction_x_+dy*active_gate_direction_y_+
      dz*active_gate_direction_z_;
    return along>=planner_gate_clearance() &&
      std::hypot(dx-along*active_gate_direction_x_,dy-along*active_gate_direction_y_)<=
        config_.gate_cross_max_horizontal_error_m &&
      std::abs(dz-along*active_gate_direction_z_)<=config_.gate_cross_max_vertical_error_m;
  };
  const auto& p=sample->translation.position;
  return cleared(p[0],p[1],p[2]) && cleared(telemetry.x,telemetry.y,telemetry.z);
}

bool MissionController::try_planner_handoff(double now_s,const Telemetry& telemetry)
{
  if (!planner_witness_ || !planner_observation_ ||
    planner_observation_->epoch!=completed_gate_count_ ||
    planner_observation_->source_time_s<=gate_guidance_not_before_s_ ||
    !vio_trajectory_allows_gate_cross(telemetry) ||
    vio_trajectory_speed_scale(telemetry)<1.-1e-9 || planner_speed_scale_<1.-1e-9)
    return false;
  const auto& path=planner_witness_->trajectory();
  const auto old=path.sample_at(planner_elapsed_s_);
  if(!old) return false;
  const auto& p=old->translation.position;
  // Replanning at full clock rate avoids changing the time transformation
  // across the seam. Recovery/slowdown continues on the existing tail.
  if(std::hypot(p[0]-telemetry.x,p[1]-telemetry.y,p[2]-telemetry.z)>
      config_.planner_policy.tracking_full_speed_fraction*config_.planner_policy.tracking_allowance_m) return false;
  const double dt=now_s-planner_last_update_s_;
  const auto seam=path.sample_at(std::min(path.duration_s(),planner_elapsed_s_+dt));
  if(!seam) return false;
  const auto& next_position=seam->translation.position;
  if(std::hypot(next_position[0]-telemetry.x,next_position[1]-telemetry.y,
      next_position[2]-telemetry.z)>config_.planner_policy.tracking_full_speed_fraction*
      config_.planner_policy.tracking_allowance_m)
    return false;
  GateWorldCenter center{};
  if(!guidance_world_center(telemetry,center)) return false;
  ControllerCrossingEnvelope reference;
  reference.center={center.x_m,center.y_m,telemetry.z+telemetry.gate_vertical_error_m};
  const double c=std::cos(telemetry.heading),s=std::sin(telemetry.heading);
  reference.direction={c,s,0.};
  if(gate_normal_is_fresh(telemetry,now_s)) {
    const double f=telemetry.gate_normal_forward,r=telemetry.gate_normal_right;
    const double d=telemetry.gate_normal_down,n=std::hypot(f,r,d);
    reference.direction={(f*c-r*s)/n,(f*s+r*c)/n,d/n};
  }
  // This first handoff mode covers the forward-facing row. A large turn
  // falls back to the stop/search path instead of snapping the yaw command.
  const double yaw=seam->yaw.unwrapped_yaw_rad;
  if(reference.direction[0]*std::cos(yaw)+reference.direction[1]*std::sin(yaw)<std::cos(.35))
    return false;
  for(std::size_t i=0;i<3;++i)
    reference.terminal[i]=reference.center[i]+config_.planner_policy.post_distance_m*reference.direction[i];
  auto result=build_planner_crossing(*planner_observation_,seam->translation,yaw,
    static_cast<std::uint32_t>(completed_gate_count_),now_s,config_.planner_policy,&reference,true);
  if(!result.witness) {planner_status_="handoff_waiting:"+result.reason;return false;}
  for(const auto& v:result.witness->trajectory().translation_control_points_m())
    if(!target_within_flight_boundary(v[0],v[1],v[2])) {
      planner_status_="handoff_path_outside_boundary";return false;
    }
  if(result.crossing)reference=aperture_execution_envelope(*result.crossing);
  commit_planner_handoff(std::move(*result.witness),reference,*seam,0.,now_s,result.crossing ? &*result.crossing : nullptr);
  invalidate_next_gate_hint(now_s);
  return true;
}

void MissionController::commit_planner_handoff(
  racing_planning::GlobalSplineContinuousWitness witness,const ControllerCrossingEnvelope& reference,
  const racing_planning::CanonicalTrajectorySample& seam,double elapsed_s,double now_s,
  const ApertureCrossingSelection* selection)
{
  candidate_approach_active_=false;
  // Call only after candidate geometry, live tracking and the seam pass.
  GateWorldCenter center{reference.center[0],reference.center[1]};
  const double yaw=seam.yaw.unwrapped_yaw_rad;
  active_gate_center_=center;active_gate_center_z_=reference.center[2];
  active_gate_route_point_=selection ? selection->point : reference.center;
  active_gate_body_clearance_m_=selection ? selection->body_clearance_m : 0.;
  active_gate_direction_x_=reference.direction[0];active_gate_direction_y_=reference.direction[1];
  active_gate_direction_z_=reference.direction[2];active_gate_normal_valid_=true;
  active_gate_heading_=yaw;
  gate_cross_start_x_=seam.translation.position[0];
  gate_cross_start_y_=seam.translation.position[1];gate_cross_start_z_=seam.translation.position[2];
  gate_cross_target_x_=reference.terminal[0];gate_cross_target_y_=reference.terminal[1];
  gate_cross_target_z_=reference.terminal[2];
  gate_cross_distance_m_=0.;
  for(std::size_t i=0;i<3;++i)
    gate_cross_distance_m_+=(reference.terminal[i]-seam.translation.position[i])*reference.direction[i];
  planner_witness_=std::move(witness);
  planner_elapsed_s_=elapsed_s;planner_last_update_s_=now_s;planner_speed_scale_=1.;
  active_gate_lock_valid_=true;active_gate_lock_center_=center;
  planner_status_="continuous_handoff_executing_gate_"+std::to_string(completed_gate_count_+1);
}

bool MissionController::begin_planner_crossing(double now_s,const Telemetry & telemetry)
{
  if (!planner_observation_) { planner_status_="waiting_for_verified_observation"; return false; }
  if (!vio_trajectory_allows_gate_cross(telemetry)) { planner_status_="waiting_for_vio"; return false; }
  const auto & o=*planner_observation_;
  const double center_difference=std::sqrt(std::pow(o.target[0]-active_gate_center_.x_m,2)+
    std::pow(o.target[1]-active_gate_center_.y_m,2)+std::pow(o.target[2]-active_gate_center_z_,2));
  if (!std::isfinite(center_difference) || center_difference>.15) {
    planner_status_="controller_planner_target_disagreement"; return false;
  }
  racing_planning::TrajectoryState start;
  start.position={telemetry.x,telemetry.y,telemetry.z};
  start.velocity={telemetry.vx,telemetry.vy,telemetry.vz};
  ControllerCrossingEnvelope reference;
  reference.center={active_gate_center_.x_m,active_gate_center_.y_m,active_gate_center_z_};
  reference.direction={active_gate_direction_x_,active_gate_direction_y_,active_gate_direction_z_};
  reference.terminal={gate_cross_target_x_,gate_cross_target_y_,gate_cross_target_z_};
  if(config_.planner_continuous_handoff)
    for(std::size_t i=0;i<3;++i)
      reference.terminal[i]=reference.center[i]+config_.planner_policy.post_distance_m*reference.direction[i];
  auto result=build_planner_crossing(o,start,active_gate_heading_,
    static_cast<std::uint32_t>(completed_gate_count_),now_s,config_.planner_policy,&reference);
  planner_status_=result.reason;
  if (!result.witness) return false;
  // Convex control hull inside the mission boundary; the trial requires a
  // convex arena (or the default convex distance/altitude boundary).
  for (const auto& p:result.witness->trajectory().translation_control_points_m()) {
    if (!target_within_flight_boundary(p[0],p[1],p[2])) {
      planner_status_="planner_path_outside_boundary"; return false;
    }
  }
  const auto end=result.witness->trajectory().realized_terminal_knot().translation.position;
  gate_cross_target_x_=end[0];gate_cross_target_y_=end[1];gate_cross_target_z_=end[2];
  if(result.crossing) {
    reference=aperture_execution_envelope(*result.crossing);
    active_gate_center_={reference.center[0],reference.center[1]};active_gate_center_z_=reference.center[2];
    active_gate_route_point_=result.crossing->point;
    active_gate_body_clearance_m_=result.crossing->body_clearance_m;
    active_gate_direction_x_=reference.direction[0];active_gate_direction_y_=reference.direction[1];
    active_gate_direction_z_=reference.direction[2];active_gate_normal_valid_=true;
  }
  if(config_.planner_continuous_handoff) {
    gate_cross_distance_m_=0.;
    for(std::size_t i=0;i<3;++i)
      gate_cross_distance_m_+=(end[i]-start.position[i])*reference.direction[i];
  }
  planner_witness_=std::move(result.witness);
  planner_elapsed_s_=0.; planner_last_update_s_=now_s;planner_speed_scale_=1.;
  planner_feedback_velocity_={};planner_feedback_acceleration_={};
  planner_status_=(config_.planner_policy.independent_aperture ? "independent_aperture_executing_gate_" :
    config_.planner_policy.allow_controller_aligned_trial ?
    "controller_aligned_trial_executing_gate_":"executing_gate_")+std::to_string(completed_gate_count_+1);
  return true;
}

const char * MissionController::update_takeoff_tracking(
  const Telemetry & telemetry, const double now_s)
{
  const double dt = now_s - takeoff_trajectory_last_update_s_;
  if (!std::isfinite(dt) || dt < 0. || dt > .2) {
    return "takeoff command clock discontinuity";
  }
  const auto start = takeoff_trajectory_->sample(takeoff_trajectory_elapsed_s_ +
    dt * vio_trajectory_speed_scale(telemetry));
  const double error = std::hypot(start.position[0] - telemetry.x,
    start.position[1] - telemetry.y, start.position[2] - telemetry.z);
  if (!std::isfinite(error) || error > .35) {
    return "takeoff tracking error exceeded 0.35 m";
  }
  auto install = [&](racing_planning::QuinticSegment trajectory) {
      takeoff_trajectory_ = std::move(trajectory);
      takeoff_trajectory_elapsed_s_ = 0.;
      takeoff_trajectory_last_update_s_ = now_s;
    };
  auto within_height = [&](const racing_planning::QuinticSegment & trajectory) {
      return trajectory.is_contained_in_convex_corridor({
        {{0., 0., 1.}, home_z_ + .05},
        {{0., 0., -1.}, config_.max_altitude_m - home_z_}}, 0.);
    };
  if (takeoff_tracking_brake_active_) {
    if (takeoff_trajectory_elapsed_s_ < takeoff_trajectory_->duration() || error > .06 ||
      !telemetry.velocity_valid ||
      std::hypot(telemetry.vx, telemetry.vy, telemetry.vz) > config_.preflight_max_speed_m_s)
    {return nullptr;}
    racing_planning::TrajectoryState finish{};
    finish.position = takeoff_tracking_resume_target_;
    // Resume from the stopped reference, not a newly sampled vehicle pose.
    try {
      const auto duration = racing_planning::search_constrained_quintic_duration(
        start, finish, config_.gate_trajectory_min_segment_s,
        config_.gate_trajectory_max_speed_m_s, config_.gate_trajectory_max_acceleration_m_s2);
      if (duration.status != racing_planning::DurationSearchStatus::CandidateFound) {return nullptr;}
      racing_planning::QuinticSegment resume{start, finish, duration.duration_s};
      if (!within_height(resume)) {return nullptr;}
      install(std::move(resume));
      takeoff_tracking_brake_active_ = false;
      planner_status_ = "first_gate_tracking_resumed";
    } catch (const std::invalid_argument &) {
      return "takeoff resume boundary invalid";
    } catch (const std::overflow_error &) {
      return "takeoff resume numerical overflow";
    }
    return nullptr;
  }
  const double speed = std::hypot(start.velocity[0], start.velocity[1], start.velocity[2]);
  double along = 0.;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const double measured = axis == 0 ? telemetry.x : (axis == 1 ? telemetry.y : telemetry.z);
    along += (start.position[axis] - measured) * start.velocity[axis];
  }
  along = speed > 1e-6 ? along / speed : 0.;
  const double transverse = std::sqrt(std::max(0., error * error - along * along));
  // An aircraft ahead along the climb does not need a slower reference.
  if (std::max(along, transverse) <= .15) {return nullptr;}
  for (int tick = 5; tick <= 40; ++tick) {
    const double duration = tick * .05;
    racing_planning::TrajectoryState finish{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
      // Integral of a cubic Hermite velocity with terminal V=A=0.
      finish.position[axis] = start.position[axis] + start.velocity[axis] * duration / 2. +
        start.acceleration[axis] * duration * duration / 12.;
    }
    racing_planning::QuinticSegment brake{start, finish, duration};
    if (brake.conservative_derivative_norm_bound(1) > config_.gate_trajectory_max_speed_m_s ||
      brake.conservative_derivative_norm_bound(2) > config_.gate_trajectory_max_acceleration_m_s2 ||
      !within_height(brake)) {continue;}
    // Enclose the entire braking curve in the tracking budget around the
    // current aircraft position, including all intermediate extrema.
    std::array<double, 3> max_error{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
      std::array<double, 3> direction{};
      direction[axis] = 1.;
      const auto bounds = brake.projected_derivative_bounds(direction, 0);
      const double measured = axis == 0 ? telemetry.x : (axis == 1 ? telemetry.y : telemetry.z);
      max_error[axis] = std::max(std::abs(bounds.minimum - measured), std::abs(bounds.maximum - measured));
    }
    if (std::hypot(max_error[0], max_error[1], max_error[2]) > .35) {continue;}
    takeoff_tracking_resume_target_ = takeoff_trajectory_->sample(takeoff_trajectory_->duration()).position;
    install(std::move(brake));
    takeoff_tracking_brake_active_ = true;
    planner_status_ = "first_gate_tracking_braking";
    return nullptr;
  }
  return "takeoff braking not proven inside tracking budget";
}

std::optional<double> MissionController::observe_first_gate_height(
  const Telemetry & telemetry, const double now_s)
{
  if (!gate_acquire_started_ ||
    first_gate_height_acquire_started_s_ != gate_acquire_started_s_)
  {
    first_gate_height_samples_.clear();
    first_gate_height_acquire_started_s_ = gate_acquire_started_s_;
  }
  while (!first_gate_height_samples_.empty() &&
    now_s - first_gate_height_samples_.front().first > 0.30)
  {
    first_gate_height_samples_.pop_front();
  }
  const double observed_s = now_s - telemetry.gate_guidance_age_s;
  const double height_z = telemetry.z + telemetry.gate_vertical_error_m;
  if (gate_acquisition_guidance_fresh_ && gate_acquire_started_ &&
    target_memory_.candidate_valid && std::isfinite(height_z) &&
    observed_s > first_gate_height_observation_s_ + 1e-4 &&
    (telemetry.gate_guidance_observation_sequence == 0 ||
    telemetry.gate_guidance_observation_sequence != first_gate_height_sequence_))
  {
    first_gate_height_observation_s_ = observed_s;
    first_gate_height_sequence_ = telemetry.gate_guidance_observation_sequence;
    for (const auto & sample : first_gate_height_samples_) {
      if (std::abs(sample.second - height_z) > 0.08) {
        first_gate_height_samples_.clear();
        break;
      }
    }
    first_gate_height_samples_.emplace_back(observed_s, height_z);
    if (first_gate_height_samples_.size() > 3) {first_gate_height_samples_.pop_front();}
  }
  if (first_gate_height_samples_.size() < 3 ||
    first_gate_height_samples_.back().first - first_gate_height_samples_.front().first + 1e-6 < 0.04)
  {
    return std::nullopt;
  }
  std::array<double, 3> heights{first_gate_height_samples_[0].second,
    first_gate_height_samples_[1].second, first_gate_height_samples_[2].second};
  std::sort(heights.begin(), heights.end());
  return heights[1];
}

bool MissionController::begin_first_gate_capture(
  const Telemetry & telemetry, const double now_s)
{
  if (!telemetry.velocity_valid || !std::isfinite(telemetry.vx) ||
    !std::isfinite(telemetry.vy) || !std::isfinite(telemetry.vz) ||
    !std::isfinite(telemetry.gate_vertical_error_m))
  {
    return false;
  }
  racing_planning::TrajectoryState start{};
  start.position = {telemetry.x, telemetry.y, telemetry.z};
  const double scale = vio_trajectory_speed_scale(telemetry);
  // The playback clock applies scale once; express measured velocity in that
  // clock's coordinates so the first published velocity still matches it.
  start.velocity = {telemetry.vx / scale, telemetry.vy / scale, telemetry.vz / scale};
  if (takeoff_trajectory_active_ && takeoff_trajectory_) {
    auto reference = takeoff_trajectory_->sample(takeoff_trajectory_elapsed_s_ +
      std::clamp(now_s - takeoff_trajectory_last_update_s_, 0.0, 0.5) * scale);
    // A lagging aircraft must first catch the smoothly braked reference.
    // Never replace a live P/V/A seam with a measured-pose jump.
    if (std::hypot(reference.position[0] - telemetry.x,
      reference.position[1] - telemetry.y, reference.position[2] - telemetry.z) > 0.15)
    {return false;}
    start = reference;
  }
  racing_planning::TrajectoryState finish{};
  finish.position = start.position;
  finish.position[2] = std::clamp(
    telemetry.z + std::clamp(telemetry.gate_vertical_error_m,
    -config_.max_alignment_vertical_step_m, config_.max_alignment_vertical_step_m),
    home_z_ - config_.max_altitude_m, home_z_ - config_.gate_search_min_altitude_m);
  racing_planning::DurationSearchResult duration;
  try {
    duration = racing_planning::search_constrained_quintic_duration(
      start, finish, std::max(config_.gate_trajectory_min_segment_s,
      std::abs(finish.position[2] - start.position[2]) /
      config_.gate_trajectory_nominal_speed_m_s),
      config_.gate_trajectory_max_speed_m_s, config_.gate_trajectory_max_acceleration_m_s2);
  } catch (const std::invalid_argument &) {
    return false;
  } catch (const std::overflow_error &) {
    return false;
  }
  if (duration.status != racing_planning::DurationSearchStatus::CandidateFound) {
    return false;
  }
  racing_planning::QuinticSegment trajectory{start, finish, duration.duration_s};
  // Certify the whole curve, including braking overshoot, rather than merely
  // clipping its endpoint. No commanded approach toward the gate is added.
  const double horizontal_margin = std::min(0.15, config_.max_alignment_horizontal_step_m);
  if (!trajectory.is_contained_in_convex_corridor({
      {{1., 0., 0.}, telemetry.x + horizontal_margin},
      {{-1., 0., 0.}, -telemetry.x + horizontal_margin},
      {{0., 1., 0.}, telemetry.y + horizontal_margin},
      {{0., -1., 0.}, -telemetry.y + horizontal_margin},
      {{0., 0., 1.}, home_z_ - config_.gate_search_min_altitude_m},
      {{0., 0., -1.}, config_.max_altitude_m - home_z_}}, 0.0))
  {
    return false;
  }
  takeoff_trajectory_ = std::move(trajectory);
  takeoff_trajectory_elapsed_s_ = 0.0;
  takeoff_trajectory_last_update_s_ = now_s;
  takeoff_trajectory_active_ = true;
  takeoff_gate_hold_active_ = false;
  planner_status_ = "first_gate_capture_executing";
  return true;
}

void MissionController::begin_takeoff_trajectory(
  const Telemetry & telemetry, const double now_s)
{
  racing_planning::TrajectoryState start{};
  start.position = {telemetry.x, telemetry.y, telemetry.z};
  if (telemetry.velocity_valid && std::isfinite(telemetry.vx) &&
    std::isfinite(telemetry.vy) && std::isfinite(telemetry.vz))
  {
    start.velocity = {telemetry.vx, telemetry.vy, telemetry.vz};
  }

  const double commanded_altitude = std::clamp(
    config_.takeoff_altitude_m, 0.0, std::max(0.0, config_.max_altitude_m));
  racing_planning::TrajectoryState finish{};
  finish.position = {home_x_, home_y_, home_z_ - commanded_altitude};
  const double distance = std::sqrt(
    std::pow(finish.position[0] - start.position[0], 2) +
    std::pow(finish.position[1] - start.position[1], 2) +
    std::pow(finish.position[2] - start.position[2], 2));
  const double seed_duration = std::max(
    config_.gate_trajectory_min_segment_s,
    distance / config_.gate_trajectory_nominal_speed_m_s);
  const double duration = racing_planning::constrained_quintic_duration(
    start, finish, seed_duration,
    config_.gate_trajectory_max_speed_m_s,
    config_.gate_trajectory_max_acceleration_m_s2);

  takeoff_trajectory_.emplace(start, finish, duration);
  takeoff_trajectory_elapsed_s_ = 0.0;
  takeoff_trajectory_last_update_s_ = now_s;
  takeoff_trajectory_active_ = true;
}

void MissionController::apply_takeoff_trajectory(
  const double now_s, const Telemetry & telemetry, MissionOutput & output)
{
  if (!takeoff_trajectory_) {
    return;
  }
  const double speed_scale = vio_trajectory_speed_scale(telemetry);
  const double dt_s = std::clamp(
    now_s - takeoff_trajectory_last_update_s_, 0.0, 0.5);
  takeoff_trajectory_elapsed_s_ += dt_s * speed_scale;
  takeoff_trajectory_last_update_s_ = now_s;
  const auto sample = takeoff_trajectory_->sample(takeoff_trajectory_elapsed_s_);
  output.target_x = sample.position[0];
  output.target_y = sample.position[1];
  output.target_z = sample.position[2];
  output.publish_kinematic_feedforward = true;
  output.continuous_trajectory_active = true;
  output.continuous_trajectory_speed_scale = speed_scale;
  for (std::size_t axis = 0; axis < sample.velocity.size(); ++axis) {
    output.target_velocity[axis] = sample.velocity[axis] * speed_scale;
    output.target_acceleration[axis] =
      sample.acceleration[axis] * speed_scale * speed_scale;
  }
}

void MissionController::begin_gate_trajectory(
  const Telemetry & telemetry, const double now_s)
{
  racing_planning::TrajectoryState start{};
  start.position = {telemetry.x, telemetry.y, telemetry.z};
  if (telemetry.velocity_valid && std::isfinite(telemetry.vx) &&
    std::isfinite(telemetry.vy) && std::isfinite(telemetry.vz))
  {
    start.velocity = {telemetry.vx, telemetry.vy, telemetry.vz};
  }

  double direction_x = std::cos(active_gate_heading_);
  double direction_y = std::sin(active_gate_heading_);
  double direction_z = 0.0;
  if (active_gate_normal_valid_) {
    direction_x = active_gate_direction_x_;
    direction_y = active_gate_direction_y_;
    direction_z = active_gate_direction_z_;
  }
  const double direction_norm = std::sqrt(
    direction_x * direction_x + direction_y * direction_y + direction_z * direction_z);
  if (!std::isfinite(direction_norm) || direction_norm <= 1e-9) {
    return;
  }
  direction_x /= direction_norm;
  direction_y /= direction_norm;
  direction_z /= direction_norm;

  racing_planning::TrajectoryState gate_plane{};
  gate_plane.position = {
    active_gate_center_.x_m, active_gate_center_.y_m, active_gate_center_z_};
  gate_plane.velocity = {
    config_.gate_trajectory_crossing_speed_m_s * direction_x,
    config_.gate_trajectory_crossing_speed_m_s * direction_y,
    config_.gate_trajectory_crossing_speed_m_s * direction_z};

  racing_planning::TrajectoryState post_gate{};
  post_gate.position = {
    gate_cross_target_x_, gate_cross_target_y_, gate_cross_target_z_};

  const auto distance = [](const std::array<double, 3> & a,
      const std::array<double, 3> & b) {
      const double dx = b[0] - a[0];
      const double dy = b[1] - a[1];
      const double dz = b[2] - a[2];
      return std::sqrt(dx * dx + dy * dy + dz * dz);
    };
  const double nominal_speed = config_.gate_trajectory_nominal_speed_m_s;
  const double minimum_duration = config_.gate_trajectory_min_segment_s;
  const double entry_seed_duration = std::max(
    minimum_duration, distance(start.position, gate_plane.position) / nominal_speed);
  const double exit_seed_duration = std::max(
    minimum_duration, distance(gate_plane.position, post_gate.position) / nominal_speed);
  const double entry_duration = racing_planning::constrained_quintic_duration(
    start, gate_plane, entry_seed_duration,
    config_.gate_trajectory_max_speed_m_s,
    config_.gate_trajectory_max_acceleration_m_s2);
  const double exit_duration = racing_planning::constrained_quintic_duration(
    gate_plane, post_gate, exit_seed_duration,
    config_.gate_trajectory_max_speed_m_s,
    config_.gate_trajectory_max_acceleration_m_s2);

  gate_entry_trajectory_.emplace(start, gate_plane, entry_duration);
  gate_exit_trajectory_.emplace(gate_plane, post_gate, exit_duration);
  gate_trajectory_elapsed_s_ = 0.0;
  gate_trajectory_last_update_s_ = now_s;
  gate_trajectory_entry_duration_s_ = entry_duration;
  gate_trajectory_active_ = true;
}

void MissionController::apply_gate_trajectory(
  const double now_s, const Telemetry & telemetry, MissionOutput & output)
{
  if (!gate_entry_trajectory_ || !gate_exit_trajectory_) {
    return;
  }
  const double speed_scale = vio_trajectory_speed_scale(telemetry);
  const double dt_s = std::clamp(
    now_s - gate_trajectory_last_update_s_, 0.0, 0.5);
  gate_trajectory_elapsed_s_ += dt_s * speed_scale;
  gate_trajectory_last_update_s_ = now_s;
  const auto sample = gate_trajectory_elapsed_s_ <= gate_trajectory_entry_duration_s_ ?
    gate_entry_trajectory_->sample(gate_trajectory_elapsed_s_) :
    gate_exit_trajectory_->sample(
    gate_trajectory_elapsed_s_ - gate_trajectory_entry_duration_s_);
  output.target_x = sample.position[0];
  output.target_y = sample.position[1];
  output.target_z = sample.position[2];
  output.publish_kinematic_feedforward = true;
  output.continuous_trajectory_active = true;
  output.continuous_trajectory_speed_scale = speed_scale;
  for (std::size_t axis = 0; axis < sample.velocity.size(); ++axis) {
    output.target_velocity[axis] = sample.velocity[axis] * speed_scale;
    output.target_acceleration[axis] =
      sample.acceleration[axis] * speed_scale * speed_scale;
  }
}

bool MissionController::vio_trajectory_allows_gate_cross(
  const Telemetry & telemetry) const
{
  return std::isfinite(telemetry.vio_prediction_error_ratio) &&
         std::isfinite(telemetry.vio_prediction_error_age_s) &&
         telemetry.vio_prediction_error_age_s >= 0.0 &&
         telemetry.vio_prediction_error_age_s <= config_.vio_prediction_error_timeout_s &&
         telemetry.vio_prediction_error_ratio < config_.vio_trajectory_hold_ratio;
}

double MissionController::vio_trajectory_speed_scale(const Telemetry & telemetry) const
{
  const double minimum = std::clamp(
    config_.vio_trajectory_min_speed_scale, 0.0, 1.0);
  if (!std::isfinite(telemetry.vio_prediction_error_ratio) ||
    !std::isfinite(telemetry.vio_prediction_error_age_s) ||
    telemetry.vio_prediction_error_age_s < 0.0 ||
    telemetry.vio_prediction_error_age_s > config_.vio_prediction_error_timeout_s)
  {
    return minimum;
  }
  if (telemetry.vio_prediction_error_ratio <= config_.vio_trajectory_slowdown_ratio) {
    return 1.0;
  }
  if (telemetry.vio_prediction_error_ratio >= config_.vio_trajectory_hold_ratio) {
    return minimum;
  }
  const double healthy_fraction =
    (config_.vio_trajectory_hold_ratio - telemetry.vio_prediction_error_ratio) /
    (config_.vio_trajectory_hold_ratio - config_.vio_trajectory_slowdown_ratio);
  return minimum + (1.0 - minimum) * healthy_fraction;
}

void MissionController::update_gate_cross_visual_target(const Telemetry & telemetry)
{
  if (active_gate_normal_valid_) {
    GateWorldCenter center{};
    if (guidance_world_center(telemetry, center)) {
      const double clearance = effective_gate_cross_clearance();
      const double previous_x = gate_cross_target_x_;
      const double previous_y = gate_cross_target_y_;
      const double previous_z = gate_cross_target_z_;
      const double fixed_longitudinal_target =
        previous_x * active_gate_direction_x_ +
        previous_y * active_gate_direction_y_ +
        previous_z * active_gate_direction_z_;
      double corrected_x = center.x_m + clearance * active_gate_direction_x_;
      double corrected_y = center.y_m + clearance * active_gate_direction_y_;
      double corrected_z = std::clamp(
        telemetry.z + telemetry.gate_vertical_error_m +
        clearance * active_gate_direction_z_,
        home_z_ - config_.max_altitude_m, home_z_ + 0.5);

      // Depth noise changes the estimated gate center along its normal.  The
      // longitudinal P_post waypoint is fixed when GateCross begins; only
      // corrections within the gate plane may move while crossing.
      const double corrected_longitudinal =
        corrected_x * active_gate_direction_x_ +
        corrected_y * active_gate_direction_y_ +
        corrected_z * active_gate_direction_z_;
      const double along_correction =
        fixed_longitudinal_target - corrected_longitudinal;
      corrected_x += along_correction * active_gate_direction_x_;
      corrected_y += along_correction * active_gate_direction_y_;
      corrected_z += along_correction * active_gate_direction_z_;

      const double bounded_z = std::clamp(
        corrected_z, home_z_ - config_.max_altitude_m, home_z_ + 0.5);
      if (std::abs(bounded_z - corrected_z) > 1e-9) {
        // Both endpoints have the same longitudinal projection.  Moving from
        // the previous safe target toward the corrected target until z reaches
        // its limit therefore preserves the gate-plane invariant without an
        // ill-conditioned division for near-vertical gate normals.
        const double z_delta = corrected_z - previous_z;
        const double scale = std::abs(z_delta) > 1e-9 ?
          std::clamp((bounded_z - previous_z) / z_delta, 0.0, 1.0) : 0.0;
        corrected_x = previous_x + scale * (corrected_x - previous_x);
        corrected_y = previous_y + scale * (corrected_y - previous_y);
        corrected_z = previous_z + scale * (corrected_z - previous_z);
      }

      if (target_within_flight_boundary(corrected_x, corrected_y, corrected_z)) {
        gate_cross_target_x_ = corrected_x;
        gate_cross_target_y_ = corrected_y;
        gate_cross_target_z_ = corrected_z;
      }
    }
    return;
  }
  const double forward_x = std::cos(active_gate_heading_);
  const double forward_y = std::sin(active_gate_heading_);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double target_forward =
    gate_cross_target_x_ * forward_x + gate_cross_target_y_ * forward_y;
  const double start_lateral =
    gate_cross_start_x_ * right_x + gate_cross_start_y_ * right_y;
  const double current_lateral = telemetry.x * right_x + telemetry.y * right_y;
  const double desired_lateral = std::clamp(
    current_lateral + config_.alignment_gain * telemetry.gate_horizontal_error_m,
    start_lateral - std::max(0.0, config_.max_alignment_horizontal_step_m),
    start_lateral + std::max(0.0, config_.max_alignment_horizontal_step_m));
  const double previous_x = gate_cross_target_x_;
  const double previous_y = gate_cross_target_y_;
  const double previous_z = gate_cross_target_z_;
  gate_cross_target_x_ = target_forward * forward_x + desired_lateral * right_x;
  gate_cross_target_y_ = target_forward * forward_y + desired_lateral * right_y;

  const double vertical_limit = std::max(0.0, config_.max_alignment_vertical_step_m);
  const double min_z = std::max(
    home_z_ - config_.max_altitude_m, alignment_anchor_z_ - vertical_limit);
  const double max_z = std::min(home_z_ + 0.5, alignment_anchor_z_ + vertical_limit);
  gate_cross_target_z_ = std::clamp(
    telemetry.z + config_.alignment_gain * telemetry.gate_vertical_error_m,
    min_z, max_z);
  if (!target_within_flight_boundary(
      gate_cross_target_x_, gate_cross_target_y_, gate_cross_target_z_))
  {
    gate_cross_target_x_ = previous_x;
    gate_cross_target_y_ = previous_y;
    gate_cross_target_z_ = previous_z;
  }
}

void MissionController::update_gate_approach_visual_target(
  const Telemetry & telemetry, const double dt_s)
{
  double desired_target_x = gate_approach_target_x_;
  double desired_target_y = gate_approach_target_y_;
  double desired_target_z = gate_approach_target_z_;
  if (active_gate_normal_valid_) {
    GateWorldCenter center{};
    if (!guidance_world_center(telemetry, center)) {
      return;
    }
    const double standoff = std::max(0.0, config_.gate_approach_standoff_m);
    desired_target_x = center.x_m - standoff * active_gate_direction_x_;
    desired_target_y = center.y_m - standoff * active_gate_direction_y_;
    desired_target_z = std::clamp(
      telemetry.z + telemetry.gate_vertical_error_m -
      standoff * active_gate_direction_z_,
      home_z_ - config_.max_altitude_m, home_z_ + 0.5);
  } else {
    const double forward_x = std::cos(active_gate_heading_);
    const double forward_y = std::sin(active_gate_heading_);
    const double right_x = -forward_y;
    const double right_y = forward_x;
    const double target_forward =
      gate_approach_target_x_ * forward_x + gate_approach_target_y_ * forward_y;
    const double start_lateral =
      gate_approach_start_x_ * right_x + gate_approach_start_y_ * right_y;
    const double current_lateral = telemetry.x * right_x + telemetry.y * right_y;
    const double desired_lateral = std::clamp(
      current_lateral + config_.alignment_gain * telemetry.gate_horizontal_error_m,
      start_lateral - std::max(0.0, config_.max_alignment_horizontal_step_m),
      start_lateral + std::max(0.0, config_.max_alignment_horizontal_step_m));
    desired_target_x = target_forward * forward_x + desired_lateral * right_x;
    desired_target_y = target_forward * forward_y + desired_lateral * right_y;

    const double vertical_limit = std::max(0.0, config_.max_alignment_vertical_step_m);
    const double min_z = std::max(
      home_z_ - config_.max_altitude_m, alignment_anchor_z_ - vertical_limit);
    const double max_z = std::min(home_z_ + 0.5, alignment_anchor_z_ + vertical_limit);
    desired_target_z = std::clamp(
      telemetry.z + config_.alignment_gain * telemetry.gate_vertical_error_m,
      min_z, max_z);
  }

  const double horizontal_target_speed =
    std::max(0.0, config_.max_alignment_horizontal_target_speed_m_s);
  if (horizontal_target_speed > 0.0) {
    const double dx = desired_target_x - gate_approach_target_x_;
    const double dy = desired_target_y - gate_approach_target_y_;
    const double distance = std::hypot(dx, dy);
    const double maximum_delta = horizontal_target_speed * std::max(0.0, dt_s);
    const double scale = distance > maximum_delta && distance > 1e-9 ?
      maximum_delta / distance : 1.0;
    gate_approach_target_x_ += dx * scale;
    gate_approach_target_y_ += dy * scale;
  } else {
    gate_approach_target_x_ = desired_target_x;
    gate_approach_target_y_ = desired_target_y;
  }

  const double vertical_target_speed =
    std::max(0.0, config_.max_alignment_vertical_target_speed_m_s);
  gate_approach_target_z_ = vertical_target_speed > 0.0 ?
    moved_towards(
      gate_approach_target_z_, desired_target_z,
      vertical_target_speed * std::max(0.0, dt_s)) : desired_target_z;
}

void MissionController::update_active_gate_heading(
  const Telemetry & telemetry, const double maximum_yaw_delta_rad, const double now_s)
{
  active_gate_normal_valid_ = false;
  if (config_.hold_takeoff_yaw) {
    active_gate_heading_ = gate_reference_heading_;
  }
  if (!config_.enable_per_gate_heading) {
    active_gate_heading_ = gate_reference_heading_;
    active_gate_direction_x_ = std::cos(active_gate_heading_);
    active_gate_direction_y_ = std::sin(active_gate_heading_);
    active_gate_direction_z_ = 0.0;
    return;
  }
  if (!std::isfinite(telemetry.heading) ||
    !std::isfinite(telemetry.gate_horizontal_error_m) ||
    !std::isfinite(telemetry.gate_forward_distance_m))
  {
    return;
  }
  const double bearing_error = std::atan2(
    telemetry.gate_horizontal_error_m,
    std::max(1e-3, telemetry.gate_forward_distance_m));
  const double maximum_step = std::max(0.0, config_.max_gate_heading_step_rad);
  // Yaw is a visual-servoing command: keep the gate opening centred in the
  // camera.  A fitted plane normal can legitimately differ from the line of
  // sight, and a noisy edge-on fit must never turn the camera away from a
  // visible gate.  The normal still defines the pre/cross/post trajectory
  // direction below; it no longer overrides the centring command.
  const double desired_heading = wrapped_angle(
    telemetry.heading + std::clamp(bearing_error, -maximum_step, maximum_step));
  if (!config_.hold_takeoff_yaw) {
    active_gate_heading_ = moved_angle_towards(
      active_gate_heading_, desired_heading, std::max(0.0, maximum_yaw_delta_rad));
  }
  if (config_.enable_gate_normal_path && gate_normal_is_fresh(telemetry, now_s)) {
    const double down = std::clamp(telemetry.gate_normal_down, -1.0, 1.0);
    const double horizontal = std::sqrt(std::max(0.0, 1.0 - down * down));
    const double normal_bearing = std::atan2(
      telemetry.gate_normal_right,
      std::max(1e-6, telemetry.gate_normal_forward));
    const double normal_heading = wrapped_angle(telemetry.heading + normal_bearing);
    active_gate_direction_x_ = horizontal * std::cos(normal_heading);
    active_gate_direction_y_ = horizontal * std::sin(normal_heading);
    active_gate_direction_z_ = down;
    active_gate_normal_valid_ = true;
    return;
  }
  active_gate_direction_x_ = std::cos(active_gate_heading_);
  active_gate_direction_y_ = std::sin(active_gate_heading_);
  active_gate_direction_z_ = 0.0;
}

bool MissionController::gate_normal_is_fresh(
  const Telemetry & telemetry, const double now_s) const
{
  const double magnitude = std::sqrt(
    telemetry.gate_normal_forward * telemetry.gate_normal_forward +
    telemetry.gate_normal_right * telemetry.gate_normal_right +
    telemetry.gate_normal_down * telemetry.gate_normal_down);
  return telemetry.gate_normal_valid &&
         (gate_guidance_not_before_s_ < 0.0 ||
         now_s - telemetry.gate_normal_age_s > gate_guidance_not_before_s_) &&
         std::isfinite(telemetry.gate_normal_age_s) &&
         telemetry.gate_normal_age_s >= 0.0 &&
         telemetry.gate_normal_age_s <= config_.gate_normal_timeout_s &&
         std::isfinite(magnitude) && magnitude > 0.9 && magnitude < 1.1 &&
         telemetry.gate_normal_forward > 0.0;
}

double MissionController::vio_search_rate_scale(const Telemetry & telemetry) const
{
  double rate_scale = 1.0;
  const bool prediction_error_is_fresh =
    std::isfinite(telemetry.vio_prediction_error_ratio) &&
    std::isfinite(telemetry.vio_prediction_error_age_s) &&
    telemetry.vio_prediction_error_age_s >= 0.0 &&
    telemetry.vio_prediction_error_age_s <= config_.vio_prediction_error_timeout_s;
  if (prediction_error_is_fresh) {
    const double ratio = std::max(0.0, telemetry.vio_prediction_error_ratio);
    if (ratio >= config_.vio_search_hold_ratio) {
      rate_scale = 0.0;
    } else if (ratio > config_.vio_search_slowdown_ratio) {
      rate_scale =
        (config_.vio_search_hold_ratio - ratio) /
        (config_.vio_search_hold_ratio - config_.vio_search_slowdown_ratio);
    }
  }
  return std::clamp(rate_scale, 0.0, 1.0);
}

bool MissionController::gate_vertical_error_within_search_band(
  const Telemetry & telemetry) const
{
  return std::isfinite(telemetry.gate_vertical_error_m) &&
         std::abs(telemetry.gate_vertical_error_m) <=
         std::max(0.0, config_.gate_search_align_vertical_band_m);
}

void MissionController::update_gate_search_horizontal_target(
  const Telemetry & telemetry, const double dt_s)
{
  const double target_speed =
    std::max(0.0, config_.max_alignment_horizontal_target_speed_m_s);
  const double maximum_step =
    std::max(0.0, config_.max_alignment_horizontal_step_m);
  if (target_speed <= 0.0 || maximum_step <= 0.0 || dt_s <= 0.0 ||
    !std::isfinite(telemetry.x) || !std::isfinite(telemetry.y) ||
    !std::isfinite(telemetry.heading) ||
    !std::isfinite(telemetry.gate_horizontal_error_m))
  {
    return;
  }

  const double forward_x = std::cos(telemetry.heading);
  const double forward_y = std::sin(telemetry.heading);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double fixed_forward =
    gate_search_hold_x_ * forward_x + gate_search_hold_y_ * forward_y;
  const double current_lateral = telemetry.x * right_x + telemetry.y * right_y;
  const double desired_lateral = current_lateral + std::clamp(
    config_.alignment_gain * telemetry.gate_horizontal_error_m,
    -maximum_step, maximum_step);
  const double target_lateral =
    gate_search_hold_x_ * right_x + gate_search_hold_y_ * right_y;
  const double maximum_delta =
    target_speed * std::clamp(vio_search_rate_scale(telemetry), 0.0, 1.0) * dt_s;
  const double next_lateral = moved_towards(
    target_lateral, desired_lateral, maximum_delta);
  const double next_x = fixed_forward * forward_x + next_lateral * right_x;
  const double next_y = fixed_forward * forward_y + next_lateral * right_y;
  if (target_within_flight_boundary(next_x, next_y, gate_search_hold_z_)) {
    gate_search_hold_x_ = next_x;
    gate_search_hold_y_ = next_y;
  }
}

void MissionController::update_gate_search_vertical_target(
  const Telemetry & telemetry)
{
  if (!std::isfinite(telemetry.z) || !std::isfinite(telemetry.gate_vertical_error_m) ||
    !std::isfinite(home_z_))
  {
    return;
  }

  const double global_minimum_altitude = std::clamp(
    config_.gate_search_vertical_min_altitude_m, 0.0,
    std::max(0.0, config_.max_altitude_m));
  const double global_maximum_altitude = std::max(global_minimum_altitude,
    completed_gate_count_==0 && first_gate_stop_ceiling_m_ ?
    std::min(config_.max_altitude_m,*first_gate_stop_ceiling_m_) : config_.max_altitude_m);
  const double minimum_altitude = search_is_reacquisition_ ?
    std::clamp(search_vertical_min_altitude_m_, global_minimum_altitude,
      global_maximum_altitude) : global_minimum_altitude;
  const double maximum_altitude = search_is_reacquisition_ ?
    std::clamp(search_vertical_max_altitude_m_, minimum_altitude,
      global_maximum_altitude) : global_maximum_altitude;
  const double step = std::max(0.0, config_.gate_search_vertical_step_m);
  const double dz = std::clamp(
    config_.alignment_gain * telemetry.gate_vertical_error_m, -step, step);
  gate_search_hold_z_ = std::clamp(
    telemetry.z + dz, home_z_ - maximum_altitude, home_z_ - minimum_altitude);
}

void MissionController::update_search_heading(
  const double now_s, const Telemetry & telemetry)
{
  if(use_next_gate_hint(now_s,telemetry)) return;
  const double rate = std::max(0.0, config_.gate_search_yaw_rate_rad_s);
  const double previous_update_s = search_last_update_s_;
  search_last_update_s_ = now_s;
  const double rate_scale = vio_search_rate_scale(telemetry);
  const double observation_hold_s = search_is_reacquisition_ ?
    std::max(0.0, config_.gate_alignment_reacquire_timeout_s) : 0.0;
  const double yaw_dt_s = std::max(
    0.0, now_s - std::max(previous_update_s, phase_started_s_ + observation_hold_s));
  const double vertical_dt_s = std::max(
    0.0, now_s - std::max(
      previous_update_s, phase_started_s_ + 2.0 * observation_hold_s));
  const double vertical_rate = std::max(0.0, config_.gate_search_vertical_rate_m_s);
  const double global_minimum_altitude = std::clamp(
    config_.gate_search_vertical_min_altitude_m, 0.0,
    std::max(0.0, config_.max_altitude_m));
  const double global_maximum_altitude = std::max(global_minimum_altitude,
    completed_gate_count_==0 && first_gate_stop_ceiling_m_ ?
    std::min(config_.max_altitude_m,*first_gate_stop_ceiling_m_) : config_.max_altitude_m);
  const double minimum_altitude = search_is_reacquisition_ ?
    search_vertical_min_altitude_m_ : global_minimum_altitude;
  const double maximum_altitude = search_is_reacquisition_ ?
    search_vertical_max_altitude_m_ : global_maximum_altitude;
  if (vertical_rate > 0.0 && maximum_altitude > minimum_altitude) {
    double altitude = std::clamp(
      home_z_ - gate_search_hold_z_, minimum_altitude, maximum_altitude);
    altitude += search_vertical_direction_ * vertical_rate *
      std::clamp(rate_scale, 0.0, 1.0) * vertical_dt_s;
    if (altitude >= maximum_altitude) {
      altitude = maximum_altitude;
      search_vertical_direction_ = -1.0;
    } else if (altitude <= minimum_altitude) {
      altitude = minimum_altitude;
      search_vertical_direction_ = 1.0;
    }
    gate_search_hold_z_ = home_z_ - altitude;
  }
  // Gate 1 -> 2 acquisition only: sweep inside a fixed operator-configured
  // lateral interval after giving the normal height search time to work.
  // This branch is never called while a provisional target is being held.
  if (completed_gate_count_ == 1U && !search_is_reacquisition_ &&
    config_.second_gate_lateral_search_half_span_m > 0.0)
  {
    const double dt_s = std::clamp(now_s - std::max(previous_update_s,
      phase_started_s_ + config_.second_gate_lateral_search_delay_s), 0.0, 0.2);
    const double step = config_.second_gate_lateral_search_speed_m_s * rate_scale * dt_s;
    if (step > 0.0) {
      const double right_x = -std::sin(gate_reference_heading_);
      const double right_y = std::cos(gate_reference_heading_);
      const double lateral = (gate_search_hold_x_ - search_lateral_anchor_x_) * right_x +
        (gate_search_hold_y_ - search_lateral_anchor_y_) * right_y;
      const double limit = search_lateral_direction_ * config_.second_gate_lateral_search_half_span_m;
      const double next = moved_towards(lateral, limit, step);
      const double x = gate_search_hold_x_ + (next - lateral) * right_x;
      const double y = gate_search_hold_y_ + (next - lateral) * right_y;
      if (target_within_flight_boundary(x, y, gate_search_hold_z_)) {
        gate_search_hold_x_ = x;
        gate_search_hold_y_ = y;
        if (std::abs(next - limit) < 1e-9) search_lateral_direction_ *= -1.0;
      } else {
        // Keep the last admitted setpoint and try the other direction next
        // tick; do not clamp to an unverified boundary point.
        search_lateral_direction_ *= -1.0;
      }
    }
  }
  // Keep vertical recovery above active when camera yaw is locked.
  if (config_.hold_takeoff_yaw) {
    search_heading_ = gate_reference_heading_;
    return;
  }
  search_progress_rad_ += rate * std::clamp(rate_scale, 0.0, 1.0) * yaw_dt_s;
  double progress_rad = search_progress_rad_;
  if (search_is_reacquisition_) {
    const double local_amplitude =
      std::max(0.0, config_.post_gate_local_search_amplitude_rad);
    if (local_amplitude <= 1e-9 || rate <= 1e-9) {
      search_heading_ = search_center_heading_;
    } else {
      search_heading_ = wrapped_angle(
        search_center_heading_ +
        local_amplitude * std::sin(progress_rad / local_amplitude));
    }
    return;
  }
  if (config_.gate_search_full_rotation) {
    if (completed_gate_count_ > 0U) {
      const double local_amplitude =
        std::max(0.0, config_.post_gate_local_search_amplitude_rad);
      if (local_amplitude > 1e-9 && rate > 1e-9) {
        const double local_progress_rad = 2.0 * std::acos(-1.0) * local_amplitude;
        if (progress_rad < local_progress_rad) {
          search_heading_ = wrapped_angle(
            search_center_heading_ +
            local_amplitude * std::sin(progress_rad / local_amplitude));
          return;
        }
        progress_rad -= local_progress_rad;
      }
    }
    search_heading_ = wrapped_angle(search_center_heading_ + progress_rad);
    return;
  }
  const double amplitude = std::max(0.0, config_.gate_search_yaw_amplitude_rad);
  if (amplitude <= 1e-9 || rate <= 1e-9) {
    search_heading_ = search_center_heading_;
    return;
  }
  search_heading_ = wrapped_angle(
    search_center_heading_ + amplitude * std::sin(progress_rad / amplitude));
}

const char * MissionController::row_transfer_fault(const Telemetry & telemetry) const
{
  return row_reference_fault(telemetry, gate_search_hold_x_, gate_search_hold_y_, gate_search_hold_z_);
}

bool MissionController::row_crossing() const
{
  return config_.enable_three_plus_three && completed_gate_count_ == 2U &&
         state_ == MissionState::GateCross;
}

MissionOutput MissionController::row_cross_output(
  const double now_s, const Telemetry & telemetry, MissionOutput output)
{
  if (!std::isfinite(now_s)) {
    return fail(now_s, telemetry, "row crossing time is invalid");
  }
  if (!row_cross_trajectory_) {
    racing_planning::TrajectoryState start{}, finish{};
    start.position = {telemetry.x, telemetry.y, telemetry.z};
    finish.position = {gate_cross_target_x_, gate_cross_target_y_, gate_cross_target_z_};
    const double distance = std::hypot(finish.position[0] - start.position[0],
      finish.position[1] - start.position[1], finish.position[2] - start.position[2]);
    // A rest-to-rest quintic follows the existing straight segment exactly.
    // Its analytic peak speed/acceleration are 1.875 D/T and (10/sqrt(3)) D/T^2.
    // This shapes POSITION only; it does not assume the vehicle is at rest or
    // change the legacy PX4 control mode by enabling kinematic feedforward.
    const double duration = std::max({0.5,
      1.875 * distance / config_.row_cross_max_speed_m_s,
      std::sqrt((10.0 / std::sqrt(3.0)) * distance / config_.row_cross_max_acceleration_m_s2)});
    if (!std::isfinite(duration) || duration >= config_.phase_timeout_s) {
      return fail(now_s, telemetry, "row crossing profile exceeds phase timeout");
    }
    row_cross_trajectory_.emplace(start, finish, duration);
    row_cross_elapsed_s_ = 0.0;
    row_cross_updated_s_ = now_s;
  }
  const auto previous = row_cross_trajectory_->sample(row_cross_elapsed_s_).position;
  if (const auto fault = row_reference_fault(telemetry, previous[0], previous[1], previous[2])) {
    return fail(now_s, telemetry, fault);
  }
  // This is a POSITION-only reference: PX4 needs a tracking error to move.
  // Slow the profile clock before normal lag reaches the hard abort bound.
  // Keep the original segment/endpoint; do not re-anchor to a drifting pose.
  const double error = std::hypot(telemetry.x - previous[0],
    telemetry.y - previous[1], telemetry.z - previous[2]);
  const double dt_s = std::clamp(now_s - row_cross_updated_s_, 0.0, 0.2);
  // Recorded flight: 0.23 m of normal POSITION-only lag slowed the clock to
  // ~15%. Permit more along-path lead only while lateral/height and yaw are
  // aligned. Retain the old policy for cross-track error or overshoot, plus
  // the hard checks on BOTH the old and new reference and the lead budget.
  const double path_x = gate_cross_target_x_ - gate_cross_start_x_;
  const double path_y = gate_cross_target_y_ - gate_cross_start_y_;
  const double path_z = gate_cross_target_z_ - gate_cross_start_z_;
  const double length = std::hypot(path_x, path_y, path_z);
  const double along_lag = length > 1e-9 ?
    ((previous[0] - telemetry.x) * path_x + (previous[1] - telemetry.y) * path_y +
    (previous[2] - telemetry.z) * path_z) / length : -1.0;
  const double cross_error = std::sqrt(std::max(0.0, error * error - along_lag * along_lag));
  const bool aligned_lag = length > 1e-9 && along_lag >= 0.0 &&
    cross_error <= config_.gate_cross_tolerance_m &&
    std::isfinite(telemetry.heading) &&
    std::abs(wrapped_angle(telemetry.heading - active_gate_heading_)) <= 0.10;
  const double advance_s = row_tracking_advance_s(
    error, config_.row_max_tracking_error_m, config_.row_cross_max_speed_m_s, dt_s, aligned_lag);
  row_cross_elapsed_s_ = std::min(row_cross_trajectory_->duration(),
    row_cross_elapsed_s_ + advance_s);
  row_cross_updated_s_ = now_s;
  const auto position = row_cross_trajectory_->sample(row_cross_elapsed_s_).position;
  if (const auto fault = row_reference_fault(telemetry, position[0], position[1], position[2])) {
    return fail(now_s, telemetry, fault);
  }
  if (!target_within_flight_boundary(position[0], position[1], position[2])) {
    return fail(now_s, telemetry, "row crossing reference outside flight boundary");
  }
  output.target_x = position[0];
  output.target_y = position[1];
  output.target_z = position[2];
  output.continuous_trajectory_active = true;
  output.continuous_trajectory_speed_scale = dt_s > 0.0 ? advance_s / dt_s : 0.0;
  return output;
}

const char * MissionController::row_reference_fault(
  const Telemetry & telemetry, const double x, const double y, const double z) const
{
  if (!std::isfinite(telemetry.vio_position_variance_m2) ||
    telemetry.vio_position_variance_m2 <= 0.0 ||
    telemetry.vio_position_variance_m2 > config_.row_max_position_variance_m2 ||
    !std::isfinite(telemetry.vio_position_covariance_age_s) ||
    telemetry.vio_position_covariance_age_s < 0.0 ||
    telemetry.vio_position_covariance_age_s > config_.vio_prediction_error_timeout_s)
  {
    return "row transfer VIO covariance invalid, stale or above limit";
  }
  // Freezing progress still commands the old point. Bound that correction,
  // rather than waiting for the much longer generic phase timeout.
  const double error = std::hypot(telemetry.x - x, telemetry.y - y, telemetry.z - z);
  if (!std::isfinite(error) || error > config_.row_max_tracking_error_m) {
    return "row transfer tracking error exceeded limit";
  }
  return nullptr;
}

bool MissionController::row_target_is_tracked(const Telemetry & telemetry) const
{
  return std::hypot(std::hypot(telemetry.x - gate_search_hold_x_,
      telemetry.y - gate_search_hold_y_), telemetry.z - gate_search_hold_z_) <=
         config_.gate_cross_tolerance_m &&
         std::abs(wrapped_angle(telemetry.heading - search_heading_)) <= 0.10;
}

bool MissionController::row_is_settled(const Telemetry & telemetry, const double now_s)
{
  const double speed = std::hypot(std::hypot(telemetry.vx, telemetry.vy), telemetry.vz);
  if (!row_target_is_tracked(telemetry) || speed > config_.preflight_max_speed_m_s) {
    row_settled_since_s_ = -1.0;
    return false;
  }
  if (row_settled_since_s_ < 0.0) {
    row_settled_since_s_ = now_s;
  }
  return now_s - row_settled_since_s_ >= config_.inter_gate_settle_s;
}

bool MissionController::prepare_compact_u_turn()
{
  row_u_turn_start_forward_m_ = (row_start_x_ - active_gate_center_.x_m) *
    std::cos(home_heading_) + (row_start_y_ - active_gate_center_.y_m) * std::sin(home_heading_);
  if (!std::isfinite(row_u_turn_start_forward_m_) || row_u_turn_start_forward_m_ <= 0.0 ||
    config_.row_u_turn_standoff_m < config_.gate_cross_clearance_m)
  {
    return false;
  }
  try {
    row_u_turn_.emplace(row_u_turn_start_forward_m_, config_.row_u_turn_standoff_m,
      config_.row_shift_right_m, config_.row_u_turn_bulge_m,
      config_.row_u_turn_speed_m_s, config_.row_u_turn_acceleration_m_s2,
      config_.row_turn_yaw_rate_rad_s);
  } catch (const std::invalid_argument &) {
    return false;
  }
  if (row_u_turn_->duration() + config_.inter_gate_settle_s >= config_.phase_timeout_s ||
    row_u_turn_->max_forward() > config_.row_u_turn_max_forward_m)
  {
    return false;
  }
  // Enclose the WHOLE curve in a home-frame rectangle. Checking its corners
  // suffices for the radial boundary; additionally exclude polygon edges
  // intersecting this rectangle, including concave notches between corners.
  const double start_forward = (row_start_x_ - home_x_) * std::cos(home_heading_) +
    (row_start_y_ - home_y_) * std::sin(home_heading_);
  const double start_right = -(row_start_x_ - home_x_) * std::sin(home_heading_) +
    (row_start_y_ - home_y_) * std::cos(home_heading_);
  const double fmin = start_forward - row_u_turn_start_forward_m_ +
    std::min(row_u_turn_start_forward_m_, config_.row_u_turn_standoff_m);
  const double fmax = start_forward - row_u_turn_start_forward_m_ + row_u_turn_->max_forward();
  const double rmin = start_right;
  const double rmax = start_right + config_.row_shift_right_m;
  for (double f : {fmin, fmax}) {
    for (double r : {rmin, rmax}) {
      if (!target_within_flight_boundary(home_x_ + f * std::cos(home_heading_) -
        r * std::sin(home_heading_), home_y_ + f * std::sin(home_heading_) +
        r * std::cos(home_heading_), gate_search_hold_z_)) {return false;}
    }
  }
  for (std::size_t i = 0; i < config_.arena_polygon.size(); ++i) {
    const auto & a = config_.arena_polygon[i];
    const auto & b = config_.arena_polygon[(i + 1) % config_.arena_polygon.size()];
    double lo = 0.0, hi = 1.0;
    const auto clip = [&lo, &hi](double origin, double delta, double min, double max) {
        if (std::abs(delta) < 1e-12) {return origin >= min && origin <= max;}
        double enter = (min - origin) / delta, leave = (max - origin) / delta;
        if (enter > leave) {std::swap(enter, leave);}
        lo = std::max(lo, enter);
        hi = std::min(hi, leave);
        return lo <= hi;
      };
    if (clip(a.forward_m, b.forward_m - a.forward_m, fmin, fmax) &&
      clip(a.right_m, b.right_m - a.right_m, rmin, rmax)) {return false;}
  }
  return true;
}

bool MissionController::row_shift_within_boundary() const
{
  const double end_x = row_start_x_ + std::sin(home_heading_) * config_.row_shift_right_m;
  const double end_y = row_start_y_ - std::cos(home_heading_) * config_.row_shift_right_m;
  if (!target_within_flight_boundary(row_start_x_, row_start_y_, gate_search_hold_z_) ||
    !target_within_flight_boundary(end_x, end_y, gate_search_hold_z_))
  {
    return false;
  }
  // A radial boundary is convex, but a configured polygon need not be. Check
  // every edge crossed by this constant-forward segment, not sampled points.
  const double dx = row_start_x_ - home_x_;
  const double dy = row_start_y_ - home_y_;
  const double forward = dx * std::cos(home_heading_) + dy * std::sin(home_heading_);
  const double right = -dx * std::sin(home_heading_) + dy * std::cos(home_heading_);
  const double end_right = right - config_.row_shift_right_m;
  const double min_right = std::min(right, end_right);
  const double max_right = std::max(right, end_right);
  constexpr double epsilon = 1e-9;
  const auto & polygon = config_.arena_polygon;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    const double df = b.forward_m - a.forward_m;
    if (std::abs(df) <= epsilon) {
      if (std::abs(forward - a.forward_m) <= epsilon &&
        std::max(a.right_m, b.right_m) >= min_right - epsilon &&
        std::min(a.right_m, b.right_m) <= max_right + epsilon)
      {
        return false;
      }
    } else {
      const double t = (forward - a.forward_m) / df;
      const double crossing_right = a.right_m + t * (b.right_m - a.right_m);
      if (t >= -epsilon && t <= 1.0 + epsilon &&
        crossing_right >= min_right - epsilon && crossing_right <= max_right + epsilon)
      {
        return false;
      }
    }
  }
  return true;
}

double MissionController::effective_gate_cross_clearance() const
{
  return std::max(0.0, config_.gate_cross_clearance_m) +
         (config_.enable_three_plus_three && completed_gate_count_ == 2U ?
         config_.row_gate_extra_clearance_m : 0.0);
}

void MissionController::finish_row_transfer(const Telemetry & telemetry, const double now_s)
{
  gate_reference_heading_ = wrapped_angle(home_heading_ + std::acos(-1.0));
  active_gate_heading_ = gate_reference_heading_;
  active_gate_normal_valid_ = false;
  active_gate_direction_x_ = std::cos(gate_reference_heading_);
  active_gate_direction_y_ = std::sin(gate_reference_heading_);
  active_gate_direction_z_ = 0.0;
  search_center_heading_ = gate_reference_heading_;
  search_heading_ = gate_reference_heading_;
  search_is_reacquisition_ = false;
  search_vertical_direction_ = 1.0;
  active_gate_lock_valid_ = false;
  preserve_gate_lock_during_acquisition_ = false;
  gate_acquire_started_ = false;
  gate_acquisition_guidance_fresh_ = false;
  gate_acquire_anchor_valid_ = false;
  gate_acquire_last_observation_s_ = -1.0;
  gate_acquire_observation_times_s_.clear();
  last_accepted_gate_guidance_s_ = -1.0;
  last_gate_guidance_observation_sequence_ = telemetry.gate_guidance_observation_sequence;
  gate_guidance_not_before_s_ = now_s;
  alignment_centered_ = false;
  alignment_centered_dropout_active_ = false;
  alignment_evidence_last_observation_s_ = -1.0;
  alignment_evidence_observation_times_s_.clear();
  post_approach_alignment_ = false;
  last_gate_vertical_error_m_ = 0.0;
  target_memory_ = GateTargetMemory{};
  target_memory_.epoch = completed_gate_count_;
  inter_gate_ready_s_ = now_s;
  transition(MissionState::GateSearchHold, now_s);
}

bool MissionController::flight_boundary_exceeded(const Telemetry & telemetry) const
{
  return !target_within_flight_boundary(telemetry.x, telemetry.y, telemetry.z);
}

bool MissionController::target_within_flight_boundary(
  const double x, const double y, const double z) const
{
  if (!home_captured_) {
    return true;
  }
  const double dx = x - home_x_;
  const double dy = y - home_y_;
  const double horizontal_distance = std::hypot(dx, dy);
  const double forward_m = dx * std::cos(home_heading_) + dy * std::sin(home_heading_);
  const double right_m = -dx * std::sin(home_heading_) + dy * std::cos(home_heading_);
  const bool horizontal_boundary_exceeded = config_.arena_polygon.size() >= 3 ?
    !point_is_inside_polygon(forward_m, right_m, config_.arena_polygon) :
    config_.max_horizontal_distance_m > 0.0 &&
    horizontal_distance > config_.max_horizontal_distance_m;
  const double altitude = home_z_ - z;
  return !horizontal_boundary_exceeded &&
         altitude <= config_.max_altitude_m && altitude >= -0.5;
}

double MissionController::landing_target_x() const
{
  if (!config_.use_landing_target) {
    return home_x_;
  }
  return home_x_ +
         config_.landing_forward_offset_m * std::cos(home_heading_) -
         config_.landing_right_offset_m * std::sin(home_heading_);
}

double MissionController::landing_target_y() const
{
  if (!config_.use_landing_target) {
    return home_y_;
  }
  return home_y_ +
         config_.landing_forward_offset_m * std::sin(home_heading_) +
         config_.landing_right_offset_m * std::cos(home_heading_);
}

bool MissionController::gate_guidance_is_fresh(
  const Telemetry & telemetry, const double now_s,
  const bool include_unseen_observation)
{
  if (gate_guidance_not_before_s_ >= 0.0 &&
    !(now_s - telemetry.gate_guidance_age_s > gate_guidance_not_before_s_))
  {
    return false;
  }
  const GateShape expected_shape = expected_gate_shape();
  const bool unseen_guidance_observation =
    include_unseen_observation &&
    telemetry.gate_guidance_observation_sequence != 0U &&
    telemetry.gate_guidance_observation_sequence !=
    last_gate_guidance_observation_sequence_;
  if (unseen_guidance_observation) {
    last_gate_guidance_observation_sequence_ =
      telemetry.gate_guidance_observation_sequence;
  }
  const GateShape observation_shape = unseen_guidance_observation ?
    telemetry.gate_guidance_observation_shape : telemetry.gate_shape;
  const bool shape_matches = expected_shape == GateShape::Unknown ||
    observation_shape == expected_shape;
  const double observation_event_grace_s = std::min(
    std::max(0.0, config_.gate_acquire_dropout_grace_s),
    std::max(0.0, config_.gate_guidance_timeout_s));
  const bool recent_unseen_guidance_observation =
    unseen_guidance_observation && telemetry.gate_guidance_age_s >= 0.0 &&
    telemetry.gate_guidance_age_s <= observation_event_grace_s;
  const bool basic_guidance_is_fresh = shape_matches &&
    (telemetry.gate_guidance_valid || recent_unseen_guidance_observation) &&
    telemetry.gate_guidance_age_s >= 0.0 &&
    telemetry.gate_guidance_age_s <= config_.gate_guidance_timeout_s &&
    std::isfinite(telemetry.gate_horizontal_error_m) &&
    std::isfinite(telemetry.gate_vertical_error_m) &&
    std::isfinite(telemetry.gate_forward_distance_m) &&
    telemetry.gate_forward_distance_m >= 0.0;
  if (!basic_guidance_is_fresh) {
    return false;
  }
  target_memory_.epoch = completed_gate_count_;
  target_memory_.observation_seen = true;
  target_memory_.last_observation_heading_rad = telemetry.heading;
  target_memory_.last_observation_s = now_s;
  target_memory_.last_observation_likely_completed =
    guidance_matches_completed_gate(telemetry);
  if (target_memory_.last_observation_likely_completed) {
    return false;
  }
  if (!active_gate_lock_valid_ && config_.active_gate_lock_radius_m > 0.0) {
    active_gate_lock_valid_ = guidance_world_center(
      telemetry, active_gate_lock_center_);
    if (!active_gate_lock_valid_) {
      return false;
    }
  }
  if (!guidance_matches_active_gate(telemetry)) {
    return false;
  }
  GateWorldCenter candidate{};
  if (!guidance_world_center(telemetry, candidate)) {
    return false;
  }
  target_memory_.candidate_valid = true;
  target_memory_.candidate_center = candidate;
  ++target_memory_.observation_count;
  last_accepted_gate_guidance_s_ = now_s - telemetry.gate_guidance_age_s;
  return true;
}

bool MissionController::gate_acquisition_confirmed(
  const Telemetry & telemetry, const double now_s)
{
  const bool guidance_is_fresh = gate_guidance_is_fresh(telemetry, now_s, true);
  // Keep the freshness result separate from the evidence result.  Search can
  // use a fresh, not-yet-confirmed candidate for coarse altitude correction,
  // while the existing observation/hold thresholds still decide when to enter
  // GateAlign.
  gate_acquisition_guidance_fresh_ = guidance_is_fresh;
  const double dropout_grace_s = std::min(
    std::max(0.0, config_.gate_acquire_dropout_grace_s),
    std::max(0.0, config_.gate_guidance_timeout_s));
  const bool brief_dropout =
    !guidance_is_fresh && gate_acquire_started_ && target_memory_.candidate_valid &&
    std::isfinite(telemetry.gate_guidance_age_s) &&
    telemetry.gate_guidance_age_s >= 0.0 &&
    telemetry.gate_guidance_age_s <= dropout_grace_s;

  if (!guidance_is_fresh && !brief_dropout) {
    gate_acquisition_guidance_fresh_ = false;
    gate_acquire_started_ = false;
    gate_acquire_anchor_valid_ = false;
    gate_acquire_last_observation_s_ = -1.0;
    gate_acquire_observation_times_s_.clear();
    if (!preserve_gate_lock_during_acquisition_) {
      active_gate_lock_valid_ = false;
      target_memory_.candidate_valid = false;
    }
    return false;
  }

  const double evidence_window_s =
    std::max(0.0, config_.gate_acquire_evidence_window_s);
  const bool evidence_mode = evidence_window_s > 0.0 &&
    config_.gate_acquire_min_observations > 0U;
  if (evidence_mode) {
    while (!gate_acquire_observation_times_s_.empty() &&
      now_s - gate_acquire_observation_times_s_.front() > evidence_window_s)
    {
      gate_acquire_observation_times_s_.pop_front();
    }
  }
  if (guidance_is_fresh) {
    const GateWorldCenter candidate = target_memory_.candidate_center;
    const double maximum_drift_m =
      std::max(0.0, config_.gate_acquire_max_center_drift_m);
    const bool candidate_drifted = gate_acquire_anchor_valid_ &&
      maximum_drift_m > 0.0 &&
      std::hypot(
        candidate.x_m - gate_acquire_anchor_.x_m,
        candidate.y_m - gate_acquire_anchor_.y_m) > maximum_drift_m;
    if (!gate_acquire_started_ || candidate_drifted) {
      gate_acquire_started_ = true;
      gate_acquire_started_s_ = now_s;
      gate_acquire_anchor_ = candidate;
      gate_acquire_anchor_valid_ = true;
      gate_acquire_last_observation_s_ = -1.0;
      gate_acquire_observation_times_s_.clear();
    }

    if (evidence_mode) {
      const double observation_s = now_s - telemetry.gate_guidance_age_s;
      if (std::isfinite(observation_s) &&
        now_s - observation_s <= evidence_window_s &&
        observation_s > gate_acquire_last_observation_s_ + 1e-4)
      {
        gate_acquire_observation_times_s_.push_back(observation_s);
        gate_acquire_last_observation_s_ = observation_s;
      }
    }
  }

  const bool enough_evidence = !evidence_mode ||
    gate_acquire_observation_times_s_.size() >=
    config_.gate_acquire_min_observations;
  const double hold_s = std::max(0.0, config_.gate_acquire_hold_s);
  if (hold_s <= 0.0) {
    return guidance_is_fresh && enough_evidence;
  }
  return gate_acquire_started_ && enough_evidence &&
    now_s - gate_acquire_started_s_ >= hold_s;
}

bool MissionController::guidance_world_center(
  const Telemetry & telemetry, GateWorldCenter & center) const
{
  if (!std::isfinite(telemetry.x) || !std::isfinite(telemetry.y) ||
    !std::isfinite(telemetry.heading) ||
    !std::isfinite(telemetry.gate_forward_distance_m) ||
    !std::isfinite(telemetry.gate_horizontal_error_m))
  {
    return false;
  }
  center.x_m = telemetry.x +
    telemetry.gate_forward_distance_m * std::cos(telemetry.heading) -
    telemetry.gate_horizontal_error_m * std::sin(telemetry.heading);
  center.y_m = telemetry.y +
    telemetry.gate_forward_distance_m * std::sin(telemetry.heading) +
    telemetry.gate_horizontal_error_m * std::cos(telemetry.heading);
  return std::isfinite(center.x_m) && std::isfinite(center.y_m);
}

bool MissionController::guidance_matches_active_gate(const Telemetry & telemetry) const
{
  const double lock_radius = config_.active_gate_lock_radius_m;
  if (!active_gate_lock_valid_ || lock_radius <= 0.0) {
    return true;
  }
  GateWorldCenter candidate{};
  return guidance_world_center(telemetry, candidate) &&
         std::hypot(
           candidate.x_m - active_gate_lock_center_.x_m,
           candidate.y_m - active_gate_lock_center_.y_m) <= lock_radius;
}

bool MissionController::guidance_matches_completed_gate(const Telemetry & telemetry) const
{
  const double exclusion_radius = config_.completed_gate_exclusion_radius_m;
  if (exclusion_radius <= 0.0 || completed_gate_centers_.empty())
  {
    return false;
  }
  GateWorldCenter candidate{};
  if (!guidance_world_center(telemetry, candidate)) {
    return false;
  }
  return std::any_of(
    completed_gate_centers_.begin(), completed_gate_centers_.end(),
    [candidate, exclusion_radius](const GateWorldCenter & center) {
      return std::hypot(candidate.x_m - center.x_m, candidate.y_m - center.y_m) <=
             exclusion_radius;
    });
}

std::size_t MissionController::effective_gate_count() const
{
  return config_.task_sequence.empty() ?
         std::max<std::size_t>(1, config_.gate_count) : config_.task_sequence.size();
}

bool MissionController::phase_timed_out(const double now_s) const
{
  return now_s - phase_started_s_ > config_.phase_timeout_s;
}

bool MissionController::state_requires_offboard() const
{
  return state_ == MissionState::Takeoff || state_ == MissionState::Hover ||
         state_ == MissionState::PostGateAcquire || state_ == MissionState::GateSearchHold ||
         state_ == MissionState::GateAlign || state_ == MissionState::GateApproach ||
         state_ == MissionState::Forward ||
         state_ == MissionState::GateCross || state_ == MissionState::FirstGateApproach || state_ == MissionState::Return ||
         state_ == MissionState::RowBrake || state_ == MissionState::RowShift ||
         state_ == MissionState::RowTurn ||
         state_ == MissionState::SoftDescent;
}

bool MissionController::gate_preflight_is_healthy(const Telemetry & telemetry) const
{
  const double speed = std::sqrt(
    telemetry.vx * telemetry.vx + telemetry.vy * telemetry.vy + telemetry.vz * telemetry.vz);
  return position_is_fresh(telemetry) && telemetry.preflight_checks_pass &&
         !telemetry.failsafe && telemetry.vio_sanity_ok && telemetry.estimator_healthy &&
         telemetry.velocity_valid && telemetry.heading_good_for_control &&
         !telemetry.dead_reckoning && std::isfinite(speed) &&
         speed <= config_.preflight_max_speed_m_s;
}

bool MissionController::flight_is_healthy(const Telemetry & telemetry) const
{
  const bool velocity_finite = std::isfinite(telemetry.vx) &&
    std::isfinite(telemetry.vy) && std::isfinite(telemetry.vz);
  return position_is_fresh(telemetry) && !telemetry.failsafe &&
         telemetry.vio_sanity_ok && telemetry.estimator_healthy &&
         telemetry.velocity_valid && velocity_finite &&
         telemetry.heading_good_for_control && !telemetry.dead_reckoning;
}

bool MissionController::gate_preflight_drift_is_stable(const Telemetry & telemetry) const
{
  return std::sqrt(
    std::pow(telemetry.x - preflight_anchor_x_, 2) +
    std::pow(telemetry.y - preflight_anchor_y_, 2) +
    std::pow(telemetry.z - preflight_anchor_z_, 2)) <= config_.preflight_max_drift_m;
}

void MissionController::begin_gate_alignment(
  const Telemetry & telemetry, const double now_s, const bool post_approach)
{
  search_is_reacquisition_ = false;
  gate_acquire_started_ = false;
  gate_acquisition_guidance_fresh_ = false;
  gate_acquire_anchor_valid_ = false;
  gate_acquire_last_observation_s_ = -1.0;
  gate_acquire_observation_times_s_.clear();
  preserve_gate_lock_during_acquisition_ = false;
  if (!post_approach) {
    active_gate_lock_valid_ = guidance_world_center(
      telemetry, active_gate_lock_center_);
  }
  // Keep the acquisition transition continuous.  Subsequent fresh visual
  // observations slew this target at the same VIO-aware bounded rate used by
  // search instead of commanding an immediate heading step.
  if (config_.enable_per_gate_heading && std::isfinite(telemetry.heading)) {
    active_gate_heading_ = wrapped_angle(telemetry.heading);
  }
  update_active_gate_heading(telemetry, 0.0, now_s);
  alignment_anchor_x_ = telemetry.x;
  alignment_anchor_y_ = telemetry.y;
  alignment_anchor_z_ = telemetry.z;
  alignment_target_x_ = alignment_anchor_x_;
  alignment_target_y_ = alignment_anchor_y_;
  alignment_target_z_ = alignment_anchor_z_;
  alignment_target_updated_s_ = now_s;
  alignment_centered_ = false;
  alignment_centered_dropout_active_ = false;
  alignment_evidence_last_observation_s_ = -1.0;
  alignment_evidence_observation_times_s_.clear();
  post_approach_alignment_ = post_approach;
  transition(MissionState::GateAlign, now_s);
}

void MissionController::begin_gate_reacquisition(
  const Telemetry & telemetry, const double now_s)
{
  gate_search_hold_x_ = telemetry.x;
  gate_search_hold_y_ = telemetry.y;
  const double minimum_altitude = std::clamp(
    config_.gate_search_vertical_min_altitude_m, 0.0,
    std::max(0.0, config_.max_altitude_m));
  const double maximum_altitude = std::max(minimum_altitude, config_.max_altitude_m);
  const double current_altitude = std::clamp(
    home_z_ - telemetry.z, minimum_altitude, maximum_altitude);
  const double observed_center_altitude = std::clamp(
    current_altitude - last_gate_vertical_error_m_, minimum_altitude, maximum_altitude);
  const double local_half_span = std::max(
    0.0, config_.gate_reacquire_vertical_half_span_m);
  search_vertical_min_altitude_m_ = std::clamp(
    std::min(current_altitude, observed_center_altitude) - local_half_span,
    minimum_altitude, maximum_altitude);
  search_vertical_max_altitude_m_ = std::clamp(
    std::max(current_altitude, observed_center_altitude) + local_half_span,
    minimum_altitude, maximum_altitude);
  gate_search_hold_z_ = home_z_ - current_altitude;
  search_center_heading_ = active_gate_heading_;
  search_heading_ = search_center_heading_;
  const double vertical_deadband = std::max(
    0.0, config_.gate_cross_max_vertical_error_m);
  if (last_gate_vertical_error_m_ < -vertical_deadband) {
    search_vertical_direction_ = 1.0;
  } else if (last_gate_vertical_error_m_ > vertical_deadband) {
    search_vertical_direction_ = -1.0;
  } else {
    const double room_above = search_vertical_max_altitude_m_ - current_altitude;
    const double room_below = current_altitude - search_vertical_min_altitude_m_;
    search_vertical_direction_ = room_above >= room_below ? 1.0 : -1.0;
  }
  search_is_reacquisition_ = true;
  gate_acquire_started_ = false;
  gate_acquisition_guidance_fresh_ = false;
  gate_acquire_anchor_valid_ = false;
  gate_acquire_last_observation_s_ = -1.0;
  gate_acquire_observation_times_s_.clear();
  preserve_gate_lock_during_acquisition_ = true;
  alignment_centered_ = false;
  alignment_evidence_last_observation_s_ = -1.0;
  alignment_evidence_observation_times_s_.clear();
  alignment_centered_dropout_active_ = false;
  transition(MissionState::GateSearchHold, now_s);
}

void MissionController::reset_preflight_stability()
{
  preflight_stability_started_ = false;
  preflight_stable_since_s_ = 0.0;
}

void MissionController::capture_home(const Telemetry & telemetry)
{
  first_gate_stop_ceiling_m_.reset();first_gate_height_anchor_.reset();
  invalidate_first_gate_plan();clear_first_gate_evidence();
  home_x_ = telemetry.x;
  home_y_ = telemetry.y;
  home_z_ = telemetry.z;
  home_heading_ = telemetry.heading;
  gate_reference_heading_ = home_heading_;
  active_gate_heading_ = home_heading_;
  search_center_heading_ = home_heading_;
  search_heading_ = home_heading_;
  home_captured_ = true;
  joint_pending_.reset();joint_frame_invalid_=false;++joint_generation_;
}

void MissionController::transition(const MissionState next, const double now_s)
{
  if (planner_witness_ && next!=MissionState::GateCross && next!=MissionState::FirstGateApproach &&
    !((config_.planner_continuous_handoff || joint_active_) && next==MissionState::PostGateAcquire)) {
    planner_witness_.reset();
    joint_active_.reset();joint_pending_.reset();++joint_generation_;
    candidate_approach_active_=false;
    remembered_request_.reset();remembered_result_.reset();++remembered_request_id_;
    planner_feedback_velocity_={};planner_feedback_acceleration_={};
    planner_observation_.reset();
    planner_status_=next==MissionState::PostGateAcquire || next==MissionState::SoftDescent ?
      "planner_crossing_completed":"planner_crossing_stopped";
  }
  if (next == MissionState::RowTurn) {
    row_turn_elapsed_s_ = 0.0;
  }
  if (next == MissionState::RowBrake || next == MissionState::RowShift ||
    next == MissionState::RowTurn)
  {
    row_updated_s_ = now_s;
    row_settled_since_s_ = -1.0;
  }
  if(next==MissionState::GateAlign) {
    // Alignment changes planning evidence, not the local coordinate frame.
    // Keep the stop restriction if guidance subsequently drops out.
    const auto ceiling=first_gate_stop_ceiling_m_;
    const auto anchor=first_gate_height_anchor_;
    invalidate_next_gate_hint(now_s);
    first_gate_stop_ceiling_m_=ceiling;first_gate_height_anchor_=anchor;
  } else if(next==MissionState::AbortLanding || next==MissionState::Aborted ||
    next==MissionState::Complete) {
    invalidate_next_gate_hint(now_s);
  }
  state_ = next;
  phase_started_s_ = now_s;
  if (next == MissionState::GateSearchHold) {
    search_progress_rad_ = 0.0;
    search_last_update_s_ = now_s;
    search_lateral_anchor_x_ = gate_search_hold_x_;
    search_lateral_anchor_y_ = gate_search_hold_y_;
    search_lateral_direction_ = -1.0;
  }
}

MissionOutput MissionController::output_for_state() const
{
  MissionOutput output{};
  const double commanded_altitude = std::clamp(
    config_.takeoff_altitude_m, 0.0, std::max(0.0, config_.max_altitude_m));
  const double flight_z = home_z_ - commanded_altitude;
  output.target_x = home_x_;
  output.target_y = home_y_;
  output.target_z = home_z_;
  output.target_yaw = home_heading_;

  switch (state_) {
    case MissionState::Warmup:
    case MissionState::WaitForOffboard:
    case MissionState::WaitForArm:
      output.publish_setpoint = true;
      break;
    case MissionState::Takeoff:
    case MissionState::Hover:
    case MissionState::Return:
      output.publish_setpoint = true;
      output.target_x = landing_target_x();
      output.target_y = landing_target_y();
      output.target_z = flight_z;
      break;
    case MissionState::PostGateAcquire:
    case MissionState::GateSearchHold:
      output.publish_setpoint = true;
      output.target_x = gate_search_hold_x_;
      output.target_y = gate_search_hold_y_;
      output.target_z = gate_search_hold_z_;
      // Provisional acquisition can capture measured yaw between scan updates.
      output.target_yaw = config_.hold_takeoff_yaw ? gate_reference_heading_ : search_heading_;
      break;
    case MissionState::RowBrake:
    case MissionState::RowShift:
    case MissionState::RowTurn:
      output.publish_setpoint = true;
      output.target_x = gate_search_hold_x_;
      output.target_y = gate_search_hold_y_;
      output.target_z = gate_search_hold_z_;
      output.target_yaw = search_heading_;
      break;
    case MissionState::GateAlign:
      output.publish_setpoint = true;
      output.target_x = alignment_target_x_;
      output.target_y = alignment_target_y_;
      output.target_z = alignment_target_z_;
      output.target_yaw = active_gate_heading_;
      break;
    case MissionState::GateApproach:
      output.publish_setpoint = true;
      output.target_x = gate_approach_target_x_;
      output.target_y = gate_approach_target_y_;
      output.target_z = gate_approach_target_z_;
      output.target_yaw = active_gate_heading_;
      break;
    case MissionState::FirstGateApproach:
    case MissionState::GateCross:
      output.publish_setpoint = true;
      output.target_x = gate_cross_target_x_;
      output.target_y = gate_cross_target_y_;
      output.target_z = gate_cross_target_z_;
      output.target_yaw = active_gate_heading_;
      break;
    case MissionState::SoftDescent:
      output.publish_setpoint = true;
      output.target_x = soft_descent_x_;
      output.target_y = soft_descent_y_;
      output.target_z = soft_descent_target_z_;
      output.target_yaw = soft_descent_yaw_;
      break;
    case MissionState::Forward:
      output.publish_setpoint = true;
      output.target_x = home_x_ + config_.forward_distance_m * std::cos(home_heading_);
      output.target_y = home_y_ + config_.forward_distance_m * std::sin(home_heading_);
      output.target_z = flight_z;
      break;
    case MissionState::Landing:
    case MissionState::AbortLanding:
      output.request_land = true;
      break;
    default:
      break;
  }

  output.request_offboard = state_ == MissionState::WaitForOffboard;
  output.request_arm =
    state_ == MissionState::WaitForArm && config_.allow_arming_command;
  return output;
}

MissionOutput MissionController::fail(
  const double now_s, const Telemetry & telemetry, const std::string & reason)
{
  if (reason_.empty()) {
    reason_ = reason;
  }
  transition(telemetry.armed ? MissionState::AbortLanding : MissionState::Aborted, now_s);
  return output_for_state();
}

}  // namespace racing_px4_control
