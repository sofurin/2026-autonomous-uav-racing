#include "uav_controller/mission_controller.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace uav_controller
{

CommandRetryPolicy::CommandRetryPolicy(const double retry_s)
{
  set_retry_s(retry_s);
}

void CommandRetryPolicy::set_retry_s(const double retry_s)
{
  retry_s_ = std::max(0.0, retry_s);
}

VehicleCommandRequest CommandRetryPolicy::next_request(
  const double now_s, const MissionOutput & output) const
{
  if (output.request_land) {
    return now_s - last_land_command_s_ >= retry_s_ ?
           VehicleCommandRequest::Land : VehicleCommandRequest::None;
  }
  if (now_s - last_normal_command_s_ < retry_s_) {
    return VehicleCommandRequest::None;
  }
  if (output.request_offboard) {
    return VehicleCommandRequest::Offboard;
  }
  if (output.request_arm) {
    return VehicleCommandRequest::Arm;
  }
  return VehicleCommandRequest::None;
}

void CommandRetryPolicy::mark_sent(
  const VehicleCommandRequest request, const double now_s)
{
  if (request == VehicleCommandRequest::Land) {
    last_land_command_s_ = now_s;
  } else if (request != VehicleCommandRequest::None) {
    last_normal_command_s_ = now_s;
  }
}

MissionController::MissionController(MissionConfig config)
: config_(std::move(config))
{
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
  home_captured_ = false;
  alignment_centered_ = false;
  obs_cross_start_x_ = 0.0;
  obs_cross_start_y_ = 0.0;
  obs_cross_distance_m_ = 0.0;
  obs_search_hold_z_ = 0.0;
  reset_preflight_stability();
  transition(MissionState::WaitForPosition, now_s);
  return true;
}

MissionOutput MissionController::update(const double now_s, const Telemetry & telemetry)
{
  if (state_ == MissionState::Standby || state_ == MissionState::Complete ||
    state_ == MissionState::Aborted)
  {
    return output_for_state();
  }

  if (state_ == MissionState::WaitForPosition) {
    if (!position_is_fresh(telemetry) || !std::isfinite(telemetry.heading) ||
      telemetry.armed || !telemetry.landed || !ground_preflight_is_healthy(telemetry))
    {
      return output_for_state();
    }
    capture_home(telemetry);
    const bool manual_obs_mission =
      config_.enable_obs_alignment || config_.obs_search_hold_mode;
    transition(manual_obs_mission ? MissionState::WaitForArm : MissionState::Warmup, now_s);
    return output_for_state();
  }

  const bool manual_obs_mission =
    config_.enable_obs_alignment || config_.obs_search_hold_mode;
  if (!manual_obs_mission && !telemetry.armed &&
    (state_ == MissionState::Warmup || state_ == MissionState::WaitForOffboard ||
    state_ == MissionState::WaitForArm) && !ground_preflight_is_healthy(telemetry))
  {
    return fail(now_s, telemetry, "preflight health was lost before arming");
  }
  if (manual_obs_mission && state_ == MissionState::WaitForArm) {
    if (!telemetry.armed) {
      reset_preflight_stability();
      return output_for_state();
    }
    if (!ground_preflight_is_healthy(telemetry)) {
      reset_preflight_stability();
      return output_for_state();
    }
    if (!preflight_stability_started_) {
      preflight_stability_started_ = true;
      preflight_stable_since_s_ = now_s;
      preflight_anchor_x_ = telemetry.x;
      preflight_anchor_y_ = telemetry.y;
      preflight_anchor_z_ = telemetry.z;
    } else if (!obs_preflight_drift_is_stable(telemetry)) {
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
  if (state_requires_armed() && !telemetry.armed) {
    reason_ = "vehicle disarmed during active mission";
    transition(MissionState::Aborted, now_s);
    return output_for_state();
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
  const bool waiting_for_manual_arm =
    state_ == MissionState::WaitForArm && !config_.allow_arming_command;
  if (phase_timed_out(now_s) && !waiting_for_manual_arm && state_ != MissionState::Hover &&
    state_ != MissionState::ObsSearchHold &&
    state_ != MissionState::Landing && state_ != MissionState::AbortLanding)
  {
    return fail(now_s, telemetry, "mission phase timed out");
  }

  switch (state_) {
    case MissionState::Warmup:
      if (now_s - phase_started_s_ >= config_.warmup_duration_s) {
        transition(MissionState::WaitForOffboard, now_s);
      }
      break;
    case MissionState::WaitForOffboard:
      if (telemetry.offboard) {
        transition(
          manual_obs_mission ? MissionState::Takeoff : MissionState::WaitForArm,
          now_s);
      }
      break;
    case MissionState::WaitForArm:
      if (!manual_obs_mission && !telemetry.offboard) {
        transition(MissionState::WaitForOffboard, now_s);
      } else if (!manual_obs_mission && telemetry.armed) {
        transition(MissionState::Takeoff, now_s);
      }
      break;
    case MissionState::Takeoff:
      if (config_.obs_search_hold_mode) {
        const double altitude = home_z_ - telemetry.z;
        const double search_altitude =
          std::min(config_.takeoff_altitude_m, config_.max_altitude_m);
        const double horizontal_error =
          std::hypot(telemetry.x - home_x_, telemetry.y - home_y_);
        const double cap_tolerance = std::min(
          0.05, std::max(0.0, config_.target_tolerance_m));
        const bool search_cap_reached =
          altitude >= search_altitude - cap_tolerance &&
          horizontal_error <= std::max(0.0, config_.target_tolerance_m);
        if (!telemetry.landed && altitude >= config_.obs_search_min_altitude_m &&
          obs_guidance_is_fresh(telemetry))
        {
          begin_obs_alignment(telemetry, now_s);
        } else if (search_cap_reached) {
          obs_search_hold_z_ = home_z_ - search_altitude;
          transition(MissionState::ObsSearchHold, now_s);
        }
      } else if (target_reached(
          telemetry, home_x_, home_y_, home_z_ - config_.takeoff_altitude_m))
      {
        transition(MissionState::Hover, now_s);
      }
      break;
    case MissionState::ObsSearchHold:
      if (obs_guidance_is_fresh(telemetry)) {
        begin_obs_alignment(telemetry, now_s);
      } else if (now_s - phase_started_s_ > std::max(0.0, config_.obs_search_timeout_s)) {
        return fail(now_s, telemetry, "obstacle search timed out without valid guidance");
      }
      break;
    case MissionState::Hover:
      if (now_s - phase_started_s_ >= config_.hover_duration_s) {
        if (config_.enable_obs_alignment) {
          alignment_anchor_x_ = telemetry.x;
          alignment_anchor_y_ = telemetry.y;
          alignment_anchor_z_ = telemetry.z;
          alignment_target_x_ = alignment_anchor_x_;
          alignment_target_y_ = alignment_anchor_y_;
          alignment_target_z_ = alignment_anchor_z_;
          alignment_centered_ = false;
          transition(MissionState::ObsAlign, now_s);
        } else if (std::abs(config_.forward_distance_m) <= 1e-6) {
          begin_soft_descent(telemetry, now_s, home_x_, home_y_);
        } else {
          transition(MissionState::Forward, now_s);
        }
      }
      break;
    case MissionState::ObsAlign:
      if (obs_guidance_is_fresh(telemetry)) {
        const double right_x = -std::sin(home_heading_);
        const double right_y = std::cos(home_heading_);
        const double current_horizontal_offset =
          (telemetry.x - alignment_anchor_x_) * right_x +
          (telemetry.y - alignment_anchor_y_) * right_y;
        const double horizontal_offset = std::clamp(
          current_horizontal_offset +
          config_.alignment_gain * telemetry.obs_horizontal_error_m,
          -config_.max_alignment_horizontal_step_m,
          config_.max_alignment_horizontal_step_m);
        const double current_vertical_offset = telemetry.z - alignment_anchor_z_;
        const double vertical_offset = std::clamp(
          current_vertical_offset +
          config_.alignment_gain * telemetry.obs_vertical_error_m,
          -config_.max_alignment_vertical_step_m,
          config_.max_alignment_vertical_step_m);
        alignment_target_x_ = alignment_anchor_x_ + right_x * horizontal_offset;
        alignment_target_y_ = alignment_anchor_y_ + right_y * horizontal_offset;
        alignment_target_z_ = std::clamp(
          alignment_anchor_z_ + vertical_offset,
          home_z_ - config_.max_altitude_m,
          home_z_ + 0.5);

        const bool centered_for_phase = telemetry.obs_centered &&
          (!config_.enable_obs_crossing || obs_cross_is_ready(telemetry));
        if (centered_for_phase) {
          if (!alignment_centered_) {
            alignment_centered_ = true;
            alignment_centered_since_s_ = now_s;
          } else if (now_s - alignment_centered_since_s_ >= config_.alignment_hold_s) {
            if (config_.enable_obs_crossing) {
              const double standoff = std::max(0.0, config_.obs_approach_standoff_m);
              const double approach_tolerance =
                std::max(0.0, config_.obs_approach_tolerance_m);
              if (telemetry.obs_forward_distance_m > standoff + approach_tolerance) {
                obs_approach_start_x_ = telemetry.x;
                obs_approach_start_y_ = telemetry.y;
                obs_approach_distance_m_ = telemetry.obs_forward_distance_m - standoff;
                obs_approach_target_x_ = obs_approach_start_x_ +
                  obs_approach_distance_m_ * std::cos(home_heading_);
                obs_approach_target_y_ = obs_approach_start_y_ +
                  obs_approach_distance_m_ * std::sin(home_heading_);
                obs_approach_target_z_ = alignment_target_z_;
                transition(MissionState::ObsApproach, now_s);
                break;
              }
              const double clearance = std::max(0.0, config_.obs_cross_clearance_m);
              const double maximum = std::max(0.0, config_.obs_cross_max_distance_m);
              const double cross_distance = telemetry.obs_forward_distance_m + clearance;
              if (!std::isfinite(cross_distance) || cross_distance > maximum) {
                return fail(
                  now_s, telemetry,
                  "requested obstacle crossing distance exceeds configured maximum");
              }
              obs_cross_start_x_ = telemetry.x;
              obs_cross_start_y_ = telemetry.y;
              obs_cross_distance_m_ = cross_distance;
              obs_cross_target_x_ =
                obs_cross_start_x_ + cross_distance * std::cos(home_heading_);
              obs_cross_target_y_ =
                obs_cross_start_y_ + cross_distance * std::sin(home_heading_);
              obs_cross_target_z_ = alignment_target_z_;
              transition(MissionState::ObsCross, now_s);
            } else {
              soft_descent_x_ = alignment_target_x_;
              soft_descent_y_ = alignment_target_y_;
              soft_descent_start_z_ = alignment_target_z_;
              soft_descent_target_z_ = soft_descent_start_z_;
              soft_descent_handoff_z_ =
                home_z_ - std::max(0.0, config_.land_handoff_height_m);
              transition(MissionState::SoftDescent, now_s);
            }
          }
        } else {
          alignment_centered_ = false;
        }
      } else if (config_.enable_obs_crossing ||
        !std::isfinite(telemetry.obs_guidance_age_s) ||
        telemetry.obs_guidance_age_s < 0.0 ||
        telemetry.obs_guidance_age_s > config_.obs_guidance_timeout_s)
      {
        alignment_centered_ = false;
      }
      break;
    case MissionState::ObsApproach:
      if (!obs_guidance_is_fresh(telemetry)) {
        return fail(now_s, telemetry, "obstacle guidance became invalid or stale during approach");
      }
      if (telemetry.obs_forward_distance_m >
        std::max(0.0, config_.obs_cross_visual_servo_min_distance_m))
      {
        update_obs_approach_visual_target(telemetry);
      }
      if (obs_approach_reached(telemetry)) {
        begin_obs_alignment(telemetry, now_s);
      }
      break;
    case MissionState::ObsCross:
      {
        const double dx = telemetry.x - obs_cross_start_x_;
        const double dy = telemetry.y - obs_cross_start_y_;
        const double forward_progress =
          dx * std::cos(home_heading_) + dy * std::sin(home_heading_);
        const double obs_plane_progress = std::max(
          0.0, obs_cross_distance_m_ - std::max(0.0, config_.obs_cross_clearance_m));
        if (!obs_guidance_is_fresh(telemetry) && forward_progress < obs_plane_progress) {
          return fail(
            now_s, telemetry, "obstacle guidance became invalid or stale before gate crossing");
        }
        if (obs_guidance_is_fresh(telemetry) &&
          telemetry.obs_forward_distance_m >
          std::max(0.0, config_.obs_cross_visual_servo_min_distance_m) &&
          forward_progress < obs_plane_progress)
        {
          update_obs_cross_visual_target(telemetry);
        }
      }
      if (obs_cross_reached(telemetry)) {
        begin_soft_descent(telemetry, now_s, obs_cross_target_x_, obs_cross_target_y_);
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
      if (target_reached(telemetry, home_x_, home_y_, home_z_ - config_.takeoff_altitude_m)) {
        transition(MissionState::Landing, now_s);
      }
      break;
    case MissionState::Landing:
      if (telemetry.landed && landed_is_fresh(telemetry)) {
        transition(MissionState::Complete, now_s);
      }
      break;
    case MissionState::AbortLanding:
      if (telemetry.landed && landed_is_fresh(telemetry)) {
        transition(MissionState::Aborted, now_s);
      }
      break;
    default:
      break;
  }

  return output_for_state();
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

MissionState MissionController::state() const
{
  return state_;
}

const std::string & MissionController::reason() const
{
  return reason_;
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
    case MissionState::ObsSearchHold: return "obs_search_hold";
    case MissionState::Hover: return "hover";
    case MissionState::ObsAlign: return "obs_align";
    case MissionState::ObsApproach: return "obs_approach";
    case MissionState::ObsCross: return "obs_cross";
    case MissionState::SoftDescent: return "soft_descent";
    case MissionState::Forward: return "forward";
    case MissionState::Return: return "return";
    case MissionState::Landing: return "landing";
    case MissionState::Complete: return "complete";
    case MissionState::AbortLanding: return "abort_landing";
    case MissionState::Aborted: return "aborted";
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
  const double speed = std::sqrt(
    telemetry.vx * telemetry.vx + telemetry.vy * telemetry.vy + telemetry.vz * telemetry.vz);
  return telemetry.velocity_valid && std::isfinite(speed) &&
         speed <= std::max(0.0, config_.target_max_speed_m_s) &&
         std::sqrt(dx * dx + dy * dy + dz * dz) <= config_.target_tolerance_m;
}

bool MissionController::obs_cross_reached(const Telemetry & telemetry) const
{
  const double forward_x = std::cos(home_heading_);
  const double forward_y = std::sin(home_heading_);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double dx = telemetry.x - obs_cross_start_x_;
  const double dy = telemetry.y - obs_cross_start_y_;
  const double forward_progress = dx * forward_x + dy * forward_y;
  const double target_dx = telemetry.x - obs_cross_target_x_;
  const double target_dy = telemetry.y - obs_cross_target_y_;
  const double lateral_error = target_dx * right_x + target_dy * right_y;
  const double vertical_error = telemetry.z - obs_cross_target_z_;
  const double tolerance = std::max(0.0, config_.obs_cross_tolerance_m);
  return forward_progress >= obs_cross_distance_m_ - tolerance &&
         std::abs(lateral_error) <= tolerance &&
         std::abs(vertical_error) <= tolerance;
}

bool MissionController::obs_approach_reached(const Telemetry & telemetry) const
{
  const double forward_x = std::cos(home_heading_);
  const double forward_y = std::sin(home_heading_);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double dx = telemetry.x - obs_approach_start_x_;
  const double dy = telemetry.y - obs_approach_start_y_;
  const double forward_progress = dx * forward_x + dy * forward_y;
  const double target_dx = telemetry.x - obs_approach_target_x_;
  const double target_dy = telemetry.y - obs_approach_target_y_;
  const double lateral_error = target_dx * right_x + target_dy * right_y;
  const double vertical_error = telemetry.z - obs_approach_target_z_;
  const double tolerance = std::max(0.0, config_.obs_approach_tolerance_m);
  return forward_progress >= obs_approach_distance_m_ - tolerance &&
         std::abs(lateral_error) <= tolerance &&
         std::abs(vertical_error) <= tolerance;
}

bool MissionController::obs_cross_is_ready(const Telemetry & telemetry) const
{
  const double horizontal_speed = std::hypot(telemetry.vx, telemetry.vy);
  return std::isfinite(horizontal_speed) && std::isfinite(telemetry.vz) &&
         std::abs(telemetry.obs_horizontal_error_m) <=
         std::max(0.0, config_.obs_cross_max_horizontal_error_m) &&
         std::abs(telemetry.obs_vertical_error_m) <=
         std::max(0.0, config_.obs_cross_max_vertical_error_m) &&
         horizontal_speed <= std::max(0.0, config_.obs_cross_max_horizontal_speed_m_s) &&
         std::abs(telemetry.vz) <= std::max(0.0, config_.obs_cross_max_vertical_speed_m_s);
}

void MissionController::update_obs_cross_visual_target(const Telemetry & telemetry)
{
  const double forward_x = std::cos(home_heading_);
  const double forward_y = std::sin(home_heading_);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double target_forward =
    obs_cross_target_x_ * forward_x + obs_cross_target_y_ * forward_y;
  const double start_lateral =
    obs_cross_start_x_ * right_x + obs_cross_start_y_ * right_y;
  const double current_lateral = telemetry.x * right_x + telemetry.y * right_y;
  const double desired_lateral = std::clamp(
    current_lateral + config_.alignment_gain * telemetry.obs_horizontal_error_m,
    start_lateral - std::max(0.0, config_.max_alignment_horizontal_step_m),
    start_lateral + std::max(0.0, config_.max_alignment_horizontal_step_m));
  obs_cross_target_x_ = target_forward * forward_x + desired_lateral * right_x;
  obs_cross_target_y_ = target_forward * forward_y + desired_lateral * right_y;

  const double vertical_limit = std::max(0.0, config_.max_alignment_vertical_step_m);
  const double min_z = std::max(
    home_z_ - config_.max_altitude_m, alignment_anchor_z_ - vertical_limit);
  const double max_z = std::min(home_z_ + 0.5, alignment_anchor_z_ + vertical_limit);
  obs_cross_target_z_ = std::clamp(
    telemetry.z + config_.alignment_gain * telemetry.obs_vertical_error_m,
    min_z, max_z);
}

void MissionController::update_obs_approach_visual_target(const Telemetry & telemetry)
{
  const double forward_x = std::cos(home_heading_);
  const double forward_y = std::sin(home_heading_);
  const double right_x = -forward_y;
  const double right_y = forward_x;
  const double target_forward =
    obs_approach_target_x_ * forward_x + obs_approach_target_y_ * forward_y;
  const double start_lateral =
    obs_approach_start_x_ * right_x + obs_approach_start_y_ * right_y;
  const double current_lateral = telemetry.x * right_x + telemetry.y * right_y;
  const double desired_lateral = std::clamp(
    current_lateral + config_.alignment_gain * telemetry.obs_horizontal_error_m,
    start_lateral - std::max(0.0, config_.max_alignment_horizontal_step_m),
    start_lateral + std::max(0.0, config_.max_alignment_horizontal_step_m));
  obs_approach_target_x_ = target_forward * forward_x + desired_lateral * right_x;
  obs_approach_target_y_ = target_forward * forward_y + desired_lateral * right_y;

  const double vertical_limit = std::max(0.0, config_.max_alignment_vertical_step_m);
  const double min_z = std::max(
    home_z_ - config_.max_altitude_m, alignment_anchor_z_ - vertical_limit);
  const double max_z = std::min(home_z_ + 0.5, alignment_anchor_z_ + vertical_limit);
  obs_approach_target_z_ = std::clamp(
    telemetry.z + config_.alignment_gain * telemetry.obs_vertical_error_m,
    min_z, max_z);
}

bool MissionController::flight_boundary_exceeded(const Telemetry & telemetry) const
{
  if (!home_captured_) {
    return false;
  }
  const double dx = telemetry.x - home_x_;
  const double dy = telemetry.y - home_y_;
  const double horizontal_distance = std::hypot(dx, dy);
  const double altitude = home_z_ - telemetry.z;
  return horizontal_distance > config_.max_horizontal_distance_m ||
         altitude > config_.max_altitude_m || altitude < -0.5;
}

bool MissionController::obs_guidance_is_fresh(const Telemetry & telemetry) const
{
  return telemetry.obs_guidance_valid && telemetry.obs_guidance_age_s >= 0.0 &&
         telemetry.obs_guidance_age_s <= config_.obs_guidance_timeout_s &&
         std::isfinite(telemetry.obs_horizontal_error_m) &&
         std::isfinite(telemetry.obs_vertical_error_m) &&
         std::isfinite(telemetry.obs_forward_distance_m) &&
         telemetry.obs_forward_distance_m >= 0.0;
}

bool MissionController::landed_is_fresh(const Telemetry & telemetry) const
{
  return std::isfinite(telemetry.landed_age_s) && telemetry.landed_age_s >= 0.0 &&
         telemetry.landed_age_s <= std::max(0.0, config_.landed_timeout_s);
}

bool MissionController::phase_timed_out(const double now_s) const
{
  return now_s - phase_started_s_ > config_.phase_timeout_s;
}

bool MissionController::state_requires_offboard() const
{
  return state_ == MissionState::Takeoff || state_ == MissionState::Hover ||
         state_ == MissionState::ObsSearchHold ||
         state_ == MissionState::ObsAlign || state_ == MissionState::ObsApproach ||
         state_ == MissionState::Forward ||
         state_ == MissionState::ObsCross || state_ == MissionState::Return ||
         state_ == MissionState::SoftDescent;
}

bool MissionController::state_requires_armed() const
{
  return state_requires_offboard();
}

bool MissionController::ground_preflight_is_healthy(const Telemetry & telemetry) const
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

bool MissionController::obs_preflight_drift_is_stable(const Telemetry & telemetry) const
{
  return std::sqrt(
    std::pow(telemetry.x - preflight_anchor_x_, 2) +
    std::pow(telemetry.y - preflight_anchor_y_, 2) +
    std::pow(telemetry.z - preflight_anchor_z_, 2)) <= config_.preflight_max_drift_m;
}

void MissionController::begin_obs_alignment(
  const Telemetry & telemetry, const double now_s)
{
  alignment_anchor_x_ = telemetry.x;
  alignment_anchor_y_ = telemetry.y;
  alignment_anchor_z_ = telemetry.z;
  alignment_target_x_ = alignment_anchor_x_;
  alignment_target_y_ = alignment_anchor_y_;
  alignment_target_z_ = alignment_anchor_z_;
  alignment_centered_ = false;
  transition(MissionState::ObsAlign, now_s);
}

void MissionController::begin_soft_descent(
  const Telemetry & telemetry, const double now_s, const double target_x,
  const double target_y)
{
  soft_descent_x_ = target_x;
  soft_descent_y_ = target_y;
  soft_descent_start_z_ = telemetry.z;
  soft_descent_target_z_ = telemetry.z;
  soft_descent_handoff_z_ = home_z_ - std::max(0.0, config_.land_handoff_height_m);
  transition(MissionState::SoftDescent, now_s);
}

void MissionController::reset_preflight_stability()
{
  preflight_stability_started_ = false;
  preflight_stable_since_s_ = 0.0;
}

void MissionController::capture_home(const Telemetry & telemetry)
{
  home_x_ = telemetry.x;
  home_y_ = telemetry.y;
  home_z_ = telemetry.z;
  home_heading_ = telemetry.heading;
  home_captured_ = true;
}

void MissionController::transition(const MissionState next, const double now_s)
{
  state_ = next;
  phase_started_s_ = now_s;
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
      output.target_z = flight_z;
      break;
    case MissionState::ObsSearchHold:
      output.publish_setpoint = true;
      output.target_z = obs_search_hold_z_;
      break;
    case MissionState::ObsAlign:
      output.publish_setpoint = true;
      output.target_x = alignment_target_x_;
      output.target_y = alignment_target_y_;
      output.target_z = alignment_target_z_;
      break;
    case MissionState::ObsApproach:
      output.publish_setpoint = true;
      output.target_x = obs_approach_target_x_;
      output.target_y = obs_approach_target_y_;
      output.target_z = obs_approach_target_z_;
      break;
    case MissionState::ObsCross:
      output.publish_setpoint = true;
      output.target_x = obs_cross_target_x_;
      output.target_y = obs_cross_target_y_;
      output.target_z = obs_cross_target_z_;
      break;
    case MissionState::SoftDescent:
      output.publish_setpoint = true;
      output.target_x = soft_descent_x_;
      output.target_y = soft_descent_y_;
      output.target_z = soft_descent_target_z_;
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
  reason_ = reason;
  transition(telemetry.armed ? MissionState::AbortLanding : MissionState::Aborted, now_s);
  return output_for_state();
}

}  // namespace uav_controller
