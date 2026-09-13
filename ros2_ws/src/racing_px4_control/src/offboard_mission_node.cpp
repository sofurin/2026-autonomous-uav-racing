#include "racing_px4_control/trial_gate_geometry.hpp"
#include "racing_px4_control/remembered_aperture.hpp"
#include <sensor_msgs/msg/camera_info.hpp>
#include "racing_px4_control/first_gate_approach.hpp"
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <racing_interfaces/msg/unified_passage_shadow.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>
#include <future>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <chrono>
#include <racing_planning/canonical_content_id.hpp>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "racing_px4_control/mission_controller.hpp"
#include "racing_px4_control/planner_frame_adapter.hpp"
#include "racing_px4_control/source_frame_queue.hpp"

namespace racing_px4_control
{

class OffboardMissionNode : public rclcpp::Node
{
public:
  OffboardMissionNode()
  : Node("offboard_mission")
  {
    MissionConfig config{};
    config.allow_mission_start = declare_parameter("allow_mission_start", false);
    config.allow_arming_command = declare_parameter("allow_arming_command", false);
    config.takeoff_altitude_m = declare_parameter("takeoff_altitude_m", 1.0);
    config.forward_distance_m = declare_parameter("forward_distance_m", 1.0);
    config.hover_duration_s = declare_parameter("hover_duration_s", 5.0);
    config.warmup_duration_s = declare_parameter("warmup_duration_s", 1.0);
    config.preflight_stable_s = declare_parameter("preflight_stable_s", 2.0);
    config.preflight_max_speed_m_s = declare_parameter("preflight_max_speed_m_s", 0.15);
    config.preflight_max_drift_m = declare_parameter("preflight_max_drift_m", 0.15);
    config.position_timeout_s = declare_parameter("position_timeout_s", 1.0);
    config.phase_timeout_s = declare_parameter("phase_timeout_s", 20.0);
    config.target_tolerance_m = declare_parameter("target_tolerance_m", 0.25);
    config.max_altitude_m = declare_parameter("max_altitude_m", 2.0);
    config.max_horizontal_distance_m =
      declare_parameter("max_horizontal_distance_m", 3.0);
    config.arena_polygon = parse_arena_polygon(
      declare_parameter("arena_polygon_forward_right_m", std::string{}));
    config.enable_gate_alignment = declare_parameter("enable_gate_alignment", false);
    config.enable_gate_crossing = declare_parameter("enable_gate_crossing", false);
    config.enable_planner_gate_sequence = declare_parameter("enable_planner_gate_sequence", false);
    const bool legacy_planner_trial = declare_parameter("enable_planner_three_gate", false);
    config.enable_planner_three_gate = legacy_planner_trial || config.enable_planner_gate_sequence;
    config.planner_continuous_handoff = declare_parameter("planner_continuous_handoff",false);
    config.planner_remembered_handoff = declare_parameter("planner_remembered_handoff",false);
    config.planner_candidate_approach = declare_parameter("planner_candidate_approach",false);
    config.next_gate_search_hint = declare_parameter("next_gate_search_hint", false);
    config.next_gate_hint_vertical_rate_m_s = declare_parameter("next_gate_hint_vertical_rate_m_s", .30);
    config.planner_handoff_clearance_m = declare_parameter("planner_handoff_clearance_m",.30);
    config.planner_policy.post_distance_m = declare_parameter("planner_stopping_clearance_m",.50);
    config.planner_policy.maximum_speed_m_s = declare_parameter("planner_max_speed_m_s",.65);
    config.planner_policy.maximum_acceleration_m_s2 = declare_parameter("planner_max_acceleration_m_s2",.60);
    config.planner_policy.tracking_allowance_m = declare_parameter("planner_tracking_allowance_m",.08);
    config.planner_policy.aperture_body_envelope=declare_parameter("planner_aperture_body_envelope",false);
    config.planner_policy.body_attitude_error_rad=declare_parameter("planner_body_attitude_error_rad",-1.);
    config.planner_policy.gate_half_thickness_m=declare_parameter("planner_gate_half_thickness_m",-1.);
    const auto body_size=declare_parameter<std::vector<double>>("planner_body_dimensions_m",{.4,.4,.2});
    const auto body_offset=declare_parameter<std::vector<double>>("planner_body_center_offset_m",{0.,0.,0.});
    if(body_size.size()!=3 || body_offset.size()!=3)throw std::invalid_argument("body dimensions/offset require three elements");
    std::copy(body_size.begin(),body_size.end(),config.planner_policy.body_dimensions_m.begin());
    std::copy(body_offset.begin(),body_offset.end(),config.planner_policy.body_center_offset_m.begin());
    config.planner_policy.tracking_full_speed_fraction = declare_parameter("planner_tracking_full_speed_fraction",.375);
    config.planner_policy.tracking_hold_fraction = declare_parameter("planner_tracking_hold_fraction",.75);
    config.planner_policy.cross_track_feedback = declare_parameter("planner_cross_track_feedback",false);
    // Route choice and geometry admission are separate. Enabling the region
    // planner alone cannot turn nominal shadow geometry into execution authority.
    config.planner_policy.independent_aperture=declare_parameter("planner_independent_aperture",false);
    independent_aperture_=config.planner_policy.independent_aperture;
    const bool admitted_aperture_model=declare_parameter("planner_aperture_geometry_verified",false);
    config.planner_policy.geometry_verified=config.planner_policy.independent_aperture && admitted_aperture_model;
    remembered_aperture_enabled_=declare_parameter("planner_remembered_aperture_enabled",false);
    config.planner_joint_execution=declare_parameter("planner_joint_execution",false);
    joint_execution_enabled_=config.planner_joint_execution;
    if(joint_execution_enabled_ && !remembered_aperture_enabled_)
      throw std::invalid_argument("joint execution requires explicit aperture temporal coverage");
    remembered_aperture_errors_.center_m=declare_parameter("planner_remembered_center_error_m",-1.);
    remembered_aperture_errors_.normal_rad=declare_parameter("planner_remembered_normal_error_rad",-1.);
    remembered_aperture_errors_.in_plane_rad=declare_parameter("planner_remembered_in_plane_error_rad",-1.);
    remembered_aperture_horizon_s_=declare_parameter("planner_remembered_error_horizon_s",-1.);
    if(remembered_aperture_enabled_) {
      if(!config.planner_policy.geometry_verified || !std::isfinite(remembered_aperture_horizon_s_) ||
          remembered_aperture_horizon_s_<=0. || remembered_aperture_horizon_s_>30.)
        throw std::invalid_argument("remembered aperture requires verified independent geometry and explicit error horizon");
      for(double bound:{remembered_aperture_errors_.center_m,remembered_aperture_errors_.normal_rad,
          remembered_aperture_errors_.in_plane_rad})
        if(!std::isfinite(bound) || bound<0. || bound>.3)
          throw std::invalid_argument("remembered aperture requires explicit bounded temporal pose errors");
    }
    config.planner_policy.aperture_slab_half_depth_m=declare_parameter("planner_aperture_slab_half_depth_m",.25);
    config.planner_policy.allow_controller_aligned_trial =
      declare_parameter("planner_controller_aligned_trial",false);
    if (explicit_planner_route(config.planner_policy) && !config.enable_planner_three_gate)
      throw std::invalid_argument("explicit planner route requires three-gate planner mode");
    if (config.enable_planner_three_gate) {
      const auto t=declare_parameter("planner_camera_translation_imu",std::vector<double>{.061641473439,.035563242774,-.007424960323});
      const auto q=declare_parameter("planner_camera_rotation_imu_xyzw",std::vector<double>{-.503052412427,.499995823483,-.496056850802,.500869291954});
      if(t.size()!=3 || q.size()!=4) throw std::invalid_argument("invalid planner camera calibration");
      planner_frame_=std::make_unique<PlannerFrameAdapter>(Eigen::Vector3d(t.data()),Eigen::Quaterniond(q[3],q[0],q[1],q[2]));
    }
    const double planner_camera_offset = declare_parameter("planner_camera_to_imu_offset_s", 0.03162736502654512);
    config.gate_search_hold_mode = declare_parameter("gate_search_hold_mode", false);
    config.smooth_first_gate_capture = declare_parameter("smooth_first_gate_capture", false);
    config.planner_first_gate_handoff = declare_parameter("planner_first_gate_handoff", false);
    config.planner_first_gate_approach = declare_parameter("planner_first_gate_approach", false);
    const auto gate_count = declare_parameter<int64_t>("gate_count", 1);
    if (gate_count < 1) {
      throw std::invalid_argument("gate_count must be at least one");
    }
    config.gate_count = static_cast<std::size_t>(gate_count);
    if(config.enable_planner_gate_sequence && gate_count<=64)
      config.planner_policy.maximum_gate_count=static_cast<std::uint32_t>(gate_count);
    config.task_sequence = parse_gate_task_sequence(
      declare_parameter("task_sequence", std::string{}));
    config.inter_gate_settle_s = declare_parameter("inter_gate_settle_s", 0.5);
    config.post_gate_forward_acquire_s = declare_parameter(
      "post_gate_forward_acquire_s", 1.5);
    config.post_gate_forward_continue_m = declare_parameter(
      "post_gate_forward_continue_m", 0.0);
    config.post_gate_local_search_amplitude_rad = declare_parameter(
      "post_gate_local_search_amplitude_rad", 0.25);
    config.second_gate_lateral_search_half_span_m = declare_parameter(
      "second_gate_lateral_search_half_span_m", 0.0);
    config.second_gate_lateral_search_speed_m_s = declare_parameter(
      "second_gate_lateral_search_speed_m_s", 0.1);
    config.second_gate_lateral_search_delay_s = declare_parameter(
      "second_gate_lateral_search_delay_s", 3.0);
    config.gate_search_min_altitude_m = declare_parameter(
      "gate_search_min_altitude_m", 0.30);
    config.gate_search_timeout_s = declare_parameter("gate_search_timeout_s", 8.0);
    config.gate_search_full_rotation = declare_parameter(
      "gate_search_full_rotation", false);
    config.completed_gate_exclusion_radius_m = declare_parameter(
      "completed_gate_exclusion_radius_m", 0.0);
    config.active_gate_lock_radius_m = declare_parameter(
      "active_gate_lock_radius_m", 0.8);
    config.gate_search_yaw_amplitude_rad = declare_parameter(
      "gate_search_yaw_amplitude_rad", 1.5707963267948966);
    config.gate_search_yaw_rate_rad_s = declare_parameter(
      "gate_search_yaw_rate_rad_s", 0.35);
    config.gate_search_vertical_min_altitude_m = declare_parameter(
      "gate_search_vertical_min_altitude_m", 0.0);
    config.gate_search_vertical_rate_m_s = declare_parameter(
      "gate_search_vertical_rate_m_s", 0.0);
    config.gate_search_align_vertical_band_m = declare_parameter(
      "gate_search_align_vertical_band_m", 0.35);
    config.gate_search_vertical_step_m = declare_parameter(
      "gate_search_vertical_step_m", 0.10);
    config.gate_acquire_hold_s = declare_parameter("gate_acquire_hold_s", 0.0);
    config.gate_acquire_dropout_grace_s =
      declare_parameter("gate_acquire_dropout_grace_s", 0.15);
    config.gate_acquire_evidence_window_s = declare_parameter(
      "gate_acquire_evidence_window_s", 0.0);
    const auto gate_acquire_min_observations = declare_parameter<int64_t>(
      "gate_acquire_min_observations", 0);
    if (gate_acquire_min_observations < 0) {
      throw std::invalid_argument("gate_acquire_min_observations cannot be negative");
    }
    config.gate_acquire_min_observations =
      static_cast<std::size_t>(gate_acquire_min_observations);
    config.gate_acquire_max_center_drift_m = declare_parameter(
      "gate_acquire_max_center_drift_m", 0.0);
    config.gate_alignment_reacquire_timeout_s = declare_parameter(
      "gate_alignment_reacquire_timeout_s", 0.0);
    config.gate_reacquire_vertical_half_span_m = declare_parameter(
      "gate_reacquire_vertical_half_span_m", 0.25);
    config.vio_search_slowdown_ratio = declare_parameter(
      "vio_search_slowdown_ratio", 0.5);
    config.vio_search_hold_ratio = declare_parameter(
      "vio_search_hold_ratio", 0.8);
    config.vio_prediction_error_timeout_s = declare_parameter(
      "vio_prediction_error_timeout_s", 0.5);
    config.gate_guidance_timeout_s = declare_parameter("gate_guidance_timeout_s", 0.5);
    config.enable_per_gate_heading = declare_parameter("enable_per_gate_heading", false);
    config.hold_takeoff_yaw = declare_parameter("hold_takeoff_yaw", false);
    config.enable_three_plus_three = declare_parameter("enable_three_plus_three", false);
    config.row_shift_right_m = declare_parameter("row_shift_right_m", 2.1);
    config.row_shift_speed_m_s = declare_parameter("row_shift_speed_m_s", 0.40);
    config.row_turn_yaw_rate_rad_s = declare_parameter("row_turn_yaw_rate_rad_s", 0.50);
    config.enable_compact_u_turn = declare_parameter("enable_compact_u_turn", false);
    config.row_u_turn_standoff_m = declare_parameter("row_u_turn_standoff_m", 1.2);
    config.row_u_turn_bulge_m = declare_parameter("row_u_turn_bulge_m", 0.45);
    config.row_u_turn_max_forward_m = declare_parameter("row_u_turn_max_forward_m", 1.6);
    config.row_u_turn_speed_m_s = declare_parameter("row_u_turn_speed_m_s", 0.65);
    config.row_u_turn_acceleration_m_s2 = declare_parameter("row_u_turn_acceleration_m_s2", 0.60);
    config.row_gate_extra_clearance_m = declare_parameter("row_gate_extra_clearance_m", 0.30);
    config.row_max_position_variance_m2 = declare_parameter("row_max_position_variance_m2", 0.04);
    config.row_max_tracking_error_m = declare_parameter("row_max_tracking_error_m", 0.35);
    config.row_cross_max_speed_m_s = declare_parameter("row_cross_max_speed_m_s", 0.90);
    config.row_cross_max_acceleration_m_s2 = declare_parameter(
      "row_cross_max_acceleration_m_s2", 0.60);
    config.enable_gate_normal_path = declare_parameter("enable_gate_normal_path", true);
    config.gate_normal_timeout_s = declare_parameter("gate_normal_timeout_s", 0.5);
    config.max_gate_heading_step_rad = declare_parameter(
      "max_gate_heading_step_rad", 0.35);
    config.initial_alignment_guidance_dropout_grace_s = declare_parameter(
      "initial_alignment_guidance_dropout_grace_s", 0.0);
    config.post_approach_guidance_dropout_grace_s = declare_parameter(
      "post_approach_guidance_dropout_grace_s", 0.5);
    config.alignment_centered_dropout_grace_s = declare_parameter(
      "alignment_centered_dropout_grace_s", 0.2);
    config.alignment_evidence_window_s = declare_parameter(
      "alignment_evidence_window_s", 0.0);
    const auto alignment_evidence_min_observations = declare_parameter<int64_t>(
      "alignment_evidence_min_observations", 0);
    if (alignment_evidence_min_observations < 0) {
      throw std::invalid_argument("alignment_evidence_min_observations cannot be negative");
    }
    config.alignment_evidence_min_observations =
      static_cast<std::size_t>(alignment_evidence_min_observations);
    config.alignment_evidence_max_horizontal_error_m = declare_parameter(
      "alignment_evidence_max_horizontal_error_m", 0.30);
    config.alignment_evidence_max_vertical_error_m = declare_parameter(
      "alignment_evidence_max_vertical_error_m", 0.12);
    config.alignment_gain = declare_parameter("alignment_gain", 0.7);
    config.gate_approach_standoff_m = declare_parameter(
      "gate_approach_standoff_m", 1.0);
    config.gate_approach_tolerance_m = declare_parameter(
      "gate_approach_tolerance_m", 0.10);
    config.max_alignment_horizontal_step_m = declare_parameter(
      "max_alignment_horizontal_step_m", 0.25);
    config.max_alignment_horizontal_target_speed_m_s = declare_parameter(
      "max_alignment_horizontal_target_speed_m_s", 0.15);
    config.max_alignment_vertical_target_speed_m_s = declare_parameter(
      "max_alignment_vertical_target_speed_m_s", 0.10);
    config.gate_cross_clearance_m = declare_parameter("gate_cross_clearance_m", 0.50);
    config.gate_cross_max_distance_m = declare_parameter("gate_cross_max_distance_m", 2.20);
    config.gate_cross_tolerance_m = declare_parameter("gate_cross_tolerance_m", 0.10);
    config.gate_cross_max_horizontal_error_m = declare_parameter(
      "gate_cross_max_horizontal_error_m", 0.20);
    config.gate_cross_max_vertical_error_m = declare_parameter(
      "gate_cross_max_vertical_error_m", 0.08);
    config.gate_cross_max_horizontal_speed_m_s = declare_parameter(
      "gate_cross_max_horizontal_speed_m_s", 0.15);
    config.gate_cross_max_vertical_speed_m_s = declare_parameter(
      "gate_cross_max_vertical_speed_m_s", 0.10);
    config.gate_cross_visual_servo_min_distance_m = declare_parameter(
      "gate_cross_visual_servo_min_distance_m", 0.65);
    config.enable_continuous_gate_trajectory = declare_parameter(
      "enable_continuous_gate_trajectory", false);
    config.gate_trajectory_nominal_speed_m_s = declare_parameter(
      "gate_trajectory_nominal_speed_m_s", 1.0);
    config.gate_trajectory_crossing_speed_m_s = declare_parameter(
      "gate_trajectory_crossing_speed_m_s", 0.4);
    config.gate_trajectory_min_segment_s = declare_parameter(
      "gate_trajectory_min_segment_s", 0.5);
    config.gate_trajectory_max_speed_m_s = declare_parameter(
      "gate_trajectory_max_speed_m_s", 1.0);
    config.gate_trajectory_max_acceleration_m_s2 = declare_parameter(
      "gate_trajectory_max_acceleration_m_s2", 1.5);
    config.vio_trajectory_slowdown_ratio = declare_parameter(
      "vio_trajectory_slowdown_ratio", 0.5);
    config.vio_trajectory_hold_ratio = declare_parameter(
      "vio_trajectory_hold_ratio", 0.8);
    config.vio_trajectory_min_speed_scale = declare_parameter(
      "vio_trajectory_min_speed_scale", 0.25);
    config.max_alignment_vertical_step_m = declare_parameter(
      "max_alignment_vertical_step_m", 0.35);
    config.alignment_hold_s = declare_parameter("alignment_hold_s", 2.0);
    config.planned_descent_rate_m_s = declare_parameter("planned_descent_rate_m_s", 0.15);
    config.land_handoff_height_m = declare_parameter("land_handoff_height_m", 0.10);
    config.use_landing_target = declare_parameter("use_landing_target", false);
    config.landing_forward_offset_m = declare_parameter(
      "landing_forward_offset_m", 0.0);
    config.landing_right_offset_m = declare_parameter(
      "landing_right_offset_m", 0.0);
    auto_start_ = declare_parameter("auto_start", false);
    command_retry_s_ = declare_parameter("command_retry_s", 1.0);
    health_timeout_s_ = declare_parameter("health_timeout_s", 1.5);
    const auto operator_land_aux_index =
      declare_parameter<int64_t>("operator_land_aux_index", 1);
    const auto operator_land_trigger_below =
      declare_parameter("operator_land_trigger_below", -0.5);
    const auto operator_land_reset_above =
      declare_parameter("operator_land_reset_above", 0.5);
    if (operator_land_aux_index < 1 || operator_land_aux_index > 6)
    {
      throw std::invalid_argument("operator_land_aux_index must be in [1, 6]");
    }
    operator_land_aux_index_ = static_cast<std::size_t>(operator_land_aux_index - 1);
    operator_land_switch_ = std::make_unique<RcLandingSwitch>(
      operator_land_trigger_below, operator_land_reset_above);
    const auto local_position_topic = declare_parameter(
      "local_position_topic", std::string{"/fmu/out/vehicle_local_position_v1"});
    const auto vehicle_status_topic = declare_parameter(
      "vehicle_status_topic", std::string{"/fmu/out/vehicle_status_v1"});
    const auto estimator_status_topic = declare_parameter(
      "estimator_status_topic", std::string{"/fmu/out/estimator_status_flags"});
    const auto vio_sanity_topic = declare_parameter(
      "vio_sanity_topic", std::string{"/uav/vio_sanity_ok"});
    const auto vio_prediction_error_ratio_topic = declare_parameter(
      "vio_prediction_error_ratio_topic",
      std::string{"/uav/vio_prediction_error_ratio"});
    const auto land_detected_topic = declare_parameter(
      "land_detected_topic", std::string{"/fmu/out/vehicle_land_detected"});
    const auto manual_control_topic = declare_parameter(
      "manual_control_topic", std::string{"/fmu/out/manual_control_setpoint"});
    const auto gate_guidance_topic = declare_parameter(
      "gate_guidance_topic", std::string{"/perception/square_gate/guidance_error"});
    const auto gate_guidance_valid_topic = declare_parameter(
      "gate_guidance_valid_topic", std::string{"/perception/square_gate/guidance_valid"});
    const auto gate_centered_topic = declare_parameter(
      "gate_centered_topic", std::string{"/perception/square_gate/centered"});
    const auto gate_shape_topic = declare_parameter(
      "gate_shape_topic", std::string{"/perception/square_gate/shape"});
    const auto gate_normal_topic = declare_parameter(
      "gate_normal_topic", std::string{"/perception/square_gate/normal"});
    const auto expected_gate_shape_topic = declare_parameter(
      "expected_gate_shape_topic", std::string{"/offboard_mission/expected_gate_shape"});
    const auto target_epoch_topic = declare_parameter(
      "target_epoch_topic", std::string{"/offboard_mission/target_epoch"});
    mission_ = std::make_unique<MissionController>(config);

    const auto input_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    local_position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      local_position_topic, input_qos,
      [this](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
        telemetry_.position_valid = msg->xy_valid && msg->z_valid &&
        std::isfinite(msg->x) && std::isfinite(msg->y) && std::isfinite(msg->z) &&
        std::isfinite(msg->heading);
        telemetry_.x = msg->x;
        telemetry_.y = msg->y;
        telemetry_.z = msg->z;
        telemetry_.heading = msg->heading;
        telemetry_.vx = msg->vx;
        telemetry_.vy = msg->vy;
        telemetry_.vz = msg->vz;
        telemetry_.velocity_valid = msg->v_xy_valid && msg->v_z_valid &&
        std::isfinite(msg->vx) && std::isfinite(msg->vy) && std::isfinite(msg->vz);
        telemetry_.heading_good_for_control = msg->heading_good_for_control;
        telemetry_.dead_reckoning = msg->dead_reckoning;
        if (planner_frame_) {
          const std::array<uint8_t,5> counters{msg->xy_reset_counter,msg->z_reset_counter,
            msg->vxy_reset_counter,msg->vz_reset_counter,msg->heading_reset_counter};
          if (planner_frame_resets_ && *planner_frame_resets_!=counters) {
            planner_frame_->clear();first_gate_pending_view_.reset();first_gate_view_frames_.clear();
            mission_->set_planner_observation(std::nullopt);
            mission_->invalidate_next_gate_hint(now().seconds());
          }
          planner_frame_resets_=counters;
          if (telemetry_.position_valid && msg->heading_good_for_control && !msg->dead_reckoning)
            planner_frame_->add_local({static_cast<double>(msg->timestamp_sample)*1e-6,
              {msg->x,msg->y,msg->z},msg->heading});
          else { planner_frame_->clear();first_gate_pending_view_.reset();first_gate_view_frames_.clear();
            mission_->set_planner_observation(std::nullopt);
            mission_->invalidate_next_gate_hint(now().seconds()); }
        }
        reset_counters_ = EstimatorResetCounters{
          msg->xy_reset_counter, msg->z_reset_counter,
          msg->vxy_reset_counter, msg->vz_reset_counter,
          msg->heading_reset_counter};
        relocalization_tracker_.update(
          reset_counters_, telemetry_.armed && !telemetry_.landed);
        last_position_rx_ = now();
        position_received_ = true;
        drain_forward_gate_frames();
      });
    vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      vehicle_status_topic, input_qos,
      [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
        telemetry_.armed = msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        telemetry_.offboard =
        msg->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        telemetry_.preflight_checks_pass = msg->pre_flight_checks_pass;
        telemetry_.failsafe = msg->failsafe;
        last_vehicle_status_rx_ = now();
        vehicle_status_received_ = true;
      });
    estimator_status_sub_ = create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
      estimator_status_topic, input_qos,
      [this](const px4_msgs::msg::EstimatorStatusFlags::SharedPtr msg) {
        telemetry_.estimator_healthy = msg->cs_ev_pos && msg->cs_ev_hgt &&
        !msg->reject_hor_pos && !msg->reject_ver_pos &&
        !msg->cs_inertial_dead_reckoning;
        last_estimator_status_rx_ = now();
        estimator_status_received_ = true;
      });
    vio_sanity_sub_ = create_subscription<std_msgs::msg::Bool>(
      vio_sanity_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        telemetry_.vio_sanity_ok = msg->data;
        last_vio_sanity_rx_ = now();
        vio_sanity_received_ = true;
      });
    vio_prediction_error_ratio_sub_ = create_subscription<std_msgs::msg::Float64>(
      vio_prediction_error_ratio_topic, rclcpp::QoS(10).best_effort(),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        telemetry_.vio_prediction_error_ratio = msg->data;
        last_vio_prediction_error_rx_ = now();
        vio_prediction_error_received_ = true;
      });
    if (config.enable_three_plus_three || config.enable_planner_three_gate) {
      const auto row_vio_odometry_topic = declare_parameter(
        "row_vio_odometry_topic", std::string{"/ov_msckf/odomimu"});
      row_vio_odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        row_vio_odometry_topic, rclcpp::QoS(1).best_effort(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U) {
            telemetry_.vio_position_variance_m2 = std::numeric_limits<double>::quiet_NaN();
            return;
          }
          const auto & cov = msg->pose.covariance;
          const bool valid = std::isfinite(cov[0]) && cov[0] > 0.0 &&
            std::isfinite(cov[7]) && cov[7] > 0.0 &&
            std::isfinite(cov[14]) && cov[14] > 0.0;
          telemetry_.vio_position_variance_m2 = valid ?
            std::max({cov[0], cov[7], cov[14]}) : std::numeric_limits<double>::quiet_NaN();
          last_row_vio_stamp_ = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type());
          if (planner_frame_) {
            const auto & p=msg->pose.pose.position;const auto & q=msg->pose.pose.orientation;
            planner_frame_->add_vio({last_row_vio_stamp_.seconds(),{p.x,p.y,p.z},
              Eigen::Quaterniond(q.w,q.x,q.y,q.z)});
          }
        });
    }
    land_detected_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
      land_detected_topic, input_qos,
      [this](const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
        telemetry_.landed = msg->landed;
      });
    manual_control_sub_ = create_subscription<px4_msgs::msg::ManualControlSetpoint>(
      manual_control_topic, input_qos,
      [this](const px4_msgs::msg::ManualControlSetpoint::SharedPtr msg) {
        const double auxiliary_values[] = {
          msg->aux1, msg->aux2, msg->aux3, msg->aux4, msg->aux5, msg->aux6};
        const bool signal_valid = msg->valid &&
          msg->data_source == px4_msgs::msg::ManualControlSetpoint::SOURCE_RC;
        if (operator_land_switch_->update(
            auxiliary_values[operator_land_aux_index_], signal_valid,
            telemetry_.armed && !telemetry_.landed))
        {
          operator_land_pending_ = true;
          RCLCPP_WARN(
            get_logger(),
            "RC AUX%zu requested controlled landing",
            operator_land_aux_index_ + 1U);
        }
      });
    gate_guidance_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
      gate_guidance_topic, 10,
      [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        if(independent_aperture_)return; // Geometry and guidance come from one typed physical observation.
        if (!std::isfinite(msg->vector.x) || !std::isfinite(msg->vector.y) ||
          !std::isfinite(msg->vector.z) || msg->vector.z < 0.0)
        {
          telemetry_.gate_guidance_valid = false;
          return;
        }
        const auto received = now();
        telemetry_.gate_horizontal_error_m = msg->vector.x;
        telemetry_.gate_vertical_error_m = msg->vector.y;
        telemetry_.gate_forward_distance_m = msg->vector.z;
        last_gate_guidance_rx_ = received;
        gate_guidance_received_ = true;
        ++telemetry_.gate_guidance_observation_sequence;
        const GateShape expected_shape = mission_->expected_gate_shape();
        telemetry_.gate_guidance_observation_shape =
          expected_shape == GateShape::Unknown ?
          telemetry_.gate_shape : expected_shape;
        auto view=telemetry_;
        view.position_age_s=position_received_ ? (received-last_position_rx_).seconds() :
          std::numeric_limits<double>::infinity();
        if(msg->header.stamp.nanosec<1000000000U)
          mission_->observe_next_gate_hint(static_cast<double>(msg->header.stamp.sec)+
            1e-9*msg->header.stamp.nanosec,received.seconds(),view);
      });
    gate_guidance_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      gate_guidance_valid_topic, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if(independent_aperture_)return;
        telemetry_.gate_guidance_valid = msg->data;
      });
    gate_centered_sub_ = create_subscription<std_msgs::msg::Bool>(
      gate_centered_topic, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if(independent_aperture_)return;
        telemetry_.gate_centered = msg->data;
      });
    gate_shape_sub_ = create_subscription<std_msgs::msg::String>(
      gate_shape_topic, 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if(independent_aperture_)return;
        try {
          telemetry_.gate_shape = gate_shape_from_string(msg->data);
        } catch (const std::invalid_argument &) {
          telemetry_.gate_shape = GateShape::Unknown;
        }
      });
    gate_normal_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
      gate_normal_topic, 10,
      [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        if(independent_aperture_)return;
        // Perception publishes the gate normal pointing back toward the camera
        // in optical coordinates (right, down, forward). Negate it to obtain
        // the passage direction in body FRD coordinates.
        const double forward = -msg->vector.z;
        const double right = -msg->vector.x;
        const double down = -msg->vector.y;
        const double magnitude = std::sqrt(
          forward * forward + right * right + down * down);
        telemetry_.gate_normal_valid =
          std::isfinite(magnitude) && magnitude > 1e-6 && forward > 0.0;
        if (telemetry_.gate_normal_valid) {
          telemetry_.gate_normal_forward = forward / magnitude;
          telemetry_.gate_normal_right = right / magnitude;
          telemetry_.gate_normal_down = down / magnitude;
          last_gate_normal_rx_ = now();
          gate_normal_received_ = true;
        }
      });

    offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", 10);
    trajectory_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", 10);
    vehicle_command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>(
      "~/state", rclcpp::QoS(1).transient_local());
    expected_gate_shape_pub_ = create_publisher<std_msgs::msg::String>(
      expected_gate_shape_topic, rclcpp::QoS(1).reliable().transient_local());
    target_epoch_pub_ = create_publisher<std_msgs::msg::UInt32>(
      target_epoch_topic, rclcpp::QoS(1).reliable().transient_local());
    completed_gate_count_pub_ = create_publisher<std_msgs::msg::UInt32>(
      "~/completed_gate_count", rclcpp::QoS(1).reliable().transient_local());
    target_memory_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "~/target_memory", rclcpp::QoS(10).reliable());
    relocalization_count_pub_ = create_publisher<std_msgs::msg::UInt32>(
      "~/relocalization_count", rclcpp::QoS(1).reliable().transient_local());
    reset_counters_pub_ = create_publisher<std_msgs::msg::UInt32MultiArray>(
      "~/reset_counters", rclcpp::QoS(1).reliable().transient_local());
    boundary_ok_pub_ = create_publisher<std_msgs::msg::Bool>(
      "~/boundary_ok", rclcpp::QoS(1).reliable().transient_local());
    mission_elapsed_pub_ = create_publisher<std_msgs::msg::Float64>(
      "~/mission_elapsed_s", rclcpp::QoS(1).reliable().transient_local());
    continuous_trajectory_active_pub_ = create_publisher<std_msgs::msg::Bool>(
      "~/continuous_trajectory_active", rclcpp::QoS(10).reliable());
    continuous_trajectory_speed_scale_pub_ = create_publisher<std_msgs::msg::Float64>(
      "~/continuous_trajectory_speed_scale", rclcpp::QoS(10).reliable());
    next_gate_hint_pub_=create_publisher<std_msgs::msg::Float64MultiArray>("~/next_gate_hint",10);
    planner_tracking_pub_=create_publisher<std_msgs::msg::Float64MultiArray>("~/planner_tracking",10);
    planner_active_pub_=create_publisher<std_msgs::msg::Bool>("~/planner_active",10);
    planner_status_pub_=create_publisher<std_msgs::msg::String>("~/planner_status",rclcpp::QoS(1).transient_local());
    if (independent_aperture_) {
      planner_attitude_sub_=create_subscription<px4_msgs::msg::VehicleAttitude>(
        "/fmu/out/vehicle_attitude",rclcpp::QoS(20).best_effort(),
        [this](px4_msgs::msg::VehicleAttitude::ConstSharedPtr m) {
          const auto generation=planner_frame_->generation();
          if(planner_attitude_reset_ && *planner_attitude_reset_!=m->quat_reset_counter)
            planner_frame_->clear();
          planner_attitude_reset_=m->quat_reset_counter;
          planner_frame_->add_attitude({static_cast<double>(m->timestamp_sample)*1e-6,
            Eigen::Quaterniond(m->q[0],m->q[1],m->q[2],m->q[3])});
          if(planner_frame_->generation()!=generation) {
            first_gate_pending_view_.reset();first_gate_view_frames_.clear();
            telemetry_.gate_guidance_valid=false;telemetry_.gate_normal_valid=false;
            mission_->set_planner_observation(std::nullopt);mission_->invalidate_next_gate_hint(seconds_now());
          }
          drain_forward_gate_frames();
        });
    }
    if (config.enable_planner_three_gate) {
      planner_sub_=create_subscription<racing_interfaces::msg::UnifiedPassageShadow>(
        "/planning/shadow/unified_passage_result",rclcpp::QoS(1).reliable(),
        [this,planner_camera_offset,planner_policy=config.planner_policy,first_gate_shape_check=config.planner_first_gate_handoff,independent_aperture=config.planner_policy.independent_aperture](racing_interfaces::msg::UnifiedPassageShadow::ConstSharedPtr m) {
          // Waiting publications do not erase a previous image: its source
          // age is checked at adoption. An invalid/new epoch cannot refresh it.
          if (m->status!=m->STATUS_CANDIDATE_BUILT) return;
          if(joint_execution_enabled_) {
            receive_joint_candidate(*m,planner_camera_offset,planner_policy);
            return;
          }
          first_gate_pending_view_.reset();
          if (m->header.frame_id!="global" || m->planned_gates.size()!=1 ||
            m->target_id!=m->planned_gates[0].track_id ||
            m->target_epoch!=mission_->target_epoch() || !std::isfinite(planner_camera_offset)) {
            mission_->set_planner_observation(std::nullopt); return;
          }
          const auto & g=m->planned_gates[0]; const auto & q=g.plane_pose.orientation;
          // The guidance event's shape is a task-routing label. The typed
          // perception result must independently identify the expected gate.
          if((independent_aperture || (first_gate_shape_check && m->target_epoch==0)) &&
            g.shape!=static_cast<std::uint8_t>(mission_->expected_gate_shape())) {
            mission_->set_planner_observation(std::nullopt);return;
          }
          const double q2=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
          if (!std::isfinite(q2) || std::abs(q2-1.)>1e-5) {
            mission_->set_planner_observation(std::nullopt); return;
          }
          PlannerObservation o;
          o.epoch=m->target_epoch;o.track_id=m->target_id;
          o.source_time_s=rclcpp::Time(m->header.stamp,get_clock()->get_clock_type()).seconds()+planner_camera_offset;
          const auto frame=independent_aperture ? planner_frame_->physical_at(o.source_time_s) : planner_frame_->at(o.source_time_s);
          if (!frame) {
            RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
              "Planner observation awaiting source-time transform");
            mission_->set_planner_observation(std::nullopt);return;
          }
          auto local=[&frame](const auto& p) {
            const auto v=frame->point(Eigen::Vector3d(p.x,p.y,p.z));
            return std::array<double,3>{v.x(),v.y(),v.z()};
          };
          o.complete_frame=g.complete_frame; o.error_region_checked=g.error_region_checked;
          o.error_region_nonempty=g.error_region_nonempty; o.center_error_m=g.center_error_m;
          o.normal_error_rad=g.normal_error_rad;o.in_plane_error_rad=g.in_plane_error_rad;
          const auto& budget=g.nominal_budget;
          o.opening_region_version=(g.complete_frame && g.source_mask==1)?g.opening_region_version:0;
          for(const auto& vertex:g.opening_region)o.opening_polygon.push_back(local(vertex));
          o.nominal_budget={budget.version,budget.body_width_m,budget.body_height_m,
            budget.tracking_error_m,budget.safety_margin_m};
          o.target=local(g.crossing_target);
          if((independent_aperture || (first_gate_shape_check && m->target_epoch==0)) && g.complete_frame)
            o.measured_center=local(g.plane_pose.position);
          const Eigen::Vector3d n=frame->rotation*(Eigen::Quaterniond(q.w,q.x,q.y,q.z)*Eigen::Vector3d::UnitZ());
          o.normal={n.x(),n.y(),n.z()};
          for(const auto & p:g.nominal_region) o.polygon.push_back(local(p));
          auto geometry_stamp=m->header.stamp;
          if(remembered_aperture_enabled_ && independent_aperture && !o.complete_frame) {
            if(auto joint=remembered_aperture_observation(*m,o,planner_camera_offset,planner_policy)) {
              // This is still the ORIGINAL full-source observation/time,
              // with additional error and a current selection restriction.
              // Repeated partial frames cannot refresh full confirmation.
              o=std::move(*joint);geometry_stamp=g.full_source.header.stamp;
            }
          }
          if(o.measured_center && m->target_epoch==0 && g.shape==1) {
            attach_first_gate_view(o,geometry_stamp);
            if(!o.minimum_view_standoff_m)
              first_gate_pending_view_=PendingFirstGateView{o,geometry_stamp,planner_frame_->generation()};
          }
          const auto& assessment=m->source_assessment;
          if(!o.complete_frame && g.shape==1 && (g.source_mask&2U) &&
            assessment.status==assessment.STATUS_CONDITIONAL_REGION &&
            assessment.region_candidate_count==1 && assessment.target_epoch==m->target_epoch &&
            assessment.source_frame_index==m->source_frame_index &&
            assessment.header.stamp==m->header.stamp) {
            auto view=telemetry_;
            view.position_age_s=position_received_ ? (now()-last_position_rx_).seconds() :
              std::numeric_limits<double>::infinity();
            mission_->observe_partial_approach(seconds_now(),o,view);
          }
          RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
            "Planner observation local=(%.3f, %.3f, %.3f), normal=(%.3f, %.3f, %.3f), age=%.3f",
            o.target[0], o.target[1], o.target[2], o.normal[0], o.normal[1], o.normal[2],
            seconds_now()-o.source_time_s);
          if(independent_aperture && o.complete_frame) {
            if(!anchor_first_gate_geometry(o)) {mission_->set_planner_observation(std::nullopt);return;}
            update_physical_guidance(o,g.shape);
          }
          mission_->set_planner_observation(std::move(o));
        });
    }

    if(config.planner_first_gate_approach) {
      first_gate_view_tracking_allowance_=config.planner_policy.tracking_allowance_m;
      gate_view_info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/realsense2_camera/depth/camera_info",rclcpp::QoS(1).best_effort(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
          gate_view_info_.reset();
          if(m->header.frame_id!="camera_depth_optical_frame" ||
             std::any_of(m->d.begin(),m->d.end(),[](double x){return !std::isfinite(x) || std::abs(x)>1e-9;}))return;
          GateViewIntrinsics k{static_cast<double>(m->width),static_cast<double>(m->height),m->k[0],m->k[4],m->k[2],m->k[5]};
          if(rectangle_view_standoff(k,1.,1.,Eigen::Matrix3d::Identity(),0.)) {
            gate_view_info_=k;
            retry_first_gate_view();
          }
        });
      first_gate_view_sub_=create_subscription<racing_interfaces::msg::GateDetectionArray>(
        "/perception/gates/detections",rclcpp::QoS(8).best_effort(),
        [this](racing_interfaces::msg::GateDetectionArray::ConstSharedPtr m) {
          if(mission_->target_epoch()!=0 || m->header.frame_id!="camera_depth_optical_frame" ||
            !m->is_full_frame || m->is_truncated)return;
          first_gate_view_frames_.push_back(m);
          while(first_gate_view_frames_.size()>16)first_gate_view_frames_.pop_front();
          retry_first_gate_view();
        });
    }
    if(config.planner_remembered_handoff) {
      forward_frame_queue_pub_=create_publisher<std_msgs::msg::UInt32MultiArray>(
        "~/forward_frame_queue",rclcpp::QoS(1).reliable().transient_local());
      const auto supplemental_topic=declare_parameter<std::string>("planner_supplemental_detections_topic","");
      if(supplemental_topic=="/perception/gates/detections")
        throw std::invalid_argument("supplemental preview must use a separate merged topic");
      const auto receive_forward=[this,planner_camera_offset,enabled=!supplemental_topic.empty()](
          racing_interfaces::msg::GateDetectionArray::ConstSharedPtr m,bool supplemental) {
          // Only circles have validated supplemental geometry. Other shapes keep
          // the original stream and incur no IR join delay or duplicate count.
          const bool use_supplement=enabled && mission_->next_gate_preview_shape()==GateShape::Circle;
          if(supplemental!=use_supplement)return;
          const double received=seconds_now();
          if(m->header.frame_id!="camera_depth_optical_frame" || !m->is_full_frame || m->is_truncated ||
            !(m->evaluated_shape_mask&(m->EVALUATED_RECTANGLE|m->EVALUATED_CIRCLE)) ||
            (m->status_flags&m->STATUS_FLAG_INSUFFICIENT_DEPTH) || m->header.stamp.nanosec>=1000000000U)
            return;
          const double source=static_cast<double>(m->header.stamp.sec)+1e-9*m->header.stamp.nanosec+planner_camera_offset;
          forward_frames_.push(source,received,mission_->target_epoch(),planner_frame_->generation(),m);
          drain_forward_gate_frames();
        };
      forward_gates_sub_=create_subscription<racing_interfaces::msg::GateDetectionArray>(
        "/perception/gates/detections",rclcpp::QoS(1).best_effort(),
        [receive_forward](racing_interfaces::msg::GateDetectionArray::ConstSharedPtr m){receive_forward(m,false);});
      if(!supplemental_topic.empty())
        supplemental_gates_sub_=create_subscription<racing_interfaces::msg::GateDetectionArray>(
          supplemental_topic,rclcpp::QoS(1).best_effort(),
          [receive_forward](racing_interfaces::msg::GateDetectionArray::ConstSharedPtr m){receive_forward(m,true);});
    }

    start_service_ = create_service<std_srvs::srv::Trigger>(
      "~/start",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = mission_->start(seconds_now());
        if (response->success) {
          begin_mission_metrics();
        }
        response->message = response->success ?
        "Offboard mission started; waiting for valid PX4 local position" :
        "Mission start rejected (mission start disabled or mission already active)";
        publish_state(true);
      });
    abort_service_ = create_service<std_srvs::srv::Trigger>(
      "~/abort",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        const auto output = mission_->abort(seconds_now(), telemetry_);
        handle_output(output);
        response->success = true;
        response->message = "Mission abort processed";
        publish_state(true);
      });

    telemetry_.landed = false;
    timer_ = create_wall_timer(
      std::chrono::milliseconds(config.enable_planner_three_gate ? 20 : 100),
      std::bind(&OffboardMissionNode::timer_callback, this));
    publish_task_contract();
    publish_state(true);

    RCLCPP_WARN(
      get_logger(),
      "PX4 Offboard can move a vehicle. allow_mission_start=%s "
      "allow_arming_command=%s auto_start=%s",
      config.allow_mission_start ? "true" : "false",
      config.allow_arming_command ? "true" : "false",
      auto_start_ ? "true" : "false");
  }

private:
  void receive_joint_candidate(const racing_interfaces::msg::UnifiedPassageShadow& m,
      double offset,const PlannerCrossingPolicy& policy) {
    if(joint_job_.valid())return;
    const auto reject=[&](const std::string& why){mission_->submit_joint_plan({{},why});};
    if(m.header.frame_id!="global" || m.header.stamp.sec<0 || m.header.stamp.nanosec>=1000000000U ||
        m.target_epoch!=mission_->target_epoch() || m.planned_gates.empty() || m.planned_gates.size()>3 ||
        m.target_id!=m.planned_gates.front().track_id || m.spline_version!=1 ||
        m.piece_durations_s.size()!=m.planned_gates.size()+1 || !std::isfinite(offset))
      return reject("joint_transport_invalid");
    const double source=rclcpp::Time(m.header.stamp,get_clock()->get_clock_type()).seconds()+offset;
    const auto frame=planner_frame_->physical_at(source);
    if(!frame)return reject("joint_source_frame_unavailable");
    std::vector<double> breaks{0.};
    for(double dt:m.piece_durations_s) {
      if(!std::isfinite(dt) || dt<=0.)return reject("joint_duration_invalid");
      breaks.push_back(breaks.back()+dt);
    }
    std::vector<std::array<double,3>> world;
    for(const auto& p:m.spline_translation_controls)world.push_back({p.x,p.y,p.z});
    auto original=racing_planning::GlobalQuinticBsplineTrajectory::create(breaks,world,
      std::vector<double>(m.spline_yaw_controls.begin(),m.spline_yaw_controls.end()));
    if(!original.trajectory)return reject("joint_spline_invalid");
    const auto id=racing_planning::compute_global_trajectory_content_id(*original.trajectory);
    if(!id || id->hex()!=m.trajectory_content_id_sha256 ||
        original.trajectory->representation_profile_id()!=m.representation_profile_id)
      return reject("joint_spline_content_mismatch");
    const auto local=[&](const auto& p) {
      const auto v=frame->point(Eigen::Vector3d(p.x,p.y,p.z));
      return std::array<double,3>{v.x(),v.y(),v.z()};
    };
    std::vector<std::array<double,3>> controls;
    for(const auto& p:m.spline_translation_controls)controls.push_back(local(p));
    // Current producer uses fixed heading. Reject unsupported yaw profiles
    // instead of incorrectly rotating Euler angles through a tilted frame.
    const double world_yaw=m.spline_yaw_controls.front();
    for(double y:m.spline_yaw_controls)
      if(std::abs(y-world_yaw)>1e-9)return reject("joint_varying_yaw_not_supported");
    const Eigen::Vector3d heading=frame->rotation*Eigen::Vector3d(std::cos(world_yaw),std::sin(world_yaw),0.);
    if(heading.head<2>().norm()<.5)return reject("joint_heading_transform_invalid");
    auto curve=racing_planning::GlobalQuinticBsplineTrajectory::create(breaks,controls,
      std::vector<double>(m.spline_yaw_controls.size(),std::atan2(heading.y(),heading.x())));
    if(!curve.trajectory)return reject("joint_local_spline_invalid");
    std::vector<PlannerObservation> observations;std::vector<std::uint8_t> shapes;
    for(std::size_t i=0;i<m.planned_gates.size();++i) {
      const auto& g=m.planned_gates[i];const auto& q=g.plane_pose.orientation;
      Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
      if(!rotation.coeffs().allFinite() || std::abs(rotation.norm()-1.)>1e-6 ||
          g.support_samples<3 || (g.shape!=1 && g.shape!=2))
        return reject("joint_gate_evidence_invalid");
      const auto& observed=g.observation_header.frame_id.empty()?m.header:g.observation_header;
      if(observed.frame_id!="global" || observed.stamp.sec<0 || observed.stamp.nanosec>=1000000000U)
        return reject("joint_gate_observation_time_invalid");
      const double gate_source=rclcpp::Time(observed.stamp,get_clock()->get_clock_type()).seconds()+offset;
      if(gate_source>source+1e-9 || source-gate_source>.5+1e-9 || (i==0 && observed!=m.header) ||
          (observed!=m.header && (!g.complete_frame || g.source_mask!=1 || g.full_source.version!=1)) ||
          (g.source_mask==1 && g.full_source.version==1 && g.full_source.header!=observed))
        return reject("joint_gate_observation_time_invalid");
      const auto gate_frame=planner_frame_->physical_at(gate_source);
      if(!gate_frame)return reject("joint_gate_source_frame_unavailable");
      const auto gate_local=[&](const auto& p) {
        const auto v=gate_frame->point(Eigen::Vector3d(p.x,p.y,p.z));
        return std::array<double,3>{v.x(),v.y(),v.z()};
      };
      PlannerObservation o;o.track_id=g.track_id;o.epoch=m.target_epoch+i;o.source_time_s=gate_source;
      o.target=gate_local(g.crossing_target);
      const Eigen::Vector3d normal=gate_frame->rotation*(rotation*Eigen::Vector3d::UnitZ());
      o.normal={normal.x(),normal.y(),normal.z()};
      o.complete_frame=g.complete_frame;o.error_region_checked=g.error_region_checked;
      o.error_region_nonempty=g.error_region_nonempty;o.center_error_m=g.center_error_m;
      o.normal_error_rad=g.normal_error_rad;o.in_plane_error_rad=g.in_plane_error_rad;
      const auto& b=g.nominal_budget;
      o.nominal_budget={b.version,b.body_width_m,b.body_height_m,b.tracking_error_m,b.safety_margin_m};
      for(const auto& p:g.nominal_region)o.polygon.push_back(gate_local(p));
      if(g.complete_frame && g.source_mask==1) {
        o.measured_center=gate_local(g.plane_pose.position);o.opening_region_version=g.opening_region_version;
        for(const auto& p:g.opening_region)o.opening_polygon.push_back(gate_local(p));
        // Explicit additional error covers this full observation throughout execution.
        o.center_error_m+=remembered_aperture_errors_.center_m;
        if(o.normal_error_rad<0. || o.in_plane_error_rad<0.)return reject("joint_unknown_full_direction");
        o.normal_error_rad+=remembered_aperture_errors_.normal_rad;
        o.in_plane_error_rad+=remembered_aperture_errors_.in_plane_rad;
        o.geometry_valid_until_s=gate_source+remembered_aperture_horizon_s_;
      } else {
        auto remembered=remembered_aperture_observation(m,o,offset,policy,i);
        if(!remembered)return reject("joint_partial_without_bounded_full_source");
        Eigen::Vector3d target(o.target.data());
        o=std::move(*remembered);
        const Eigen::Vector3d normal(o.normal.data()),center(o.measured_center->data());
        target-=normal*(target-center).dot(normal);
        o.target={target.x(),target.y(),target.z()};
      }
      observations.push_back(std::move(o));shapes.push_back(g.shape);
    }
    const auto seam=mission_->joint_extension_start();
    const auto generation=planner_frame_->generation();const double now_s=seconds_now();
    joint_job_=std::async(std::launch::async,[path=std::move(*curve.trajectory),
        observations=std::move(observations),shapes=std::move(shapes),epoch=m.target_epoch,
        now_s,policy,seam,generation]() {
      auto result=seam?build_joint_aperture_extension(*seam,observations,shapes,epoch,now_s,policy):
        check_joint_aperture_execution(path,observations,shapes,epoch,now_s,policy);
      if(!seam && !result.plan) {
        // Retain the producer's joint route, but adapt its timing/knots to
        // admitted geometry and limits while preserving its complete start PVA.
        const auto head=path.realized_start_knot();
        result=build_joint_aperture_extension(
          {head.translation,head.yaw.unwrapped_yaw_rad,0.,0},observations,shapes,epoch,now_s,policy);
        if(result.plan)result.plan->extension.reset();
      }
      return std::make_pair(generation,std::move(result));
    });
  }
  std::optional<PlannerFrameAdapter::Transform> planner_optical_at(double source) const {
    return independent_aperture_ ? planner_frame_->physical_optical_at(source) : planner_frame_->optical_at(source);
  }
  void update_physical_guidance(const PlannerObservation& o,std::uint8_t shape) {
    if(!o.measured_center || !telemetry_.position_valid || !std::isfinite(telemetry_.heading))return;
    const double age=seconds_now()-o.source_time_s;if(!std::isfinite(age) || age<0. || age>.50)return;
    const double c=std::cos(telemetry_.heading),s=std::sin(telemetry_.heading);
    const double dx=(*o.measured_center)[0]-telemetry_.x,dy=(*o.measured_center)[1]-telemetry_.y;
    const double forward=dx*c+dy*s;
    if(forward<0.) {telemetry_.gate_guidance_valid=false;return;}
    telemetry_.gate_horizontal_error_m=-dx*s+dy*c;
    telemetry_.gate_vertical_error_m=(*o.measured_center)[2]-telemetry_.z;
    telemetry_.gate_forward_distance_m=forward;
    telemetry_.gate_shape=static_cast<GateShape>(shape);
    telemetry_.gate_guidance_observation_shape=telemetry_.gate_shape;
    ++telemetry_.gate_guidance_observation_sequence;
    telemetry_.gate_guidance_valid=true;telemetry_.gate_centered=false;
    last_gate_guidance_rx_=rclcpp::Time(static_cast<int64_t>(std::llround(o.source_time_s*1e9)),get_clock()->get_clock_type());
    gate_guidance_received_=true;
    telemetry_.gate_normal_forward=-o.normal[0]*c-o.normal[1]*s;
    telemetry_.gate_normal_right=o.normal[0]*s-o.normal[1]*c;
    telemetry_.gate_normal_down=-o.normal[2];
    telemetry_.gate_normal_valid=true;gate_normal_received_=true;last_gate_normal_rx_=last_gate_guidance_rx_;
  }
  double seconds_now() const
  {
    return now().seconds();
  }

  uint64_t timestamp_us() const
  {
    return static_cast<uint64_t>(now().nanoseconds() / 1000);
  }

  void timer_callback()
  {
    drain_forward_gate_frames();
    if(forward_frame_queue_pub_) {
      const auto& c=forward_frames_.counters();std_msgs::msg::UInt32MultiArray status;
      status.layout.dim.resize(1);
      status.layout.dim[0].label="pending,accepted,delivered,expired,invalidated,rejected,deferred,recovered";
      status.layout.dim[0].size=8;status.layout.dim[0].stride=8;
      status.data={static_cast<std::uint32_t>(forward_frames_.pending()),c.accepted,c.delivered,
        c.expired,c.invalidated,c.rejected,c.deferred,c.recovered};forward_frame_queue_pub_->publish(status);
    }
    if (auto_start_ && !auto_start_attempted_) {
      auto_start_attempted_ = true;
      if (!mission_->start(seconds_now())) {
        RCLCPP_ERROR(get_logger(), "auto_start was rejected; check allow_mission_start");
      } else {
        begin_mission_metrics();
      }
    }

    telemetry_.position_age_s = position_received_ ?
      (now() - last_position_rx_).seconds() : std::numeric_limits<double>::infinity();
    telemetry_.gate_guidance_age_s = gate_guidance_received_ ?
      (now() - last_gate_guidance_rx_).seconds() :
      std::numeric_limits<double>::infinity();
    telemetry_.vio_prediction_error_age_s = vio_prediction_error_received_ ?
      (now() - last_vio_prediction_error_rx_).seconds() :
      std::numeric_limits<double>::infinity();
    telemetry_.vio_position_covariance_age_s = last_row_vio_stamp_.nanoseconds() > 0 ?
      (now() - last_row_vio_stamp_).seconds() : std::numeric_limits<double>::infinity();
    telemetry_.gate_normal_age_s = gate_normal_received_ ?
      (now() - last_gate_normal_rx_).seconds() :
      std::numeric_limits<double>::infinity();
    if (!vehicle_status_received_ ||
      (now() - last_vehicle_status_rx_).seconds() > health_timeout_s_)
    {
      telemetry_.preflight_checks_pass = false;
    }
    if (!estimator_status_received_ ||
      (now() - last_estimator_status_rx_).seconds() > health_timeout_s_)
    {
      telemetry_.estimator_healthy = false;
    }
    if (!vio_sanity_received_ ||
      (now() - last_vio_sanity_rx_).seconds() > health_timeout_s_)
    {
      telemetry_.vio_sanity_ok = false;
    }

    if(first_gate_job_.valid() && first_gate_job_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      try {auto done=first_gate_job_.get();mission_->submit_first_gate_result(done.first,std::move(done.second));}
      catch(const std::exception& e) {
        mission_->invalidate_first_gate_plan();
        RCLCPP_WARN(get_logger(),"First gate planning failed: %s",e.what());
      }
    }
    if(joint_job_.valid() && joint_job_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      try {
        auto done=joint_job_.get();
        if(done.first==planner_frame_->generation())mission_->submit_joint_plan(std::move(done.second));
      } catch(const std::exception& e) {
        mission_->submit_joint_plan({{},std::string("joint_worker_failed:")+e.what()});
      }
    }
    if(remembered_job_.valid() && remembered_job_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      try {auto done=remembered_job_.get();mission_->submit_remembered_handoff(done.first,std::move(done.second));}
      catch(const std::exception& e) {
        mission_->invalidate_next_gate_hint(seconds_now());
        RCLCPP_WARN(get_logger(),"Remembered handoff planning failed: %s",e.what());
      }
    }
    const auto previous_state = mission_->state();
    const bool operator_land_requested = operator_land_pending_;
    operator_land_pending_ = false;
    const auto output = operator_land_requested ?
      mission_->request_operator_land(seconds_now(), telemetry_) :
      mission_->update(seconds_now(), telemetry_);
    handle_output(output);
    if(!joint_execution_enabled_ && !first_gate_job_.valid()) {
      try {
        if(auto request=mission_->take_first_gate_request(seconds_now(),telemetry_)) {
          if(request->approach_only && request->observation.minimum_view_standoff_m)
            RCLCPP_INFO(get_logger(),"first_gate_measured_view_standoff_m=%.3f source_s=%.9f track=%llu",
              *request->observation.minimum_view_standoff_m,request->observation.source_time_s,
              static_cast<unsigned long long>(request->observation.track_id));
          first_gate_job_=std::async(std::launch::async,[r=std::move(*request)] {
            return std::make_pair(r.id,r.approach_only ? racing_px4_control::prepare_first_gate_approach(r) :
              racing_px4_control::prepare_first_gate_crossing(r));
          });
        }
      } catch(const std::exception& e) {
        mission_->invalidate_first_gate_plan();
        RCLCPP_WARN(get_logger(),"Cannot start first gate worker: %s",e.what());
      }
    }
    if(!joint_execution_enabled_ && !remembered_job_.valid()) {
      try {
      if(auto request=mission_->take_remembered_handoff_request(seconds_now(),telemetry_))
        remembered_job_=std::async(std::launch::async,[r=std::move(*request)]() mutable {
          auto result=prepare_stopping_tail_preview(r.active,r.current,r.next,r.elapsed_s,r.lead_s,r.now_s,r.policy,r.approach_only);
          return std::make_pair(r.id,std::move(result));
        });
      } catch(const std::exception& e) {
        mission_->invalidate_next_gate_hint(seconds_now());
        RCLCPP_WARN(get_logger(),"Cannot start remembered handoff worker: %s",e.what());
      }
    }
    publish_task_contract();
    if (mission_->state() != previous_state) {
      publish_state(true);
    }
  }

  void handle_output(const MissionOutput & output)
  {
    std_msgs::msg::Bool planner_active;planner_active.data=output.planner_trajectory_active;
    planner_active_pub_->publish(planner_active);
    std_msgs::msg::Float64MultiArray tracking;
    tracking.data.assign(output.planner_tracking_diagnostics.begin(),output.planner_tracking_diagnostics.end());
    planner_tracking_pub_->publish(tracking);
    const auto hint=mission_->next_gate_hint();
    std_msgs::msg::Float64MultiArray hint_message;
    hint_message.data={hint.valid?1.:0.,hint.source_time_s,1.,
      static_cast<double>(hint.observations),hint.center[0],hint.center[1],hint.center[2]};
    next_gate_hint_pub_->publish(hint_message);
    const auto status=mission_->planner_status();
    if(status!=last_planner_status_) {
      std_msgs::msg::String message;message.data=status;planner_status_pub_->publish(message);
      RCLCPP_INFO(get_logger(),"planner_status=%s",status.c_str());last_planner_status_=status;
      if(status=="candidate_approach_executing_gate_2")
        RCLCPP_INFO(get_logger(),"candidate_approach_evidence=%s",mission_->last_candidate_approach_evidence().c_str());
    }
    std_msgs::msg::Bool trajectory_active{};
    trajectory_active.data = output.continuous_trajectory_active;
    continuous_trajectory_active_pub_->publish(trajectory_active);
    std_msgs::msg::Float64 trajectory_speed_scale{};
    trajectory_speed_scale.data = output.continuous_trajectory_speed_scale;
    continuous_trajectory_speed_scale_pub_->publish(trajectory_speed_scale);

    if (output.publish_setpoint) {
      publish_offboard_mode();
      publish_trajectory(output);
    }

    const double current_s = seconds_now();
    if (current_s - last_command_s_ < command_retry_s_) {
      return;
    }
    if (output.request_offboard) {
      publish_vehicle_command(
        px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
      last_command_s_ = current_s;
    } else if (output.request_arm) {
      publish_vehicle_command(
        px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
        static_cast<float>(px4_msgs::msg::VehicleCommand::ARMING_ACTION_ARM), 0.0F);
      last_command_s_ = current_s;
    } else if (output.request_land) {
      publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND, 0.0F, 0.0F);
      last_command_s_ = current_s;
    }
  }

  void publish_offboard_mode()
  {
    px4_msgs::msg::OffboardControlMode msg{};
    msg.timestamp = timestamp_us();
    msg.position = true;
    offboard_mode_pub_->publish(msg);
  }

  void publish_trajectory(const MissionOutput & output)
  {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.timestamp = timestamp_us();
    msg.position = {
      static_cast<float>(output.target_x), static_cast<float>(output.target_y),
      static_cast<float>(output.target_z)};
    if (output.publish_kinematic_feedforward) {
      msg.velocity = {
        static_cast<float>(output.target_velocity[0]),
        static_cast<float>(output.target_velocity[1]),
        static_cast<float>(output.target_velocity[2])};
      msg.acceleration = {
        static_cast<float>(output.target_acceleration[0]),
        static_cast<float>(output.target_acceleration[1]),
        static_cast<float>(output.target_acceleration[2])};
    } else {
      msg.velocity = {nan, nan, nan};
      msg.acceleration = {nan, nan, nan};
    }
    msg.jerk = {nan, nan, nan};
    msg.yaw = static_cast<float>(output.target_yaw);
    msg.yawspeed = nan;
    trajectory_pub_->publish(msg);
  }

  void publish_vehicle_command(const uint32_t command, const float param1, const float param2)
  {
    px4_msgs::msg::VehicleCommand msg{};
    msg.timestamp = timestamp_us();
    msg.param1 = param1;
    msg.param2 = param2;
    msg.command = command;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    vehicle_command_pub_->publish(msg);
  }

  void publish_state(const bool log)
  {
    std_msgs::msg::String msg{};
    msg.data = MissionController::state_name(mission_->state());
    if (!mission_->reason().empty()) {
      msg.data += ": " + mission_->reason();
    }
    state_pub_->publish(msg);
    if (log) {
      RCLCPP_INFO(get_logger(), "Mission state: %s", msg.data.c_str());
    }
  }

  void publish_task_contract()
  {
    std_msgs::msg::String expected_shape{};
    expected_shape.data = gate_shape_name(mission_->expected_gate_shape());
    expected_gate_shape_pub_->publish(expected_shape);

    std_msgs::msg::UInt32 epoch{};
    epoch.data = static_cast<uint32_t>(mission_->target_epoch());
    target_epoch_pub_->publish(epoch);

    std_msgs::msg::UInt32 completed{};
    completed.data = static_cast<std::uint32_t>(mission_->target_epoch());
    completed_gate_count_pub_->publish(completed);

    const auto memory = mission_->target_memory();
    std_msgs::msg::Float64MultiArray target_memory{};
    // [seen, candidate_valid, likely_completed, epoch, observations,
    //  world_x_m, world_y_m, observation_heading_rad, observation_time_s]
    target_memory.data = {
      memory.observation_seen ? 1.0 : 0.0,
      memory.candidate_valid ? 1.0 : 0.0,
      memory.last_observation_likely_completed ? 1.0 : 0.0,
      static_cast<double>(memory.epoch),
      static_cast<double>(memory.observation_count),
      memory.candidate_center.x_m,
      memory.candidate_center.y_m,
      memory.last_observation_heading_rad,
      memory.last_observation_s};
    target_memory_pub_->publish(target_memory);

    std_msgs::msg::UInt32 relocalizations{};
    relocalizations.data = relocalization_tracker_.count();
    relocalization_count_pub_->publish(relocalizations);

    std_msgs::msg::UInt32MultiArray counters{};
    counters.data = {
      reset_counters_.xy, reset_counters_.z, reset_counters_.vxy,
      reset_counters_.vz, reset_counters_.heading};
    reset_counters_pub_->publish(counters);

    std_msgs::msg::Bool boundary_ok{};
    boundary_ok.data = mission_->within_flight_boundary(telemetry_);
    boundary_ok_pub_->publish(boundary_ok);

    std_msgs::msg::Float64 elapsed{};
    elapsed.data = mission_metrics_started_ ?
      std::max(0.0, seconds_now() - mission_started_s_) : 0.0;
    mission_elapsed_pub_->publish(elapsed);
  }

  void begin_mission_metrics()
  {
    mission_started_s_ = seconds_now();
    mission_metrics_started_ = true;
    relocalization_tracker_.reset_count();
  }

  std::unique_ptr<MissionController> mission_;
  std::unique_ptr<RcLandingSwitch> operator_land_switch_;
  Telemetry telemetry_{};
  bool auto_start_{false};
  bool auto_start_attempted_{false};
  bool position_received_{false};
  bool vehicle_status_received_{false};
  bool estimator_status_received_{false};
  bool vio_sanity_received_{false};
  bool vio_prediction_error_received_{false};
  bool gate_guidance_received_{false};
  bool gate_normal_received_{false};
  bool mission_metrics_started_{false};
  bool operator_land_pending_{false};
  std::size_t operator_land_aux_index_{0U};
  double command_retry_s_{1.0};
  double health_timeout_s_{1.5};
  double last_command_s_{-std::numeric_limits<double>::infinity()};
  double mission_started_s_{0.0};
  EstimatorResetCounters reset_counters_{};
  RelocalizationTracker relocalization_tracker_{};
  rclcpp::Time last_position_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_vehicle_status_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_estimator_status_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_vio_sanity_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_vio_prediction_error_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_row_vio_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_gate_normal_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_gate_guidance_rx_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr estimator_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr vio_sanity_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr row_vio_odometry_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr
    vio_prediction_error_ratio_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;
  rclcpp::Subscription<px4_msgs::msg::ManualControlSetpoint>::SharedPtr manual_control_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr gate_guidance_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gate_guidance_valid_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gate_centered_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gate_shape_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr gate_normal_sub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_pub_;
  rclcpp::Subscription<racing_interfaces::msg::UnifiedPassageShadow>::SharedPtr planner_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr planner_active_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr planner_tracking_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr next_gate_hint_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr planner_status_pub_;
  std::string last_planner_status_;
  void drain_forward_gate_frames() {
    if(!planner_frame_ || !mission_) return;
    const double processed=seconds_now();
    auto ready=forward_frames_.take_ready(processed,mission_->target_epoch(),planner_frame_->generation(),
      [this](double source){return planner_optical_at(source).has_value();});
    for(const auto& queued:ready) {
      const auto frame=planner_optical_at(queued.source);if(!frame)continue;
      const auto shape=mission_->next_gate_preview_shape();
      const auto mask=shape==GateShape::Rectangle ? queued.payload->EVALUATED_RECTANGLE :
        shape==GateShape::Circle ? queued.payload->EVALUATED_CIRCLE : 0;
      if(!mask || !(queued.payload->evaluated_shape_mask&mask)) continue;
      std::vector<PreviewDetection> batch;
      bool valid=true;
      for(const auto& raw:queued.payload->detections) {
        if(raw.shape!=static_cast<unsigned>(shape)) continue;
        const auto& q=raw.pose.orientation;const auto& point=raw.pose.position;
        Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
        if(!rotation.coeffs().allFinite() || std::abs(rotation.norm()-1.)>1e-5) {valid=false;break;}
        const auto center=frame->point({point.x,point.y,point.z});
        const Eigen::Vector3d normal=frame->rotation*(rotation.normalized()*Eigen::Vector3d::UnitZ());
        PreviewDetection d;d.shape=raw.shape;d.quality=raw.geometry_confidence;d.partial=raw.is_partial;
        d.gate.complete_frame=!raw.is_partial;d.gate.source_time_s=queued.source;
        d.gate.target={center.x(),center.y(),center.z()};d.gate.normal={normal.x(),normal.y(),normal.z()};
        batch.push_back(std::move(d));
      }
      if(!valid) {mission_->invalidate_next_gate_hint(processed);continue;}
      auto view=telemetry_;view.position_age_s=position_received_ ?
        (now()-last_position_rx_).seconds() : std::numeric_limits<double>::infinity();
      mission_->observe_forward_gates(queued.source,processed,batch,view);
    }
  }
  void attach_first_gate_view(PlannerObservation& o,const builtin_interfaces::msg::Time& stamp) const {
    if(!o.measured_center || !gate_view_info_)return;
    const auto& k=*gate_view_info_;
    for(const auto& raw_frame:first_gate_view_frames_) {
      if(raw_frame->header.stamp!=stamp || raw_frame->source_image_width!=k.width ||
         raw_frame->source_image_height!=k.height)continue;
      unsigned matches=0;std::optional<double> distance;
      for(const auto& raw:raw_frame->detections) {
        if(raw.shape!=1 || raw.is_partial)continue;
        const auto center=local_optical_point(raw.pose.position,o.source_time_s);
        if(!center || (*center-Eigen::Vector3d(o.measured_center->data())).norm()>.10)continue;
        // Two plausible objects remain ambiguous even if one has invalid dimensions/orientation.
        ++matches;
        const auto& q=raw.pose.orientation;const Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
        if(!rotation.coeffs().allFinite() || std::abs(rotation.norm()-1.)>1e-5)continue;
        const auto optical=planner_optical_at(o.source_time_s);if(!optical)continue;
        const Eigen::Vector3d center_offset=optical->rotation.transpose()*
          (*center-Eigen::Vector3d(o.measured_center->data()));
        const Eigen::Vector3d approach_normal=optical->rotation.transpose()*Eigen::Vector3d(o.normal.data());
        distance=rectangle_view_standoff(k,raw.measured_outer_width_m,raw.measured_outer_height_m,
          rotation.normalized().toRotationMatrix(),first_gate_view_tracking_allowance_,
          GateViewApproach{approach_normal,center_offset});
      }
      if(matches==1)o.minimum_view_standoff_m=distance;
      return;
    }
  }
  void retry_first_gate_view() {
    if(!first_gate_pending_view_)return;
    auto& pending=*first_gate_pending_view_;
    const double age=seconds_now()-pending.observation.source_time_s;
    if(mission_->target_epoch()!=0 || pending.generation!=planner_frame_->generation() ||
       !std::isfinite(age) || age<0. || age>.50) {first_gate_pending_view_.reset();return;}
    attach_first_gate_view(pending.observation,pending.stamp);
    if(pending.observation.minimum_view_standoff_m) {
      // Same source time: this enriches one observation, never adds a confirmation frame.
      auto observation=std::move(pending.observation);first_gate_pending_view_.reset();
      mission_->set_planner_observation(std::move(observation));
    }
  }
  struct PendingFirstGateView {
    PlannerObservation observation;
    builtin_interfaces::msg::Time stamp;
    std::uint64_t generation;
  };
  std::optional<PendingFirstGateView> first_gate_pending_view_;
  std::optional<Eigen::Vector3d> local_optical_point(const geometry_msgs::msg::Point& p,double source) const {
    const auto frame=planner_optical_at(source);if(!frame)return {};
    return frame->point({p.x,p.y,p.z});
  }
  std::optional<PlannerObservation> remembered_aperture_observation(
      const racing_interfaces::msg::UnifiedPassageShadow& message,const PlannerObservation& partial,
      double camera_offset,const PlannerCrossingPolicy& policy,std::size_t index=0) {
    const auto& g=message.planned_gates[index];const auto& source=g.full_source;
    const auto& assessment=message.source_assessment;
    if(!assessment.assessment_only || assessment.header.stamp!=message.header.stamp ||
        assessment.source_frame_index!=message.source_frame_index || assessment.target_epoch!=message.target_epoch ||
        (g.shape==1 && (assessment.status!=assessment.STATUS_CONDITIONAL_REGION || assessment.region_candidate_count!=1)) ||
        (g.shape==2 && assessment.status!=assessment.STATUS_NO_REGION && assessment.status!=assessment.STATUS_CONDITIONAL_REGION))
      return {};
    const bool same_image=g.source_mask==3 && source.version==1 &&
      source.header.stamp==message.header.stamp;
    if((!same_image && (g.source_mask!=2 || source.version!=2)) || source.header.frame_id!=message.header.frame_id ||
        source.header.stamp.sec<0 || source.header.stamp.nanosec>=1000000000U ||
        source.shape!=g.shape || source.model_key.empty() || source.model_key!=g.model_key || source.nominal_budget!=g.nominal_budget ||
        !std::isfinite(source.quality) || source.quality<.5 || source.quality>1.)return {};
    const auto& q=source.plane_pose.orientation;
    const Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
    if(!rotation.coeffs().allFinite() || std::abs(rotation.norm()-1.)>1e-6)return {};
    PlannerObservation full;full.epoch=partial.epoch;full.track_id=partial.track_id;
    full.source_time_s=rclcpp::Time(source.header.stamp,get_clock()->get_clock_type()).seconds()+camera_offset;
    const auto frame=planner_frame_->physical_at(full.source_time_s);if(!frame)return {};
    const auto local=[&](const auto& p) {
      const auto v=frame->point(Eigen::Vector3d(p.x,p.y,p.z));
      return std::array<double,3>{v.x(),v.y(),v.z()};
    };
    full.complete_frame=true;full.measured_center=local(source.plane_pose.position);
    full.target=local(source.crossing_target);
    const Eigen::Vector3d n=frame->rotation*(rotation*Eigen::Vector3d::UnitZ());
    full.normal={n.x(),n.y(),n.z()};full.nominal_budget=partial.nominal_budget;
    full.center_error_m=source.center_error_m;full.normal_error_rad=source.normal_error_rad;
    full.in_plane_error_rad=source.in_plane_error_rad;
    full.error_region_checked=source.error_region_checked;full.error_region_nonempty=source.error_region_nonempty;
    for(const auto& p:source.nominal_region)full.polygon.push_back(local(p));
    full.opening_region_version=1;
    for(const auto& p:source.opening_region)full.opening_polygon.push_back(local(p));
    if(!inside_nominal_gate_region(full,full.target))return {};
    auto error=remembered_aperture_errors_;
    error.valid_until_s=full.source_time_s+remembered_aperture_horizon_s_;
    auto restriction=partial;restriction.complete_frame=false;
    auto result=same_image?prepare_same_image_aperture(full,restriction,error,seconds_now(),policy):
      prepare_remembered_aperture(full,restriction,error,seconds_now(),policy);
    if(!result.geometry)
      RCLCPP_DEBUG_THROTTLE(get_logger(),*get_clock(),1000,"Remembered aperture rejected: %s",result.reason.c_str());
    return std::move(result.geometry);
  }
  std::optional<GateViewIntrinsics> gate_view_info_;
  double first_gate_view_tracking_allowance_{.16};
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr gate_view_info_sub_;
  rclcpp::Subscription<racing_interfaces::msg::GateDetectionArray>::SharedPtr first_gate_view_sub_;
  std::deque<racing_interfaces::msg::GateDetectionArray::ConstSharedPtr> first_gate_view_frames_;
  SourceFrameQueue<racing_interfaces::msg::GateDetectionArray::ConstSharedPtr> forward_frames_;
  rclcpp::Publisher<std_msgs::msg::UInt32MultiArray>::SharedPtr forward_frame_queue_pub_;
  std::unique_ptr<PlannerFrameAdapter> planner_frame_;
  bool independent_aperture_{false};
  bool joint_execution_enabled_{false};
  std::future<std::pair<std::uint64_t,JointApertureResult>> joint_job_;
  bool remembered_aperture_enabled_{false};
  RelativeApertureErrorBounds remembered_aperture_errors_;
  double remembered_aperture_horizon_s_{-1.};
  std::optional<std::uint8_t> planner_attitude_reset_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr planner_attitude_sub_;
  rclcpp::Subscription<racing_interfaces::msg::GateDetectionArray>::SharedPtr forward_gates_sub_,supplemental_gates_sub_;
  std::future<std::pair<std::uint64_t,racing_px4_control::PlannerCrossingResult>> first_gate_job_;
  std::future<std::pair<std::uint64_t,StoppingTailPreview>> remembered_job_;
  std::optional<std::array<uint8_t,5>> planner_frame_resets_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr expected_gate_shape_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr target_epoch_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr completed_gate_count_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr target_memory_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr relocalization_count_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32MultiArray>::SharedPtr reset_counters_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr boundary_ok_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr mission_elapsed_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr continuous_trajectory_active_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr
    continuous_trajectory_speed_scale_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr abort_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace racing_px4_control

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<racing_px4_control::OffboardMissionNode>());
  rclcpp::shutdown();
  return 0;
}
