#include "racing_planning_ros/gate_observation_adapter.hpp"
#include "racing_planning_ros/gate_track_event_snapshot.hpp"
#include "racing_planning_ros/openvins_event_state_parser.hpp"
#include "racing_planning_ros/planner_shadow_selection_adapter.hpp"
#include "racing_planning_ros/rolling_minco_shadow_event_builder.hpp"
#include "racing_planning_ros/rolling_minco_shadow_result_adapter.hpp"
#include "racing_planning_ros/partial_passage_minco_bridge.hpp"
#include "racing_planning_ros/mission_preview_scope.hpp"
#include <racing_interfaces/msg/planner_preview_scope.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>
#include <racing_interfaces/msg/planner_shadow_selection.hpp>
#include <racing_interfaces/msg/rolling_minco_shadow_result.hpp>
#include <racing_planning/gate_track_manager.hpp>
#include <racing_planning/rolling_minco_shadow_request.hpp>
#include <racing_planning/serpentine_gate_selector.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace racing_planning_ros
{
namespace
{

constexpr char kOpenVinsOdometryTopic[] = "/ov_msckf/odomimu";
constexpr char kGateDetectionsTopic[] = "/perception/gates/detections";
constexpr char kShadowSelectionTopic[] = "/planning/shadow/selection";
constexpr char kRollingMincoResultTopic[] =
  "/planning/shadow/rolling_minco_result";
constexpr std::size_t kOdometryHistoryDepth = 64U;
constexpr std::size_t kDetectionHistoryDepth = 1U;
constexpr std::size_t kOutputHistoryDepth = 16U;
constexpr std::size_t kPendingDetectionHardCap = 16U;
constexpr double kPi = 3.141592653589793238462643383279502884;

enum class PendingDetectionProcessStatus : std::uint8_t
{
  Consumed = 0U,
  AwaitingOdometry = 1U,
};

enum class PendingDetectionQueueRejectionReason : std::uint8_t
{
  OverflowDroppedOldest = 1U,
};

bool finite(const double value) noexcept
{
  return std::isfinite(value);
}

bool finite_positive(const double value) noexcept
{
  return finite(value) && value > 0.0;
}

bool finite_nonnegative(const double value) noexcept
{
  return finite(value) && value >= 0.0;
}

std::size_t checked_positive_size(
  const std::string & name, const std::int64_t value)
{
  if (value <= 0 ||
    static_cast<std::uint64_t>(value) >
    static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max()))
  {
    throw std::invalid_argument(name + " must be a positive size");
  }
  return static_cast<std::size_t>(value);
}

std::size_t checked_nonnegative_size(
  const std::string & name, const std::int64_t value)
{
  if (value < 0 ||
    static_cast<std::uint64_t>(value) >
    static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max()))
  {
    throw std::invalid_argument(name + " must be a nonnegative size");
  }
  return static_cast<std::size_t>(value);
}

std::uint64_t checked_positive_u64(
  const std::string & name, const std::int64_t value)
{
  if (value <= 0) {
    throw std::invalid_argument(name + " must be nonzero and positive");
  }
  return static_cast<std::uint64_t>(value);
}

std::uint32_t checked_positive_u32(
  const std::string & name, const std::int64_t value)
{
  if (value <= 0 ||
    static_cast<std::uint64_t>(value) >
    std::numeric_limits<std::uint32_t>::max())
  {
    throw std::invalid_argument(name + " is outside uint32 range");
  }
  return static_cast<std::uint32_t>(value);
}

std::uint8_t checked_positive_u8(
  const std::string & name, const std::int64_t value)
{
  if (value <= 0 || value > std::numeric_limits<std::uint8_t>::max()) {
    throw std::invalid_argument(name + " is outside uint8 range");
  }
  return static_cast<std::uint8_t>(value);
}

bool contains_invalid_marker(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](const unsigned char character) {
      return static_cast<char>(std::toupper(character));
    });
  return value.find("INVALID") != std::string::npos ||
         value.find("PLACEHOLDER") != std::string::npos;
}

template<typename Enum>
unsigned int wire_reason(const Enum value) noexcept
{
  static_assert(std::is_enum_v<Enum>);
  return static_cast<unsigned int>(value);
}

struct NodeConfiguration final
{
  OpenVinsEventStateParserConfig openvins{};
  GateObservationAdapterConfig adapter{};
  racing_planning::GateTrackManagerProvenance provenance{};
  racing_planning::GateTrackConfig tracker{};
  racing_planning::SerpentineCourseConfig course{};
  double course_start_position_error_radius_m{-1.0};
  racing_planning::RollingMincoShadowPolicy minco{};
};

class RollingMincoShadowNode final : public rclcpp::Node
{
public:
  explicit RollingMincoShadowNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("rolling_minco_shadow", options)
  {
    configuration_ = declare_and_validate_configuration();
    runtime_provenance_ = configuration_.provenance;

    // Construction of the stateful core objects is also a startup validation
    // boundary. No subscription exists until all fail-closed inputs pass.
    openvins_parser_ = std::make_unique<OpenVinsEventStateParser>(
      configuration_.openvins);
    admission_ = std::make_unique<GateTrackEventAdmission>(
      configuration_.provenance, configuration_.tracker);
    validate_course_constructor();
    if (declare_parameter<bool>("partial_passage_minco_enabled", false)) {
      partial_minco_ = std::make_unique<PartialPassageMincoBridge>(
        *this, configuration_.openvins, configuration_.minco);
    }
    const bool mission_epoch_preview_enabled =
      declare_parameter<bool>("mission_epoch_preview_enabled", false);

    // Configuration is immutable after the constructor snapshot. Rejecting
    // parameter services avoids a misleading accepted update that the sealed
    // stateful chain cannot safely apply halfway through a source epoch.
    parameter_change_guard_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason = "rolling MINCO shadow parameters are startup-only";
        return result;
      });

    auto odometry_qos = rclcpp::QoS(
      rclcpp::KeepLast(kOdometryHistoryDepth));
    odometry_qos.reliable();
    auto detections_qos = rclcpp::QoS(
      rclcpp::KeepLast(kDetectionHistoryDepth));
    detections_qos.reliable();
    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(kOutputHistoryDepth));
    output_qos.reliable();

    selection_publisher_ =
      create_publisher<racing_interfaces::msg::PlannerShadowSelection>(
      kShadowSelectionTopic, output_qos);
    rolling_result_publisher_ =
      create_publisher<racing_interfaces::msg::RollingMincoShadowResult>(
      kRollingMincoResultTopic, output_qos);

    if (mission_epoch_preview_enabled) {
      preview_scope_ = std::make_unique<MissionPreviewScope>(
        runtime_provenance_.tracker_source_instance);
      scope_publisher_ = create_publisher<racing_interfaces::msg::PlannerPreviewScope>(
        "/planning/shadow/preview_scope", rclcpp::QoS(1).reliable().transient_local());
      epoch_subscription_ = create_subscription<std_msgs::msg::UInt32>(
        "/offboard_mission/target_epoch", 10,
        [this](std_msgs::msg::UInt32::ConstSharedPtr epoch) {
          if (preview_scope_->observe_epoch(epoch->data, now().nanoseconds())) {
            reset_local_preview();
          }
        });
      state_subscription_ = create_subscription<std_msgs::msg::String>(
        "/offboard_mission/state", 10,
        [this](std_msgs::msg::String::ConstSharedPtr state) {
          if (state->data == "takeoff" && mission_state_ != "takeoff" &&
            preview_scope_->restart(now().nanoseconds()))
          {
            reset_local_preview();
          }
          mission_state_ = state->data;
        });
      scope_clock_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
        if (preview_scope_->observe_time(now().nanoseconds())) reset_local_preview();
      });
      publish_preview_scope();
    }

    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      kOpenVinsOdometryTopic, odometry_qos,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        on_openvins_odometry(*message);
      });
    detections_subscription_ =
      create_subscription<racing_interfaces::msg::GateDetectionArray>(
      kGateDetectionsTopic, detections_qos,
      [this](
        racing_interfaces::msg::GateDetectionArray::ConstSharedPtr message) {
        on_gate_detections(std::move(message));
      });

    RCLCPP_INFO(
      get_logger(),
      "rolling MINCO shadow node ready: candidate-only telemetry; no motion authority");
  }

private:
  void publish_preview_scope()
  {
    racing_interfaces::msg::PlannerPreviewScope scope;
    scope.header.stamp = now();
    scope.header.frame_id = configuration_.adapter.world_frame_id;
    scope.shadow_only = scope.candidate_only = true;
    scope.status = static_cast<uint8_t>(preview_scope_->status());
    scope.has_target_epoch = preview_scope_->epoch().has_value();
    scope.target_epoch = preview_scope_->epoch().value_or(0);
    scope.generation = preview_scope_->generation();
    scope.tracker_source_instance = preview_scope_->source_instance();
    scope.world_frame_epoch = runtime_provenance_.world_frame_epoch;
    scope.monotonic_clock_epoch = runtime_provenance_.monotonic_clock_epoch;
    scope.source_floor = rclcpp::Time(preview_scope_->source_floor_ns());
    scope_publisher_->publish(scope);
    RCLCPP_INFO(get_logger(),
      "local_preview_scope status=%u target_epoch=%u generation=%llu tracker_source_instance=%llu",
      scope.status, scope.target_epoch, static_cast<unsigned long long>(scope.generation),
      static_cast<unsigned long long>(scope.tracker_source_instance));
  }

  void reset_local_preview()
  {
    // This reset withdraws local diagnostic candidates. It does not call the
    // selector's crossing/completion API or claim any physical progress.
    pending_detections_.clear();
    selector_.reset();
    admission_.reset();
    course_heading_rad_ = std::numeric_limits<double>::quiet_NaN();
    preview_target_latched_ = false;
    if (preview_scope_->status() == MissionPreviewScope::Status::Active) {
      runtime_provenance_.tracker_source_instance = preview_scope_->source_instance();
      admission_ = std::make_unique<GateTrackEventAdmission>(
        runtime_provenance_, configuration_.tracker);
    }
    // Keep the VIO buffer and image source-order checks across mission epochs.
    publish_preview_scope();
  }

  NodeConfiguration declare_and_validate_configuration()
  {
    NodeConfiguration config;

    config.openvins.calibration_id = declare_parameter<std::string>(
      "openvins.calibration_id", "INVALID_SET_FULL_IMU_FROM_DEPTH_OPTICAL");
    config.openvins.camera_to_imu_offset_s = declare_parameter<double>(
      "openvins.camera_to_imu_offset_s",
      std::numeric_limits<double>::quiet_NaN());
    config.openvins.maximum_bracket_gap_s = declare_parameter<double>(
      "openvins.maximum_bracket_gap_s",
      std::numeric_limits<double>::quiet_NaN());
    config.openvins.transform_translation_uncertainty_m =
      declare_parameter<double>(
      "openvins.transform_translation_uncertainty_m",
      std::numeric_limits<double>::quiet_NaN());
    config.openvins.transform_rotation_uncertainty_rad =
      declare_parameter<double>(
      "openvins.transform_rotation_uncertainty_rad",
      std::numeric_limits<double>::quiet_NaN());
    config.openvins.maximum_buffered_odometry_samples = checked_positive_size(
      "openvins.maximum_buffered_odometry_samples",
      declare_parameter<std::int64_t>(
        "openvins.maximum_buffered_odometry_samples", 128));
    auto & extrinsic = config.openvins.imu_from_camera_depth_optical;
    extrinsic.translation.x = declare_parameter<double>(
      "openvins.imu_from_camera_depth_optical.translation.x",
      std::numeric_limits<double>::quiet_NaN());
    extrinsic.translation.y = declare_parameter<double>(
      "openvins.imu_from_camera_depth_optical.translation.y",
      std::numeric_limits<double>::quiet_NaN());
    extrinsic.translation.z = declare_parameter<double>(
      "openvins.imu_from_camera_depth_optical.translation.z",
      std::numeric_limits<double>::quiet_NaN());
    extrinsic.rotation.x = declare_parameter<double>(
      "openvins.imu_from_camera_depth_optical.rotation.x",
      std::numeric_limits<double>::quiet_NaN());
    extrinsic.rotation.y = declare_parameter<double>(
      "openvins.imu_from_camera_depth_optical.rotation.y",
      std::numeric_limits<double>::quiet_NaN());
    extrinsic.rotation.z = declare_parameter<double>(
      "openvins.imu_from_camera_depth_optical.rotation.z",
      std::numeric_limits<double>::quiet_NaN());
    extrinsic.rotation.w = declare_parameter<double>(
      "openvins.imu_from_camera_depth_optical.rotation.w",
      std::numeric_limits<double>::quiet_NaN());

    config.adapter.world_frame_id = declare_parameter<std::string>(
      "adapter.world_frame_id", "global");
    config.adapter.required_evaluated_shape_mask = checked_positive_u8(
      "adapter.required_evaluated_shape_mask",
      declare_parameter<std::int64_t>(
        "adapter.required_evaluated_shape_mask", 3));
    config.adapter.maximum_detections_per_batch = checked_positive_size(
      "adapter.maximum_detections_per_batch",
      declare_parameter<std::int64_t>(
        "adapter.maximum_detections_per_batch", 32));
    config.adapter.maximum_image_width_px = checked_positive_u32(
      "adapter.maximum_image_width_px",
      declare_parameter<std::int64_t>(
        "adapter.maximum_image_width_px", 1920));
    config.adapter.maximum_image_height_px = checked_positive_u32(
      "adapter.maximum_image_height_px",
      declare_parameter<std::int64_t>(
        "adapter.maximum_image_height_px", 1080));
    config.adapter.minimum_valid_depth_fraction = declare_parameter<double>(
      "adapter.minimum_valid_depth_fraction", 0.25);
    config.adapter.quaternion_norm_tolerance = declare_parameter<double>(
      "adapter.quaternion_norm_tolerance", 1.0e-6);
    config.adapter.rectangle.center_m = declare_parameter<double>(
      "adapter.rectangle.center_uncertainty_m", 0.08);
    config.adapter.rectangle.normal_angle_rad = declare_parameter<double>(
      "adapter.rectangle.normal_uncertainty_rad", 0.04);
    config.adapter.circle.center_m = declare_parameter<double>(
      "adapter.circle.center_uncertainty_m", 0.06);
    config.adapter.circle.normal_angle_rad = declare_parameter<double>(
      "adapter.circle.normal_uncertainty_rad", 0.03);

    config.provenance.tracker_source_instance = checked_positive_u64(
      "provenance.tracker_source_instance",
      declare_parameter<std::int64_t>(
        "provenance.tracker_source_instance", 0));
    config.provenance.world_frame_epoch = checked_positive_u64(
      "provenance.world_frame_epoch",
      declare_parameter<std::int64_t>("provenance.world_frame_epoch", 0));
    config.provenance.monotonic_clock_epoch = checked_positive_u64(
      "provenance.monotonic_clock_epoch",
      declare_parameter<std::int64_t>(
        "provenance.monotonic_clock_epoch", 0));

    config.tracker.association_distance_m = declare_parameter<double>(
      "tracker.association_distance_m", 0.75);
    config.tracker.confirmations_required = checked_positive_size(
      "tracker.confirmations_required",
      declare_parameter<std::int64_t>("tracker.confirmations_required", 3));
    config.tracker.max_age_s = declare_parameter<double>(
      "tracker.max_age_s", 2.0);
    config.tracker.maximum_stable_center_deviation_m =
      declare_parameter<double>(
      "tracker.maximum_stable_center_deviation_m", 0.25);
    config.tracker.maximum_stable_normal_angle_rad =
      declare_parameter<double>(
      "tracker.maximum_stable_normal_angle_rad", 0.20);
    config.tracker.maximum_identity_center_deviation_m =
      declare_parameter<double>(
      "tracker.maximum_identity_center_deviation_m", 0.75);
    config.tracker.maximum_identity_normal_angle_rad =
      declare_parameter<double>(
      "tracker.maximum_identity_normal_angle_rad", 0.35);
    config.tracker.maximum_observations_per_batch = checked_positive_size(
      "tracker.maximum_observations_per_batch",
      declare_parameter<std::int64_t>(
        "tracker.maximum_observations_per_batch", 64));
    config.tracker.maximum_live_tracks = checked_positive_size(
      "tracker.maximum_live_tracks",
      declare_parameter<std::int64_t>("tracker.maximum_live_tracks", 32));
    config.tracker.maximum_consecutive_full_outliers =
      checked_nonnegative_size(
      "tracker.maximum_consecutive_full_outliers",
      declare_parameter<std::int64_t>(
        "tracker.maximum_consecutive_full_outliers", 0));

    const auto leg_gate_counts = declare_parameter<std::vector<std::int64_t>>(
      "course.leg_gate_counts", std::vector<std::int64_t>{3});
    config.course.leg_gate_counts.reserve(leg_gate_counts.size());
    for (const auto count : leg_gate_counts) {
      config.course.leg_gate_counts.push_back(
        checked_positive_size("course.leg_gate_counts", count));
    }
    config.course.allow_incremental_leg_acquisition =
      declare_parameter<bool>(
      "course.allow_incremental_leg_acquisition", false);
    const auto sweep = declare_parameter<std::int64_t>(
      "course.sweep_lateral_sign", 0);
    if (sweep < -1 || sweep > 1) {
      throw std::invalid_argument(
              "course.sweep_lateral_sign must be -1, 0, or 1");
    }
    config.course.sweep_lateral_sign = static_cast<int>(sweep);
    config.course.minimum_track_quality = declare_parameter<double>(
      "course.minimum_track_quality", 0.5);
    config.course.maximum_track_age_s = declare_parameter<double>(
      "course.maximum_track_age_s", 1.0);
    config.course.maximum_row_lateral_residual_m = declare_parameter<double>(
      "course.maximum_row_lateral_residual_m", 0.30);
    config.course.minimum_gate_spacing_m = declare_parameter<double>(
      "course.minimum_gate_spacing_m", 0.75);
    config.course.maximum_gate_spacing_m = declare_parameter<double>(
      "course.maximum_gate_spacing_m", 4.0);
    config.course.maximum_initial_lateral_offset_m = declare_parameter<double>(
      "course.maximum_initial_lateral_offset_m", 0.75);
    config.course.minimum_inter_leg_lateral_offset_m =
      declare_parameter<double>(
      "course.minimum_inter_leg_lateral_offset_m", 1.0);
    config.course.maximum_inter_leg_lateral_offset_m =
      declare_parameter<double>(
      "course.maximum_inter_leg_lateral_offset_m", 1.75);
    config.course.maximum_transition_distance_m = declare_parameter<double>(
      "course.maximum_transition_distance_m", 5.0);
    config.course.maximum_first_gate_backward_m = declare_parameter<double>(
      "course.maximum_first_gate_backward_m", 0.25);
    config.course.maximum_leg_lateral_slope = declare_parameter<double>(
      "course.maximum_leg_lateral_slope", 0.365);
    config.course.target_rebind_radius_m = declare_parameter<double>(
      "course.target_rebind_radius_m", 0.35);
    config.course.completed_exclusion_radius_m = declare_parameter<double>(
      "course.completed_exclusion_radius_m", 0.60);
    config.course.maximum_candidate_tracks = checked_positive_size(
      "course.maximum_candidate_tracks",
      declare_parameter<std::int64_t>(
        "course.maximum_candidate_tracks", 24));
    config.course.maximum_hypotheses = checked_positive_size(
      "course.maximum_hypotheses",
      declare_parameter<std::int64_t>("course.maximum_hypotheses", 4096));
    config.course.maximum_track_aliases_per_slot = checked_positive_size(
      "course.maximum_track_aliases_per_slot",
      declare_parameter<std::int64_t>(
        "course.maximum_track_aliases_per_slot", 4));
    config.course.maximum_retired_tracker_source_instances =
      checked_positive_size(
      "course.maximum_retired_tracker_source_instances",
      declare_parameter<std::int64_t>(
        "course.maximum_retired_tracker_source_instances", 8));
    config.course_start_position_error_radius_m = declare_parameter<double>(
      "course.start_position_error_radius_m", 0.10);

    config.minco.nominal_speed_m_s = declare_parameter<double>(
      "minco.nominal_speed_m_s", 1.0);
    config.minco.minimum_piece_duration_s = declare_parameter<double>(
      "minco.minimum_piece_duration_s", 0.25);
    config.minco.maximum_piece_duration_s = declare_parameter<double>(
      "minco.maximum_piece_duration_s", 3.0);
    config.minco.maximum_total_duration_s = declare_parameter<double>(
      "minco.maximum_total_duration_s", 10.0);
    config.minco.post_terminal_stop_distance_m = declare_parameter<double>(
      "minco.post_terminal_stop_distance_m", 0.50);

    validate_configuration(config);
    return config;
  }

  static void validate_configuration(const NodeConfiguration & config)
  {
    const auto & parser = config.openvins;
    const auto & transform = parser.imu_from_camera_depth_optical;
    if (parser.calibration_id.empty() ||
      contains_invalid_marker(parser.calibration_id))
    {
      throw std::invalid_argument(
              "openvins.calibration_id must identify a reviewed full extrinsic");
    }
    if (!finite(parser.camera_to_imu_offset_s) ||
      !finite_positive(parser.maximum_bracket_gap_s) ||
      !finite_positive(parser.transform_translation_uncertainty_m) ||
      !finite_positive(parser.transform_rotation_uncertainty_rad) ||
      parser.transform_rotation_uncertainty_rad > kPi ||
      parser.maximum_buffered_odometry_samples >
      OpenVinsEventStateParser::kOdometryBufferHardCap)
    {
      throw std::invalid_argument("invalid OpenVINS timing or uncertainty bounds");
    }
    if (!finite(transform.translation.x) ||
      !finite(transform.translation.y) || !finite(transform.translation.z) ||
      !finite(transform.rotation.x) || !finite(transform.rotation.y) ||
      !finite(transform.rotation.z) || !finite(transform.rotation.w))
    {
      throw std::invalid_argument(
              "full IMU-from-depth-optical extrinsic must be finite");
    }
    const double quaternion_norm = std::hypot(
      std::hypot(transform.rotation.x, transform.rotation.y),
      std::hypot(transform.rotation.z, transform.rotation.w));
    if (!finite(quaternion_norm) || quaternion_norm <= 0.0 ||
      std::abs(quaternion_norm - 1.0) > 1.0e-3)
    {
      throw std::invalid_argument(
              "IMU-from-depth-optical quaternion must be normalized");
    }

    const auto & adapter = config.adapter;
    constexpr std::uint8_t known_shapes =
      racing_interfaces::msg::GateDetectionArray::EVALUATED_RECTANGLE |
      racing_interfaces::msg::GateDetectionArray::EVALUATED_CIRCLE;
    if (adapter.world_frame_id != "global" ||
      adapter.required_evaluated_shape_mask == 0U ||
      (adapter.required_evaluated_shape_mask & ~known_shapes) != 0U ||
      adapter.maximum_detections_per_batch > 32U ||
      adapter.maximum_image_width_px > 16384U ||
      adapter.maximum_image_height_px > 16384U ||
      !finite_positive(adapter.minimum_valid_depth_fraction) ||
      adapter.minimum_valid_depth_fraction > 1.0 ||
      !finite_positive(adapter.quaternion_norm_tolerance) ||
      adapter.quaternion_norm_tolerance > 1.0e-3 ||
      !finite_positive(adapter.rectangle.center_m) ||
      !finite_positive(adapter.rectangle.normal_angle_rad) ||
      adapter.rectangle.normal_angle_rad > kPi ||
      !finite_positive(adapter.circle.center_m) ||
      !finite_positive(adapter.circle.normal_angle_rad) ||
      adapter.circle.normal_angle_rad > kPi)
    {
      throw std::invalid_argument("invalid gate observation adapter configuration");
    }

    if (!finite_nonnegative(config.course_start_position_error_radius_m)) {
      throw std::invalid_argument(
              "course.start_position_error_radius_m must be finite and nonnegative");
    }
    const auto & policy = config.minco;
    if (!finite_positive(policy.nominal_speed_m_s) ||
      !finite_positive(policy.minimum_piece_duration_s) ||
      !finite(policy.maximum_piece_duration_s) ||
      policy.maximum_piece_duration_s < policy.minimum_piece_duration_s ||
      !finite(policy.maximum_total_duration_s) ||
      policy.maximum_total_duration_s < policy.minimum_piece_duration_s ||
      !finite_positive(policy.post_terminal_stop_distance_m))
    {
      throw std::invalid_argument("invalid rolling MINCO shadow policy");
    }
  }

  void validate_course_constructor() const
  {
    racing_planning::CourseFrame probe_frame;
    probe_frame.start_position = {0.0, 0.0};
    probe_frame.start_heading_rad = 0.0;
    probe_frame.expected_tracker_source_instance =
      configuration_.provenance.tracker_source_instance;
    probe_frame.world_frame_epoch = configuration_.provenance.world_frame_epoch;
    probe_frame.monotonic_clock_epoch =
      configuration_.provenance.monotonic_clock_epoch;
    probe_frame.start_position_error_radius_m =
      configuration_.course_start_position_error_radius_m;
    racing_planning::SerpentineGateSelector probe{
      configuration_.course, probe_frame};
    (void)probe;
  }

  template<typename Enum>
  void log_rejection(
    const char * stage, const Enum reason,
    const std::uint32_t source_frame_index,
    const builtin_interfaces::msg::Time & stamp) const
  {
    RCLCPP_WARN(
      get_logger(),
      "stage=%s reason=%u source_frame_index=%u sec=%d nanosec=%u",
      stage, wire_reason(reason), source_frame_index,
      static_cast<int>(stamp.sec), static_cast<unsigned int>(stamp.nanosec));
  }

  void initialize_selector(const SealedOpenVinsEventState & event_state)
  {
    if (selector_) {
      return;
    }
    const auto & head = event_state.shadow_head();
    racing_planning::CourseFrame course_frame;
    course_frame.start_position = {
      head.translation.position[0U], head.translation.position[1U]};
    course_frame.start_heading_rad = head.yaw.unwrapped_yaw_rad;
    course_frame.expected_tracker_source_instance =
      runtime_provenance_.tracker_source_instance;
    course_frame.world_frame_epoch = configuration_.provenance.world_frame_epoch;
    course_frame.monotonic_clock_epoch =
      configuration_.provenance.monotonic_clock_epoch;
    course_frame.start_position_error_radius_m =
      configuration_.course_start_position_error_radius_m;

    auto selector = std::make_unique<racing_planning::SerpentineGateSelector>(
      configuration_.course, course_frame);
    course_heading_rad_ = course_frame.start_heading_rad;
    selector_ = std::move(selector);
    RCLCPP_INFO(
      get_logger(),
      "latched shadow course start: x=%.6f y=%.6f yaw=%.6f",
      course_frame.start_position[0U], course_frame.start_position[1U],
      course_frame.start_heading_rad);
  }

  void on_openvins_odometry(const nav_msgs::msg::Odometry & message)
  {
    if (partial_minco_) partial_minco_->ingest(message);
    if (preview_scope_ && preview_scope_->observe_time(now().nanoseconds())) {
      reset_local_preview();
    }
    const auto status = openvins_parser_->ingest_openvins_odometry(message);
    if (status != OpenVinsOdometryIngestStatus::Accepted) {
      log_rejection(
        "openvins_odometry_ingest", status, 0U, message.header.stamp);
      return;
    }
    drain_pending_detections();
  }

  void on_gate_detections(
    racing_interfaces::msg::GateDetectionArray::ConstSharedPtr detections)
  {
    if (preview_scope_ && preview_scope_->observe_time(now().nanoseconds())) {
      reset_local_preview();
    }
    if (pending_detections_.size() == kPendingDetectionHardCap) {
      const auto & dropped = *pending_detections_.front();
      log_rejection(
        "pending_detection_queue",
        PendingDetectionQueueRejectionReason::OverflowDroppedOldest,
        dropped.source_frame_index, dropped.header.stamp);
      pending_detections_.pop_front();
    }
    pending_detections_.push_back(std::move(detections));
    drain_pending_detections();
  }

  void drain_pending_detections()
  {
    while (!pending_detections_.empty()) {
      const auto status = process_gate_detections(
        *pending_detections_.front());
      if (status == PendingDetectionProcessStatus::AwaitingOdometry) {
        return;
      }
      pending_detections_.pop_front();
    }
  }

  PendingDetectionProcessStatus process_gate_detections(
    const racing_interfaces::msg::GateDetectionArray & detections)
  {
    if (preview_scope_) {
      const auto & stamp = detections.header.stamp;
      if (stamp.sec < 0 || stamp.nanosec >= 1000000000U ||
        !preview_scope_->admits(
          static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec,
          now().nanoseconds()))
      {
        log_rejection("local_preview_source_scope", preview_scope_->status(),
          detections.source_frame_index, stamp);
        return PendingDetectionProcessStatus::Consumed;
      }
    }
    auto state_result = openvins_parser_->try_make_event_state(
      detections.header, detections.source_frame_index);
    if (!state_result.accepted()) {
      if (state_result.rejection_reason ==
        OpenVinsEventStateRejectionReason::NoOdometry ||
        state_result.rejection_reason ==
        OpenVinsEventStateRejectionReason::ExtrapolationForbidden)
      {
        return PendingDetectionProcessStatus::AwaitingOdometry;
      }
      log_rejection(
        "openvins_event_state", state_result.rejection_reason,
        detections.source_frame_index, detections.header.stamp);
      return PendingDetectionProcessStatus::Consumed;
    }
    const auto & event_state = *state_result.event_state;

    try {
      initialize_selector(event_state);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(
        get_logger(),
        "stage=selector_start_latch reason=exception source_frame_index=%u sec=%d nanosec=%u detail=%s",
        detections.source_frame_index,
        static_cast<int>(detections.header.stamp.sec),
        static_cast<unsigned int>(detections.header.stamp.nanosec),
        error.what());
      return PendingDetectionProcessStatus::Consumed;
    }

    auto conversion = try_make_gate_observation_batch(
      detections, event_state.global_from_camera(), runtime_provenance_,
      configuration_.adapter);
    if (!conversion.accepted()) {
      log_rejection(
        "gate_observation_conversion", conversion.rejection_reason(),
        detections.source_frame_index, detections.header.stamp);
      return PendingDetectionProcessStatus::Consumed;
    }

    if(partial_minco_) partial_minco_->inspect_full(conversion,event_state);

    auto snapshot_result = try_make_gate_track_event_snapshot(
      configuration_.adapter.world_frame_id, event_state.world_header(),
      std::move(conversion), *admission_);
    if (!snapshot_result.accepted()) {
      log_rejection(
        "gate_track_event", snapshot_result.rejection_reason,
        detections.source_frame_index, detections.header.stamp);
      return PendingDetectionProcessStatus::Consumed;
    }

    const auto tracker_diagnostics =
      admission_->last_successful_update_diagnostics();
    const auto & tracks = snapshot_result.event->snapshot().tracks();
    RCLCPP_DEBUG(
      get_logger(),
      "stage=gate_track_snapshot source_frame_index=%u batch_revision=%llu "
      "input=%u valid=%u associated=%u created=%u discarded=%u ambiguous_tracks=%u live=%zu",
      detections.source_frame_index,
      static_cast<unsigned long long>(
        snapshot_result.event->snapshot().batch_revision()),
      tracker_diagnostics.input_observation_count,
      tracker_diagnostics.valid_observation_count,
      tracker_diagnostics.associated_observation_count,
      tracker_diagnostics.created_track_count,
      tracker_diagnostics.discarded_observation_count,
      tracker_diagnostics.ambiguous_track_count,
      tracks.size());
    for (const auto & track : tracks) {
      RCLCPP_DEBUG(
        get_logger(),
        "stage=gate_track_state source_frame_index=%u track_id=%llu "
        "confirmed=%u latest_partial=%u held_full_geometry=%u "
        "observations=%zu full_observations=%zu "
        "quality=%.6f center=(%.6f,%.6f,%.6f) normal=(%.6f,%.6f,%.6f) "
        "center_error=%.6f normal_error=%.6f geometry_revision=%llu",
        detections.source_frame_index,
        static_cast<unsigned long long>(track.id),
        track.confirmed ? 1U : 0U,
        track.last_observation_partial ? 1U : 0U,
        track.geometry_held_from_prior_full_observation ? 1U : 0U,
        track.observation_count,
        track.full_observation_count,
        track.quality,
        track.center[0], track.center[1], track.center[2],
        track.normal[0], track.normal[1], track.normal[2],
        track.center_error_radius_m,
        track.normal_angle_error_rad,
        static_cast<unsigned long long>(track.geometry_revision));
    }

    // A local preview has no course-start heading authority before acquiring
    // its first target. Empty images during search must not freeze that frame.
    // Retain all tracker evidence; refresh only the uncommitted selector frame
    // on current, confirmed full geometry. After acquisition it stays fixed.
    const double snapshot_time = snapshot_result.event->snapshot().snapshot_time_s();
    if (preview_scope_ && !preview_target_latched_ &&
      std::any_of(tracks.begin(), tracks.end(), [this, snapshot_time](const auto & track) {
        return track.confirmed && !track.last_observation_partial &&
               !track.geometry_held_from_prior_full_observation &&
               track.last_seen_s == snapshot_time &&
               track.quality >= configuration_.course.minimum_track_quality;
      }))
    {
      selector_.reset();
      try {
        initialize_selector(event_state);
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "local preview frame rejected: %s", error.what());
        return PendingDetectionProcessStatus::Consumed;
      }
    }

    auto selected_result = try_select_gate_track_event(
      std::move(*snapshot_result.event), *selector_);
    if (!selected_result.accepted()) {
      log_rejection(
        "gate_track_selection_event", selected_result.rejection_reason,
        detections.source_frame_index, detections.header.stamp);
      return PendingDetectionProcessStatus::Consumed;
    }
    const auto & selected_event = *selected_result.selected_event;

    auto selection_message = try_make_planner_shadow_selection(selected_event);
    if (!selection_message.accepted()) {
      log_rejection(
        "shadow_selection_adapter", selection_message.rejection_reason,
        detections.source_frame_index, detections.header.stamp);
      return PendingDetectionProcessStatus::Consumed;
    }
    if (preview_scope_ && selection_message.message->has_active_target) {
      preview_target_latched_ = true;
    }

    auto build_result = try_build_uncertified_rolling_minco_shadow_event(
      selected_event, event_state, course_heading_rad_, configuration_.minco);
    if (!build_result.accepted()) {
      log_rejection(
        "rolling_minco_event_builder", build_result.rejection_reason,
        detections.source_frame_index, detections.header.stamp);
      return PendingDetectionProcessStatus::Consumed;
    }

    auto result_message = try_make_rolling_minco_shadow_result(
      selected_event, *build_result.build_result,
      build_result.solver_elapsed_ns);
    if (!result_message.accepted()) {
      log_rejection(
        "rolling_minco_result_adapter", result_message.rejection_reason,
        detections.source_frame_index, detections.header.stamp);
      return PendingDetectionProcessStatus::Consumed;
    }

    // The observable pair is emitted in deterministic callback order. Both
    // messages were produced by typed adapters from the same sealed event.
    selection_publisher_->publish(std::move(*selection_message.message));
    rolling_result_publisher_->publish(std::move(*result_message.message));
    return PendingDetectionProcessStatus::Consumed;
  }

  NodeConfiguration configuration_{};
  racing_planning::GateTrackManagerProvenance runtime_provenance_{};
  std::unique_ptr<MissionPreviewScope> preview_scope_{};
  std::string mission_state_{};
  bool preview_target_latched_{false};
  rclcpp::Publisher<racing_interfaces::msg::PlannerPreviewScope>::SharedPtr scope_publisher_{};
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_subscription_{};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_subscription_{};
  rclcpp::TimerBase::SharedPtr scope_clock_timer_{};
  std::unique_ptr<PartialPassageMincoBridge> partial_minco_{};
  std::unique_ptr<OpenVinsEventStateParser> openvins_parser_{};
  std::unique_ptr<GateTrackEventAdmission> admission_{};
  std::unique_ptr<racing_planning::SerpentineGateSelector> selector_{};
  double course_heading_rad_{std::numeric_limits<double>::quiet_NaN()};

  rclcpp::Publisher<racing_interfaces::msg::PlannerShadowSelection>::SharedPtr
    selection_publisher_{};
  rclcpp::Publisher<racing_interfaces::msg::RollingMincoShadowResult>::SharedPtr
    rolling_result_publisher_{};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
    odometry_subscription_{};
  rclcpp::Subscription<racing_interfaces::msg::GateDetectionArray>::SharedPtr
    detections_subscription_{};
  std::deque<racing_interfaces::msg::GateDetectionArray::ConstSharedPtr>
    pending_detections_{};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    parameter_change_guard_{};
};

}  // namespace
}  // namespace racing_planning_ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<racing_planning_ros::RollingMincoShadowNode>(
      rclcpp::NodeOptions{});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::fprintf(
      stderr, "rolling_minco_shadow startup rejected: %s\n", error.what());
    rclcpp::shutdown();
    return 2;
  }
}
