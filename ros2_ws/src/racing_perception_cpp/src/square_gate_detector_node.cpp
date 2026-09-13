#include "racing_perception_cpp/depth_geometry.hpp"
#include "racing_perception_cpp/depth_frame_proposals.hpp"
#include "racing_perception_cpp/gate_contract.hpp"
#include "racing_perception_cpp/gate_detection_batch.hpp"
#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/obs_guidance.hpp"
#include "racing_perception_cpp/obs_tracker.hpp"
#include "racing_perception_cpp/timing_stats.hpp"
#include "racing_perception_cpp/processing_rate_limiter.hpp"
#include "racing_perception_cpp/types.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <racing_interfaces/msg/gate_detection_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace racing_perception_cpp {

class SquareGateDetectorNode : public rclcpp::Node {
public:
  SquareGateDetectorNode() : Node("square_gate_detector") {
    using namespace std::placeholders;

    depth_topic_ = declare_parameter<std::string>(
        "depth_topic", "/camera/realsense2_camera/depth/image_rect_raw");
    camera_info_topic_ = declare_parameter<std::string>(
        "camera_info_topic", "/camera/realsense2_camera/depth/camera_info");
    pose_topic_ = declare_parameter<std::string>(
        "pose_topic", "/perception/square_gate/pose");
    normal_topic_ = declare_parameter<std::string>(
        "normal_topic", "/perception/square_gate/normal");
    size_topic_ = declare_parameter<std::string>(
        "size_topic", "/perception/square_gate/size");
    opening_size_topic_ = declare_parameter<std::string>(
        "opening_size_topic", "/perception/square_gate/nominal_opening_size");
    confidence_topic_ = declare_parameter<std::string>(
        "confidence_topic", "/perception/square_gate/confidence");
    shape_topic_ = declare_parameter<std::string>(
        "shape_topic", "/perception/square_gate/shape");
    valid_topic_ = declare_parameter<std::string>(
        "valid_topic", "/perception/square_gate/valid");
    guidance_error_topic_ = declare_parameter<std::string>(
        "guidance_error_topic", "/perception/square_gate/guidance_error");
    safe_half_topic_ = declare_parameter<std::string>(
        "safe_half_clearance_topic",
        "/perception/square_gate/safe_half_clearance");
    geometry_passable_topic_ = declare_parameter<std::string>(
        "geometry_passable_topic", "/perception/square_gate/geometry_passable");
    centered_topic_ = declare_parameter<std::string>(
        "centered_topic", "/perception/square_gate/centered");
    guidance_valid_topic_ = declare_parameter<std::string>(
        "guidance_valid_topic", "/perception/square_gate/guidance_valid");
    expected_shape_topic_ = declare_parameter<std::string>(
        "expected_shape_topic", "/offboard_mission/expected_gate_shape");
    target_epoch_topic_ = declare_parameter<std::string>(
        "target_epoch_topic", "/offboard_mission/target_epoch");
    mission_state_topic_ = declare_parameter<std::string>(
        "mission_state_topic", "/offboard_mission/state");
    detection_array_topic_ = declare_parameter<std::string>(
        "detection_array_topic", "perception/gates/detections");

    const double rate_hz =
        declare_parameter<double>("processing_rate_hz", 30.0);
    if (rate_hz <= 0.0)
      throw std::invalid_argument("processing_rate_hz must be positive");
    period_ns_ = static_cast<int64_t>(1e9 / rate_hz);

    detector_cfg_.min_depth_m = declare_parameter<double>("min_depth_m", 0.5);
    detector_cfg_.max_depth_m = declare_parameter<double>("max_depth_m", 3.0);
    scene_max_depth_m_ = declare_parameter<double>("full_frame_batch_max_depth_m", 4.5);
    if(!std::isfinite(scene_max_depth_m_) || scene_max_depth_m_<=0.)
      throw std::invalid_argument("full_frame_batch_max_depth_m must be positive");
    detector_cfg_.pixel_stride = declare_parameter<int>("pixel_stride", 4);
    detector_cfg_.cluster_tolerance_m =
        declare_parameter<double>("cluster_tolerance_m", 0.06);
    detector_cfg_.min_cluster_points =
        declare_parameter<int>("min_cluster_points", 25);
    detector_cfg_.max_cluster_points =
        declare_parameter<int>("max_cluster_points", 50000);
    detector_cfg_.min_frame_size_m =
        declare_parameter<double>("min_gate_size_m", 0.4);
    detector_cfg_.max_frame_size_m =
        declare_parameter<double>("max_gate_size_m", 2.5);
    detector_cfg_.min_frame_score =
        declare_parameter<double>("min_frame_score", 0.32);
    detector_cfg_.max_plane_rms_m =
        declare_parameter<double>("max_plane_rms_m", 0.08);
    expected_opening_w_ =
        declare_parameter<double>("expected_opening_width_m", 1.2);
    expected_opening_h_ =
        declare_parameter<double>("expected_opening_height_m", 0.7);
    expected_circle_opening_diameter_m_ =
        declare_parameter<double>("expected_circle_opening_diameter_m", 1.0);
    expected_center_height_m_ =
        declare_parameter<double>("expected_center_height_m", 1.5);
    const auto max_detection_batch_size =
        declare_parameter<int64_t>("max_detection_batch_size", 16);
    if (max_detection_batch_size < 1 || max_detection_batch_size > 32)
      throw std::invalid_argument(
          "max_detection_batch_size must be between 1 and 32");
    detection_batch_cfg_ = {
        expected_opening_w_, expected_opening_h_,
        0.5 * expected_circle_opening_diameter_m_,
        static_cast<size_t>(max_detection_batch_size),
        declare_parameter<double>(
            "min_valid_depth_fraction_for_negative_observation", 0.05)};
    validate_gate_detection_batch_config(detection_batch_cfg_);
    detector_cfg_.expected_opening_width_m = expected_opening_w_;
    detector_cfg_.expected_opening_height_m = expected_opening_h_;
    detector_cfg_.max_aspect_ratio_log_error =
        declare_parameter<double>("max_aspect_ratio_log_error", 0.35);
    detector_cfg_.min_outer_opening_scale =
        declare_parameter<double>("min_outer_opening_scale", 0.0);
    detector_cfg_.min_outer_opening_width_scale =
        declare_parameter<double>("min_outer_opening_width_scale", 0.0);
    detector_cfg_.min_outer_opening_height_scale =
        declare_parameter<double>("min_outer_opening_height_scale", 0.0);
    detector_cfg_.min_facing_normal_z =
        declare_parameter<double>("min_facing_normal_z", 0.50);
    detector_cfg_.min_partial_frame_post_length_m = declare_parameter<double>(
        "min_partial_frame_post_length_m", 0.20);
    detector_cfg_.min_partial_frame_crossbar_coverage =
        declare_parameter<double>("min_partial_frame_crossbar_coverage", 0.60);
    detector_cfg_.min_ring_points =
        declare_parameter<int>("min_ring_points", 100);
    detector_cfg_.min_ring_radius_m =
        0.5 * declare_parameter<double>("circle_min_gate_diameter_m", 0.7);
    detector_cfg_.max_ring_radius_m =
        0.5 * declare_parameter<double>("circle_max_gate_diameter_m", 2.0);
    detector_cfg_.min_ring_score =
        declare_parameter<double>("circle_min_frame_score", 0.25);
    detector_cfg_.max_ring_radial_rms_m =
        declare_parameter<double>("circle_max_radial_rms_m", 0.15);
    detector_cfg_.min_ring_angular_coverage =
        declare_parameter<double>("circle_min_angular_coverage", 0.50);
    detector_cfg_.max_ring_kurtosis =
        declare_parameter<double>("max_ring_kurtosis", -0.75);
    detector_cfg_.cross_shape_alias_horizontal_m =
        declare_parameter<double>("cross_shape_alias_horizontal_m", 0.25);
    detector_cfg_.cross_shape_alias_vertical_m =
        declare_parameter<double>("cross_shape_alias_vertical_m", 0.25);
    detector_cfg_.cross_shape_alias_depth_m =
        declare_parameter<double>("cross_shape_alias_depth_m", 0.25);
    enable_circle_detection_ =
        declare_parameter<bool>("enable_circle_detection", false);

    passage_ = {expected_opening_w_, expected_opening_h_,
                declare_parameter<double>("airframe_width_m", 0.4),
                declare_parameter<double>("airframe_height_m", 0.4),
                declare_parameter<double>("passage_safety_margin_m", 0.05)};
    ring_safety_margin_m_ =
        declare_parameter<double>("ring_safety_margin_m", 0.05);

    body_cx_ = declare_parameter<double>("body_center_x_in_camera_m", 0.0);
    body_cy_ = declare_parameter<double>("body_center_y_in_camera_m", 0.0);
    min_guidance_confidence_ =
        declare_parameter<double>("min_guidance_confidence", 0.30);
    if (!std::isfinite(min_guidance_confidence_) ||
        min_guidance_confidence_ < 0.0 || min_guidance_confidence_ > 1.0)
      throw std::invalid_argument("min_guidance_confidence must be in [0, 1]");
    target_lock_min_initial_quality_ = declare_parameter<double>(
        "target_lock_min_initial_quality", 0.18);
    if (!std::isfinite(target_lock_min_initial_quality_) ||
        target_lock_min_initial_quality_ < 0.0 ||
        target_lock_min_initial_quality_ > 1.0)
      throw std::invalid_argument(
          "target_lock_min_initial_quality must be in [0, 1]");
    target_lock_allow_partial_targets_ = declare_parameter<bool>(
        "target_lock_allow_partial_targets", false);

    tracker_ = ObsCenterTracker(TrackerConfig{
        declare_parameter<double>("tracker_smoothing_alpha", 0.35),
        declare_parameter<double>("tracker_max_center_jump_m", 0.45),
        static_cast<int>(
            declare_parameter<int64_t>("tracker_min_confirmations", 3)),
        declare_parameter<double>("tracker_timeout_s", 0.7)});

    target_lock_ = ObsTargetLock(TargetLockConfig{
        declare_parameter<double>("target_lock_max_horizontal_jump_m", 0.35),
        declare_parameter<double>("target_lock_max_vertical_jump_m", 0.75),
        declare_parameter<double>("target_lock_max_depth_jump_m", 0.35),
        target_lock_min_initial_quality_, target_lock_allow_partial_targets_});

    locked_pixel_stride_ = declare_parameter<int>("locked_pixel_stride", 4);
    if (locked_pixel_stride_ < 1)
      throw std::invalid_argument("locked_pixel_stride must be at least one");
    locked_cfg_ = detector_cfg_;
    locked_cfg_.pixel_stride = locked_pixel_stride_;
    locked_cfg_.cluster_tolerance_m =
        declare_parameter<double>("locked_cluster_tolerance_m", 0.10);
    locked_cfg_.max_plane_rms_m =
        declare_parameter<double>("locked_max_plane_rms_m", 0.14);
    locked_cfg_.max_aspect_ratio_log_error =
        declare_parameter<double>("locked_max_aspect_ratio_log_error", 0.42);
    locked_cfg_.min_outer_opening_width_scale =
        declare_parameter<double>("locked_min_outer_opening_width_scale", 0.0);
    locked_cfg_.min_outer_opening_height_scale =
        declare_parameter<double>("locked_min_outer_opening_height_scale", 0.0);
    lookahead_detection_divisor_ =
        declare_parameter<int>("lookahead_detection_divisor", 2);
    full_frame_batch_every_frame_ =
        declare_parameter<bool>("full_frame_batch_every_frame", false);
    depth_frame_proposals_enabled_ =
        declare_parameter<bool>("depth_frame_proposals_enabled", false);
    if (depth_frame_proposals_enabled_ && !full_frame_batch_every_frame_)
      throw std::invalid_argument(
          "depth frame proposals require full_frame_batch_every_frame");
    if (full_frame_batch_every_frame_ && !enable_circle_detection_)
      throw std::invalid_argument(
          "full_frame_batch_every_frame requires circle detection");
    if (lookahead_detection_divisor_ < 1)
      throw std::invalid_argument(
          "lookahead_detection_divisor must be at least one");

    locked_roi_ = {
        declare_parameter<double>("locked_roi_x_min_fraction", 0.15),
        declare_parameter<double>("locked_roi_x_max_fraction", 0.85),
        declare_parameter<double>("locked_roi_y_min_fraction", 0.0),
        declare_parameter<double>("locked_roi_y_max_fraction", 0.90)};

    // --- Publishers ----------------------------------------------------
    pose_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic_, 10);
    normal_pub_ =
        create_publisher<geometry_msgs::msg::Vector3Stamped>(normal_topic_, 10);
    size_pub_ =
        create_publisher<geometry_msgs::msg::Vector3Stamped>(size_topic_, 10);
    opening_size_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        opening_size_topic_, 10);
    confidence_pub_ =
        create_publisher<std_msgs::msg::Float32>(confidence_topic_, 10);
    shape_pub_ = create_publisher<std_msgs::msg::String>(shape_topic_, 10);
    valid_pub_ = create_publisher<std_msgs::msg::Bool>(valid_topic_, 10);
    guidance_error_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        guidance_error_topic_, 10);
    safe_half_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        safe_half_topic_, 10);
    geometry_passable_pub_ =
        create_publisher<std_msgs::msg::Bool>(geometry_passable_topic_, 10);
    centered_pub_ = create_publisher<std_msgs::msg::Bool>(centered_topic_, 10);
    guidance_valid_pub_ =
        create_publisher<std_msgs::msg::Bool>(guidance_valid_topic_, 10);
    detection_array_pub_ =
        create_publisher<racing_interfaces::msg::GateDetectionArray>(
            detection_array_topic_,
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    // --- Subscriptions -------------------------------------------------
    // realsense2_camera publishes depth/infra images with RELIABLE QoS.
    // A best-effort subscription (SensorDataQoS) downgrades the ~814 KB depth
    // image to best-effort delivery: with ~600+ fragments any lost fragment is
    // never retransmitted, so the frame can never be reassembled and the
    // detector silently stops receiving depth after the first few frames.
    // Reliable delivery protects fragmented depth frames. Keep only the newest
    // complete frame so control never consumes an avoidable image backlog.
    auto realsense_qos = rclcpp::SensorDataQoS().keep_last(1).reliable();

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic_, realsense_qos,
        std::bind(&SquareGateDetectorNode::camera_info_callback, this, _1));
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic_, realsense_qos,
        std::bind(&SquareGateDetectorNode::depth_callback, this, _1));

    auto task_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    expected_shape_sub_ = create_subscription<std_msgs::msg::String>(
        expected_shape_topic_, task_qos,
        std::bind(&SquareGateDetectorNode::expected_shape_callback, this, _1));
    target_epoch_sub_ = create_subscription<std_msgs::msg::UInt32>(
        target_epoch_topic_, task_qos,
        std::bind(&SquareGateDetectorNode::target_epoch_callback, this, _1));
    mission_state_sub_ = create_subscription<std_msgs::msg::String>(
        mission_state_topic_, task_qos,
        std::bind(&SquareGateDetectorNode::mission_state_callback, this, _1));

    RCLCPP_INFO(
        get_logger(),
        "C++ multi-shape depth detector ready; nominal opening %.2f x %.2f m; "
        "safe center window +/-%.2f x +/-%.2f m; candidate batch %s",
        expected_opening_w_, expected_opening_h_, passage_.safe_half_width_m(),
        passage_.safe_half_height_m(), detection_array_topic_.c_str());
  }

private:
  void release_target() {
    target_lock_.reset();
    tracker_.reset();
    tracked_ring_radius_m_.reset();
  }

  void expected_shape_callback(const std_msgs::msg::String::SharedPtr msg) {
    try {
      const auto requested = parse_expected_gate_shape(msg->data);
      if (requested != expected_gate_shape_) {
        expected_gate_shape_ = requested;
        release_target();
      }
    } catch (const std::invalid_argument &error) {
      RCLCPP_WARN(get_logger(), "%s", error.what());
    }
  }

  void target_epoch_callback(const std_msgs::msg::UInt32::SharedPtr msg) {
    if (msg->data != target_epoch_) {
      target_epoch_ = msg->data;
      release_target();
    }
  }

  void mission_state_callback(const std_msgs::msg::String::SharedPtr msg) {
    if (mission_state_requires_target_reset(mission_state_, msg->data))
      release_target();
    mission_state_ = msg->data;
  }

  void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    intrinsics_ = CameraIntrinsics{msg->k[0], msg->k[4], msg->k[2], msg->k[5]};
    frame_id_ = msg->header.frame_id;
  }

  void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    const uint32_t source_frame_index = ++source_frame_index_;
    if (!intrinsics_)
      return;

    const auto now =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    if (!processing_limiter_.admit(now,period_ns_))
      return;

    const double stamp_s =
        msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    const auto processing_started = std::chrono::steady_clock::now();
    DetectorTiming frame_timing;
    DetectionPassMetadata pass_metadata;
    std::optional<std::vector<Obstacle>> full_frame_batch;
    bool batch_scan_failed = false;

    try {
      if (msg->encoding != "16UC1" && msg->encoding != "mono16")
        throw std::runtime_error("unsupported depth encoding: " +
                                 msg->encoding);

      depth_image_ = decode_depth(*msg);
      Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> proc_depth =
          depth_image_;
      CameraIntrinsics proc_intrinsics = *intrinsics_;
      DetectorConfig proc_cfg = detector_cfg_;

      const bool target_locked = target_lock_.locked();
      const auto locked_kind = target_lock_.locked_kind();
      const bool square_locked =
          locked_kind == ObstacleKind::SquareFrame;
      auto processing_roi = locked_roi_;
      std::optional<FrameContinuationContext> frame_context;
      std::optional<RingContinuationContext> ring_context;
      if (tracker_.confirmed_at(stamp_s)) {
        if(const auto reference=target_lock_.confirmed_ring_reference())
          ring_context=RingContinuationContext{*reference,*intrinsics_,
            static_cast<int>(msg->width),static_cast<int>(msg->height)};
        if (const auto reference = target_lock_.confirmed_square_reference()) {
          frame_context = FrameContinuationContext{
              *reference, *intrinsics_, static_cast<int>(msg->width),
              static_cast<int>(msg->height)};
          processing_roi = frame_preserving_roi(
              locked_roi_, *reference, *intrinsics_, msg->width, msg->height);
        }
      }
      const auto *frame_reference = frame_context ? &*frame_context : nullptr;
      const auto *ring_reference = ring_context ? &*ring_context : nullptr;
      if (target_locked && square_locked) {
        auto [cropped, cropped_ci] =
            crop_depth_roi(depth_image_, *intrinsics_, processing_roi[0],
                           processing_roi[1], processing_roi[2], processing_roi[3]);
        proc_depth = cropped;
        proc_intrinsics = cropped_ci;
        proc_cfg = locked_cfg_;
      }

      detections_.clear();
      std::vector<Obstacle> ring_continuations;
      const bool run_lookahead =
          processed_frames_ % static_cast<size_t>(lookahead_detection_divisor_) ==
          0;
      const auto pass_plan = detection_pass_plan(
          target_locked, target_locked ? locked_kind : std::nullopt,
          enable_circle_detection_, run_lookahead);
      auto full_cfg=detector_cfg_;
      if(full_frame_batch_every_frame_)
        full_cfg.max_depth_m=std::max(full_cfg.max_depth_m,scene_max_depth_m_);
      if (!target_locked) {
        detections_ = (pass_plan.evaluated_shape_mask &
                       racing_interfaces::msg::GateDetectionArray::
                           EVALUATED_CIRCLE)
                          ? detect_obstacles(
                                depth_image_, *intrinsics_, full_cfg,
                                {ObstacleKind::SquareFrame,
                                 ObstacleKind::CircularRing},
                                &frame_timing, &ring_continuations, frame_reference, ring_reference)
                          : detect_obstacles(depth_image_, *intrinsics_,
                                             full_cfg,
                                             {ObstacleKind::SquareFrame},
                                             &frame_timing, &ring_continuations,
                                             frame_reference, ring_reference);
      } else if (square_locked) {
        detections_ = pass_plan.use_full_frame
                          ? detect_obstacles(
                                depth_image_, *intrinsics_, full_cfg,
                                {ObstacleKind::SquareFrame,
                                 ObstacleKind::CircularRing},
                                &frame_timing, &ring_continuations, frame_reference, ring_reference)
                          : detect_obstacles(proc_depth, proc_intrinsics,
                                             proc_cfg,
                                             {ObstacleKind::SquareFrame},
                                             &frame_timing, &ring_continuations,
                                             frame_reference, ring_reference);
      } else if (enable_circle_detection_) {
        detections_ =
            (pass_plan.evaluated_shape_mask &
             racing_interfaces::msg::GateDetectionArray::EVALUATED_RECTANGLE)
                          ? detect_obstacles(
                                depth_image_, *intrinsics_, full_cfg,
                                {ObstacleKind::SquareFrame,
                                 ObstacleKind::CircularRing},
                                &frame_timing, &ring_continuations, frame_reference, ring_reference)
                          : detect_obstacles(depth_image_, *intrinsics_,
                                             full_cfg,
                                             {ObstacleKind::CircularRing},
                                             &frame_timing, &ring_continuations,
                                             frame_reference, ring_reference);
      }

      pass_metadata.source_frame_index = source_frame_index;
      pass_metadata.source_image_width = msg->width;
      pass_metadata.source_image_height = msg->height;
      pass_metadata.is_full_frame = pass_plan.use_full_frame;
      pass_metadata.evaluated_shape_mask = pass_plan.evaluated_shape_mask;
      if (pass_plan.use_full_frame) {
        pass_metadata.roi.x_offset = 0;
        pass_metadata.roi.y_offset = 0;
        pass_metadata.roi.width = msg->width;
        pass_metadata.roi.height = msg->height;
        pass_metadata.valid_depth_fraction = sampled_valid_depth_fraction(
            frame_timing.point_count, static_cast<size_t>(depth_image_.rows()),
            static_cast<size_t>(depth_image_.cols()),
            detector_cfg_.pixel_stride);
      } else {
        pass_metadata.roi.x_offset = static_cast<uint32_t>(
            std::floor(static_cast<double>(msg->width) * processing_roi[0]));
        pass_metadata.roi.y_offset = static_cast<uint32_t>(
            std::floor(static_cast<double>(msg->height) * processing_roi[2]));
        pass_metadata.roi.width = static_cast<uint32_t>(proc_depth.cols());
        pass_metadata.roi.height = static_cast<uint32_t>(proc_depth.rows());
        pass_metadata.valid_depth_fraction = sampled_valid_depth_fraction(
            frame_timing.point_count, static_cast<size_t>(proc_depth.rows()),
            static_cast<size_t>(proc_depth.cols()), proc_cfg.pixel_stride);
      }
      // Completed clipped views remain explicitly partial in the typed batch.
      // Legacy shape retention still requires a fresh same-cluster fit;
      // expected-shape filtering and all existing tracking checks still apply.
      obstacles_ = target_tracking_obstacles(detections_, ring_continuations,
                                             target_lock_);
      obstacles_.erase(std::remove_if(obstacles_.begin(), obstacles_.end(),
                                      [this](const Obstacle &obstacle) {
                                        return obstacle.center.z()>detector_cfg_.max_depth_m ||
                                            !gate_matches_expected_shape(
                                            obstacle.kind,
                                            expected_gate_shape_);
                                      }),
                       obstacles_.end());
      std::sort(obstacles_.begin(), obstacles_.end(),
                [](const Obstacle &a, const Obstacle &b) {
                  return a.center.z() < b.center.z();
                });
      if (needs_full_frame_batch_pass(pass_plan, full_frame_batch_every_frame_)) {
        // Reuse an existing full dual-shape pass whenever possible. Otherwise
        // scan the SAME image with the normal full-frame detector. Keep the
        // legacy ROI results and tracker inputs untouched; never relabel them.
        DetectorTiming batch_timing;
        try {
          full_frame_batch = detect_obstacles(
              depth_image_, *intrinsics_, full_cfg,
              {ObstacleKind::SquareFrame, ObstacleKind::CircularRing},
              &batch_timing, nullptr, frame_reference, ring_reference);
          pass_metadata.is_full_frame = true;
          pass_metadata.evaluated_shape_mask =
              racing_interfaces::msg::GateDetectionArray::EVALUATED_RECTANGLE |
              racing_interfaces::msg::GateDetectionArray::EVALUATED_CIRCLE;
          pass_metadata.roi.x_offset = pass_metadata.roi.y_offset = 0;
          pass_metadata.roi.width = msg->width;
          pass_metadata.roi.height = msg->height;
          pass_metadata.valid_depth_fraction = sampled_valid_depth_fraction(
              batch_timing.point_count, msg->height, msg->width,
              detector_cfg_.pixel_stride);
        } catch (const std::exception &error) {
          // An optional batch failure cannot suppress legacy guidance or
          // publish old/ROI detections as current complete scene evidence.
          batch_scan_failed = true;
          RCLCPP_ERROR(get_logger(), "Supplemental batch scan failed: %s", error.what());
        }
        frame_timing.point_cloud_ms += batch_timing.point_cloud_ms;
        frame_timing.clustering_ms += batch_timing.clustering_ms;
        frame_timing.square_ms += batch_timing.square_ms;
        frame_timing.ring_ms += batch_timing.ring_ms;
        frame_timing.point_count += batch_timing.point_count;
        frame_timing.cluster_count += batch_timing.cluster_count;
      }
      if (depth_frame_proposals_enabled_ && !batch_scan_failed) {
        const auto started=std::chrono::steady_clock::now();
        const auto supplement=detect_depth_frame_proposals(
            depth_image_,*intrinsics_,full_cfg);
        full_frame_batch=merge_depth_frame_proposals(
            full_frame_batch ? *full_frame_batch : detections_,supplement);
        frame_timing.square_ms+=1000.*std::chrono::duration<double>(
            std::chrono::steady_clock::now()-started).count();
        if(supplement.overflow)
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
              "Depth frame proposal budget exceeded; retained original batch");
      }
    } catch (const std::exception &e) {
      errors_++;
      if (errors_ <= 5 || errors_ % 50 == 0)
        RCLCPP_ERROR(get_logger(), "Frame processing error #%d: %s", errors_,
                     e.what());
      return;
    }

    const double processing_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      processing_started)
            .count();
    ++processed_frames_;
    detected_frames_ += !obstacles_.empty() ? 1U : 0U;
    processing_total_s_ += processing_s;
    detector_timing_total_.point_cloud_ms += frame_timing.point_cloud_ms;
    detector_timing_total_.clustering_ms += frame_timing.clustering_ms;
    detector_timing_total_.square_ms += frame_timing.square_ms;
    detector_timing_total_.ring_ms += frame_timing.ring_ms;
    detector_timing_total_.point_count += frame_timing.point_count;
    detector_timing_total_.cluster_count += frame_timing.cluster_count;
    processing_samples_ms_.push_back(1000.0 * processing_s);
    constexpr size_t kLatencyWindowSize = 200;
    if (processing_samples_ms_.size() > kLatencyWindowSize)
      processing_samples_ms_.erase(processing_samples_ms_.begin());
    if (processed_frames_ == 1 || processed_frames_ % 25 == 0) {
      const double p50_ms =
          latency_percentile_ms(processing_samples_ms_, 0.50);
      const double p95_ms =
          latency_percentile_ms(processing_samples_ms_, 0.95);
      const double max_ms = *std::max_element(processing_samples_ms_.begin(),
                                              processing_samples_ms_.end());
      RCLCPP_INFO(
          get_logger(),
          "Gate detector processed %zu frames; detections=%zu; mean=%.1f ms; "
          "window_p50=%.1f ms; window_p95=%.1f ms; window_max=%.1f ms",
          processed_frames_, detected_frames_,
          1000.0 * processing_total_s_ /
          static_cast<double>(processed_frames_),
          p50_ms, p95_ms, max_ms);
      const double frame_count = static_cast<double>(processed_frames_);
      const double measured_stage_total_ms =
          detector_timing_total_.point_cloud_ms +
          detector_timing_total_.clustering_ms +
          detector_timing_total_.square_ms + detector_timing_total_.ring_ms;
      RCLCPP_INFO(
          get_logger(),
          "Gate detector stage means: cloud=%.1f ms; cluster=%.1f ms; "
          "square=%.1f ms; ring=%.1f ms; other=%.1f ms; points=%.0f; "
          "clusters=%.1f",
          detector_timing_total_.point_cloud_ms / frame_count,
          detector_timing_total_.clustering_ms / frame_count,
          detector_timing_total_.square_ms / frame_count,
          detector_timing_total_.ring_ms / frame_count,
          (1000.0 * processing_total_s_ - measured_stage_total_ms) /
              frame_count,
          static_cast<double>(detector_timing_total_.point_count) / frame_count,
          static_cast<double>(detector_timing_total_.cluster_count) /
              frame_count);
    }

    publish_obs_measurement(msg->header, stamp_s);
    if (!batch_scan_failed)
      publish_detection_array(msg->header, pass_metadata,
                              full_frame_batch ? *full_frame_batch : detections_);
  }

  void publish_detection_array(const std_msgs::msg::Header &header,
                               const DetectionPassMetadata &metadata,
                               const std::vector<Obstacle> &batch_detections) {
    try {
      auto batch_header = header;
      if (batch_header.frame_id.empty())
        batch_header.frame_id = frame_id_;
      detection_array_pub_->publish(make_gate_detection_array(
          batch_header, metadata, batch_detections, detection_batch_cfg_));
    } catch (const std::exception &error) {
      ++batch_publication_errors_;
      if (batch_publication_errors_ <= 5 ||
          batch_publication_errors_ % 50 == 0) {
        RCLCPP_ERROR(get_logger(), "Candidate batch publication error #%d: %s",
                     batch_publication_errors_, error.what());
      }
    }
  }

  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic>
  decode_depth(const sensor_msgs::msg::Image &msg) {
    const int w = static_cast<int>(msg.width);
    const int h = static_cast<int>(msg.height);
    const int step = static_cast<int>(msg.step);
    if (w <= 0 || h <= 0)
      throw std::runtime_error("image dimensions must be positive");
    if (step < w * 2 || step % 2 != 0)
      throw std::runtime_error(
          "step is invalid for a 16-bit single-channel image");

    Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(h, w);
    const uint8_t *src = msg.data.data();

    if (msg.is_bigendian) {
      for (int r = 0; r < h; ++r) {
        for (int c = 0; c < w; ++c) {
          depth(r, c) = (static_cast<uint16_t>(src[r * step + c * 2]) << 8) |
                        static_cast<uint16_t>(src[r * step + c * 2 + 1]);
        }
      }
    } else {
      for (int r = 0; r < h; ++r) {
        for (int c = 0; c < w; ++c) {
          depth(r, c) = static_cast<uint16_t>(src[r * step + c * 2]) |
                        (static_cast<uint16_t>(src[r * step + c * 2 + 1]) << 8);
        }
      }
    }
    return depth;
  }

  RingPassageEnvelope ring_passage(
      const std::optional<double> &measured_radius_m = std::nullopt) const {
    const double nominal_radius_m =
        0.5 * expected_circle_opening_diameter_m_;
    const double opening_radius_m = measured_radius_m
                                        ? effective_ring_opening_radius(
                                              nominal_radius_m,
                                              *measured_radius_m,
                                              detector_cfg_.min_ring_radius_m,
                                              detector_cfg_.max_ring_radius_m)
                                        : nominal_radius_m;
    return RingPassageEnvelope{
        opening_radius_m,
        0.5 * std::hypot(passage_.airframe_width_m, passage_.airframe_height_m),
        ring_safety_margin_m_};
  }

  void update_tracked_ring_radius(double measured_radius_m) {
    if (!std::isfinite(measured_radius_m) ||
        measured_radius_m < detector_cfg_.min_ring_radius_m ||
        measured_radius_m > detector_cfg_.max_ring_radius_m)
      return;
    if (!tracked_ring_radius_m_) {
      tracked_ring_radius_m_ = measured_radius_m;
      return;
    }
    // Match the center tracker smoothing so a single noisy radius fit cannot
    // suddenly widen or shrink the control-facing passage envelope.
    constexpr double kRingRadiusSmoothingAlpha = 0.35;
    *tracked_ring_radius_m_ =
        kRingRadiusSmoothingAlpha * measured_radius_m +
        (1.0 - kRingRadiusSmoothingAlpha) * *tracked_ring_radius_m_;
  }

  void publish_diagnostics(const std_msgs::msg::Header &header,
                           const std::optional<ObstacleKind> &selected_kind,
                           const std::optional<double> &ring_radius_m =
                               std::nullopt) {
    const bool circle =
        selected_kind && *selected_kind == ObstacleKind::CircularRing;
    const auto circle_envelope = ring_passage(circle ? ring_radius_m
                                                   : std::nullopt);
    auto geo_passable = std_msgs::msg::Bool();
    geo_passable.data =
        circle ? circle_envelope.is_passable() : passage_.is_passable();
    geometry_passable_pub_->publish(geo_passable);

    auto safe_half = geometry_msgs::msg::Vector3Stamped();
    safe_half.header = header;
    safe_half.vector.x = circle ? circle_envelope.safe_half_radius_m()
                                : passage_.safe_half_width_m();
    safe_half.vector.y = circle ? circle_envelope.safe_half_radius_m()
                                : passage_.safe_half_height_m();
    safe_half_pub_->publish(safe_half);
  }

  void publish_obs_measurement(const std_msgs::msg::Header &header,
                               double stamp_s) {
    auto valid = std_msgs::msg::Bool();
    auto centered = std_msgs::msg::Bool();
    auto gv = std_msgs::msg::Bool();
    centered.data = false;
    gv.data = false;

    const Obstacle *sel = nullptr;
    if (!obstacles_.empty()) {
      const auto selection = target_lock_.select_target(obstacles_);
      if (selection && selection->index >= 0 &&
          selection->index < static_cast<int>(obstacles_.size())) {
        if (selection->restart_confirmation) {
          tracker_.reset();
          tracked_ring_radius_m_.reset();
          target_lock_.begin_reclassification(obstacles_[selection->index]);
        }
        sel = &obstacles_[selection->index];
      }
    }
    const auto selection_validity =
        observation_validity(sel != nullptr, false, false);
    valid.data = selection_validity.valid;

    if (!sel) {
      publish_diagnostics(header, std::nullopt);
      valid_pub_->publish(valid);
      auto conf = std_msgs::msg::Float32();
      conf.data = 0.0f;
      confidence_pub_->publish(conf);
      auto shape = std_msgs::msg::String();
      shape.data = "";
      shape_pub_->publish(shape);
      if (tracker_.miss(stamp_s)) {
        target_lock_.release_tracking_reference();
        tracked_ring_radius_m_.reset();
      }
      centered_pub_->publish(centered);
      guidance_valid_pub_->publish(gv);
      return;
    }

    valid_pub_->publish(valid);

    const auto &est = *sel;
    const auto track = tracker_.update(est.center, stamp_s);
    if (est.kind != ObstacleKind::CircularRing) {
      tracked_ring_radius_m_.reset();
    } else if (track.observation_accepted && track.confirmed) {
      update_tracked_ring_radius(est.radius);
    }
    const std::optional<double> active_ring_radius =
        est.kind == ObstacleKind::CircularRing && track.confirmed
            ? tracked_ring_radius_m_
            : std::nullopt;
    publish_diagnostics(header, std::optional<ObstacleKind>(est.kind),
                        active_ring_radius);
    if (!track.observation_accepted) {
      // Keep the confirmed identity without refreshing any control-facing
      // pose/normal/confidence or guidance from the rejected observation.
      // The unselected raw hypotheses remain available in the typed batch.
      centered_pub_->publish(centered);
      guidance_valid_pub_->publish(gv);
      return;
    }
    Obstacle tracked_estimate = est;
    tracked_estimate.center = track.center;
    target_lock_.observe(tracked_estimate, track.confirmed);
    const std::string fid =
        header.frame_id.empty() ? frame_id_ : header.frame_id;

    auto pose = geometry_msgs::msg::PoseStamped();
    pose.header = header;
    pose.header.frame_id = fid;
    pose.pose.position.x = est.center.x();
    pose.pose.position.y = est.center.y();
    pose.pose.position.z = est.center.z();
    auto q = normal_to_quaternion(est.normal);
    pose.pose.orientation.x = q[0];
    pose.pose.orientation.y = q[1];
    pose.pose.orientation.z = q[2];
    pose.pose.orientation.w = q[3];
    pose_pub_->publish(pose);

    auto normal = geometry_msgs::msg::Vector3Stamped();
    normal.header = pose.header;
    normal.vector.x = est.normal.x();
    normal.vector.y = est.normal.y();
    normal.vector.z = est.normal.z();
    normal_pub_->publish(normal);

    auto size = geometry_msgs::msg::Vector3Stamped();
    size.header = pose.header;
    if (est.kind == ObstacleKind::CircularRing) {
      size.vector.x = 2.0 * est.radius;
      size.vector.y = 2.0 * est.radius;
    } else {
      size.vector.x = est.width;
      size.vector.y = est.height;
    }
    size_pub_->publish(size);

    auto opening = geometry_msgs::msg::Vector3Stamped();
    opening.header = pose.header;
    if (est.kind == ObstacleKind::CircularRing) {
      opening.vector.x = expected_circle_opening_diameter_m_;
      opening.vector.y = expected_circle_opening_diameter_m_;
    } else {
      opening.vector.x = expected_opening_w_;
      opening.vector.y = expected_opening_h_;
    }
    opening_size_pub_->publish(opening);

    auto conf = std_msgs::msg::Float32();
    conf.data = static_cast<float>(
        std::clamp(obstacle_guidance_confidence(est), 0.0, 1.0));
    confidence_pub_->publish(conf);
    auto shape = std_msgs::msg::String();
    shape.data = gate_shape_name(est.kind);
    shape_pub_->publish(shape);

    // A detector-level target can be tracked before its confidence is high
    // enough for guidance.  Keep valid=true and the target identity alive, but
    // keep guidance_valid=false until both tracking confirmation and the
    // conservative guidance threshold are satisfied.
    const bool guidance_eligible =
        is_guidance_eligible(est, min_guidance_confidence_);
    const auto publication_validity =
        observation_validity(true, track.confirmed && track.observation_accepted,
                             guidance_eligible);
    if (!publication_validity.guidance_valid) {
      centered_pub_->publish(centered);
      guidance_valid_pub_->publish(gv);
      return;
    }

    const auto guidance =
        est.kind == ObstacleKind::CircularRing
            ? evaluate_ring_guidance(track.center, body_cx_, body_cy_,
                                     ring_passage(active_ring_radius))
            : evaluate_guidance(track.center, body_cx_, body_cy_, passage_);
    auto gerr = geometry_msgs::msg::Vector3Stamped();
    gerr.header = pose.header;
    gerr.vector.x = guidance.horizontal_error_m;
    gerr.vector.y = guidance.vertical_error_m;
    gerr.vector.z = guidance.forward_distance_m;
    guidance_error_pub_->publish(gerr);

    gv.data = publication_validity.guidance_valid;
    guidance_valid_pub_->publish(gv);
    centered.data = guidance.centered;
    centered_pub_->publish(centered);
  }

  static std::array<double, 4>
  normal_to_quaternion(const Eigen::Vector3d &normal) {
    Eigen::Vector3d n = normal.normalized();
    const double dot = n.z();
    if (dot >= 1.0 - 1e-12)
      return {0.0, 0.0, 0.0, 1.0};
    if (dot <= -1.0 + 1e-12)
      return {1.0, 0.0, 0.0, 0.0};
    const double scale = std::sqrt(2.0 * (1.0 + dot));
    return {-n.y() / scale, n.x() / scale, 0.0, scale / 2.0};
  }

  // --- Parameters ------------------------------------------------------
  std::string depth_topic_, camera_info_topic_, pose_topic_, normal_topic_,
      size_topic_, opening_size_topic_, confidence_topic_, shape_topic_,
      valid_topic_, guidance_error_topic_, safe_half_topic_,
      geometry_passable_topic_, centered_topic_, guidance_valid_topic_;
  std::string expected_shape_topic_, target_epoch_topic_, mission_state_topic_;
  std::string detection_array_topic_;
  bool enable_circle_detection_ = false;
  int64_t period_ns_ = 0;
  double expected_opening_w_ = 1.2, expected_opening_h_ = 0.7;
  double expected_circle_opening_diameter_m_ = 1.0;
  double expected_center_height_m_ = 1.5;
  double body_cx_ = 0.0, body_cy_ = 0.0;
  double min_guidance_confidence_ = 0.30;
  double target_lock_min_initial_quality_ = 0.18;
  bool target_lock_allow_partial_targets_ = false;
  double ring_safety_margin_m_ = 0.05;
  int locked_pixel_stride_ = 4;
  int lookahead_detection_divisor_ = 2;
  bool full_frame_batch_every_frame_ = false;
  bool depth_frame_proposals_enabled_ = false;
  double scene_max_depth_m_ = 4.5;
  std::array<double, 4> locked_roi_ = {0.15, 0.85, 0.0, 0.90};

  DetectorConfig detector_cfg_;
  DetectorConfig locked_cfg_;
  GateDetectionBatchConfig detection_batch_cfg_;
  PassageEnvelope passage_;
  ObsCenterTracker tracker_;
  ObsTargetLock target_lock_;

  // --- State -----------------------------------------------------------
  std::optional<CameraIntrinsics> intrinsics_;
  std::optional<ObstacleKind> expected_gate_shape_;
  uint32_t target_epoch_ = 0;
  std::string mission_state_;
  std::string frame_id_;
  ProcessingRateLimiter processing_limiter_;
  int errors_ = 0;
  int batch_publication_errors_ = 0;
  uint32_t source_frame_index_ = 0;
  size_t processed_frames_ = 0;
  size_t detected_frames_ = 0;
  double processing_total_s_ = 0.0;
  DetectorTiming detector_timing_total_;
  std::vector<double> processing_samples_ms_;
  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth_image_;
  std::vector<Obstacle> detections_;
  std::vector<Obstacle> obstacles_;
  // Confirmed-ring radius used for the circular passage envelope.  It is
  // reset with the target lifecycle and smoothed before reaching guidance.
  std::optional<double> tracked_ring_radius_m_;

  // --- ROS handles -----------------------------------------------------
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
      camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr expected_shape_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr target_epoch_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_state_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr normal_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr size_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr
      opening_size_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr confidence_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr shape_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr
      guidance_error_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr
      safe_half_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr geometry_passable_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr centered_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr guidance_valid_pub_;
  rclcpp::Publisher<racing_interfaces::msg::GateDetectionArray>::SharedPtr
      detection_array_pub_;
};

} // namespace racing_perception_cpp

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<racing_perception_cpp::SquareGateDetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
