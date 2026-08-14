#include "uav_perception/depth_geometry.hpp"
#include "uav_perception/obs_guidance.hpp"
#include "uav_perception/obs_tracker.hpp"
#include "uav_perception/obs_detector.hpp"
#include "uav_perception/types.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>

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

namespace uav_perception {

class ObsDetectorNode : public rclcpp::Node {
 public:
  ObsDetectorNode() : Node("obs_detector") {
    using namespace std::placeholders;

    depth_topic_ = declare_parameter<std::string>(
        "depth_topic", "/camera/realsense2_camera/depth/image_rect_raw");
    camera_info_topic_ = declare_parameter<std::string>(
        "camera_info_topic", "/camera/realsense2_camera/depth/camera_info");
    pose_topic_ = declare_parameter<std::string>(
        "pose_topic", "/perception/obs/pose");
    size_topic_ = declare_parameter<std::string>(
        "size_topic", "/perception/obs/size");
    opening_size_topic_ = declare_parameter<std::string>(
        "opening_size_topic", "/perception/obs/nominal_opening_size");
    confidence_topic_ = declare_parameter<std::string>(
        "confidence_topic", "/perception/obs/confidence");
    valid_topic_ = declare_parameter<std::string>(
        "valid_topic", "/perception/obs/valid");
    guidance_error_topic_ = declare_parameter<std::string>(
        "guidance_error_topic", "/perception/obs/guidance_error");
    safe_half_topic_ = declare_parameter<std::string>(
        "safe_half_clearance_topic", "/perception/obs/safe_half_clearance");
    geometry_passable_topic_ = declare_parameter<std::string>(
        "geometry_passable_topic", "/perception/obs/geometry_passable");
    centered_topic_ = declare_parameter<std::string>(
        "centered_topic", "/perception/obs/centered");
    guidance_valid_topic_ = declare_parameter<std::string>(
        "guidance_valid_topic", "/perception/obs/guidance_valid");

    const double rate_hz = declare_parameter<double>("processing_rate_hz", 5.0);
    if (rate_hz <= 0.0)
      throw std::invalid_argument("processing_rate_hz must be positive");
    period_ns_ = static_cast<int64_t>(1e9 / rate_hz);

    detector_cfg_.min_depth_m = declare_parameter<double>("min_depth_m", 0.5);
    detector_cfg_.max_depth_m = declare_parameter<double>("max_depth_m", 3.0);
    detector_cfg_.pixel_stride = declare_parameter<int>("pixel_stride", 4);
    detector_cfg_.cluster_tolerance_m =
        declare_parameter<double>("cluster_tolerance_m", 0.06);
    detector_cfg_.min_cluster_points =
        declare_parameter<int>("min_cluster_points", 25);
    detector_cfg_.max_cluster_points =
        declare_parameter<int>("max_cluster_points", 50000);
    detector_cfg_.min_frame_size_m =
        declare_parameter<double>("min_frame_size_m", 0.4);
    detector_cfg_.max_frame_size_m =
        declare_parameter<double>("max_frame_size_m", 2.5);
    detector_cfg_.min_frame_score =
        declare_parameter<double>("min_frame_score", 0.32);
    detector_cfg_.max_plane_rms_m =
        declare_parameter<double>("max_plane_rms_m", 0.08);
    expected_opening_w_ =
        declare_parameter<double>("expected_opening_width_m", 1.2);
    expected_opening_h_ =
        declare_parameter<double>("expected_opening_height_m", 0.7);
    detector_cfg_.expected_opening_width_m = expected_opening_w_;
    detector_cfg_.expected_opening_height_m = expected_opening_h_;
    detector_cfg_.max_aspect_ratio_log_error =
        declare_parameter<double>("max_aspect_ratio_log_error", 0.35);
    detector_cfg_.min_outer_opening_scale =
        declare_parameter<double>("min_outer_opening_scale", 0.0);
    detector_cfg_.min_facing_normal_z =
        declare_parameter<double>("min_facing_normal_z", 0.50);

    passage_ = {expected_opening_w_, expected_opening_h_,
                declare_parameter<double>("airframe_width_m", 0.4),
                declare_parameter<double>("airframe_height_m", 0.4),
                declare_parameter<double>("passage_safety_margin_m", 0.05)};

    body_cx_ = declare_parameter<double>("body_center_x_in_camera_m", 0.0);
    body_cy_ = declare_parameter<double>("body_center_y_in_camera_m", 0.0);

    tracker_ = ObsCenterTracker(TrackerConfig{
        declare_parameter<double>("tracker_smoothing_alpha", 0.35),
        declare_parameter<double>("tracker_max_center_jump_m", 0.45),
        static_cast<int>(declare_parameter<int64_t>("tracker_min_confirmations", 3)),
        declare_parameter<double>("tracker_timeout_s", 0.7)});

    target_lock_ = ObsTargetLock(TargetLockConfig{
        declare_parameter<double>("target_lock_max_horizontal_jump_m", 0.35),
        declare_parameter<double>("target_lock_max_vertical_jump_m", 0.75),
        declare_parameter<double>("target_lock_max_depth_jump_m", 0.35)});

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

    locked_roi_ = {
        declare_parameter<double>("locked_roi_x_min_fraction", 0.15),
        declare_parameter<double>("locked_roi_x_max_fraction", 0.85),
        declare_parameter<double>("locked_roi_y_min_fraction", 0.0),
        declare_parameter<double>("locked_roi_y_max_fraction", 0.90)};



    // --- Publishers ----------------------------------------------------
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic_, 10);
    size_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(size_topic_, 10);
    opening_size_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        opening_size_topic_, 10);
    confidence_pub_ = create_publisher<std_msgs::msg::Float32>(confidence_topic_, 10);
    valid_pub_ = create_publisher<std_msgs::msg::Bool>(valid_topic_, 10);
    guidance_error_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        guidance_error_topic_, 10);
    safe_half_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        safe_half_topic_, 10);
    geometry_passable_pub_ = create_publisher<std_msgs::msg::Bool>(
        geometry_passable_topic_, 10);
    centered_pub_ = create_publisher<std_msgs::msg::Bool>(centered_topic_, 10);
    guidance_valid_pub_ = create_publisher<std_msgs::msg::Bool>(
        guidance_valid_topic_, 10);

    // --- Subscriptions -------------------------------------------------
    auto realsense_qos = rclcpp::SensorDataQoS().keep_last(1);

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic_, realsense_qos,
        std::bind(&ObsDetectorNode::camera_info_callback, this, _1));
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic_, realsense_qos,
        std::bind(&ObsDetectorNode::depth_callback, this, _1));

    RCLCPP_INFO(get_logger(),
                "Obstacle-frame depth detector ready; nominal opening %.2f x %.2f m; "
                "safe center window +/-%.2f x +/-%.2f m",
                expected_opening_w_, expected_opening_h_,
                passage_.safe_half_width_m(), passage_.safe_half_height_m());
  }

 private:
  void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    intrinsics_ = CameraIntrinsics{msg->k[0], msg->k[4], msg->k[2], msg->k[5]};
    frame_id_ = msg->header.frame_id;
  }

  void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (!intrinsics_) return;

    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    if (last_processed_ns_ && (now - *last_processed_ns_ < period_ns_)) return;
    last_processed_ns_ = now;

    const double stamp_s =
        msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

    try {
      if (msg->encoding != "16UC1" && msg->encoding != "mono16")
        throw std::runtime_error("unsupported depth encoding: " + msg->encoding);

      depth_image_ = decode_depth(*msg);

      Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> proc_depth = depth_image_;
      CameraIntrinsics proc_intrinsics = *intrinsics_;
      DetectorConfig proc_cfg = detector_cfg_;

      if (target_lock_.locked()) {
        auto [cropped, cropped_ci] =
            crop_depth_roi(depth_image_, *intrinsics_, locked_roi_[0],
                           locked_roi_[1], locked_roi_[2], locked_roi_[3]);
        proc_depth = cropped;
        proc_intrinsics = cropped_ci;
        proc_cfg = locked_cfg_;
      }

      detections_ = detect_obstacle_frames(proc_depth, proc_intrinsics, proc_cfg);
    } catch (const std::exception& e) {
      errors_++;
      if (errors_ <= 5 || errors_ % 50 == 0)
        RCLCPP_ERROR(get_logger(), "Frame processing error #%d: %s", errors_,
                     e.what());
      return;
    }

    publish_diagnostics(msg->header);
    publish_obs_measurement(msg->header, stamp_s);
  }



  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> decode_depth(
      const sensor_msgs::msg::Image& msg) {
    const int w = static_cast<int>(msg.width);
    const int h = static_cast<int>(msg.height);
    const int step = static_cast<int>(msg.step);
    if (w <= 0 || h <= 0)
      throw std::runtime_error("image dimensions must be positive");
    if (step < w * 2 || step % 2 != 0)
      throw std::runtime_error("step is invalid for a 16-bit single-channel image");

    Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(h, w);
    const uint8_t* src = msg.data.data();

    if (msg.is_bigendian) {
      for (int r = 0; r < h; ++r) {
        for (int c = 0; c < w; ++c) {
          depth(r, c) =
              (static_cast<uint16_t>(src[r * step + c * 2]) << 8) |
              static_cast<uint16_t>(src[r * step + c * 2 + 1]);
        }
      }
    } else {
      for (int r = 0; r < h; ++r) {
        for (int c = 0; c < w; ++c) {
          depth(r, c) =
              static_cast<uint16_t>(src[r * step + c * 2]) |
              (static_cast<uint16_t>(src[r * step + c * 2 + 1]) << 8);
        }
      }
    }
    return depth;
  }

  void publish_diagnostics(const std_msgs::msg::Header& header) {
    auto geo_passable = std_msgs::msg::Bool();
    geo_passable.data = passage_.is_passable();
    geometry_passable_pub_->publish(geo_passable);

    auto safe_half = geometry_msgs::msg::Vector3Stamped();
    safe_half.header = header;
    safe_half.vector.x = passage_.safe_half_width_m();
    safe_half.vector.y = passage_.safe_half_height_m();
    safe_half_pub_->publish(safe_half);
  }


  void publish_obs_measurement(const std_msgs::msg::Header& header, double stamp_s) {
    auto valid = std_msgs::msg::Bool();
    auto centered = std_msgs::msg::Bool();
    auto gv = std_msgs::msg::Bool();
    centered.data = false;
    gv.data = false;

    const ObstacleFrameDetection* sel = nullptr;
    if (!detections_.empty()) {
      std::vector<Eigen::Vector3d> centers;
      for (const auto& d : detections_)
        centers.push_back(d.estimate.center);
      auto idx = target_lock_.select_index(centers);
      if (idx && *idx >= 0 && *idx < static_cast<int>(detections_.size()))
        sel = &detections_[*idx];
    }
    valid.data = (sel != nullptr);

    if (!sel) {
      valid_pub_->publish(valid);
      auto conf = std_msgs::msg::Float32();
      conf.data = 0.0f;
      confidence_pub_->publish(conf);
      if (tracker_.miss(stamp_s)) target_lock_.reset();
      centered_pub_->publish(centered);
      guidance_valid_pub_->publish(gv);
      return;
    }

    valid_pub_->publish(valid);

    const auto& est = sel->estimate;
    const std::string fid = header.frame_id.empty() ? frame_id_ : header.frame_id;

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

    auto size = geometry_msgs::msg::Vector3Stamped();
    size.header = pose.header;
    size.vector.x = est.width;
    size.vector.y = est.height;
    size_pub_->publish(size);

    auto opening = geometry_msgs::msg::Vector3Stamped();
    opening.header = pose.header;
    opening.vector.x = expected_opening_w_;
    opening.vector.y = expected_opening_h_;
    opening_size_pub_->publish(opening);

    auto conf = std_msgs::msg::Float32();
    conf.data = static_cast<float>(
        std::max(0.0, std::min(1.0, est.frame_score)));
    confidence_pub_->publish(conf);

    auto track = tracker_.update(est.center, stamp_s);
    target_lock_.observe(track.center, track.confirmed);

    if (!track.confirmed) {
      centered_pub_->publish(centered);
      guidance_valid_pub_->publish(gv);
      return;
    }

    auto guidance = evaluate_guidance(track.center, body_cx_, body_cy_, passage_);
    auto gerr = geometry_msgs::msg::Vector3Stamped();
    gerr.header = pose.header;
    gerr.vector.x = guidance.horizontal_error_m;
    gerr.vector.y = guidance.vertical_error_m;
    gerr.vector.z = guidance.forward_distance_m;
    guidance_error_pub_->publish(gerr);

    gv.data = true;
    guidance_valid_pub_->publish(gv);
    centered.data = guidance.centered;
    centered_pub_->publish(centered);
  }

  static std::array<double, 4> normal_to_quaternion(
      const Eigen::Vector3d& normal) {
    Eigen::Vector3d n = normal.normalized();
    const double dot = n.z();
    if (dot >= 1.0 - 1e-12) return {0.0, 0.0, 0.0, 1.0};
    if (dot <= -1.0 + 1e-12) return {1.0, 0.0, 0.0, 0.0};
    const double scale = std::sqrt(2.0 * (1.0 + dot));
    return {-n.y() / scale, n.x() / scale, 0.0, scale / 2.0};
  }

  // --- Parameters ------------------------------------------------------
  std::string depth_topic_, camera_info_topic_, pose_topic_, size_topic_,
      opening_size_topic_, confidence_topic_, valid_topic_,
      guidance_error_topic_, safe_half_topic_, geometry_passable_topic_,
      centered_topic_, guidance_valid_topic_;
  int64_t period_ns_ = 0;
  double expected_opening_w_ = 1.2, expected_opening_h_ = 0.7;
  double body_cx_ = 0.0, body_cy_ = 0.0;
  int locked_pixel_stride_ = 4;
  std::array<double, 4> locked_roi_ = {0.15, 0.85, 0.0, 0.90};

  DetectorConfig detector_cfg_;
  DetectorConfig locked_cfg_;
  PassageEnvelope passage_;
  ObsCenterTracker tracker_;
  ObsTargetLock target_lock_;

  // --- State -----------------------------------------------------------
  std::optional<CameraIntrinsics> intrinsics_;
  std::string frame_id_;
  std::optional<int64_t> last_processed_ns_;
  int errors_ = 0;
  Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth_image_;
  std::vector<ObstacleFrameDetection> detections_;

  // --- ROS handles -----------------------------------------------------
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr size_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr opening_size_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr confidence_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr guidance_error_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr safe_half_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr geometry_passable_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr centered_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr guidance_valid_pub_;
};

}  // namespace uav_perception

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<uav_perception::ObsDetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
