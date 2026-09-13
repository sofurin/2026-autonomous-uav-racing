#include "racing_perception_cpp/gate_contract.hpp"
#include "racing_perception_cpp/partial_passage_products.hpp"
#include "racing_perception_cpp/passage_freshness.hpp"

#include <racing_interfaces/msg/partial_passage_assessment.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include <chrono>
#include <memory>

namespace racing_perception_cpp {
using Assessment = racing_interfaces::msg::PartialPassageAssessment;

class PartialPassageAssessmentNode : public rclcpp::Node {
public:
  PartialPassageAssessmentNode() : Node("partial_passage_assessment") {
    enabled_ = declare_parameter("assessment_enabled", false);
    batch_enabled_ = declare_parameter("publish_partial_batch", false);
    timeout_s_ = declare_parameter("validity_timeout_s", 0.5);
    guard_ = PassageFreshnessGuard(timeout_s_);
    profile_.name = declare_parameter<std::string>("model_profile", "");
    profile_.outer_width_m = declare_parameter("assumed_outer_width_m", 0.0);
    profile_.outer_heights_m = declare_parameter<std::vector<double>>(
        "assumed_outer_heights_m", std::vector<double>{});
    profile_.opening_width_m = declare_parameter("assumed_opening_width_m", 0.0);
    profile_.opening_height_m = declare_parameter("assumed_opening_height_m", 0.0);
    profile_.pose_error_m = declare_parameter("assumed_pose_error_m", -1.0);
    profile_.footprint.width_m = declare_parameter("assumed_plane_body_width_m", 0.0);
    profile_.footprint.height_m = declare_parameter("assumed_plane_body_height_m", 0.0);
    const double tracking_error = declare_parameter("assumed_tracking_error_m", -1.0);
    profile_.footprint.tracking_error_m = Eigen::Vector2d::Constant(tracking_error);
    profile_.footprint.safety_margin_m = declare_parameter("assumed_safety_margin_m", 0.0);
    if (enabled_) validate_partial_passage_profile(profile_);

    config_.pixel_stride = declare_parameter("pixel_stride", 6);
    config_.cluster_tolerance_m = declare_parameter("cluster_tolerance_m", 0.08);
    config_.min_cluster_points = declare_parameter("min_cluster_points", 25);
    config_.max_depth_m = declare_parameter("max_depth_m", 3.0);
    config_.min_frame_score = 0.18;
    config_.expected_opening_width_m = profile_.opening_width_m;
    config_.expected_opening_height_m = profile_.opening_height_m;
    config_.max_aspect_ratio_log_error = 0.25;
    config_.min_outer_opening_scale = 1.1;
    if (config_.pixel_stride < 1 || config_.min_cluster_points < 1 ||
        !std::isfinite(config_.cluster_tolerance_m) || config_.cluster_tolerance_m <= 0.0 ||
        !std::isfinite(config_.max_depth_m) || config_.max_depth_m <= config_.min_depth_m)
      throw std::invalid_argument("invalid assessment depth sampling configuration");

    const auto output = declare_parameter<std::string>(
        "assessment_topic", "perception/gates/partial_passage_assessment");
    publisher_ = create_publisher<Assessment>(output, rclcpp::QoS(1).reliable().transient_local());
    if(batch_enabled_)batch_publisher_=create_publisher<racing_interfaces::msg::PartialPassageAssessmentBatch>(
      declare_parameter<std::string>("batch_topic", "perception/gates/partial_passage_assessment_batch"),
      rclcpp::QoS(1).reliable().transient_local());
    // Match the deployed RealSense/legacy detector contract and retain only
    // the newest image while reliable DDS completes fragmented depth frames.
    const auto camera_qos = rclcpp::SensorDataQoS().keep_last(1).reliable();
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        declare_parameter<std::string>("camera_info_topic", "/camera/realsense2_camera/depth/camera_info"),
        camera_qos, [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
          const CameraIntrinsics next{message->k[0], message->k[4], message->k[2], message->k[5]};
          if (!std::isfinite(next.fx) || !std::isfinite(next.fy) ||
              !std::isfinite(next.cx) || !std::isfinite(next.cy) || next.fx <= 0 || next.fy <= 0 ||
              message->width == 0 || message->height == 0) {
            camera_.reset();
            invalidate(Assessment::STATUS_INVALID_INPUT);
            return;
          }
          if (camera_ && (camera_->fx != next.fx || camera_->fy != next.fy ||
              camera_->cx != next.cx || camera_->cy != next.cy ||
              image_width_ != message->width || image_height_ != message->height ||
              camera_frame_ != message->header.frame_id))
            invalidate(Assessment::STATUS_INVALID_INPUT);
          camera_ = next;
          image_width_ = message->width;
          image_height_ = message->height;
          camera_frame_ = message->header.frame_id;
        });
    epoch_sub_ = create_subscription<std_msgs::msg::UInt32>(
        declare_parameter<std::string>("target_epoch_topic", "/offboard_mission/target_epoch"), 10,
        [this](std_msgs::msg::UInt32::ConstSharedPtr message) {
          if (guard_.set_epoch(message->data, now().seconds())) {
            epoch_ = message->data;
            invalidate(Assessment::STATUS_TARGET_CHANGED);
          }
        });
    mission_sub_ = create_subscription<std_msgs::msg::String>(
        declare_parameter<std::string>("mission_state_topic", "/offboard_mission/state"), 10,
        [this](std_msgs::msg::String::ConstSharedPtr message) {
          if (message->data == "takeoff" && mission_state_ != "takeoff") {
            source_not_before_s_ = std::max(source_not_before_s_, now().seconds());
            invalidate(Assessment::STATUS_MISSION_RESET);
          }
          mission_state_ = message->data;
        });
    shape_sub_ = create_subscription<std_msgs::msg::String>(
        declare_parameter<std::string>("expected_shape_topic", "/offboard_mission/expected_gate_shape"), 10,
        [this](std_msgs::msg::String::ConstSharedPtr message) {
          try {
            const auto next = parse_expected_gate_shape(message->data);
            if (!shape_input_valid_ || next != expected_shape_) {
              source_not_before_s_ = std::max(source_not_before_s_, now().seconds());
              invalidate(Assessment::STATUS_TARGET_CHANGED);
            }
            expected_shape_ = next;
            shape_input_valid_ = true;
          } catch (const std::invalid_argument &) {
            shape_input_valid_ = false;
            invalidate(Assessment::STATUS_INVALID_INPUT);
          }
        });
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        declare_parameter<std::string>("depth_topic", "/camera/realsense2_camera/depth/image_rect_raw"),
        camera_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_depth(*message); });
    watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
      if (last_status_ != Assessment::STATUS_CONDITIONAL_REGION && !last_batch_nonempty_) return;
      const double source_age = now().seconds() - last_region_source_s_;
      if (guard_.expired(steady_seconds()) || source_age > timeout_s_ || source_age < 0.0)
        invalidate(Assessment::STATUS_STALE);
    });
    invalidate(enabled_ ? Assessment::STATUS_NO_REGION : Assessment::STATUS_DISABLED);
  }

private:
  static double steady_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  std_msgs::msg::Header event_header() {
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = camera_frame_;
    return header;
  }
  Assessment base_message(uint8_t status, const std_msgs::msg::Header &header) const {
    Assessment message;
    message.header = header;
    message.source_frame_index = source_frame_index_;
    message.target_epoch = epoch_;
    message.status = status;
    message.plane_pose.orientation.w = 0.0;
    message.assessment_only = true;
    message.model_profile = profile_.name;
    message.assumed_outer_width_m = profile_.outer_width_m;
    message.assumed_outer_heights_m.assign(
        profile_.outer_heights_m.begin(), profile_.outer_heights_m.end());
    message.assumed_opening_width_m = profile_.opening_width_m;
    message.assumed_opening_height_m = profile_.opening_height_m;
    message.assumed_plane_body_width_m = profile_.footprint.width_m;
    message.assumed_plane_body_height_m = profile_.footprint.height_m;
    message.assumed_pose_error_m = profile_.pose_error_m;
    message.assumed_tracking_error_m = profile_.footprint.tracking_error_m.x();
    message.assumed_safety_margin_m = profile_.footprint.safety_margin_m;
    message.max_source_age_s = timeout_s_;
    return message;
  }
  void publish(Assessment message) {
    last_status_ = message.status;
    publisher_->publish(message);
  }
  void invalidate(uint8_t status) {
    guard_.invalidate();
    auto message=base_message(enabled_ ? status : Assessment::STATUS_DISABLED, event_header());
    publish_batch(make_partial_passage_products(message,{},false).batch);
    publish(std::move(message));
  }
  void publish_batch(racing_interfaces::msg::PartialPassageAssessmentBatch message) {
    last_batch_nonempty_=batch_enabled_ && !message.regions.empty();
    if(batch_publisher_)batch_publisher_->publish(message);
  }
  void on_depth(const sensor_msgs::msg::Image &image) {
    ++source_frame_index_;
    if (!enabled_) {
      auto message=base_message(Assessment::STATUS_DISABLED,image.header);
      publish_batch(make_partial_passage_products(message,{},false).batch);
      publish(std::move(message));
      return;
    }
    try {
      const double stamp = rclcpp::Time(image.header.stamp).seconds();
      const double source_age = now().seconds() - stamp;
      if (!std::isfinite(source_age) || source_age < 0.0 || source_age > timeout_s_ ||
          stamp < source_not_before_s_ || !guard_.accept_frame(stamp, steady_seconds()) ||
          !camera_ || !shape_input_valid_ || image.header.frame_id.empty() ||
          (!camera_frame_.empty() && image.header.frame_id != camera_frame_) ||
          image.width != image_width_ || image.height != image_height_ ||
          image.width > 4096 || image.height > 4096 ||
          (image.encoding != "16UC1" && image.encoding != "mono16") ||
          image.step < 2 * image.width ||
          image.data.size() < static_cast<size_t>(image.step) * image.height) {
        invalidate(Assessment::STATUS_INVALID_INPUT);
        return;
      }
      if (expected_shape_ == ObstacleKind::CircularRing && !batch_enabled_) {
        guard_.invalidate();
        publish(base_message(Assessment::STATUS_NO_REGION, image.header));
        return;
      }
      Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(image.height, image.width);
      for (uint32_t y = 0; y < image.height; ++y) {
        for (uint32_t x = 0; x < image.width; ++x) {
          const size_t index = static_cast<size_t>(y) * image.step + 2 * x;
          depth(y, x) = image.is_bigendian
              ? (static_cast<uint16_t>(image.data[index]) << 8) | image.data[index + 1]
              : image.data[index] | (static_cast<uint16_t>(image.data[index + 1]) << 8);
        }
      }
      const auto point_cloud = depth_to_point_cloud(depth, *camera_, config_.min_depth_m,
          config_.max_depth_m, config_.pixel_stride);
      const auto clusters = euclidean_cluster_indices(point_cloud.first, config_.cluster_tolerance_m,
          config_.min_cluster_points, config_.max_cluster_points);
      std::vector<ConditionalPassageGeometry> candidates;
      for (const auto &indices : clusters) {
        std::vector<Eigen::Vector3d> points;
        points.reserve(indices.size());
        for (int index : indices) points.push_back(point_cloud.first[index]);
        if (auto region = assess_partial_cluster(points, *camera_, image.width, image.height, config_, profile_))
          candidates.push_back(*region);
      }
      if (guard_.expired(steady_seconds()) || now().seconds() - stamp > timeout_s_) {
        invalidate(Assessment::STATUS_STALE);
        return;
      }
      auto products=make_partial_passage_products(base_message(Assessment::STATUS_NO_REGION,image.header),
        candidates,expected_shape_!=ObstacleKind::CircularRing);
      if(products.scalar.status==Assessment::STATUS_CONDITIONAL_REGION ||
          (batch_enabled_ && !products.batch.regions.empty()))last_region_source_s_=stamp;
      else guard_.invalidate();
      publish_batch(std::move(products.batch));
      publish(std::move(products.scalar));
    } catch (const std::exception &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Passage assessment rejected input: %s", error.what());
      invalidate(Assessment::STATUS_INVALID_INPUT);
    }
  }

  bool enabled_ = false, shape_input_valid_ = true, batch_enabled_=false, last_batch_nonempty_=false;
  double timeout_s_ = 0.5, source_not_before_s_ = 0.0, last_region_source_s_ = 0.0;
  uint32_t epoch_ = 0, source_frame_index_ = 0, image_width_ = 0, image_height_ = 0;
  uint8_t last_status_ = Assessment::STATUS_DISABLED;
  std::string camera_frame_, mission_state_;
  std::optional<CameraIntrinsics> camera_;
  std::optional<ObstacleKind> expected_shape_;
  PartialPassageProfile profile_;
  DetectorConfig config_;
  PassageFreshnessGuard guard_{0.5};
  rclcpp::Publisher<Assessment>::SharedPtr publisher_;
  rclcpp::Publisher<racing_interfaces::msg::PartialPassageAssessmentBatch>::SharedPtr batch_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_sub_, shape_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
} // namespace racing_perception_cpp

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<racing_perception_cpp::PartialPassageAssessmentNode>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("partial_passage_assessment"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
