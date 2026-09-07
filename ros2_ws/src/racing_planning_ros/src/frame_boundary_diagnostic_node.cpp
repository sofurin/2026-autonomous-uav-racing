#include "racing_perception_cpp/frame_view_requirement.hpp"
#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_planning_ros/openvins_event_state_parser.hpp"
#include <racing_interfaces/msg/frame_boundary_diagnostic.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <chrono>

namespace racing_planning_ros {
using namespace racing_perception_cpp;
class FrameBoundaryDiagnosticNode : public rclcpp::Node {
  using D = racing_interfaces::msg::FrameBoundaryDiagnostic;
  using Image = sensor_msgs::msg::Image;
public:
  FrameBoundaryDiagnosticNode() : Node("frame_boundary_diagnostic") {
    enabled_ = declare_parameter("enabled", false);
    output_ = create_publisher<D>("/perception/gates/frame_boundary_diagnostic",
        rclcpp::QoS(1).reliable().transient_local());
    if (enabled_) load_configuration();
    parameter_guard_ = add_on_set_parameters_callback([](const auto &) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false; result.reason = "restart diagnostics to change its fixed configuration";
      return result;
    });
    if (!enabled_) { publish(D::STATUS_DISABLED); return; }
    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1).reliable();
    info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/realsense2_camera/depth/camera_info", sensor_qos,
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) { camera_info(*message); });
    depth_ = create_subscription<Image>("/camera/realsense2_camera/depth/image_rect_raw", sensor_qos,
        [this](Image::ConstSharedPtr image) { receive_depth(std::move(image)); });
    odometry_ = create_subscription<nav_msgs::msg::Odometry>("/ov_msckf/odomimu", rclcpp::QoS(128).reliable(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          if (fault_) return;
          const auto status = parser_->ingest_openvins_odometry(*message);
          if (status == OpenVinsOdometryIngestStatus::Accepted) consume();
          else if (status != OpenVinsOdometryIngestStatus::TimestampReplay) fail();
        });
    epoch_input_ = create_subscription<std_msgs::msg::UInt32>("/offboard_mission/target_epoch", 10,
        [this](std_msgs::msg::UInt32::ConstSharedPtr message) {
          if (!epoch_ || *epoch_ != message->data) { epoch_ = message->data; reset_scope(D::STATUS_SCOPE_CHANGED); }
        });
    shape_input_ = create_subscription<std_msgs::msg::String>("/offboard_mission/expected_gate_shape", 10,
        [this](std_msgs::msg::String::ConstSharedPtr message) {
          const bool rectangle = message->data == "rectangle" || message->data == "obs1";
          if (rectangle != rectangle_) {
            rectangle_ = rectangle;
            reset_scope(rectangle ? D::STATUS_SCOPE_CHANGED : D::STATUS_SHAPE_UNSUPPORTED);
          } else if (!rectangle) publish(D::STATUS_SHAPE_UNSUPPORTED);
        });
    mission_input_ = create_subscription<std_msgs::msg::String>("/offboard_mission/state", 10,
        [this](std_msgs::msg::String::ConstSharedPtr message) {
          if (message->data == "takeoff" && mission_ != "takeoff") reset_scope(D::STATUS_SCOPE_CHANGED);
          mission_ = message->data;
        });
    vio_input_ = create_subscription<std_msgs::msg::Bool>("/uav/vio_sanity_ok", 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr message) {
          if (!message->data && vio_seen_valid_) { fail(); return; }
          vio_ok_ = message->data; vio_seen_valid_ |= message->data;
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(25), [this] {
      if (fault_) return;
      const auto clock = now().nanoseconds();
      if (clock < last_clock_ns_) { fail(); return; }
      last_clock_ns_ = clock;
      consume();
      if (fault_ || !epoch_) return;
      const auto result = tracker_->poll(now().nanoseconds(), steady_ns());
      if (result.status == BoundaryTrackStatus::Expired) publish(D::STATUS_EXPIRED);
      else if (result.status == BoundaryTrackStatus::Rejected) fail();
    });
    publish(D::STATUS_WAITING);
  }
private:
  static constexpr uint64_t timeout_ns_ = 500000000;
  static constexpr const char *camera_frame_ = "camera_depth_optical_frame";
  static uint64_t steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  BoundaryTrackContext context() const {
    return {epoch_.value_or(0), world_epoch_, camera_frame_, "global", calibration_id_};
  }
  static uint8_t status_code(BoundaryTrackStatus status) {
    switch (status) {
      case BoundaryTrackStatus::Rejected: return D::STATUS_REJECTED;
      case BoundaryTrackStatus::Missing: return D::STATUS_MISSING;
      case BoundaryTrackStatus::Tentative: return D::STATUS_TENTATIVE;
      case BoundaryTrackStatus::Observed: return D::STATUS_OBSERVED;
      case BoundaryTrackStatus::Unmatched: return D::STATUS_UNMATCHED;
      case BoundaryTrackStatus::Ambiguous: return D::STATUS_AMBIGUOUS;
      case BoundaryTrackStatus::Expired: return D::STATUS_EXPIRED;
    }
    return D::STATUS_INVALID_INPUT;
  }
  void publish(uint8_t status, const Image *source = nullptr, const BoundaryTrackBatch *batch = nullptr,
               const BoundaryTrackResult *result = nullptr) {
    D message;message.header.stamp = now();message.header.frame_id = camera_frame_;
    message.source_instance = instance_;message.scope_generation = generation_;
    message.target_epoch_valid = epoch_.has_value();message.target_epoch = epoch_.value_or(0);
    message.world_epoch = world_epoch_;message.world_frame = "global";message.calibration_id = calibration_id_;
    message.diagnostic_only = true;message.status = fault_ ? D::STATUS_INVALID_INPUT : status;
    message.max_source_age_s = .5;
    if (source) {
      message.source_stamp = source->header.stamp;
      // Rejected input was never admitted as an image event.
      if (status != D::STATUS_REJECTED) message.source_frame_index = source_index_;
    }
    if (batch && result) {
      message.observation_count = batch->candidates.size();message.hypothesis_id = result->hypothesis_id;
      const auto view = assess_frame_view(*batch, *result);
      if (!fault_ && message.status == D::STATUS_OBSERVED && view.requirement != FrameViewRequirement::Unavailable) {
        message.pose_stamp = message.source_stamp;
        message.supported_side_mask = view.supported;message.unknown_side_mask = view.unknown;
        message.image_contact_mask = view.image_contact;
        message.view_requirement = static_cast<uint8_t>(view.requirement);
      } else if (message.status == D::STATUS_OBSERVED) {
        message.status = D::STATUS_INVALID_INPUT;
      }
    }
    output_->publish(message);
  }
  void reset_scope(uint8_t status) {
    source_floor_ns_ = std::max(source_floor_ns_, now().nanoseconds());
    pending_.reset(); ++generation_;
    if (epoch_ && tracker_) tracker_->reset(context(), source_floor_ns_);
    publish(status);
  }
  void fail() { fault_ = true;pending_.reset();publish(D::STATUS_INVALID_INPUT); }
  void camera_info(const sensor_msgs::msg::CameraInfo &message) {
    const CameraIntrinsics c{message.k[0],message.k[4],message.k[2],message.k[5]};
    if (!std::isfinite(c.fx) || !std::isfinite(c.fy) || !std::isfinite(c.cx) || !std::isfinite(c.cy) ||
        c.fx <= 0. || c.fy <= 0. || !message.width || !message.height ||
        message.width > 1920 || message.height > 1080 || message.header.frame_id != camera_frame_) {
      camera_.reset();reset_scope(D::STATUS_INVALID_INPUT);return;
    }
    const bool changed = camera_ && (camera_->fx != c.fx || camera_->fy != c.fy ||
        camera_->cx != c.cx || camera_->cy != c.cy || width_ != message.width || height_ != message.height);
    camera_ = c;width_ = message.width;height_ = message.height;
    if (changed) reset_scope(D::STATUS_SCOPE_CHANGED);
  }
  void receive_depth(Image::ConstSharedPtr image) {
    if (fault_) { publish(D::STATUS_INVALID_INPUT); return; }
    if (!epoch_ || !vio_ok_ || !camera_) { publish(D::STATUS_WAITING); return; }
    if (!rectangle_) { publish(D::STATUS_SHAPE_UNSUPPORTED); return; }
    if (image->header.stamp.sec < 0 || image->header.stamp.nanosec >= 1000000000U) {
      publish(D::STATUS_REJECTED, image.get());return;
    }
    const auto source = rclcpp::Time(image->header.stamp).nanoseconds();
    const auto clock = now().nanoseconds();
    if (source <= last_image_ns_ || source < source_floor_ns_ || source <= 0 || clock < source ||
        clock - source > static_cast<int64_t>(timeout_ns_) || image->header.frame_id != camera_frame_) {
      publish(D::STATUS_REJECTED, image.get());return;
    }
    last_image_ns_ = source;++source_index_;pending_ = std::move(image);pending_received_ns_ = steady_ns();
    publish(D::STATUS_AWAITING_POSE, pending_.get());consume();
  }
  void consume() {
    if (fault_ || !pending_ || !epoch_ || !camera_) return;
    const auto source = rclcpp::Time(pending_->header.stamp).nanoseconds();
    const auto clock = now().nanoseconds();
    if (clock < source || clock - source > static_cast<int64_t>(timeout_ns_) ||
        steady_ns() - pending_received_ns_ > timeout_ns_) {
      reset_scope(D::STATUS_EXPIRED);return;
    }
    auto state = parser_->try_make_event_state(pending_->header, source_index_);
    if (!state.accepted()) {
      if (state.rejection_reason == OpenVinsEventStateRejectionReason::NoOdometry ||
          state.rejection_reason == OpenVinsEventStateRejectionReason::ExtrapolationForbidden) return;
      fail();return;
    }
    const auto image = std::move(pending_);
    if (image->width != width_ || image->height != height_ || image->step < 2 * width_ || image->is_bigendian > 1 ||
        (image->encoding != "16UC1" && image->encoding != "mono16") ||
        image->data.size() < static_cast<size_t>(image->step) * height_) {
      reset_scope(D::STATUS_INVALID_INPUT);return;
    }
    Eigen::Matrix<uint16_t,Eigen::Dynamic,Eigen::Dynamic> depth(height_,width_);
    for (uint32_t y=0;y<height_;++y) for (uint32_t x=0;x<width_;++x) {
      const size_t i = static_cast<size_t>(y)*image->step+2*x;
      depth(y,x) = image->is_bigendian ? (uint16_t(image->data[i])<<8)|image->data[i+1] :
          image->data[i]|(uint16_t(image->data[i+1])<<8);
    }
    const auto [points,pixels] = depth_to_point_cloud(depth,*camera_,.5,3.,6);
    const auto groups = euclidean_cluster_indices(points,.08,25,50000);
    const auto &pose = state.event_state->global_from_camera().target_from_source;
    if (pose.header.stamp != image->header.stamp || pose.child_frame_id != image->header.frame_id ||
        pose.header.frame_id != "global" || state.event_state->source_frame_index() != source_index_) {
      fail();return;
    }
    const auto &p = pose.transform.translation;const auto &q = pose.transform.rotation;
    BoundaryTrackBatch batch{context(),static_cast<uint64_t>(source),static_cast<uint64_t>(source),0,0,{}};
    for (const auto &group:groups) {
      std::vector<Eigen::Vector3d> cloud;cloud.reserve(group.size());
      for (int i:group) cloud.push_back(points[i]);
      const auto observation = observe_frame_boundaries(cloud,*camera_,width_,height_);
      if (!observation) continue;
      const auto candidate = make_boundary_track_candidate(*observation,cloud,{q.w,q.x,q.y,q.z},{p.x,p.y,p.z},
          transform_position_error_,transform_angle_error_,measurement_position_error_,measurement_angle_error_);
      if (!candidate || batch.candidates.size() >= 32) { reset_scope(D::STATUS_INVALID_INPUT);return; }
      batch.candidates.push_back(*candidate);
    }
    batch.source_now_ns = now().nanoseconds();batch.steady_now_ns = steady_ns();
    if (batch.source_now_ns < batch.source_ns || batch.source_now_ns-batch.source_ns > timeout_ns_) {
      reset_scope(D::STATUS_EXPIRED);return;
    }
    const auto result = tracker_->update(batch);
    publish(status_code(result.status),image.get(),&batch,&result);
  }
  void load_configuration() {
    auto number = [this](const std::string &name) {return declare_parameter<double>(name,NAN);};
    auto positive_integer = [this](const std::string &name) {
      const auto v = declare_parameter<int64_t>(name,0);
      if (v <= 0) throw std::invalid_argument("positive configuration required: "+name);
      return static_cast<uint64_t>(v);
    };
    instance_ = positive_integer("source_instance");world_epoch_ = positive_integer("world_epoch");
    BoundaryTrackConfig tracking;tracking.plane_distance_m = number("association.plane_distance_m");
    tracking.support_distance_m = number("association.support_distance_m");
    tracker_ = std::make_unique<FrameBoundaryTracker>(tracking);
    measurement_position_error_ = number("measurement.position_error_m");
    measurement_angle_error_ = number("measurement.normal_error_rad");
    if (!std::isfinite(measurement_position_error_) || measurement_position_error_ <= 0. ||
        !std::isfinite(measurement_angle_error_) || measurement_angle_error_ <= 0. || measurement_angle_error_ > .5)
      throw std::invalid_argument("explicit measurement uncertainty required");
    OpenVinsEventStateParserConfig config;
    calibration_id_ = config.calibration_id = declare_parameter<std::string>("openvins.calibration_id","");
    config.camera_to_imu_offset_s = number("openvins.camera_to_imu_offset_s");
    config.maximum_bracket_gap_s = number("openvins.maximum_bracket_gap_s");
    transform_position_error_ = config.transform_translation_uncertainty_m = number("openvins.transform_translation_uncertainty_m");
    transform_angle_error_ = config.transform_rotation_uncertainty_rad = number("openvins.transform_rotation_uncertainty_rad");
    config.maximum_buffered_odometry_samples = positive_integer("openvins.maximum_buffered_odometry_samples");
    auto &t = config.imu_from_camera_depth_optical.translation;auto &q = config.imu_from_camera_depth_optical.rotation;
    const std::string prefix = "openvins.imu_from_camera_depth_optical.";
    t.x=number(prefix+"translation.x");t.y=number(prefix+"translation.y");t.z=number(prefix+"translation.z");
    q.x=number(prefix+"rotation.x");q.y=number(prefix+"rotation.y");q.z=number(prefix+"rotation.z");q.w=number(prefix+"rotation.w");
    parser_ = std::make_unique<OpenVinsEventStateParser>(config);
  }
  bool enabled_=false,fault_=false,rectangle_=false,vio_ok_=false,vio_seen_valid_=false;
  uint64_t instance_=0,world_epoch_=0,generation_=0,pending_received_ns_=0;
  int64_t source_floor_ns_=0,last_image_ns_=0,last_clock_ns_=0;
  uint32_t source_index_=0,width_=0,height_=0;
  double transform_position_error_=0.,transform_angle_error_=0.,measurement_position_error_=0.,measurement_angle_error_=0.;
  std::string calibration_id_,mission_;std::optional<uint32_t> epoch_;std::optional<CameraIntrinsics> camera_;
  std::unique_ptr<FrameBoundaryTracker> tracker_;std::unique_ptr<OpenVinsEventStateParser> parser_;
  Image::ConstSharedPtr pending_;
  rclcpp::Publisher<D>::SharedPtr output_;
  rclcpp::Subscription<Image>::SharedPtr depth_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_input_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr shape_input_,mission_input_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr vio_input_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};
} // namespace racing_planning_ros

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try { rclcpp::spin(std::make_shared<racing_planning_ros::FrameBoundaryDiagnosticNode>()); }
  catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("frame_boundary_diagnostic"),"%s",error.what());rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
