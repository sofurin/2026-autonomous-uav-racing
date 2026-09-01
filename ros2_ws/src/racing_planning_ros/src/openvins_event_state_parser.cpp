#include "racing_planning_ros/openvins_event_state_parser.hpp"

#include "racing_planning_ros/ros_event_time_token.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string_view>
#include <utility>

namespace racing_planning_ros
{
namespace
{

constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;
constexpr long double kNanosecondsPerSecondLongDouble = 1000000000.0L;
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kQuaternionNormTolerance = 1.0e-3;
constexpr std::size_t kCalibrationIdHardCap = 256U;
constexpr std::string_view kGlobalFrameId{"global"};
constexpr std::string_view kImuFrameId{"imu"};
constexpr std::string_view kCameraFrameId{"camera_depth_optical_frame"};

struct BufferedOdometrySample final
{
  builtin_interfaces::msg::Time stamp{};
  std::int64_t stamp_ns{0};
  Eigen::Vector3d position_global_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_global_m_s{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond global_from_imu{Eigen::Quaterniond::Identity()};
};

enum class NumericSampleStatus : std::uint8_t
{
  Valid,
  InvalidNumericState,
  InvalidQuaternion,
};

bool finite_positive(const double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

bool valid_stamp(const builtin_interfaces::msg::Time & value) noexcept
{
  return value.sec >= 0 &&
         value.nanosec < static_cast<std::uint32_t>(kNanosecondsPerSecond) &&
         (value.sec != 0 || value.nanosec != 0U);
}

std::int64_t stamp_nanoseconds(
  const builtin_interfaces::msg::Time & value) noexcept
{
  return static_cast<std::int64_t>(value.sec) * kNanosecondsPerSecond +
         static_cast<std::int64_t>(value.nanosec);
}

bool same_stamp(
  const builtin_interfaces::msg::Time & left,
  const builtin_interfaces::msg::Time & right) noexcept
{
  return left.sec == right.sec && left.nanosec == right.nanosec;
}

bool finite_vector(const Eigen::Vector3d & value) noexcept
{
  return value.array().isFinite().all();
}

void canonicalize_quaternion_sign(Eigen::Quaterniond & value) noexcept
{
  const bool negate = value.w() < 0.0 ||
    (value.w() == 0.0 &&
    (value.x() < 0.0 ||
    (value.x() == 0.0 &&
    (value.y() < 0.0 || (value.y() == 0.0 && value.z() < 0.0)))));
  if (negate) {
    value.coeffs() *= -1.0;
  }
}

bool normalize_quaternion(
  const geometry_msgs::msg::Quaternion & input,
  Eigen::Quaterniond & output) noexcept
{
  output = Eigen::Quaterniond(input.w, input.x, input.y, input.z);
  if (!output.coeffs().array().isFinite().all()) {
    return false;
  }
  const double norm = output.norm();
  if (!std::isfinite(norm) || norm <= 0.0 ||
    std::abs(norm - 1.0) > kQuaternionNormTolerance)
  {
    return false;
  }
  output.normalize();
  canonicalize_quaternion_sign(output);
  return output.coeffs().array().isFinite().all();
}

bool finite_transform_translation(
  const geometry_msgs::msg::Transform & transform) noexcept
{
  return std::isfinite(transform.translation.x) &&
         std::isfinite(transform.translation.y) &&
         std::isfinite(transform.translation.z);
}

bool valid_config(
  const OpenVinsEventStateParserConfig & config,
  Eigen::Quaterniond & normalized_imu_from_camera) noexcept
{
  return !config.calibration_id.empty() &&
         config.calibration_id.size() <= kCalibrationIdHardCap &&
         std::isfinite(config.camera_to_imu_offset_s) &&
         finite_positive(config.maximum_bracket_gap_s) &&
         finite_positive(config.transform_translation_uncertainty_m) &&
         finite_positive(config.transform_rotation_uncertainty_rad) &&
         config.transform_rotation_uncertainty_rad <= kPi &&
         config.maximum_buffered_odometry_samples > 0U &&
         config.maximum_buffered_odometry_samples <=
         OpenVinsEventStateParser::kOdometryBufferHardCap &&
         finite_transform_translation(config.imu_from_camera_depth_optical) &&
         normalize_quaternion(
           config.imu_from_camera_depth_optical.rotation,
           normalized_imu_from_camera);
}

NumericSampleStatus make_numeric_sample(
  const nav_msgs::msg::Odometry & input,
  BufferedOdometrySample & output) noexcept
{
  const Eigen::Vector3d position{
    input.pose.pose.position.x,
    input.pose.pose.position.y,
    input.pose.pose.position.z};
  // OpenVINS Propagator stores state_plus(7:9) as v_IinI. ROS2Visualizer
  // publishes it directly, so rotate each sample into global before any
  // temporal interpolation.
  const Eigen::Vector3d velocity_imu{
    input.twist.twist.linear.x,
    input.twist.twist.linear.y,
    input.twist.twist.linear.z};
  if (!finite_vector(position) || !finite_vector(velocity_imu)) {
    return NumericSampleStatus::InvalidNumericState;
  }
  Eigen::Quaterniond global_from_imu;
  if (!normalize_quaternion(input.pose.pose.orientation, global_from_imu)) {
    return NumericSampleStatus::InvalidQuaternion;
  }
  const Eigen::Vector3d velocity_global = global_from_imu * velocity_imu;
  if (!finite_vector(velocity_global)) {
    return NumericSampleStatus::InvalidNumericState;
  }
  output.stamp = input.header.stamp;
  output.stamp_ns = stamp_nanoseconds(input.header.stamp);
  output.position_global_m = position;
  output.velocity_global_m_s = velocity_global;
  output.global_from_imu = global_from_imu;
  return NumericSampleStatus::Valid;
}

bool same_vector(
  const Eigen::Vector3d & left, const Eigen::Vector3d & right) noexcept
{
  return left.x() == right.x() && left.y() == right.y() &&
         left.z() == right.z();
}

bool same_quaternion(
  const Eigen::Quaterniond & left,
  const Eigen::Quaterniond & right) noexcept
{
  return left.x() == right.x() && left.y() == right.y() &&
         left.z() == right.z() && left.w() == right.w();
}

bool same_sample_payload(
  const BufferedOdometrySample & left,
  const BufferedOdometrySample & right) noexcept
{
  return same_vector(left.position_global_m, right.position_global_m) &&
         same_vector(left.velocity_global_m_s, right.velocity_global_m_s) &&
         same_quaternion(left.global_from_imu, right.global_from_imu);
}

std::array<double, 3> array_from_eigen(
  const Eigen::Vector3d & value) noexcept
{
  return {value.x(), value.y(), value.z()};
}

geometry_msgs::msg::Quaternion quaternion_message(
  Eigen::Quaterniond value) noexcept
{
  value.normalize();
  canonicalize_quaternion_sign(value);
  geometry_msgs::msg::Quaternion output;
  output.x = value.x();
  output.y = value.y();
  output.z = value.z();
  output.w = value.w();
  return output;
}

double principal_yaw(const Eigen::Quaterniond & orientation) noexcept
{
  const double sin_yaw = 2.0 *
    (orientation.w() * orientation.z() +
    orientation.x() * orientation.y());
  const double cos_yaw = 1.0 - 2.0 *
    (orientation.y() * orientation.y() +
    orientation.z() * orientation.z());
  return std::atan2(sin_yaw, cos_yaw);
}

OpenVinsEventStateBuildResult rejected(
  const OpenVinsEventStateRejectionReason reason) noexcept
{
  OpenVinsEventStateBuildResult result;
  result.rejection_reason = reason;
  return result;
}

bool finite_array(const std::array<double, 3> & value) noexcept
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) &&
         std::isfinite(value[2]);
}

bool normalized_transform_quaternion(
  const geometry_msgs::msg::Quaternion & value) noexcept
{
  Eigen::Quaterniond normalized;
  return normalize_quaternion(value, normalized);
}

}  // namespace

class OpenVinsEventStateParser::Impl final
{
public:
  explicit Impl(OpenVinsEventStateParserConfig input_config)
  : config(std::move(input_config))
  {
    configuration_valid = valid_config(config, imu_from_camera_rotation);
    imu_from_camera_translation = Eigen::Vector3d{
      config.imu_from_camera_depth_optical.translation.x,
      config.imu_from_camera_depth_optical.translation.y,
      config.imu_from_camera_depth_optical.translation.z};
  }

  const BufferedOdometrySample & sample(const std::size_t index) const noexcept
  {
    return samples[
      (start_index + index) % config.maximum_buffered_odometry_samples];
  }

  BufferedOdometrySample & sample(const std::size_t index) noexcept
  {
    return samples[
      (start_index + index) % config.maximum_buffered_odometry_samples];
  }

  void append(const BufferedOdometrySample & value) noexcept
  {
    if (sample_count < config.maximum_buffered_odometry_samples) {
      sample(sample_count) = value;
      ++sample_count;
      return;
    }
    samples[start_index] = value;
    start_index =
      (start_index + 1U) % config.maximum_buffered_odometry_samples;
  }

  OpenVinsEventStateParserConfig config;
  bool configuration_valid{false};
  bool compromised{false};
  Eigen::Quaterniond imu_from_camera_rotation{
    Eigen::Quaterniond::Identity()};
  Eigen::Vector3d imu_from_camera_translation{Eigen::Vector3d::Zero()};
  std::array<BufferedOdometrySample, kOdometryBufferHardCap> samples{};
  std::size_t start_index{0U};
  std::size_t sample_count{0U};
  bool has_source_event_watermark{false};
  std::int64_t last_camera_event_stamp_ns{0};
  std::uint32_t last_source_frame_index{0U};
  bool has_unwrapped_yaw{false};
  double last_unwrapped_yaw_rad{0.0};
};

SealedOpenVinsEventState::SealedOpenVinsEventState(
  std_msgs::msg::Header world_header,
  const std::uint64_t exact_camera_event_time_token,
  const std::uint32_t source_frame_index,
  VerifiedRigidTransformAtBatch global_from_camera,
  racing_planning::QuinticKnot shadow_head,
  std::array<double, 3> openvins_linear_velocity_global_m_s,
  std::string calibration_id,
  OpenVinsInterpolationBracket interpolation_bracket)
: world_header_(std::move(world_header)),
  exact_camera_event_time_token_(exact_camera_event_time_token),
  source_frame_index_(source_frame_index),
  global_from_camera_(std::move(global_from_camera)),
  shadow_head_(shadow_head),
  openvins_linear_velocity_global_m_s_(
    openvins_linear_velocity_global_m_s),
  calibration_id_(std::move(calibration_id)),
  interpolation_bracket_(interpolation_bracket)
{
}

SealedOpenVinsEventState::SealedOpenVinsEventState(
  SealedOpenVinsEventState && source) noexcept
: world_header_(std::move(source.world_header_)),
  exact_camera_event_time_token_(
    std::exchange(source.exact_camera_event_time_token_, 0U)),
  source_frame_index_(source.source_frame_index_),
  global_from_camera_(std::move(source.global_from_camera_)),
  shadow_head_(source.shadow_head_),
  openvins_linear_velocity_global_m_s_(
    source.openvins_linear_velocity_global_m_s_),
  calibration_id_(std::move(source.calibration_id_)),
  interpolation_bracket_(source.interpolation_bracket_)
{
  source.source_frame_index_ = 0U;
}

bool SealedOpenVinsEventState::valid() const noexcept
{
  if (world_header_.frame_id != kGlobalFrameId ||
    !valid_stamp(world_header_.stamp) ||
    exact_camera_event_time_token_ == 0U ||
    ros_event_time_token(world_header_.stamp) !=
    exact_camera_event_time_token_ ||
    calibration_id_.empty() || calibration_id_.size() > kCalibrationIdHardCap)
  {
    return false;
  }
  const auto & transform = global_from_camera_;
  if (transform.source_frame_index != source_frame_index_ ||
    transform.target_from_source.header.frame_id != kGlobalFrameId ||
    transform.target_from_source.child_frame_id != kCameraFrameId ||
    !same_stamp(
      transform.target_from_source.header.stamp, world_header_.stamp) ||
    !finite_positive(transform.translation_uncertainty_m) ||
    !finite_positive(transform.rotation_uncertainty_rad) ||
    transform.rotation_uncertainty_rad > kPi ||
    !finite_transform_translation(transform.target_from_source.transform) ||
    !normalized_transform_quaternion(
      transform.target_from_source.transform.rotation))
  {
    return false;
  }
  if (!finite_array(shadow_head_.translation.position) ||
    !finite_array(shadow_head_.translation.velocity) ||
    !finite_array(shadow_head_.translation.acceleration) ||
    !finite_array(openvins_linear_velocity_global_m_s_) ||
    shadow_head_.translation.velocity !=
    openvins_linear_velocity_global_m_s_ ||
    shadow_head_.translation.acceleration != std::array<double, 3>{} ||
    !std::isfinite(shadow_head_.yaw.unwrapped_yaw_rad) ||
    shadow_head_.yaw.yaw_rate_rad_s != 0.0 ||
    shadow_head_.yaw.yaw_acceleration_rad_s2 != 0.0)
  {
    return false;
  }
  const auto & bracket = interpolation_bracket_;
  if (!valid_stamp(bracket.lower_odom_stamp) ||
    !valid_stamp(bracket.upper_odom_stamp) ||
    !std::isfinite(bracket.camera_to_imu_offset_s) ||
    !std::isfinite(bracket.interpolation_fraction) ||
    !std::isfinite(bracket.bracket_gap_s))
  {
    return false;
  }
  if (bracket.exact_sample) {
    return same_stamp(bracket.lower_odom_stamp, bracket.upper_odom_stamp) &&
           bracket.interpolation_fraction == 0.0 &&
           bracket.bracket_gap_s == 0.0;
  }
  return stamp_nanoseconds(bracket.lower_odom_stamp) <
           stamp_nanoseconds(bracket.upper_odom_stamp) &&
         bracket.interpolation_fraction > 0.0 &&
         bracket.interpolation_fraction < 1.0 &&
         bracket.bracket_gap_s > 0.0;
}

const std_msgs::msg::Header &
SealedOpenVinsEventState::world_header() const noexcept
{
  return world_header_;
}

std::uint64_t
SealedOpenVinsEventState::exact_camera_event_time_token() const noexcept
{
  return exact_camera_event_time_token_;
}

std::uint32_t SealedOpenVinsEventState::source_frame_index() const noexcept
{
  return source_frame_index_;
}

const VerifiedRigidTransformAtBatch &
SealedOpenVinsEventState::global_from_camera() const noexcept
{
  return global_from_camera_;
}

const racing_planning::QuinticKnot &
SealedOpenVinsEventState::shadow_head() const noexcept
{
  return shadow_head_;
}

const std::array<double, 3> &
SealedOpenVinsEventState::openvins_linear_velocity_global_m_s() const noexcept
{
  return openvins_linear_velocity_global_m_s_;
}

const std::string & SealedOpenVinsEventState::calibration_id() const noexcept
{
  return calibration_id_;
}

const OpenVinsInterpolationBracket &
SealedOpenVinsEventState::interpolation_bracket() const noexcept
{
  return interpolation_bracket_;
}

OpenVinsEventStateParser::OpenVinsEventStateParser(
  OpenVinsEventStateParserConfig config)
: impl_(std::make_unique<Impl>(std::move(config)))
{
}

OpenVinsEventStateParser::~OpenVinsEventStateParser() = default;

OpenVinsOdometryIngestStatus
OpenVinsEventStateParser::ingest_openvins_odometry(
  const nav_msgs::msg::Odometry & odometry) noexcept
{
  if (!impl_->configuration_valid) {
    return OpenVinsOdometryIngestStatus::InvalidConfiguration;
  }
  if (impl_->compromised) {
    return OpenVinsOdometryIngestStatus::ParserCompromised;
  }
  if (!valid_stamp(odometry.header.stamp)) {
    return OpenVinsOdometryIngestStatus::InvalidTimestamp;
  }
  const std::int64_t incoming_stamp_ns =
    stamp_nanoseconds(odometry.header.stamp);
  if (impl_->sample_count != 0U) {
    const auto & previous = impl_->sample(impl_->sample_count - 1U);
    if (incoming_stamp_ns < previous.stamp_ns) {
      impl_->compromised = true;
      return OpenVinsOdometryIngestStatus::TimestampRollback;
    }
    if (incoming_stamp_ns == previous.stamp_ns) {
      if (odometry.header.frame_id != kGlobalFrameId ||
        odometry.child_frame_id != kImuFrameId)
      {
        impl_->compromised = true;
        return OpenVinsOdometryIngestStatus::TimestampConflict;
      }
      BufferedOdometrySample replay_candidate;
      if (make_numeric_sample(odometry, replay_candidate) !=
        NumericSampleStatus::Valid ||
        !same_sample_payload(previous, replay_candidate))
      {
        impl_->compromised = true;
        return OpenVinsOdometryIngestStatus::TimestampConflict;
      }
      return OpenVinsOdometryIngestStatus::TimestampReplay;
    }
  }
  if (odometry.header.frame_id != kGlobalFrameId ||
    odometry.child_frame_id != kImuFrameId)
  {
    return OpenVinsOdometryIngestStatus::FrameMismatch;
  }
  BufferedOdometrySample parsed;
  switch (make_numeric_sample(odometry, parsed)) {
    case NumericSampleStatus::Valid:
      break;
    case NumericSampleStatus::InvalidNumericState:
      return OpenVinsOdometryIngestStatus::InvalidNumericState;
    case NumericSampleStatus::InvalidQuaternion:
      return OpenVinsOdometryIngestStatus::InvalidQuaternion;
  }
  impl_->append(parsed);
  return OpenVinsOdometryIngestStatus::Accepted;
}

OpenVinsEventStateBuildResult OpenVinsEventStateParser::try_make_event_state(
  const std_msgs::msg::Header & detection_header,
  const std::uint32_t source_frame_index) noexcept
{
  using Reason = OpenVinsEventStateRejectionReason;
  if (!impl_->configuration_valid) {
    return rejected(Reason::InvalidConfiguration);
  }
  if (impl_->compromised) {
    return rejected(Reason::ParserCompromised);
  }
  const std::uint64_t exact_camera_token =
    ros_event_time_token(detection_header.stamp);
  if (exact_camera_token == 0U) {
    return rejected(Reason::InvalidDetectionHeader);
  }
  const std::int64_t camera_stamp_ns =
    stamp_nanoseconds(detection_header.stamp);
  if (impl_->has_source_event_watermark) {
    const bool stamp_equal =
      camera_stamp_ns == impl_->last_camera_event_stamp_ns;
    const bool frame_index_equal =
      source_frame_index == impl_->last_source_frame_index;
    if (stamp_equal && frame_index_equal) {
      if (detection_header.frame_id != kCameraFrameId) {
        impl_->compromised = true;
        return rejected(Reason::SourceEventConflict);
      }
      return rejected(Reason::SourceEventReplay);
    }
    if (camera_stamp_ns < impl_->last_camera_event_stamp_ns ||
      source_frame_index < impl_->last_source_frame_index)
    {
      impl_->compromised = true;
      return rejected(Reason::SourceEventRollback);
    }
    if (stamp_equal || frame_index_equal) {
      impl_->compromised = true;
      return rejected(Reason::SourceEventConflict);
    }
  }
  if (detection_header.frame_id != kCameraFrameId) {
    return rejected(Reason::FrameMismatch);
  }
  if (impl_->sample_count == 0U) {
    return rejected(Reason::NoOdometry);
  }

  const long double query_time_ns =
    static_cast<long double>(camera_stamp_ns) +
    static_cast<long double>(impl_->config.camera_to_imu_offset_s) *
    kNanosecondsPerSecondLongDouble;
  if (!std::isfinite(query_time_ns)) {
    return rejected(Reason::InvalidDetectionHeader);
  }
  const auto & first = impl_->sample(0U);
  const auto & last = impl_->sample(impl_->sample_count - 1U);
  if (query_time_ns < static_cast<long double>(first.stamp_ns) ||
    query_time_ns > static_cast<long double>(last.stamp_ns))
  {
    return rejected(Reason::ExtrapolationForbidden);
  }

  const BufferedOdometrySample * lower = nullptr;
  const BufferedOdometrySample * upper = nullptr;
  bool exact_sample = false;
  for (std::size_t index = 0U; index < impl_->sample_count; ++index) {
    const auto & candidate = impl_->sample(index);
    const long double candidate_ns =
      static_cast<long double>(candidate.stamp_ns);
    if (query_time_ns == candidate_ns) {
      lower = &candidate;
      upper = &candidate;
      exact_sample = true;
      break;
    }
    if (candidate_ns < query_time_ns) {
      lower = &candidate;
      continue;
    }
    upper = &candidate;
    break;
  }
  if (lower == nullptr || upper == nullptr) {
    impl_->compromised = true;
    return rejected(Reason::InternalFailure);
  }

  double interpolation_fraction = 0.0;
  double bracket_gap_s = 0.0;
  if (!exact_sample) {
    const std::int64_t gap_ns = upper->stamp_ns - lower->stamp_ns;
    if (gap_ns <= 0) {
      impl_->compromised = true;
      return rejected(Reason::InternalFailure);
    }
    const long double configured_maximum_gap_ns =
      static_cast<long double>(impl_->config.maximum_bracket_gap_s) *
      kNanosecondsPerSecondLongDouble;
    if (static_cast<long double>(gap_ns) > configured_maximum_gap_ns) {
      return rejected(Reason::BracketGapExceeded);
    }
    const long double fraction =
      (query_time_ns - static_cast<long double>(lower->stamp_ns)) /
      static_cast<long double>(gap_ns);
    interpolation_fraction = static_cast<double>(fraction);
    bracket_gap_s = static_cast<double>(
      static_cast<long double>(gap_ns) /
      kNanosecondsPerSecondLongDouble);
    if (!std::isfinite(interpolation_fraction) ||
      interpolation_fraction <= 0.0 || interpolation_fraction >= 1.0 ||
      !finite_positive(bracket_gap_s))
    {
      impl_->compromised = true;
      return rejected(Reason::InternalFailure);
    }
  }

  try {
    const double alpha = interpolation_fraction;
    const Eigen::Vector3d position = exact_sample ?
      lower->position_global_m :
      (1.0 - alpha) * lower->position_global_m +
      alpha * upper->position_global_m;
    const Eigen::Vector3d velocity = exact_sample ?
      lower->velocity_global_m_s :
      (1.0 - alpha) * lower->velocity_global_m_s +
      alpha * upper->velocity_global_m_s;
    Eigen::Quaterniond global_from_imu = exact_sample ?
      lower->global_from_imu :
      lower->global_from_imu.slerp(alpha, upper->global_from_imu);
    global_from_imu.normalize();
    canonicalize_quaternion_sign(global_from_imu);
    if (!finite_vector(position) || !finite_vector(velocity) ||
      !global_from_imu.coeffs().array().isFinite().all())
    {
      impl_->compromised = true;
      return rejected(Reason::InternalFailure);
    }

    double unwrapped_yaw = principal_yaw(global_from_imu);
    if (impl_->has_unwrapped_yaw) {
      unwrapped_yaw = impl_->last_unwrapped_yaw_rad + std::remainder(
        unwrapped_yaw - impl_->last_unwrapped_yaw_rad, 2.0 * kPi);
    }
    if (!std::isfinite(unwrapped_yaw)) {
      impl_->compromised = true;
      return rejected(Reason::InternalFailure);
    }

    const Eigen::Quaterniond global_from_camera_rotation =
      global_from_imu * impl_->imu_from_camera_rotation;
    const Eigen::Vector3d global_from_camera_translation =
      position + global_from_imu * impl_->imu_from_camera_translation;
    if (!finite_vector(global_from_camera_translation) ||
      !global_from_camera_rotation.coeffs().array().isFinite().all())
    {
      impl_->compromised = true;
      return rejected(Reason::InternalFailure);
    }

    std_msgs::msg::Header world_header = detection_header;
    world_header.frame_id = std::string{kGlobalFrameId};
    VerifiedRigidTransformAtBatch transform;
    transform.source_frame_index = source_frame_index;
    transform.target_from_source.header = world_header;
    transform.target_from_source.child_frame_id = std::string{kCameraFrameId};
    transform.target_from_source.transform.translation.x =
      global_from_camera_translation.x();
    transform.target_from_source.transform.translation.y =
      global_from_camera_translation.y();
    transform.target_from_source.transform.translation.z =
      global_from_camera_translation.z();
    transform.target_from_source.transform.rotation =
      quaternion_message(global_from_camera_rotation);
    transform.translation_uncertainty_m =
      impl_->config.transform_translation_uncertainty_m;
    transform.rotation_uncertainty_rad =
      impl_->config.transform_rotation_uncertainty_rad;

    racing_planning::QuinticKnot head;
    head.translation.position = array_from_eigen(position);
    head.translation.velocity = array_from_eigen(velocity);
    // Explicit shadow convention: OpenVINS odometry provides no trusted
    // linear acceleration, yaw rate, or yaw acceleration for this boundary.
    head.translation.acceleration = {0.0, 0.0, 0.0};
    head.yaw.unwrapped_yaw_rad = unwrapped_yaw;
    head.yaw.yaw_rate_rad_s = 0.0;
    head.yaw.yaw_acceleration_rad_s2 = 0.0;

    OpenVinsInterpolationBracket bracket;
    bracket.lower_odom_stamp = lower->stamp;
    bracket.upper_odom_stamp = upper->stamp;
    bracket.camera_to_imu_offset_s =
      impl_->config.camera_to_imu_offset_s;
    bracket.interpolation_fraction = interpolation_fraction;
    bracket.bracket_gap_s = bracket_gap_s;
    bracket.exact_sample = exact_sample;

    SealedOpenVinsEventState state{
      std::move(world_header), exact_camera_token, source_frame_index,
      std::move(transform), head, array_from_eigen(velocity),
      impl_->config.calibration_id, bracket};
    if (!state.valid()) {
      impl_->compromised = true;
      return rejected(Reason::InternalFailure);
    }
    OpenVinsEventStateBuildResult result;
    result.rejection_reason = Reason::None;
    result.event_state.emplace(std::move(state));

    // Advance identity/yaw only after the complete move-only envelope exists.
    impl_->has_source_event_watermark = true;
    impl_->last_camera_event_stamp_ns = camera_stamp_ns;
    impl_->last_source_frame_index = source_frame_index;
    impl_->has_unwrapped_yaw = true;
    impl_->last_unwrapped_yaw_rad = unwrapped_yaw;
    return result;
  } catch (...) {
    return rejected(Reason::InternalFailure);
  }
}

std::size_t OpenVinsEventStateParser::buffered_odometry_count() const noexcept
{
  return impl_->sample_count;
}

bool OpenVinsEventStateParser::compromised() const noexcept
{
  return impl_->compromised;
}

}  // namespace racing_planning_ros
