#include "racing_planning_ros/gate_observation_adapter.hpp"
#include "racing_planning_ros/ros_event_time_token.hpp"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cfenv>
#include <cmath>
#include <limits>
#include <tuple>
#include <utility>

#if defined(__SSE__)
#include <xmmintrin.h>
#endif

#if defined(__GLIBC__) && (defined(__x86_64__) || defined(__i386__))
#include <fpu_control.h>
#endif

namespace racing_planning_ros
{
namespace
{

using ArrayMessage = racing_interfaces::msg::GateDetectionArray;
using DetectionMessage = racing_interfaces::msg::GateDetection;
using Reason = GateObservationBatchRejectionReason;

constexpr std::size_t kMessageDetectionHardCap = 32U;
constexpr std::uint32_t kImageDimensionHardCap = 16384U;
constexpr std::uint32_t kNanosecondsPerSecond = 1000000000U;
constexpr double kPi = 3.141592653589793238462643383279502884;
// The fixed quaternion-normalize/rotate/translate/normalize graph has far
// fewer than 256 binary64 rounding sites. Scaling epsilon by 256, then by a
// conservative L1 magnitude, encloses both relative and (via +1) absolute
// roundoff while remaining negligible at racing-course scales.
constexpr double kNumericRoundoffRelative =
  256.0 * std::numeric_limits<double>::epsilon();

#if defined(__SSE__)
constexpr bool kAdapterCanInspectGradualUnderflowMode = true;
#else
constexpr bool kAdapterCanInspectGradualUnderflowMode = false;
#endif

#if defined(__GLIBC__) && (defined(__x86_64__) || defined(__i386__))
constexpr bool kAdapterCanInspectX87ControlWord = true;
#else
constexpr bool kAdapterCanInspectX87ControlWord = false;
#endif

#if defined(__FAST_MATH__)
constexpr bool kAdapterCompiledWithFastMath = true;
#else
constexpr bool kAdapterCompiledWithFastMath = false;
#endif

#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0
constexpr bool kAdapterCompiledWithFiniteMathOnly = true;
#else
constexpr bool kAdapterCompiledWithFiniteMathOnly = false;
#endif

#if defined(RACING_PLANNING_ROS_STRICT_FP_ADAPTER) && \
  RACING_PLANNING_ROS_STRICT_FP_ADAPTER == 1
constexpr bool kAdapterBuiltWithConfiguredStrictFpFlags = true;
#else
constexpr bool kAdapterBuiltWithConfiguredStrictFpFlags = false;
#endif

constexpr bool kSupportedAdapterCompileProfile =
  kAdapterBuiltWithConfiguredStrictFpFlags &&
  !kAdapterCompiledWithFastMath && !kAdapterCompiledWithFiniteMathOnly &&
  std::numeric_limits<double>::is_iec559 && FLT_EVAL_METHOD == 0 &&
  kAdapterCanInspectGradualUnderflowMode &&
  kAdapterCanInspectX87ControlWord;

bool adapter_numeric_environment_supported() noexcept
{
  if (!kSupportedAdapterCompileProfile || std::fegetround() != FE_TONEAREST) {
    return false;
  }
#if defined(__GLIBC__) && (defined(__x86_64__) || defined(__i386__))
  fpu_control_t x87_control_word = 0U;
  _FPU_GETCW(x87_control_word);
  constexpr fpu_control_t kX87ExceptionMask = static_cast<fpu_control_t>(
    _FPU_MASK_IM | _FPU_MASK_DM | _FPU_MASK_ZM |
    _FPU_MASK_OM | _FPU_MASK_UM | _FPU_MASK_PM);
  constexpr fpu_control_t kX87PrecisionMask =
    static_cast<fpu_control_t>(0x0300U);
  constexpr fpu_control_t kX87RoundingMask =
    static_cast<fpu_control_t>(_FPU_RC_ZERO);
  if ((x87_control_word & kX87ExceptionMask) != kX87ExceptionMask ||
    (x87_control_word & kX87PrecisionMask) !=
    static_cast<fpu_control_t>(_FPU_EXTENDED) ||
    (x87_control_word & kX87RoundingMask) !=
    static_cast<fpu_control_t>(_FPU_RC_NEAREST))
  {
    return false;
  }
#endif
#if defined(__SSE__)
  constexpr unsigned int kDenormalsAreZeroMask = 1U << 6U;
  constexpr unsigned int kExceptionMask = 0x3FU << 7U;
  constexpr unsigned int kRoundingControlMask = 3U << 13U;
  constexpr unsigned int kFlushToZeroMask = 1U << 15U;
  const unsigned int control_status = _mm_getcsr();
  if ((control_status & kExceptionMask) != kExceptionMask) {
    return false;
  }
  if ((control_status &
    (kDenormalsAreZeroMask | kRoundingControlMask | kFlushToZeroMask)) != 0U)
  {
    return false;
  }
#endif
  return true;
}

struct Quaternion final
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

enum class ObservationBuildStatus : std::uint8_t
{
  Success,
  InvalidDetection,
  InvalidUncertainty,
};

bool finite_positive(const double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

bool valid_shape_uncertainty(const ShapeDetectionUncertainty & uncertainty) noexcept
{
  return finite_positive(uncertainty.center_m) &&
         finite_positive(uncertainty.normal_angle_rad) &&
         uncertainty.normal_angle_rad <= kPi;
}

bool valid_config(const GateObservationAdapterConfig & config) noexcept
{
  constexpr std::uint8_t known_shape_mask =
    ArrayMessage::EVALUATED_RECTANGLE | ArrayMessage::EVALUATED_CIRCLE;
  return !config.world_frame_id.empty() &&
         config.required_evaluated_shape_mask != 0U &&
         (config.required_evaluated_shape_mask & ~known_shape_mask) == 0U &&
         config.maximum_detections_per_batch > 0U &&
         config.maximum_detections_per_batch <= kMessageDetectionHardCap &&
         config.maximum_image_width_px > 0U &&
         config.maximum_image_width_px <= kImageDimensionHardCap &&
         config.maximum_image_height_px > 0U &&
         config.maximum_image_height_px <= kImageDimensionHardCap &&
         finite_positive(config.minimum_valid_depth_fraction) &&
         config.minimum_valid_depth_fraction <= 1.0 &&
         finite_positive(config.quaternion_norm_tolerance) &&
         config.quaternion_norm_tolerance <= 1e-3 &&
         valid_shape_uncertainty(config.rectangle) &&
         valid_shape_uncertainty(config.circle);
}

bool valid_stamp(const builtin_interfaces::msg::Time & stamp) noexcept
{
  return stamp.sec >= 0 && stamp.nanosec < kNanosecondsPerSecond &&
         (stamp.sec != 0 || stamp.nanosec != 0U);
}

bool same_stamp(
  const builtin_interfaces::msg::Time & left,
  const builtin_interfaces::msg::Time & right) noexcept
{
  return left.sec == right.sec && left.nanosec == right.nanosec;
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp) noexcept
{
  return static_cast<double>(stamp.sec) +
         static_cast<double>(stamp.nanosec) * 1e-9;
}

bool finite_vector(const std::array<double, 3> & vector) noexcept
{
  return std::isfinite(vector[0]) && std::isfinite(vector[1]) &&
         std::isfinite(vector[2]);
}

bool normalized_quaternion(
  const Quaternion & input, const double norm_tolerance,
  Quaternion & output) noexcept
{
  if (!std::isfinite(input.x) || !std::isfinite(input.y) ||
    !std::isfinite(input.z) || !std::isfinite(input.w))
  {
    return false;
  }
  const double norm_squared =
    ((input.x * input.x + input.y * input.y) + input.z * input.z) +
    input.w * input.w;
  const double norm = std::sqrt(norm_squared);
  if (!std::isfinite(norm) || norm <= 0.0 ||
    std::abs(norm - 1.0) > norm_tolerance)
  {
    return false;
  }
  output = {input.x / norm, input.y / norm, input.z / norm, input.w / norm};
  return std::isfinite(output.x) && std::isfinite(output.y) &&
         std::isfinite(output.z) && std::isfinite(output.w);
}

std::array<double, 3> rotate(
  const Quaternion & quaternion, const std::array<double, 3> & vector) noexcept
{
  const std::array<double, 3> twice_cross{
    2.0 * (quaternion.y * vector[2] - quaternion.z * vector[1]),
    2.0 * (quaternion.z * vector[0] - quaternion.x * vector[2]),
    2.0 * (quaternion.x * vector[1] - quaternion.y * vector[0])};
  const std::array<double, 3> second_cross{
    quaternion.y * twice_cross[2] - quaternion.z * twice_cross[1],
    quaternion.z * twice_cross[0] - quaternion.x * twice_cross[2],
    quaternion.x * twice_cross[1] - quaternion.y * twice_cross[0]};
  return {
    vector[0] + quaternion.w * twice_cross[0] + second_cross[0],
    vector[1] + quaternion.w * twice_cross[1] + second_cross[1],
    vector[2] + quaternion.w * twice_cross[2] + second_cross[2]};
}

bool normalize_vector(std::array<double, 3> & vector) noexcept
{
  if (!finite_vector(vector)) {
    return false;
  }
  const double norm_squared =
    (vector[0] * vector[0] + vector[1] * vector[1]) +
    vector[2] * vector[2];
  const double norm = std::sqrt(norm_squared);
  if (!std::isfinite(norm) || norm <= 0.0) {
    return false;
  }
  for (double & value : vector) {
    value /= norm;
  }
  return finite_vector(vector);
}

double add_upper(const double left, const double right) noexcept
{
  if (!std::isfinite(left) || left < 0.0 ||
    !std::isfinite(right) || right < 0.0)
  {
    return std::numeric_limits<double>::infinity();
  }
  const double rounded = left + right;
  if (!std::isfinite(rounded)) {
    return std::numeric_limits<double>::infinity();
  }
  return std::nextafter(rounded, std::numeric_limits<double>::infinity());
}

double multiply_upper(const double left, const double right) noexcept
{
  if (!std::isfinite(left) || left < 0.0 ||
    !std::isfinite(right) || right < 0.0)
  {
    return std::numeric_limits<double>::infinity();
  }
  const double rounded = left * right;
  if (!std::isfinite(rounded)) {
    return std::numeric_limits<double>::infinity();
  }
  return std::nextafter(rounded, std::numeric_limits<double>::infinity());
}

double l1_magnitude_upper(const std::array<double, 3> & vector) noexcept
{
  double magnitude = add_upper(std::abs(vector[0]), std::abs(vector[1]));
  magnitude = add_upper(magnitude, std::abs(vector[2]));
  return magnitude;
}

double euclidean_magnitude_upper(
  const std::array<double, 3> & vector, const double l1_upper) noexcept
{
  const double scale = std::max({std::abs(vector[0]), std::abs(vector[1]),
    std::abs(vector[2])});
  if (scale == 0.0) return 0.0;
  // Scaling avoids squared-distance overflow/underflow. Every ratio, square
  // and sum is rounded outward under the adapter's checked binary64 profile.
  double squared_upper = 0.0;
  for (const double component : vector) {
    const double ratio_upper = std::nextafter(
      std::abs(component) / scale, std::numeric_limits<double>::infinity());
    squared_upper = add_upper(squared_upper, multiply_upper(ratio_upper, ratio_upper));
  }
  const double root = std::nextafter(
    std::sqrt(squared_upper), std::numeric_limits<double>::infinity());
  // Check a downward bound on root^2 rather than assuming a libm error bound.
  // If this cannot establish root >= sqrt(squared_upper), retain the L1 bound.
  const double squared_lower = std::nextafter(
    root * root, -std::numeric_limits<double>::infinity());
  if (!std::isfinite(root) || !(squared_lower >= squared_upper)) return l1_upper;
  return std::min(l1_upper, multiply_upper(scale, root));
}

bool finite_in_unit_interval(const double value) noexcept
{
  return std::isfinite(value) && value >= 0.0 && value <= 1.0;
}

bool positive_float(const float value) noexcept
{
  return std::isfinite(value) && value > 0.0F;
}

bool zero_float(const float value) noexcept
{
  return value == 0.0F;
}

bool valid_rectangle_dimensions(const DetectionMessage & detection) noexcept
{
  return positive_float(detection.measured_outer_width_m) &&
         positive_float(detection.measured_outer_height_m) &&
         positive_float(detection.nominal_opening_width_m) &&
         positive_float(detection.nominal_opening_height_m) &&
         detection.nominal_opening_width_m < detection.measured_outer_width_m &&
         detection.nominal_opening_height_m < detection.measured_outer_height_m &&
         zero_float(detection.measured_ring_radius_m) &&
         zero_float(detection.nominal_opening_radius_m);
}

bool valid_circle_dimensions(const DetectionMessage & detection) noexcept
{
  // The detector fits the centreline of the thin annulus.  That fitted radius
  // is an independent measurement of the aperture, not an outer-frame radius,
  // so there is no physically valid ordering against the course-configured
  // nominal opening radius.
  return positive_float(detection.measured_ring_radius_m) &&
         positive_float(detection.nominal_opening_radius_m) &&
         zero_float(detection.measured_outer_width_m) &&
         zero_float(detection.measured_outer_height_m) &&
         zero_float(detection.nominal_opening_width_m) &&
         zero_float(detection.nominal_opening_height_m);
}

ObservationBuildStatus make_observation(
  const DetectionMessage & detection, const Quaternion & world_from_source,
  const VerifiedRigidTransformAtBatch & transform,
  const GateObservationAdapterConfig & config,
  const double transform_translation_magnitude_upper, const double stamp_s,
  racing_planning::GateObservation & observation, GateApertureGeometry & aperture) noexcept
{
  const std::array<double, 3> source_center{
    detection.pose.position.x,
    detection.pose.position.y,
    detection.pose.position.z};
  if (!finite_vector(source_center) || !std::isfinite(detection.plane_rms_m) ||
    detection.plane_rms_m < 0.0F ||
    !finite_in_unit_interval(detection.detection_quality) ||
    !finite_in_unit_interval(detection.geometry_confidence))
  {
    return ObservationBuildStatus::InvalidDetection;
  }

  racing_planning::GateShape shape = racing_planning::GateShape::Unknown;
  ShapeDetectionUncertainty detection_uncertainty;
  if (detection.shape == DetectionMessage::SHAPE_RECTANGLE) {
    if (!valid_rectangle_dimensions(detection)) {
      return ObservationBuildStatus::InvalidDetection;
    }
    shape = racing_planning::GateShape::Rectangle;
    detection_uncertainty = config.rectangle;
  } else if (detection.shape == DetectionMessage::SHAPE_CIRCLE) {
    if (detection.is_partial || !valid_circle_dimensions(detection)) {
      return ObservationBuildStatus::InvalidDetection;
    }
    shape = racing_planning::GateShape::Circle;
    detection_uncertainty = config.circle;
  } else {
    return ObservationBuildStatus::InvalidDetection;
  }

  Quaternion source_gate_orientation;
  const Quaternion raw_source_gate_orientation{
    detection.pose.orientation.x,
    detection.pose.orientation.y,
    detection.pose.orientation.z,
    detection.pose.orientation.w};
  if (!normalized_quaternion(
      raw_source_gate_orientation, config.quaternion_norm_tolerance,
      source_gate_orientation))
  {
    return ObservationBuildStatus::InvalidDetection;
  }

  std::array<double, 3> source_normal =
    rotate(source_gate_orientation, {0.0, 0.0, 1.0});
  if (!normalize_vector(source_normal)) {
    return ObservationBuildStatus::InvalidDetection;
  }
  const double camera_facing_dot =
    source_center[0] * source_normal[0] +
    source_center[1] * source_normal[1] +
    source_center[2] * source_normal[2];
  if (!std::isfinite(camera_facing_dot) || camera_facing_dot >= 0.0) {
    return ObservationBuildStatus::InvalidDetection;
  }
  std::array<double, 3> world_normal = rotate(world_from_source, source_normal);
  if (!normalize_vector(world_normal)) {
    return ObservationBuildStatus::InvalidDetection;
  }

  std::array<double, 3> world_center = rotate(world_from_source, source_center);
  world_center[0] += transform.target_from_source.transform.translation.x;
  world_center[1] += transform.target_from_source.transform.translation.y;
  world_center[2] += transform.target_from_source.transform.translation.z;
  if (!finite_vector(world_center)) {
    return ObservationBuildStatus::InvalidDetection;
  }

  const double source_l1 = l1_magnitude_upper(source_center);
  if (!std::isfinite(source_l1)) {
    return ObservationBuildStatus::InvalidUncertainty;
  }
  // For relative rotation <= theta, displacement is bounded by
  // 2*||p||_2*sin(theta/2) <= ||p||_2*theta. L1 adds orientation-dependent
  // inflation without additional geometric coverage. Keep L1 for arithmetic
  // roundoff below, whose operation-count proof uses component magnitudes.
  const double source_range = euclidean_magnitude_upper(source_center, source_l1);
  const double rotation_center_error =
    multiply_upper(source_range, transform.rotation_uncertainty_rad);
  double numeric_scale = add_upper(
    source_l1, transform_translation_magnitude_upper);
  numeric_scale = add_upper(numeric_scale, 1.0);
  const double numeric_center_roundoff =
    multiply_upper(numeric_scale, kNumericRoundoffRelative);
  const double numeric_normal_roundoff = std::nextafter(
    kNumericRoundoffRelative, std::numeric_limits<double>::infinity());
  double center_uncertainty = add_upper(
    detection_uncertainty.center_m, static_cast<double>(detection.plane_rms_m));
  center_uncertainty = add_upper(
    center_uncertainty, transform.translation_uncertainty_m);
  center_uncertainty = add_upper(center_uncertainty, rotation_center_error);
  center_uncertainty = add_upper(center_uncertainty, numeric_center_roundoff);
  double normal_uncertainty = add_upper(
    detection_uncertainty.normal_angle_rad,
    transform.rotation_uncertainty_rad);
  normal_uncertainty = add_upper(
    normal_uncertainty, numeric_normal_roundoff);
  if (!std::isfinite(center_uncertainty) || !std::isfinite(normal_uncertainty)) {
    return ObservationBuildStatus::InvalidUncertainty;
  }

  observation.shape = shape;
  observation.center = world_center;
  observation.normal = world_normal;
  observation.quality = std::min(
    static_cast<double>(detection.detection_quality),
    static_cast<double>(detection.geometry_confidence));
  observation.partial = detection.is_partial;
  observation.stamp_s = stamp_s;
  observation.center_uncertainty_m = center_uncertainty;
  observation.normal_angle_uncertainty_rad = normal_uncertainty;
  aperture.world_width_axis=rotate(world_from_source,rotate(source_gate_orientation,{1.,0.,0.}));
  aperture.world_height_axis=rotate(world_from_source,rotate(source_gate_orientation,{0.,1.,0.}));
  if(!normalize_vector(aperture.world_width_axis) || !normalize_vector(aperture.world_height_axis))
    return ObservationBuildStatus::InvalidDetection;
  aperture.nominal_opening_width_m=detection.nominal_opening_width_m;
  aperture.nominal_opening_height_m=detection.nominal_opening_height_m;
  aperture.nominal_opening_radius_m=detection.nominal_opening_radius_m;
  aperture.source_center_uncertainty_m=add_upper(
    add_upper(detection_uncertainty.center_m,static_cast<double>(detection.plane_rms_m)),
    multiply_upper(add_upper(source_l1,1.),kNumericRoundoffRelative));
  aperture.source_normal_uncertainty_rad=add_upper(
    detection_uncertainty.normal_angle_rad,numeric_normal_roundoff);
  return ObservationBuildStatus::Success;
}

}  // namespace

GateObservationBatchConversionResult::GateObservationBatchConversionResult(
  const GateObservationBatchRejectionReason rejection_reason) noexcept
: rejection_reason_(rejection_reason)
{
}

GateObservationBatchConversionResult::GateObservationBatchConversionResult(
  GateObservationBatchConversionResult && source) noexcept
: rejection_reason_(source.rejection_reason_),
  batch_(std::move(source.batch_)),
  apertures_(std::move(source.apertures_)),
  exact_event_time_token_(
    std::exchange(source.exact_event_time_token_, 0U)),
  source_frame_index_(source.source_frame_index_),
  converted_world_frame_id_(std::move(source.converted_world_frame_id_))
{
  source.rejection_reason_ =
    GateObservationBatchRejectionReason::InternalFailure;
  source.batch_.reset();
  source.apertures_.clear();
  source.source_frame_index_ = 0U;
  source.converted_world_frame_id_.clear();
}

GateObservationBatchRejectionReason
GateObservationBatchConversionResult::rejection_reason() const noexcept
{
  return rejection_reason_;
}

const std::optional<racing_planning::GateObservationBatch> &
GateObservationBatchConversionResult::batch() const noexcept
{
  return batch_;
}

const std::vector<GateApertureGeometry> &
GateObservationBatchConversionResult::apertures() const noexcept {return apertures_;}

std::uint64_t
GateObservationBatchConversionResult::exact_event_time_token() const noexcept
{
  return exact_event_time_token_;
}

std::uint32_t
GateObservationBatchConversionResult::source_frame_index() const noexcept
{
  return source_frame_index_;
}

const std::string &
GateObservationBatchConversionResult::converted_world_frame_id() const noexcept
{
  return converted_world_frame_id_;
}

GateObservationBatchConversionResult try_make_gate_observation_batch(
  const racing_interfaces::msg::GateDetectionArray & detections,
  const VerifiedRigidTransformAtBatch & transform,
  const racing_planning::GateTrackManagerProvenance & provenance,
  const GateObservationAdapterConfig & config) noexcept
{
  const auto rejected = [](const Reason reason) noexcept {
      return GateObservationBatchConversionResult{reason};
    };
  try {
    if (!adapter_numeric_environment_supported()) {
      return rejected(Reason::NumericEnvironmentUnsupported);
    }
    if (!valid_config(config)) {
      return rejected(Reason::InvalidConfiguration);
    }
    if (provenance.tracker_source_instance == 0U ||
      provenance.world_frame_epoch == 0U ||
      provenance.monotonic_clock_epoch == 0U)
    {
      return rejected(Reason::InvalidProvenance);
    }
    if (detections.source_frame_index != transform.source_frame_index) {
      return rejected(Reason::BatchIdentityMismatch);
    }
    if (!valid_stamp(detections.header.stamp) ||
      !valid_stamp(transform.target_from_source.header.stamp) ||
      !same_stamp(
        detections.header.stamp, transform.target_from_source.header.stamp))
    {
      return rejected(Reason::InvalidTimestamp);
    }
    if (detections.header.frame_id.empty() ||
      transform.target_from_source.child_frame_id != detections.header.frame_id ||
      transform.target_from_source.header.frame_id != config.world_frame_id)
    {
      return rejected(Reason::FrameMismatch);
    }
    if (detections.detections.size() > config.maximum_detections_per_batch ||
      detections.detections.size() > kMessageDetectionHardCap ||
      detections.source_image_width == 0U ||
      detections.source_image_height == 0U ||
      detections.source_image_width > config.maximum_image_width_px ||
      detections.source_image_height > config.maximum_image_height_px)
    {
      return rejected(Reason::ResourceLimitExceeded);
    }
    if (!detections.is_full_frame || detections.roi.do_rectify ||
      detections.roi.x_offset != 0U ||
      detections.roi.y_offset != 0U ||
      detections.roi.width != detections.source_image_width ||
      detections.roi.height != detections.source_image_height)
    {
      return rejected(Reason::IncompleteFrame);
    }
    constexpr std::uint8_t known_status_flags =
      ArrayMessage::STATUS_FLAG_INSUFFICIENT_DEPTH |
      ArrayMessage::STATUS_FLAG_REJECTED_CANDIDATE;
    const bool reports_rejected_candidate =
      (detections.status_flags &
      ArrayMessage::STATUS_FLAG_REJECTED_CANDIDATE) != 0U;
    const bool has_rejected_candidate =
      detections.rejected_detection_count != 0U;
    if (reports_rejected_candidate != has_rejected_candidate) {
      return rejected(Reason::InvalidBatchMetadata);
    }
    if (detections.is_truncated ||
      (detections.status_flags & ~known_status_flags) != 0U ||
      (detections.status_flags &
      ArrayMessage::STATUS_FLAG_INSUFFICIENT_DEPTH) != 0U ||
      (has_rejected_candidate && detections.detections.empty()))
    {
      return rejected(Reason::DegradedDetectionBatch);
    }
    constexpr std::uint8_t known_shape_mask =
      ArrayMessage::EVALUATED_RECTANGLE | ArrayMessage::EVALUATED_CIRCLE;
    if ((detections.evaluated_shape_mask & ~known_shape_mask) != 0U ||
      (detections.evaluated_shape_mask & config.required_evaluated_shape_mask) !=
      config.required_evaluated_shape_mask)
    {
      return rejected(Reason::ShapeCoverageInsufficient);
    }
    if (!finite_in_unit_interval(detections.valid_depth_fraction)) {
      return rejected(Reason::InvalidBatchMetadata);
    }
    if (static_cast<double>(detections.valid_depth_fraction) <
      config.minimum_valid_depth_fraction)
    {
      return rejected(Reason::InsufficientDepthCoverage);
    }
    if (!finite_positive(transform.translation_uncertainty_m) ||
      !finite_positive(transform.rotation_uncertainty_rad) ||
      transform.rotation_uncertainty_rad > kPi)
    {
      return rejected(Reason::InvalidUncertainty);
    }
    const auto & raw_translation = transform.target_from_source.transform.translation;
    if (!std::isfinite(raw_translation.x) || !std::isfinite(raw_translation.y) ||
      !std::isfinite(raw_translation.z))
    {
      return rejected(Reason::InvalidTransform);
    }
    const double transform_translation_magnitude_upper = l1_magnitude_upper(
      {raw_translation.x, raw_translation.y, raw_translation.z});
    if (!std::isfinite(transform_translation_magnitude_upper)) {
      return rejected(Reason::InvalidUncertainty);
    }
    const auto & raw_rotation = transform.target_from_source.transform.rotation;
    Quaternion world_from_source;
    if (!normalized_quaternion(
        {raw_rotation.x, raw_rotation.y, raw_rotation.z, raw_rotation.w},
        config.quaternion_norm_tolerance, world_from_source))
    {
      return rejected(Reason::InvalidTransform);
    }

    const double batch_stamp_s = stamp_seconds(detections.header.stamp);
    if (!std::isfinite(batch_stamp_s) || batch_stamp_s <= 0.0) {
      return rejected(Reason::InvalidTimestamp);
    }
    racing_planning::GateObservationBatch output;
    output.target_tracker_source_instance = provenance.tracker_source_instance;
    output.world_frame_epoch = provenance.world_frame_epoch;
    output.monotonic_clock_epoch = provenance.monotonic_clock_epoch;
    output.snapshot_time_s = batch_stamp_s;
    output.observations.reserve(detections.detections.size());
    std::vector<std::pair<racing_planning::GateObservation,GateApertureGeometry>> paired;
    paired.reserve(detections.detections.size());
    for (const auto & detection : detections.detections) {
      const std::uint8_t shape_bit =
        detection.shape == DetectionMessage::SHAPE_RECTANGLE ?
        ArrayMessage::EVALUATED_RECTANGLE :
        detection.shape == DetectionMessage::SHAPE_CIRCLE ?
        ArrayMessage::EVALUATED_CIRCLE : 0U;
      if (shape_bit == 0U ||
        (detections.evaluated_shape_mask & shape_bit) == 0U)
      {
        return rejected(Reason::InvalidDetection);
      }
      racing_planning::GateObservation observation;
      GateApertureGeometry aperture;
      aperture.source_detection_index=paired.size();
      const ObservationBuildStatus build_status = make_observation(
        detection, world_from_source, transform, config,
        transform_translation_magnitude_upper, batch_stamp_s, observation, aperture);
      if (build_status == ObservationBuildStatus::InvalidUncertainty) {
        return rejected(Reason::InvalidUncertainty);
      }
      if (build_status != ObservationBuildStatus::Success) {
        return rejected(Reason::InvalidDetection);
      }
      paired.emplace_back(observation,aperture);
    }
    std::sort(
      paired.begin(), paired.end(),
      [](const auto & left_pair, const auto & right_pair)
      {
        const auto & left=left_pair.first;
        const auto & right=right_pair.first;
        const auto left_key = std::tie(
          left.shape, left.center, left.normal, left.quality, left.partial,
          left.stamp_s, left.center_uncertainty_m,
          left.normal_angle_uncertainty_rad);
        const auto right_key = std::tie(
          right.shape, right.center, right.normal, right.quality, right.partial,
          right.stamp_s, right.center_uncertainty_m,
          right.normal_angle_uncertainty_rad);
        return left_key < right_key;
      });

    GateObservationBatchConversionResult result{Reason::None};
    result.apertures_.reserve(paired.size());
    for(const auto & entry:paired) {
      output.observations.push_back(entry.first);
      result.apertures_.push_back(entry.second);
    }
    result.batch_.emplace(std::move(output));
    result.exact_event_time_token_ = ros_event_time_token(detections.header.stamp);
    result.source_frame_index_ = detections.source_frame_index;
    result.converted_world_frame_id_ = config.world_frame_id;
    if (result.exact_event_time_token_ == 0U) {
      return rejected(Reason::InvalidTimestamp);
    }
    return result;
  } catch (...) {
    return rejected(Reason::InternalFailure);
  }
}

}  // namespace racing_planning_ros
