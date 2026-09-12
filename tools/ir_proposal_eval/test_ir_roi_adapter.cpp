// Offline tests for ir_roi_adapter.hpp. No ROS, no network, no hardware.
//
// The synthetic fixtures are deliberately honest: the IR image is an 8 px
// hollow gate outline, the depth image is a 12 px hollow square frame of
// measured depth at 2.5 m, and the all-zero case really has no depth at all.
// Nothing here fabricates a registration between pixels that do not exist.

#include "ir_roi_adapter.hpp"

#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace {

namespace racing = racing_perception_cpp;
namespace teammate = uav_perception;

using ir_roi_adapter::AdapterConfig;
using ir_roi_adapter::AdapterInput;
using ir_roi_adapter::AdapterResult;
using ir_roi_adapter::RejectReason;
using ir_roi_adapter::RoiBox;

constexpr int kRows = 480;
constexpr int kCols = 640;
// Outer pixel box shared by the IR outline and the measured depth frame.
constexpr int kX0 = 200;
constexpr int kX1 = 444;
constexpr int kY0 = 120;
constexpr int kY1 = 360;

racing::CameraIntrinsics test_intrinsics() {
  racing::CameraIntrinsics k;
  k.fx = 300.0;  // 2.5 m frame spans ~2 m, comfortably inside the size gates
  k.fy = 300.0;
  k.cx = 320.0;
  k.cy = 240.0;
  return k;
}

AdapterConfig test_config() {
  AdapterConfig config;
  // No resize inside the prose extractor: keeps the fixture geometry exact.
  config.ir.processing_scale = 1.0;
  return config;
}

// Bright hollow rectangular gate: two posts plus two crossbars.
cv::Mat make_ir_gate_frame() {
  cv::Mat ir = cv::Mat::zeros(kRows, kCols, CV_8UC1);
  constexpr int thickness = 8;
  for (int v = kY0; v < kY1; ++v) {
    for (int u = kX0; u < kX1; ++u) {
      const bool on_bar = u < kX0 + thickness || u >= kX1 - thickness ||
                          v < kY0 + thickness || v >= kY1 - thickness;
      if (on_bar) ir.at<uint8_t>(v, u) = 255;
    }
  }
  return ir;
}

// Hollow square frame of measured depth, fully inside the IR outline's box.
cv::Mat make_depth_square_frame() {
  cv::Mat depth = cv::Mat::zeros(kRows, kCols, CV_16UC1);
  constexpr int thickness = 12;
  constexpr uint16_t z_mm = 2500;
  for (int v = kY0; v < kY1; ++v) {
    for (int u = kX0; u < kX1; ++u) {
      const bool on_bar = u < kX0 + thickness || u >= kX1 - thickness ||
                          v < kY0 + thickness || v >= kY1 - thickness;
      if (on_bar) depth.at<uint16_t>(v, u) = z_mm;
    }
  }
  return depth;
}

AdapterInput valid_input(const cv::Mat & ir, const cv::Mat & depth) {
  AdapterInput in;
  in.ir = ir;
  in.depth = depth;
  in.intrinsics = test_intrinsics();
  in.ir_stamp_s = 100.0;
  in.depth_stamp_s = 100.02;
  in.frame_id = 3;
  in.source_frame_id = "ir_0003";
  in.registration_verified = true;
  return in;
}

teammate::IrGateCandidate candidate_box(int x0, int y0, int x1, int y1,
                                        double quality) {
  teammate::IrGateCandidate c;
  c.kind = teammate::ObstacleKind::SquareFrame;
  c.x_min = x0;
  c.y_min = y0;
  c.x_max = x1;
  c.y_max = y1;
  c.quality = quality;
  return c;
}

RejectReason reject_of(const AdapterInput & in) {
  return ir_roi_adapter::adapt_ir_gate_to_rois(in, test_config()).reject;
}

}  // namespace

// ---------------------------------------------------------------- admission

TEST(IrRoiAdapterAdmission, RejectsWhenRegistrationIsNotVerified) {
  AdapterInput in = valid_input(make_ir_gate_frame(), make_depth_square_frame());
  in.registration_verified = false;
  const AdapterResult r = ir_roi_adapter::adapt_ir_gate_to_rois(in, test_config());
  EXPECT_FALSE(r.processed);
  EXPECT_EQ(r.reject, RejectReason::RegistrationNotVerified);
  EXPECT_TRUE(r.rois.empty());
  EXPECT_EQ(r.proposal_count, 0);  // refused before any IR work happened
  EXPECT_TRUE(r.preview_only);
}

TEST(IrRoiAdapterAdmission, SyncDeltaBoundaryAcceptedAndExcessRejected) {
  AdapterInput in = valid_input(make_ir_gate_frame(), make_depth_square_frame());
  in.ir_stamp_s = 10.0;
  in.depth_stamp_s = 10.04;  // exactly the default 0.04 s budget

  const AdapterResult accepted =
      ir_roi_adapter::adapt_ir_gate_to_rois(in, test_config());
  EXPECT_TRUE(accepted.processed);
  EXPECT_EQ(accepted.reject, RejectReason::None);
  EXPECT_NEAR(accepted.sync_delta_s, 0.04, 1e-12);

  in.depth_stamp_s = 10.0400001;  // just past the budget
  const AdapterResult refused =
      ir_roi_adapter::adapt_ir_gate_to_rois(in, test_config());
  EXPECT_FALSE(refused.processed);
  EXPECT_EQ(refused.reject, RejectReason::SyncDeltaExceeded);
  EXPECT_TRUE(refused.rois.empty());
  EXPECT_EQ(refused.proposal_count, 0);

  in.ir_stamp_s = 10.04;  // symmetric: the pair is stale either way round
  in.depth_stamp_s = 10.0;
  EXPECT_EQ(reject_of(in), RejectReason::None);
  in.depth_stamp_s = 9.9599999;
  EXPECT_EQ(reject_of(in), RejectReason::SyncDeltaExceeded);
}

TEST(IrRoiAdapterAdmission, RejectsNonFiniteAndNegativeTimestamps) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  AdapterInput in = valid_input(make_ir_gate_frame(), make_depth_square_frame());

  in.depth_stamp_s = nan;
  EXPECT_EQ(reject_of(in), RejectReason::NonFiniteTimestamp);
  in.depth_stamp_s = inf;
  EXPECT_EQ(reject_of(in), RejectReason::NonFiniteTimestamp);
  in.ir_stamp_s = nan;
  in.depth_stamp_s = 100.0;
  EXPECT_EQ(reject_of(in), RejectReason::NonFiniteTimestamp);

  in.ir_stamp_s = -0.001;
  in.depth_stamp_s = 0.0;
  EXPECT_EQ(reject_of(in), RejectReason::NegativeTimestamp);
  in.ir_stamp_s = 0.0;
  in.depth_stamp_s = -5.0;
  EXPECT_EQ(reject_of(in), RejectReason::NegativeTimestamp);
}

TEST(IrRoiAdapterAdmission, RejectsNonFiniteIntrinsicsAndBadFocalLength) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  AdapterInput in = valid_input(make_ir_gate_frame(), make_depth_square_frame());

  in.intrinsics.fx = nan;
  EXPECT_EQ(reject_of(in), RejectReason::NonFiniteIntrinsics);
  in.intrinsics = test_intrinsics();
  in.intrinsics.cy = nan;
  EXPECT_EQ(reject_of(in), RejectReason::NonFiniteIntrinsics);
  in.intrinsics = test_intrinsics();
  in.intrinsics.cx = std::numeric_limits<double>::infinity();
  EXPECT_EQ(reject_of(in), RejectReason::NonFiniteIntrinsics);

  in.intrinsics = test_intrinsics();
  in.intrinsics.fx = 0.0;
  EXPECT_EQ(reject_of(in), RejectReason::InvalidFocalLength);
  in.intrinsics = test_intrinsics();
  in.intrinsics.fy = -300.0;
  EXPECT_EQ(reject_of(in), RejectReason::InvalidFocalLength);
  // A non-positive focal length is refused even with an otherwise fine cx/cy.
  in.intrinsics = test_intrinsics();
  in.intrinsics.cx = -9000.0;  // unusual but finite: not the adapter's business
  in.intrinsics.cy = -9000.0;
  EXPECT_EQ(reject_of(in), RejectReason::None);
}

TEST(IrRoiAdapterAdmission, RejectsEmptyTypeAndSizeMismatch) {
  AdapterInput in = valid_input(make_ir_gate_frame(), make_depth_square_frame());

  in.depth = cv::Mat();
  EXPECT_EQ(reject_of(in), RejectReason::ImageEmpty);

  in = valid_input(cv::Mat(), make_depth_square_frame());
  EXPECT_EQ(reject_of(in), RejectReason::ImageEmpty);

  in = valid_input(cv::Mat::zeros(kRows, kCols, CV_16UC1),
                   make_depth_square_frame());  // IR must be 8-bit
  EXPECT_EQ(reject_of(in), RejectReason::ImageTypeMismatch);

  in = valid_input(make_ir_gate_frame(), cv::Mat::zeros(kRows, kCols, CV_8UC1));
  EXPECT_EQ(reject_of(in), RejectReason::ImageTypeMismatch);

  in = valid_input(make_ir_gate_frame(), cv::Mat::zeros(kRows, kCols - 16, CV_16UC1));
  EXPECT_EQ(reject_of(in), RejectReason::ImageSizeMismatch);

  in = valid_input(make_ir_gate_frame(), cv::Mat::zeros(kRows - 16, kCols, CV_16UC1));
  EXPECT_EQ(reject_of(in), RejectReason::ImageSizeMismatch);
}

// ------------------------------------------------------------------ ROI math

TEST(IrRoiAdapterRoi, IntegerCropShiftsPrincipalPointOnly) {
  ir_roi_adapter::DepthMatrix depth(20, 30);
  for (int v = 0; v < 20; ++v)
    for (int u = 0; u < 30; ++u)
      depth(v, u) = static_cast<uint16_t>(v * 100 + u);

  const racing::CameraIntrinsics k = test_intrinsics();
  const RoiBox roi{7, 5, 25, 17};  // x1/y1 exclusive
  const auto cropped = ir_roi_adapter::crop_depth_roi_pixels(depth, k, roi);

  EXPECT_EQ(cropped.first.rows(), 12);
  EXPECT_EQ(cropped.first.cols(), 18);
  // cx -= x0, cy -= y0 and nothing else moves.
  EXPECT_DOUBLE_EQ(cropped.second.cx, 320.0 - 7.0);
  EXPECT_DOUBLE_EQ(cropped.second.cy, 240.0 - 5.0);
  EXPECT_DOUBLE_EQ(cropped.second.fx, k.fx);
  EXPECT_DOUBLE_EQ(cropped.second.fy, k.fy);
  // Integer-index crop: neighbouring pixels, not a resampled average.
  EXPECT_EQ(cropped.first(0, 0), depth(5, 7));
  EXPECT_EQ(cropped.first(0, 1), depth(5, 8));
  EXPECT_EQ(cropped.first(11, 17), depth(16, 24));
  // The caller's intrinsics are untouched.
  EXPECT_DOUBLE_EQ(k.cx, 320.0);
  EXPECT_DOUBLE_EQ(k.cy, 240.0);
}

TEST(IrRoiAdapterBudget, PrimaryBudgetAndExplorationRotationDoNotDuplicate) {
  std::vector<teammate::IrGateCandidate> candidates;
  for (int i = 0; i < 6; ++i)
    candidates.push_back(
        candidate_box(10 + i * 90, 10, 70 + i * 90, 70, 1.0 - 0.05 * i));

  const AdapterConfig config = test_config();  // max_rois 4, primary 3

  const auto s0 = ir_roi_adapter::select_rois(candidates, kCols, kRows, 0, config);
  ASSERT_EQ(s0.indices.size(), 4u);
  EXPECT_EQ(s0.primary_count, 3);
  EXPECT_EQ(s0.indices[0], 0);
  EXPECT_EQ(s0.indices[1], 1);
  EXPECT_EQ(s0.indices[2], 2);
  EXPECT_EQ(s0.indices[3], 3);

  // The single exploration slot rotates with the frame id over the leftovers.
  EXPECT_EQ(ir_roi_adapter::select_rois(candidates, kCols, kRows, 1, config).indices[3], 4);
  EXPECT_EQ(ir_roi_adapter::select_rois(candidates, kCols, kRows, 2, config).indices[3], 5);
  EXPECT_EQ(ir_roi_adapter::select_rois(candidates, kCols, kRows, 3, config).indices[3], 3);
  EXPECT_EQ(ir_roi_adapter::select_rois(candidates, kCols, kRows, -1, config).indices[3], 5);

  // Repeated frames never repeat an ROI inside one selection.
  for (int64_t frame = 0; frame < 6; ++frame) {
    const auto selection =
        ir_roi_adapter::select_rois(candidates, kCols, kRows, frame, config);
    std::vector<RoiBox> boxes;
    for (int index : selection.indices)
      boxes.push_back(ir_roi_adapter::clamp_candidate_box(
          candidates[static_cast<size_t>(index)], kCols, kRows));
    ASSERT_EQ(boxes.size(), 4u);
    for (size_t a = 0; a < boxes.size(); ++a)
      for (size_t b = a + 1; b < boxes.size(); ++b)
        EXPECT_FALSE(ir_roi_adapter::boxes_duplicate(boxes[a], boxes[b]));
  }
}

TEST(IrRoiAdapterBudget, DuplicateAndDegenerateBoxesAreDropped) {
  std::vector<teammate::IrGateCandidate> candidates;
  candidates.push_back(candidate_box(100, 100, 200, 200, 1.0));
  candidates.push_back(candidate_box(100, 100, 200, 200, 0.9));  // same ROI
  candidates.push_back(candidate_box(300, 100, 400, 200, 0.8));
  candidates.push_back(candidate_box(500, 100, 600, 200, 0.7));
  candidates.push_back(candidate_box(-50, -50, 0, 0, 0.6));  // clamps to nothing

  const auto selection =
      ir_roi_adapter::select_rois(candidates, kCols, kRows, 0, test_config());
  EXPECT_EQ(selection.indices.size(), 3u);  // three distinct usable ROIs only
  EXPECT_EQ(std::count(selection.indices.begin(), selection.indices.end(), 1), 0);
  EXPECT_EQ(std::count(selection.indices.begin(), selection.indices.end(), 4), 0);

  std::vector<RoiBox> boxes;
  for (int index : selection.indices)
    boxes.push_back(ir_roi_adapter::clamp_candidate_box(
        candidates[static_cast<size_t>(index)], kCols, kRows));
  for (size_t a = 0; a < boxes.size(); ++a) {
    EXPECT_FALSE(boxes[a].empty());
    for (size_t b = a + 1; b < boxes.size(); ++b)
      EXPECT_FALSE(ir_roi_adapter::boxes_duplicate(boxes[a], boxes[b]));
  }

  // A zero budget attempts nothing at all.
  AdapterConfig no_budget = test_config();
  no_budget.max_rois = 0;
  EXPECT_TRUE(ir_roi_adapter::select_rois(candidates, kCols, kRows, 0, no_budget)
                  .indices.empty());
}

// -------------------------------------------------------------- end to end

TEST(IrRoiAdapterEndToEnd, AllZeroDepthYieldsProposalsWithoutGeometry) {
  const cv::Mat depth = cv::Mat::zeros(kRows, kCols, CV_16UC1);
  const AdapterInput in = valid_input(make_ir_gate_frame(), depth);
  const AdapterResult r = ir_roi_adapter::adapt_ir_gate_to_rois(in, test_config());

  ASSERT_TRUE(r.processed);
  EXPECT_TRUE(r.preview_only);
  EXPECT_EQ(r.reject, RejectReason::None);
  EXPECT_EQ(r.frame_id, 3);
  EXPECT_EQ(r.source_frame_id, "ir_0003");
  EXPECT_DOUBLE_EQ(r.ir_stamp_s, 100.0);
  EXPECT_DOUBLE_EQ(r.depth_stamp_s, 100.02);
  EXPECT_NEAR(r.sync_delta_s, 0.02, 1e-12);

  ASSERT_GE(r.proposal_count, 1);  // the IR channel really proposed something
  ASSERT_FALSE(r.rois.empty());
  EXPECT_LE(r.rois.size(), 4u);
  for (const auto & attempt : r.rois) {
    EXPECT_FALSE(attempt.roi.empty());
    // No depth -> no measured geometry -> no Obstacle. The proposal stands alone.
    EXPECT_TRUE(attempt.obstacles.empty());
  }
}

TEST(IrRoiAdapterEndToEnd, FittedGeometryMatchesDirectDetectorCallOnTheSameRoi) {
  const cv::Mat ir = make_ir_gate_frame();
  const cv::Mat depth = make_depth_square_frame();
  const AdapterConfig config = test_config();
  const AdapterInput in = valid_input(ir, depth);
  const AdapterResult r = ir_roi_adapter::adapt_ir_gate_to_rois(in, config);

  ASSERT_TRUE(r.processed);
  ASSERT_GE(r.proposal_count, 1);
  ASSERT_FALSE(r.rois.empty());

  const ir_roi_adapter::RoiAttempt & first = r.rois.front();
  EXPECT_EQ(first.candidate_index, 0);
  EXPECT_FALSE(first.exploration_slot);
  EXPECT_EQ(first.kind, racing::ObstacleKind::SquareFrame);
  ASSERT_FALSE(first.obstacles.empty())
      << "a hollow 2.5 m frame inside the ROI must fit as a SquareFrame";

  // Byte-for-byte the same call the adapter makes, through the public helper.
  const auto cropped = ir_roi_adapter::crop_depth_roi_pixels(
      ir_roi_adapter::to_depth_matrix(depth), in.intrinsics, first.roi);
  const std::vector<racing::Obstacle> direct = racing::detect_obstacles(
      cropped.first, cropped.second, config.depth,
      {racing::ObstacleKind::SquareFrame});

  ASSERT_EQ(direct.size(), first.obstacles.size());
  for (size_t i = 0; i < direct.size(); ++i) {
    EXPECT_EQ(direct[i].kind, first.obstacles[i].kind);
    EXPECT_DOUBLE_EQ(direct[i].center.x(), first.obstacles[i].center.x());
    EXPECT_DOUBLE_EQ(direct[i].center.y(), first.obstacles[i].center.y());
    EXPECT_DOUBLE_EQ(direct[i].center.z(), first.obstacles[i].center.z());
    EXPECT_DOUBLE_EQ(direct[i].width, first.obstacles[i].width);
    EXPECT_DOUBLE_EQ(direct[i].height, first.obstacles[i].height);
    EXPECT_DOUBLE_EQ(direct[i].quality, first.obstacles[i].quality);
    EXPECT_EQ(direct[i].cluster_size, first.obstacles[i].cluster_size);
    EXPECT_EQ(direct[i].partial, first.obstacles[i].partial);
  }

  // The depth is measured, so the fit sits at the fixture's range, and only the
  // proposed shape was fitted.
  EXPECT_NEAR(first.obstacles.front().center.z(), 2.5, 0.05);
  EXPECT_NEAR(std::abs(first.obstacles.front().center.x()), 0.0, 0.10);
  EXPECT_NEAR(std::abs(first.obstacles.front().center.y()), 0.0, 0.10);
  for (const auto & attempt : r.rois)
    for (const auto & obstacle : attempt.obstacles)
      EXPECT_EQ(obstacle.kind, attempt.kind);
}

TEST(IrRoiAdapterAdmission, InvalidSyncConfigurationCannotDisablePairChecks) {
  auto in = valid_input(make_ir_gate_frame(), make_depth_square_frame());
  in.ir_stamp_s = in.depth_stamp_s = 0.0;
  for (double limit : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(), -0.04}) {
    auto config = test_config();
    config.max_sync_delta_s = limit;
    const auto result = ir_roi_adapter::adapt_ir_gate_to_rois(in, config);
    EXPECT_FALSE(result.processed);
    EXPECT_TRUE(result.rois.empty());
  }
}

TEST(IrRoiAdapterAdmission, InvalidRoiBudgetIsRejected) {
  auto in = valid_input(make_ir_gate_frame(), make_depth_square_frame());
  auto config = test_config();
  config.max_rois = 100;
  EXPECT_FALSE(ir_roi_adapter::adapt_ir_gate_to_rois(in, config).processed);
  config.max_rois = -1;
  EXPECT_FALSE(ir_roi_adapter::adapt_ir_gate_to_rois(in, config).processed);
}

TEST(IrRoiAdapterRoi, CropKeepsFullFrameDepthSamplingLattice) {
  const auto c = candidate_box(7, 5, 25, 17, 1.0);
  const auto box = ir_roi_adapter::clamp_candidate_box(c, 30, 20, 6);
  EXPECT_EQ(box.x0, 6);
  EXPECT_EQ(box.y0, 0);
  EXPECT_EQ(box.x1, 30);
  EXPECT_EQ(box.y1, 18);
  // detect_obstacles samples from local (0,0): preserve full-frame rays.
  for (int y = box.y0; y < box.y1; y += 6)
    for (int x = box.x0; x < box.x1; x += 6) {
      EXPECT_EQ(x % 6, 0);
      EXPECT_EQ(y % 6, 0);
    }
}

TEST(IrRoiAdapterEndToEnd, GeometryArbitrationCanOverrideWrongIrShapeLabel) {
  cv::Mat depth = cv::Mat::zeros(kRows, kCols, CV_16UC1);
  cv::circle(depth, cv::Point(322,240), 95, cv::Scalar(2500), 6);
  auto in = valid_input(make_ir_gate_frame(), depth);
  auto config = test_config();
  // Deliberately mismatched 2D outline: the measured points form a circle.
  const auto restricted = ir_roi_adapter::adapt_ir_gate_to_rois(in, config);
  ASSERT_GT(restricted.proposal_count, 0);
  ASSERT_FALSE(restricted.rois.empty());
  EXPECT_EQ(restricted.rois.front().kind, racing::ObstacleKind::SquareFrame);
  EXPECT_TRUE(restricted.rois.front().obstacles.empty());
  config.allow_geometry_shape_arbitration = true;
  const auto result = ir_roi_adapter::adapt_ir_gate_to_rois(in, config);
  ASSERT_FALSE(result.rois.empty());
  const auto& first = result.rois.front();
  ASSERT_FALSE(first.obstacles.empty());
  EXPECT_EQ(first.kind, racing::ObstacleKind::SquareFrame); // original proposal provenance
  EXPECT_EQ(first.obstacles.front().kind, racing::ObstacleKind::CircularRing);
  EXPECT_NEAR(first.obstacles.front().center.z(), 2.5, 0.01);
  EXPECT_NEAR(first.obstacles.front().radius, 95.0*2.5/300.0, 0.04);
  const auto cropped = ir_roi_adapter::crop_depth_roi_pixels(
      ir_roi_adapter::to_depth_matrix(depth), in.intrinsics, first.roi);
  const auto direct = racing::detect_obstacles(cropped.first, cropped.second, config.depth);
  ASSERT_EQ(direct.size(), first.obstacles.size());
  EXPECT_NEAR((direct.front().center-first.obstacles.front().center).norm(), 0.0, 1e-12);
  in.depth.setTo(0);
  const auto missing = ir_roi_adapter::adapt_ir_gate_to_rois(in, config);
  ASSERT_GT(missing.proposal_count, 0);
  for (const auto& roi : missing.rois) EXPECT_TRUE(roi.obstacles.empty());
}
