// Offline sensitivity experiment for the 20260905 depth export format.
// All dimensions/error bounds below are explicitly ASSUMED. This executable
// publishes no ROS messages and cannot issue a vehicle command.
#include "racing_perception_cpp/obs_detector.hpp"
#include "racing_perception_cpp/passage_region.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace racing_perception_cpp;

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: probe_partial_passage DEPTH_EXPORT_DIRECTORY OUTPUT.csv\n";
    return 2;
  }
  DetectorConfig config;
  config.max_depth_m = 3.0;
  config.pixel_stride = 6;
  config.min_cluster_points = 25;
  config.min_frame_score = 0.18;
  config.expected_opening_width_m = 1.2;
  config.expected_opening_height_m = 0.7;
  config.max_aspect_ratio_log_error = 0.25;
  config.min_outer_opening_scale = 1.1;
  const CameraIntrinsics camera{425.87762451171875, 425.87762451171875,
                                424.7430114746094, 248.15628051757812};
  const std::array<double, 3> assumed_outer_heights{0.9, 1.0, 1.1};
  std::vector<std::filesystem::path> paths;
  for (const auto &entry : std::filesystem::directory_iterator(argv[1]))
    if (entry.path().extension() == ".bin") paths.push_back(entry.path());
  std::sort(paths.begin(), paths.end());
  std::ofstream output(argv[2]);
  if (!output) return 2;
  output << std::setprecision(12)
         << "file,pose_error_m,tracking_error_m,models,status,region_width_m,"
            "region_height_m,target_x,target_y,target_z,shift_from_model_center_m\n";

  for (const auto &path : paths) {
    std::ifstream input(path, std::ios::binary);
    int32_t height = 0, width = 0;
    input.read(reinterpret_cast<char *>(&height), sizeof(height));
    input.read(reinterpret_cast<char *>(&width), sizeof(width));
    if (!input || width != 848 || height != 480) {
      std::cerr << "Invalid exported image: " << path << '\n';
      return 2;
    }
    Eigen::Matrix<uint16_t, Eigen::Dynamic, Eigen::Dynamic> depth(height, width);
    for (int y = 0; y < height; ++y)
      for (int x = 0; x < width; ++x)
        input.read(reinterpret_cast<char *>(&depth(y, x)), sizeof(uint16_t));
    if (!input) return 2;
    const auto points_and_pixels = depth_to_point_cloud(
        depth, camera, 0.5, 3.0, 6);
    const auto &points = points_and_pixels.first;
    const auto clusters = euclidean_cluster_indices(points, 0.08, 25, 50000);
    std::vector<Eigen::Vector3d> foreground;
    if (!clusters.empty())
      for (int index : clusters.front()) foreground.push_back(points[index]);
    std::vector<ModeledFrameEstimate> estimates;
    for (double model_height : assumed_outer_heights)
      if (const auto estimate = estimate_modeled_clipped_frame(
              foreground, {1.6, model_height}, camera, width, height, config))
        estimates.push_back(*estimate);

    for (double error : {0.0, 0.01, 0.02, 0.03}) {
      output << path.filename().string() << ',' << error << ',' << error << ','
             << estimates.size() << ',';
      if (estimates.size() != assumed_outer_heights.size()) {
        output << "missing_model,nan,nan,nan,nan,nan,nan\n";
        continue;
      }
      const auto &middle = estimates[1];
      const Eigen::Vector3d axis_x = middle.axis_x.normalized();
      const Eigen::Vector3d axis_y = middle.normal.cross(axis_x).normalized();
      std::vector<PassageHypothesis> hypotheses;
      bool common_plane = true;
      for (const auto &estimate : estimates) {
        if (estimate.upper_missing != middle.upper_missing ||
            estimate.normal.dot(middle.normal) < 1.0 - 1e-8 ||
            estimate.axis_x.dot(axis_x) < 1.0 - 1e-8)
          common_plane = false;
        const Eigen::Vector3d offset = estimate.center - middle.center;
        hypotheses.push_back({{offset.dot(axis_x), offset.dot(axis_y)},
                              1.2, 0.7, 0.0, {error, error}});
      }
      if (!common_plane || std::abs(middle.normal.z()) < 1e-8) {
        output << "inconsistent_plane,nan,nan,nan,nan,nan,nan\n";
        continue;
      }
      // Project the camera's forward ray onto the observed plane. This is a
      // preferred point for a geometric experiment, not a planned trajectory.
      const double ray_depth = middle.normal.dot(middle.center) / middle.normal.z();
      const Eigen::Vector3d offset = Eigen::Vector3d(0.0, 0.0, ray_depth) - middle.center;
      const Eigen::Vector2d preferred(offset.dot(axis_x), offset.dot(axis_y));
      // ASSUMED conservative envelope in this plane, not an attitude-aware
      // projection inferred from recorded vehicle telemetry.
      const PassageFootprint footprint{0.4, 0.4, {error, error}, 0.05};
      const auto region = common_passage_region(hypotheses, footprint, preferred);
      if (!region) {
        output << "empty_intersection,nan,nan,nan,nan,nan,nan\n";
        continue;
      }
      Eigen::Vector2d low = region->vertices.front(), high = low;
      for (const auto &vertex : region->vertices) {
        low = low.cwiseMin(vertex);
        high = high.cwiseMax(vertex);
      }
      const Eigen::Vector3d target = middle.center +
          region->target.x() * axis_x + region->target.y() * axis_y;
      output << "conditional_region," << high.x() - low.x() << ','
             << high.y() - low.y() << ',' << target.x() << ',' << target.y() << ','
             << target.z() << ',' << (target - middle.center).norm() << '\n';
    }
  }
  return output ? 0 : 2;
}
