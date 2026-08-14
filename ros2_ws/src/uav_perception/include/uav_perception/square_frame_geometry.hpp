#pragma once

/// @file square_frame_geometry.hpp
/// @brief PCA-based hollow rectangular-frame estimation from a point cluster.

#include "uav_perception/types.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace uav_perception {

inline std::optional<SquareFrameEstimate> estimate_square_frame(
    const std::vector<Eigen::Vector3d>& points, double min_size = 0.20,
    double max_size = 5.00, double min_frame_score = 0.32,
    double max_plane_rms = 0.08) {
  // --- Validate inputs -------------------------------------------------
  if (min_size <= 0.0 || max_size <= min_size)
    throw std::invalid_argument("size limits must be positive and increasing");
  if (min_frame_score < 0.0 || min_frame_score > 1.0)
    throw std::invalid_argument("min_frame_score must be between zero and one");

  // --- Filter finite points --------------------------------------------
  std::vector<Eigen::Vector3d> cloud;
  cloud.reserve(points.size());
  for (const auto& p : points) {
    if (p.allFinite()) cloud.push_back(p);
  }
  const int N = static_cast<int>(cloud.size());
  if (N < 20) return std::nullopt;

  // --- PCA -------------------------------------------------------------
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& p : cloud) mean += p;
  mean /= N;

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto& p : cloud) {
    const Eigen::Vector3d c = p - mean;
    cov += c * c.transpose();
  }
  cov /= N;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(cov);
  const Eigen::Vector3d eigenvalues = eigensolver.eigenvalues();
  const Eigen::Matrix3d eigenvectors = eigensolver.eigenvectors();

  // smallest eigenvalue → normal
  Eigen::Vector3d normal = eigenvectors.col(0);
  double plane_rms = std::sqrt(std::max(0.0, eigenvalues[0]));
  if (plane_rms > max_plane_rms) return std::nullopt;

  const Eigen::Vector3d basis_u = eigenvectors.col(2);
  const Eigen::Vector3d basis_v = eigenvectors.col(1);

  // --- Project onto plane ----------------------------------------------
  std::vector<double> proj_u(N), proj_v(N);
  for (int i = 0; i < N; ++i) {
    const Eigen::Vector3d c = cloud[i] - mean;
    proj_u[i] = c.dot(basis_u);
    proj_v[i] = c.dot(basis_v);
  }

  // --- Angular search for minimum-area rectangle -----------------------
  constexpr int kAngleSteps = 181;
  double best_area = std::numeric_limits<double>::max();
  Eigen::Vector3d best_axis_x, best_axis_y;
  double best_xmin = 0, best_xmax = 0, best_ymin = 0, best_ymax = 0;

  for (int step = 0; step < kAngleSteps; ++step) {
    const double angle = (M_PI / 2.0) * static_cast<double>(step) / kAngleSteps;
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const Eigen::Vector3d axis_x = c * basis_u + s * basis_v;
    const Eigen::Vector3d axis_y = -s * basis_u + c * basis_v;

    // project all points
    std::vector<double> xs(N), ys(N);
    for (int i = 0; i < N; ++i) {
      xs[i] = c * proj_u[i] + s * proj_v[i];
      ys[i] = -s * proj_u[i] + c * proj_v[i];
    }

    // 1st / 99th percentile
    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end());
    const int lo = static_cast<int>(N * 0.01);
    const int hi = static_cast<int>(N * 0.99) - 1;
    const double x_min = xs[std::max(0, lo)];
    const double x_max = xs[std::min(N - 1, hi)];
    const double y_min = ys[std::max(0, lo)];
    const double y_max = ys[std::min(N - 1, hi)];
    const double area = (x_max - x_min) * (y_max - y_min);

    if (area < best_area) {
      best_area = area;
      best_axis_x = axis_x;
      best_axis_y = axis_y;
      best_xmin = x_min;
      best_xmax = x_max;
      best_ymin = y_min;
      best_ymax = y_max;
    }
  }

  // --- Compute dimensions in best frame --------------------------------
  double width = best_xmax - best_xmin;
  double height = best_ymax - best_ymin;
  double x_mid = (best_xmin + best_xmax) / 2.0;
  double y_mid = (best_ymin + best_ymax) / 2.0;

  // Local coordinates
  std::vector<double> local_x(N), local_y(N);
  for (int i = 0; i < N; ++i) {
    const Eigen::Vector3d c = cloud[i] - mean;
    local_x[i] = c.dot(best_axis_x);
    local_y[i] = c.dot(best_axis_y);
  }

  // Ensure width >= height
  if (width < height) {
    std::swap(width, height);
    std::swap(local_x, local_y);
    std::swap(x_mid, y_mid);
  }

  // --- Size checks -----------------------------------------------------
  if (width < min_size || height < min_size || width > max_size ||
      height > max_size)
    return std::nullopt;
  if (width / height > 2.0) return std::nullopt;

  // --- Frame score (how many points lie on the boundary) ---------------
  const double edge_band = std::max(0.02, 0.06 * std::min(width, height));
  int edge_count = 0;
  for (int i = 0; i < N; ++i) {
    const double dx = std::abs(std::abs(local_x[i] - x_mid) - width / 2.0);
    const double dy = std::abs(std::abs(local_y[i] - y_mid) - height / 2.0);
    if (std::min(dx, dy) <= edge_band) ++edge_count;
  }
  const double frame_score = static_cast<double>(edge_count) / N;
  if (frame_score < min_frame_score) return std::nullopt;

  // --- Final pose ------------------------------------------------------
  const Eigen::Vector3d center =
      mean + x_mid * best_axis_x + y_mid * best_axis_y;
  Eigen::Vector3d frame_normal = best_axis_x.cross(best_axis_y).normalized();
  if (frame_normal.z() > 0.0) frame_normal = -frame_normal;

  return SquareFrameEstimate{center, frame_normal, width, height, plane_rms,
                             frame_score};
}

}  // namespace uav_perception
