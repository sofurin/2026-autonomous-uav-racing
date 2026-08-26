#pragma once

/// @file square_frame_geometry.hpp
/// @brief PCA-based hollow rectangular-frame estimation from a point cluster.

#include "racing_perception_cpp/types.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace racing_perception_cpp {

inline std::optional<SquareFrameEstimate>
estimate_square_frame(const std::vector<Eigen::Vector3d> &points,
                      double min_size = 0.20, double max_size = 5.00,
                      double min_frame_score = 0.32,
                      double max_plane_rms = 0.08, double max_radial_rms = 0.05,
                      int min_edge_points_for_circle = 12) {
  // --- Validate inputs -------------------------------------------------
  if (min_size <= 0.0 || max_size <= min_size)
    throw std::invalid_argument("size limits must be positive and increasing");
  if (min_frame_score < 0.0 || min_frame_score > 1.0)
    throw std::invalid_argument("min_frame_score must be between zero and one");
  if (max_radial_rms < 0.0)
    throw std::invalid_argument("max_radial_rms must be non-negative");
  if (min_edge_points_for_circle < 0)
    throw std::invalid_argument(
        "min_edge_points_for_circle must be non-negative");

  // --- Filter finite points --------------------------------------------
  std::vector<Eigen::Vector3d> cloud;
  cloud.reserve(points.size());
  for (const auto &p : points) {
    if (p.allFinite())
      cloud.push_back(p);
  }
  const int N = static_cast<int>(cloud.size());
  if (N < 20)
    return std::nullopt;

  // --- PCA -------------------------------------------------------------
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto &p : cloud)
    mean += p;
  mean /= N;

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto &p : cloud) {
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
  if (plane_rms > max_plane_rms)
    return std::nullopt;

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

    // 1st / 99th percentile.  We only need two order statistics per axis, so
    // use nth_element (O(N) average) instead of sorting the whole array
    // (O(N log N)).  Capturing min before the max call for that axis is safe:
    // nth_element only guarantees the nth position; a second call may scramble
    // earlier positions, so read the min first.
    const int lo = std::max(0, static_cast<int>(N * 0.01));
    const int hi = std::min(N - 1, static_cast<int>(N * 0.99) - 1);

    std::nth_element(xs.begin(), xs.begin() + lo, xs.end());
    const double x_min = xs[lo];
    std::nth_element(xs.begin(), xs.begin() + hi, xs.end());
    const double x_max = xs[hi];

    std::nth_element(ys.begin(), ys.begin() + lo, ys.end());
    const double y_min = ys[lo];
    std::nth_element(ys.begin(), ys.begin() + hi, ys.end());
    const double y_max = ys[hi];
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

  // Ensure width >= height.  Swap the axes alongside the projected
  // coordinates and midpoints: the center is reconstructed later as
  // mean + x_mid * best_axis_x + y_mid * best_axis_y, so leaving the axes
  // un-swapped while swapping x_mid/y_mid would place the center on the
  // wrong corner of the rectangle (mirrors the reference Python
  // square_gate_geometry.py, which swaps axis_x/axis_y here too).
  if (width < height) {
    std::swap(width, height);
    std::swap(best_axis_x, best_axis_y);
    std::swap(local_x, local_y);
    std::swap(x_mid, y_mid);
  }

  // --- Size checks -----------------------------------------------------
  if (width < min_size || height < min_size || width > max_size ||
      height > max_size)
    return std::nullopt;
  if (width / height > 2.0)
    return std::nullopt;

  // --- Frame score (how many points lie on the boundary) ---------------
  const double edge_band = std::max(0.02, 0.06 * std::min(width, height));
  int edge_count = 0;
  std::vector<double> edge_x, edge_y; // boundary points centred on x_mid/y_mid
  edge_x.reserve(N);
  edge_y.reserve(N);
  for (int i = 0; i < N; ++i) {
    const double dx = std::abs(std::abs(local_x[i] - x_mid) - width / 2.0);
    const double dy = std::abs(std::abs(local_y[i] - y_mid) - height / 2.0);
    if (std::min(dx, dy) <= edge_band) {
      ++edge_count;
      edge_x.push_back(local_x[i] - x_mid);
      edge_y.push_back(local_y[i] - y_mid);
    }
  }
  const double frame_score = static_cast<double>(edge_count) / N;
  if (frame_score < min_frame_score)
    return std::nullopt;

  // --- Circular-ring exclusion (symmetric to the ring channel) ---------
  // A circular ring's depth points also satisfy the square-frame priors above
  // (thin plane, near-square bounding box, high edge-band occupancy), so
  // without this check the square channel would misclassify a ring as a frame.
  // Fit a circle to the boundary points and reject the cluster when they sit
  // on a single radius (small radial RMS) — the square-channel counterpart to
  // estimate_circular_ring's radial check, which rejects rectangular borders.
  if (static_cast<int>(edge_x.size()) >= min_edge_points_for_circle) {
    const int M = static_cast<int>(edge_x.size());
    Eigen::MatrixXd A(M, 3);
    Eigen::VectorXd rhs(M);
    for (int i = 0; i < M; ++i) {
      const double x = edge_x[i], y = edge_y[i];
      A(i, 0) = 2.0 * x;
      A(i, 1) = 2.0 * y;
      A(i, 2) = 1.0;
      rhs(i) = x * x + y * y;
    }
    // Kasa least-squares circle fit: 2a x + 2b y + c = x^2 + y^2,
    // radius^2 = c + a^2 + b^2 (same as circular_ring_geometry.hpp).
    const Eigen::Vector3d sol = A.colPivHouseholderQr().solve(rhs);
    const double a = sol(0), b = sol(1);
    const double radius_sq = sol(2) + a * a + b * b;
    if (radius_sq > 0.0) {
      const double radius = std::sqrt(radius_sq);
      double sum_sq = 0.0;
      for (int i = 0; i < M; ++i) {
        const double dx = edge_x[i] - a;
        const double dy = edge_y[i] - b;
        const double err = std::sqrt(dx * dx + dy * dy) - radius;
        sum_sq += err * err;
      }
      const double radial_rms = std::sqrt(sum_sq / M);
      if (radial_rms < max_radial_rms)
        return std::nullopt; // ring, not frame
    }
  }

  // --- Final pose ------------------------------------------------------
  const Eigen::Vector3d center =
      mean + x_mid * best_axis_x + y_mid * best_axis_y;
  Eigen::Vector3d frame_normal = best_axis_x.cross(best_axis_y).normalized();
  if (frame_normal.z() > 0.0)
    frame_normal = -frame_normal;

  return SquareFrameEstimate{center, frame_normal, width,
                             height, plane_rms,    frame_score};
}

} // namespace racing_perception_cpp
