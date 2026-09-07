#pragma once

/// @file circular_ring_geometry.hpp
/// @brief PCA-based circular-ring (annulus) estimation from a point cluster.
///
/// Ported from multi-gate-runtime-3490c05 racing_perception
/// `circle_gate_geometry.estimate_circle_gate`.  The gate chain rejects
/// filled discs and incomplete arcs, not just anything that approximately fits
/// a circle:
///   1. plane RMS        — points must lie in a thin plane;
///   2. radius range     — the fitted circle must be a plausible gate size;
///   3. radial RMS       — points must sit on a single radius (rejects a
///                         filled disc's interior);
///   4. frame score      — a large fraction must lie on the ring band
///                         (edge band = max(0.02, 0.08 * radius));
///   5. angular coverage — the occupied polar-angle bins (36) must cover a
///                         minimum fraction of the full circle (rejects
///                         partial arcs);
///   6. shape evidence  — radial kurtosis rejects flat rectangular borders;
///                         a broad annulus can also be flat, so independently
///                         consistent sector radii can establish circularity.
/// The raw thin-band frame score above remains an admission gate. An accepted
/// hollow annulus can additionally report well-sampled sector support for the
/// detector's overall shape score; this does not change its fitted geometry.

#include "racing_perception_cpp/types.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

namespace racing_perception_cpp {

inline std::optional<CircularRingEstimate> estimate_circular_ring(
    const std::vector<Eigen::Vector3d> &points, int min_points = 100,
    double min_radius = 0.20, double max_radius = 2.50,
    double min_frame_score = 0.65, double max_plane_rms = 0.08,
    double max_radial_rms = 0.05, double min_angular_coverage = 0.55,
    double max_ring_kurtosis = -0.75) {
  // --- Validate inputs -------------------------------------------------
  if (min_points < 20)
    throw std::invalid_argument("min_points must be at least 20");
  if (min_radius <= 0.0 || max_radius <= min_radius)
    throw std::invalid_argument(
        "ring radius limits must be positive and increasing");
  if (min_frame_score < 0.0 || min_frame_score > 1.0)
    throw std::invalid_argument("min_frame_score must be between zero and one");
  if (min_angular_coverage < 0.0 || min_angular_coverage > 1.0)
    throw std::invalid_argument(
        "min_angular_coverage must be between zero and one");
  if (max_plane_rms <= 0.0 || max_radial_rms <= 0.0)
    throw std::invalid_argument("fit-error limits must be positive");
  if (max_ring_kurtosis >= 0.0)
    throw std::invalid_argument("max_ring_kurtosis must be negative");

  // --- Filter finite points --------------------------------------------
  std::vector<Eigen::Vector3d> cloud;
  cloud.reserve(points.size());
  for (const auto &p : points) {
    if (p.allFinite())
      cloud.push_back(p);
  }
  const int N = static_cast<int>(cloud.size());
  if (N < min_points)
    return std::nullopt;

  // --- PCA (same decomposition as the square-frame estimator) ---------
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

  Eigen::Vector3d normal = eigenvectors.col(0);
  const double plane_rms = std::sqrt(std::max(0.0, eigenvalues[0]));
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

  // --- Least-squares circle fit (Kasa) ---------------------------------
  // Algebraic circle: (x-a)^2 + (y-b)^2 = R^2  =>  2a x + 2b y + c = x^2+y^2
  // with c = R^2 - a^2 - b^2.  Solve the linear system for (a, b, c).
  Eigen::MatrixXd A(N, 3);
  Eigen::VectorXd rhs(N);
  for (int i = 0; i < N; ++i) {
    A(i, 0) = 2.0 * proj_u[i];
    A(i, 1) = 2.0 * proj_v[i];
    A(i, 2) = 1.0;
    rhs(i) = proj_u[i] * proj_u[i] + proj_v[i] * proj_v[i];
  }
  const Eigen::Vector3d sol = A.colPivHouseholderQr().solve(rhs);
  const double a = sol(0);
  const double b = sol(1);
  const double radius_squared = sol(2) + a * a + b * b;
  if (radius_squared <= 0.0)
    return std::nullopt;
  const double radius = std::sqrt(radius_squared);

  if (radius < min_radius || radius > max_radius)
    return std::nullopt;

  // --- Radial RMS -------------------------------------------------------
  // distance of each point from the fitted circle; a filled disc or a
  // rectangular border spans a wide radius range and blows this up.
  std::vector<double> radial_error(N);
  double radial_error_sum_sq = 0.0;
  for (int i = 0; i < N; ++i) {
    const double dx = proj_u[i] - a;
    const double dy = proj_v[i] - b;
    const double err = std::sqrt(dx * dx + dy * dy) - radius;
    radial_error[i] = err;
    radial_error_sum_sq += err * err;
  }
  const double radial_rms = std::sqrt(radial_error_sum_sq / N);
  if (radial_rms > max_radial_rms)
    return std::nullopt;

  // --- Frame score (fraction of points on the ring band) ---------------
  const double edge_band = std::max(0.02, 0.08 * radius);
  int frame_count = 0;
  for (int i = 0; i < N; ++i)
    if (std::abs(radial_error[i]) <= edge_band)
      ++frame_count;
  const double frame_score = static_cast<double>(frame_count) / N;
  if (frame_score < min_frame_score)
    return std::nullopt;

  // --- Angular coverage (36 bins; rejects partial arcs) ----------------
  std::array<bool, 36> occupied{};
  std::array<std::vector<double>, 36> sector_radii;
  for (int i = 0; i < N; ++i) {
    const double dx = proj_u[i] - a;
    const double dy = proj_v[i] - b;
    double angle = std::atan2(dy, dx);
    if (angle < 0.0)
      angle += 2.0 * M_PI;
    int bin = static_cast<int>(std::floor(angle / (2.0 * M_PI) * 36.0));
    bin = std::min(35, std::max(0, bin));
    occupied[static_cast<size_t>(bin)] = true;
    sector_radii[static_cast<size_t>(bin)].push_back(radial_error[i] + radius);
  }
  int occupied_count = 0;
  for (bool b : occupied)
    if (b)
      ++occupied_count;
  const double angular_coverage = static_cast<double>(occupied_count) / 36.0;
  if (angular_coverage < min_angular_coverage)
    return std::nullopt;

  // A thick ring is not a noisy, zero-width circumference: its radial errors
  // can be almost uniform and therefore have negative kurtosis. A rectangle
  // instead changes its median radius from edge centers to corners. Positive
  // circularity needs two thirds of the sectors. A measured half-circle can
  // already contradict circularity, however: cropping must not turn a large
  // radius variation into missing evidence. Both require enough samples per
  // sector that isolated edge flyers cannot establish the evidence.
  std::vector<double> median_radii;
  // A distant annulus has fewer depth samples at the same pixel stride. Keep
  // at least three samples per sector and all 24 independent sectors; asking
  // every sector for eight points silently requires >288 total returns even
  // though the detector admits 100-point rings. Dense near-field clouds keep
  // the original eight-point requirement.
  const size_t minimum_sector_samples=static_cast<size_t>(std::clamp(N/72,3,8));
  for (auto &sector : sector_radii) {
    if (sector.size() < minimum_sector_samples)
      continue;
    std::sort(sector.begin(), sector.end());
    median_radii.push_back(
        0.5 * (sector[(sector.size() - 1) / 2] + sector[sector.size() / 2]));
  }
  bool consistent_angular_radius = false;
  double angular_radius_spread_ratio = std::numeric_limits<double>::quiet_NaN();
  if (median_radii.size() >= 18) {
    std::sort(median_radii.begin(), median_radii.end());
    const size_t last = median_radii.size() - 1;
    const double spread = median_radii[last * 9 / 10] - median_radii[last / 10];
    angular_radius_spread_ratio = spread / radius;
    consistent_angular_radius = median_radii.size() >= 24 &&
                                angular_radius_spread_ratio <= 0.18;
  }

  // A broad fabric annulus need not concentrate its points on a thin
  // circumference. Preserve the raw frame score and all admission gates;
  // additionally count independently sampled, mutually consistent sectors.
  // Empty center here concerns this cluster only, not free passage space.
  double annular_support_score = 0.0;
  const bool central_return_absent = std::all_of(
      radial_error.begin(), radial_error.end(),
      [radius](double error) { return error + radius > 0.5 * radius; });
  if (consistent_angular_radius && central_return_absent) {
    const size_t count = median_radii.size();
    const double median = 0.5 * (median_radii[(count - 1) / 2] + median_radii[count / 2]);
    const size_t supported = std::count_if(
        median_radii.begin(), median_radii.end(), [median, radius](double value) {
          return std::abs(value - median) <= 0.18 * radius;
        });
    if (supported >= 24)
      annular_support_score = static_cast<double>(supported) / 36.0;
  }

  // --- Rectangular-frame exclusion via radial-error kurtosis ------------
  // A near-square frame's border points pass every ring gate above (thin plane,
  // plausible radius, ring-band occupancy, angular coverage) because its border
  // hugs a circle within max_radial_rms.  But its radial-error distribution is
  // flat-topped — the four edges sit at four distinct radii — so its excess
  // kurtosis is strongly negative (~-1.1), while a true annulus under sensor
  // noise has a near-Gaussian radial-error distribution (kurtosis ≈ 0).  Trim
  // depth-edge flyers with a median/MAD criterion first so a handful of far
  // outliers cannot inflate the fourth moment and hide the frame signature.
  {
    // Median of the radial errors (reference center for the MAD trim).
    std::vector<double> sorted = radial_error;
    std::sort(sorted.begin(), sorted.end());
    const double med = 0.5 * (sorted[(N - 1) / 2] + sorted[N / 2]);

    // Median absolute deviation (robust scale).
    std::vector<double> absdev(N);
    for (int i = 0; i < N; ++i)
      absdev[i] = std::abs(radial_error[i] - med);
    std::nth_element(absdev.begin(), absdev.begin() + N / 2, absdev.end());
    double mad = absdev[N / 2];
    if (mad < 1e-9)
      mad = radial_rms;

    // Excess kurtosis over the inlier subset (|err − med| ≤ 3·MAD).
    double sum2 = 0.0, sum4 = 0.0;
    int inlier = 0;
    for (int i = 0; i < N; ++i) {
      if (std::abs(radial_error[i] - med) > 3.0 * mad)
        continue;
      const double d = radial_error[i];
      sum2 += d * d;
      sum4 += d * d * d * d;
      ++inlier;
    }
    if (inlier < 20) {
      // Outliers dominate the cluster (pathological); fall back to the full
      // set.
      sum2 = radial_error_sum_sq;
      sum4 = 0.0;
      for (int i = 0; i < N; ++i) {
        const double d = radial_error[i];
        sum4 += d * d * d * d;
      }
      inlier = N;
    }
    const double kurtosis =
        (sum2 > 1e-12)
            ? sum4 * static_cast<double>(inlier) / (sum2 * sum2) - 3.0
            : 0.0; // near-zero residuals: a perfect annulus, not a frame
    if (kurtosis < max_ring_kurtosis && !consistent_angular_radius)
      return std::nullopt;
  }

  // --- Final pose ------------------------------------------------------
  const Eigen::Vector3d center = mean + a * basis_u + b * basis_v;
  if (normal.z() > 0.0)
    normal = -normal;

  return CircularRingEstimate{center,          normal.normalized(), radius,
                              plane_rms,       radial_rms,          frame_score,
                              angular_coverage, consistent_angular_radius,
                              angular_radius_spread_ratio, annular_support_score};
}

} // namespace racing_perception_cpp
