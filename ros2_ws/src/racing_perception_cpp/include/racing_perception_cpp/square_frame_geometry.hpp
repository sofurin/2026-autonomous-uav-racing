#pragma once

/// @file square_frame_geometry.hpp
/// @brief PCA-based hollow rectangular-frame estimation from a point cluster.

#include "racing_perception_cpp/types.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace racing_perception_cpp {

namespace detail {
// Score a measured thick frame against its four bar median lines. This is a
// supplementary quality measurement, never an alternative shape-admission test.
// The caller must already have passed full-frame, hollow-aperture and ring guards.
inline std::optional<double> four_bar_centerline_score(
    const std::vector<double> &xs, const std::vector<double> &ys,
    double cx, double cy, double width, double height) {
  std::array<std::vector<double>,4> bars;
  for(size_t i=0;i<xs.size();++i) {
    const double x=xs[i]-cx,y=ys[i]-cy;
    if(std::abs(y)<height/3. && std::abs(x)>width/4.)
      bars[x<0.?0:1].push_back(xs[i]);
    if(std::abs(x)<width/3. && std::abs(y)>height/4.)
      bars[y<0.?2:3].push_back(ys[i]);
  }
  std::array<double,4> lines{};
  for(size_t side=0;side<4;++side) {
    auto &bar=bars[side];if(bar.size()<6)return std::nullopt;
    const auto mid=bar.begin()+bar.size()/2;
    std::nth_element(bar.begin(),mid,bar.end());lines[side]=*mid;
  }
  const double w=lines[1]-lines[0],h=lines[3]-lines[2];
  const double xmid=.5*(lines[0]+lines[1]),ymid=.5*(lines[2]+lines[3]);
  const double original_band=std::max(.02,.06*std::min(width,height));
  if(w<width*.5 || h<height*.5 || w>width || h>height || w<h || w/h>2. ||
      std::abs(xmid-cx)>original_band || std::abs(ymid-cy)>original_band)
    return std::nullopt;
  const double band=std::max(.02,.06*std::min(w,h));
  constexpr int bins=6;
  std::array<std::array<int,bins>,4> support{};
  const auto record=[&](int side,double along) {
    if(along<=0. || along>=1.)return;
    const int bin=static_cast<int>(along*bins);
    if(bin>0 && bin<bins-1)++support[side][bin];
  };
  size_t count=0,interior=0;
  for(size_t i=0;i<xs.size();++i) {
    const double x=xs[i]-xmid,y=ys[i]-ymid;
    if(std::abs(x)<w/4. && std::abs(y)<h/4.)++interior;
    // Long legs must not inflate quality merely by extending the post line.
    if(std::abs(x)>w/2.+band || std::abs(y)>h/2.+band)continue;
    const double dx=std::abs(std::abs(x)-w/2.),dy=std::abs(std::abs(y)-h/2.);
    if(dx<=band)record(x<0.?0:1,y/h+.5);
    if(dy<=band)record(y<0.?2:3,x/w+.5);
    if(std::min(dx,dy)<=band)++count;
  }
  if(interior>.05*xs.size())return std::nullopt;
  for(const auto &side:support)
    if(std::count_if(side.begin(),side.end(),[](int n){return n>=2;})<3)
      return std::nullopt;
  return static_cast<double>(count)/xs.size();
}
} // namespace detail

inline std::optional<SquareFrameEstimate>
estimate_square_frame(const std::vector<Eigen::Vector3d> &points,
                      double min_size = 0.20, double max_size = 5.00,
                      double min_frame_score = 0.32,
                      double max_plane_rms = 0.08, double max_radial_rms = 0.05,
                      int min_edge_points_for_circle = 12,
                      bool allow_three_sided_structure = false) {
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
  double best_area = std::numeric_limits<double>::max();
  double best_angle = 0.0;
  Eigen::Vector3d best_axis_x, best_axis_y;
  double best_xmin = 0, best_xmax = 0, best_ymin = 0, best_ymax = 0;
  const int lo = std::max(0, static_cast<int>(N * 0.01));
  const int hi = std::min(N - 1, static_cast<int>(N * 0.99) - 1);
  std::vector<double> xs(N), ys(N);
  auto evaluate_angle = [&](double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const Eigen::Vector3d axis_x = c * basis_u + s * basis_v;
    const Eigen::Vector3d axis_y = -s * basis_u + c * basis_v;

    // project all points
    for (int i = 0; i < N; ++i) {
      xs[i] = c * proj_u[i] + s * proj_v[i];
      ys[i] = -s * proj_u[i] + c * proj_v[i];
    }

    // 1st / 99th percentile.  We only need two order statistics per axis, so
    // use nth_element (O(N) average) instead of sorting the whole array
    // (O(N log N)).  Capturing min before the max call for that axis is safe:
    // nth_element only guarantees the nth position; a second call may scramble
    // earlier positions, so read the min first.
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
      best_angle = angle;
      best_axis_x = axis_x;
      best_axis_y = axis_y;
      best_xmin = x_min;
      best_xmax = x_max;
      best_ymin = y_min;
      best_ymax = y_max;
    }
  };

  // A coarse-to-fine search retains sub-degree orientation resolution while
  // avoiding the 181 full-cloud percentile evaluations previously performed
  // for every candidate cluster.
  constexpr int kCoarseSteps = 18;
  for (int step = 0; step < kCoarseSteps; ++step)
    evaluate_angle(M_PI_2 * static_cast<double>(step) / kCoarseSteps);
  const double coarse_step = M_PI_2 / kCoarseSteps;
  constexpr int kFineSteps = 20;
  const double coarse_best_angle = best_angle;
  for (int step = 0; step <= kFineSteps; ++step) {
    const double angle = coarse_best_angle - coarse_step +
                         2.0 * coarse_step * step / kFineSteps;
    if (angle >= 0.0 && angle <= M_PI_2)
      evaluate_angle(angle);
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
  double edge_band = std::max(0.02, 0.06 * std::min(width, height));
  int edge_count = 0;
  // Three sides (for example a bottom crossbar and its support legs) also
  // produce a high aggregate frame score. A *full* aperture needs independent
  // support along all four sides. Exclude corner bins so the ends of adjacent
  // posts cannot manufacture the missing crossbar. Incomplete observations
  // can still take the partial-frame path and continue an established target.
  constexpr int kSideBins = 6;
  std::array<std::array<int, kSideBins>, 4> side_bins{};
  const auto record_side = [&side_bins](int side, double along) {
    if (!std::isfinite(along) || along <= 0.0 || along >= 1.0)
      return;
    const int bin = static_cast<int>(std::floor(along * kSideBins));
    if (bin > 0 && bin < kSideBins - 1)
      ++side_bins[side][bin];
  };
  std::vector<double> edge_x, edge_y; // boundary points centred on x_mid/y_mid
  edge_x.reserve(N);
  edge_y.reserve(N);
  const auto measure_boundary = [&]() {
    edge_count = 0;
    side_bins = {};
    edge_x.clear();
    edge_y.clear();
    edge_band = std::max(0.02, 0.06 * std::min(width, height));
    for (int i = 0; i < N; ++i) {
      const double dx = std::abs(std::abs(local_x[i] - x_mid) - width / 2.0);
      const double dy = std::abs(std::abs(local_y[i] - y_mid) - height / 2.0);
      if (dx <= edge_band)
        record_side(local_x[i] < x_mid ? 0 : 1,
                    (local_y[i] - y_mid) / height + 0.5);
      if (dy <= edge_band)
        record_side(local_y[i] < y_mid ? 2 : 3,
                    (local_x[i] - x_mid) / width + 0.5);
      if (std::min(dx, dy) <= edge_band) {
        ++edge_count;
        edge_x.push_back(local_x[i] - x_mid);
        edge_y.push_back(local_y[i] - y_mid);
      }
    }
    int supported = 0;
    for (const auto &side : side_bins) {
      const int supported_bins = static_cast<int>(std::count_if(
        side.begin(), side.end(), [](int count) { return count >= 2; }));
      if (supported_bins >= 3)
        ++supported;
    }
    return supported;
  };
  int supported_sides = measure_boundary();
  double measured_outer_width = width, measured_outer_height = height;
  if (supported_sides < 4 && !allow_three_sided_structure) {
    // Extremal corners and support legs can move the enclosing rectangle
    // beyond a real crossbar. Estimate the four bar locations from their
    // interior spans instead; never infer a missing bar from its neighbours.
    std::array<std::vector<double>, 4> bars;
    for (int i = 0; i < N; ++i) {
      const double x = local_x[i] - x_mid, y = local_y[i] - y_mid;
      if (std::abs(y) < height / 3.0 && std::abs(x) > width / 4.0)
        bars[x < 0.0 ? 0 : 1].push_back(local_x[i]);
      // Rods beyond a crossbar can enlarge the enclosing height enough that
      // the real bar lies inside its middle half. Restrict its horizontal
      // span (excluding posts), not its distance from the enclosing center.
      // The four-side support, hollow-aperture and ring guards still apply.
      if (std::abs(x) < width / 3.0)
        bars[y < 0.0 ? 2 : 3].push_back(local_y[i]);
    }
    if (std::all_of(bars.begin(), bars.end(),
                    [](const auto &bar) { return bar.size() >= 6; })) {
      std::array<double, 4> edge{}, outer_edge{};
      for (size_t side = 0; side < bars.size(); ++side) {
        auto &bar = bars[side];
        const auto middle = bar.begin() + bar.size() / 2;
        std::nth_element(bar.begin(), middle, bar.end());
        edge[side] = *middle;
        const auto outer = bar.begin() + std::min(
            bar.size() - 1, static_cast<size_t>(bar.size() * (side % 2 == 0 ? .05 : .95)));
        std::nth_element(bar.begin(), outer, bar.end());
        outer_edge[side] = *outer;
      }
      const double measured_width = edge[1] - edge[0];
      const double measured_height = edge[3] - edge[2];
      if (measured_width >= min_size && measured_height >= min_size &&
          measured_width >= measured_height && measured_width <= max_size &&
          measured_height <= max_size && measured_width / measured_height <= 2.0) {
        width = measured_width;
        height = measured_height;
        x_mid = (edge[0] + edge[1]) / 2.0;
        y_mid = (edge[2] + edge[3]) / 2.0;
        supported_sides = measure_boundary();
        // The batch contract reports outer frame extents, not the separation
        // between the median support lines used for four-side validation.
        measured_outer_width = outer_edge[1] - outer_edge[0];
        measured_outer_height = outer_edge[3] - outer_edge[2];
        if (measured_outer_width < width || measured_outer_height < height ||
            measured_outer_width < measured_outer_height ||
            measured_outer_width / measured_outer_height > 2.0 ||
            measured_outer_width > max_size || measured_outer_height > max_size)
          return std::nullopt;
      }
    }
  }
  const double frame_score = static_cast<double>(edge_count) / N;
  if (frame_score < min_frame_score)
    return std::nullopt;
  if (supported_sides < (allow_three_sided_structure ? 3 : 4))
    return std::nullopt;

  // Four supported exterior sides also describe a solid panel. Apply the
  // aperture check to both the enclosing-rectangle and recovered-bar paths,
  // including unions of disconnected components. This only rejects filled
  // geometry in this planar cluster; it does not certify a clear flight path.
  int interior_points = 0;
  for (int i = 0; i < N; ++i)
    if (std::abs(local_x[i] - x_mid) < width / 4.0 &&
        std::abs(local_y[i] - y_mid) < height / 4.0)
      ++interior_points;
  if (interior_points > 0.05 * N)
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

  SquareFrameEstimate estimate{center, frame_normal, measured_outer_width,
                               measured_outer_height, plane_rms, frame_score};
  // An enclosing-rectangle fit used to score thick fabric at its outer edges,
  // while recovered-bar fits scored at the bar medians. Keep every geometric
  // admission/pose above unchanged and use the same measured support reference
  // for quality when four independent median lines are available. Three-sided
  // shape-veto probes deliberately retain their original score semantics.
  if(!allow_three_sided_structure)
    if(const auto quality=detail::four_bar_centerline_score(
        local_x,local_y,x_mid,y_mid,width,height))
      estimate.frame_score=std::max(frame_score,*quality);
  estimate.axis_x = best_axis_x;
  // Opt-in partials provide shape evidence only. Their bounding-box midpoint
  // is not a reconstructed aperture center and must not authorize guidance.
  estimate.partial = supported_sides < 4;
  return estimate;
}

inline std::optional<SquareFrameEstimate> estimate_partial_square_frame(
    const std::vector<Eigen::Vector3d> &points, double expected_width,
    double expected_height, double max_plane_rms = 0.08,
    double min_post_length_m = 0.20,
    double min_crossbar_coverage = 0.60) {
  if (expected_width <= 0.0 || expected_height <= 0.0)
    throw std::invalid_argument("expected opening dimensions must be positive");
  if (min_post_length_m <= 0.0)
    throw std::invalid_argument("min_post_length_m must be positive");
  if (min_crossbar_coverage < 0.0 || min_crossbar_coverage > 1.0)
    throw std::invalid_argument(
        "min_crossbar_coverage must be between zero and one");

  std::vector<Eigen::Vector3d> cloud;
  cloud.reserve(points.size());
  for (const auto &point : points) {
    if (point.allFinite())
      cloud.push_back(point);
  }
  const int count = static_cast<int>(cloud.size());
  if (count < 20)
    return std::nullopt;

  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto &point : cloud)
    mean += point;
  mean /= count;

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto &point : cloud) {
    const Eigen::Vector3d centered = point - mean;
    covariance += centered * centered.transpose();
  }
  covariance /= count;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(covariance);
  const Eigen::Vector3d eigenvalues = eigensolver.eigenvalues();
  const Eigen::Matrix3d eigenvectors = eigensolver.eigenvectors();
  const double plane_rms = std::sqrt(std::max(0.0, eigenvalues[0]));
  if (plane_rms > max_plane_rms)
    return std::nullopt;

  const Eigen::Vector3d basis_u = eigenvectors.col(2);
  const Eigen::Vector3d basis_v = eigenvectors.col(1);
  std::vector<double> projected_u(count), projected_v(count);
  for (int index = 0; index < count; ++index) {
    const Eigen::Vector3d centered = cloud[index] - mean;
    projected_u[index] = centered.dot(basis_u);
    projected_v[index] = centered.dot(basis_v);
  }

  double best_area = std::numeric_limits<double>::max();
  double best_angle = 0.0;
  double best_x_min = 0.0, best_x_max = 0.0;
  double best_y_min = 0.0, best_y_max = 0.0;
  const int low_index = std::max(0, static_cast<int>(count * 0.01));
  const int high_index =
      std::min(count - 1, static_cast<int>(count * 0.99) - 1);
  std::vector<double> xs(count), ys(count);
  auto evaluate_angle = [&](double angle) {
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    for (int index = 0; index < count; ++index) {
      xs[index] = cosine * projected_u[index] + sine * projected_v[index];
      ys[index] = -sine * projected_u[index] + cosine * projected_v[index];
    }
    std::nth_element(xs.begin(), xs.begin() + low_index, xs.end());
    const double x_min = xs[low_index];
    std::nth_element(xs.begin(), xs.begin() + high_index, xs.end());
    const double x_max = xs[high_index];
    std::nth_element(ys.begin(), ys.begin() + low_index, ys.end());
    const double y_min = ys[low_index];
    std::nth_element(ys.begin(), ys.begin() + high_index, ys.end());
    const double y_max = ys[high_index];
    const double area = (x_max - x_min) * (y_max - y_min);
    if (area < best_area) {
      best_area = area;
      best_angle = angle;
      best_x_min = x_min;
      best_x_max = x_max;
      best_y_min = y_min;
      best_y_max = y_max;
    }
  };

  constexpr int kCoarseSteps = 18;
  for (int step = 0; step < kCoarseSteps; ++step)
    evaluate_angle(M_PI_2 * static_cast<double>(step) / kCoarseSteps);
  const double coarse_step = M_PI_2 / kCoarseSteps;
  constexpr int kFineSteps = 20;
  const double coarse_best_angle = best_angle;
  for (int step = 0; step <= kFineSteps; ++step) {
    const double angle = coarse_best_angle - coarse_step +
                         2.0 * coarse_step * step / kFineSteps;
    if (angle >= 0.0 && angle <= M_PI_2)
      evaluate_angle(angle);
  }

  const double cosine = std::cos(best_angle);
  const double sine = std::sin(best_angle);
  Eigen::Vector3d axis_x = cosine * basis_u + sine * basis_v;
  Eigen::Vector3d axis_y = -sine * basis_u + cosine * basis_v;
  double width = best_x_max - best_x_min;
  double height = best_y_max - best_y_min;
  double x_mid = (best_x_min + best_x_max) / 2.0;
  double y_mid = (best_y_min + best_y_max) / 2.0;
  std::vector<double> local_x(count), local_y(count);
  for (int index = 0; index < count; ++index) {
    const Eigen::Vector3d centered = cloud[index] - mean;
    local_x[index] = centered.dot(axis_x);
    local_y[index] = centered.dot(axis_y);
  }
  if (width < height) {
    std::swap(width, height);
    std::swap(axis_x, axis_y);
    std::swap(local_x, local_y);
    std::swap(x_mid, y_mid);
  }
  if (width <= 0.0 || height <= 0.0)
    return std::nullopt;

  constexpr int kBins = 12;
  std::array<double, kBins> column_min, column_max, row_min, row_max;
  std::array<int, kBins> column_count{}, row_count{};
  column_min.fill(std::numeric_limits<double>::max());
  row_min.fill(std::numeric_limits<double>::max());
  column_max.fill(std::numeric_limits<double>::lowest());
  row_max.fill(std::numeric_limits<double>::lowest());
  for (int index = 0; index < count; ++index) {
    const double x = local_x[index] - x_mid;
    const double y = local_y[index] - y_mid;
    const int x_bin = std::clamp(
        static_cast<int>((x + width / 2.0) / width * kBins), 0, kBins - 1);
    const int y_bin = std::clamp(
        static_cast<int>((y + height / 2.0) / height * kBins), 0, kBins - 1);
    column_min[x_bin] = std::min(column_min[x_bin], y);
    column_max[x_bin] = std::max(column_max[x_bin], y);
    row_min[y_bin] = std::min(row_min[y_bin], x);
    row_max[y_bin] = std::max(row_max[y_bin], x);
    ++column_count[x_bin];
    ++row_count[y_bin];
  }

  bool left_found = false, right_found = false;
  double left_x = 0.0, right_x = 0.0;
  double left_span = 0.0, right_span = 0.0;
  for (int bin = 0; bin < kBins; ++bin) {
    if (column_count[bin] < 3)
      continue;
    const double span = column_max[bin] - column_min[bin];
    if (span < min_post_length_m)
      continue;
    const double center = -width / 2.0 +
                          (static_cast<double>(bin) + 0.5) * width / kBins;
    if (center < 0.0 && (!left_found || center < left_x)) {
      left_found = true;
      left_x = center;
      left_span = span;
    } else if (center >= 0.0 && (!right_found || center > right_x)) {
      right_found = true;
      right_x = center;
      right_span = span;
    }
  }
  if (!left_found || !right_found)
    return std::nullopt;

  bool crossbar_found = false;
  double crossbar_y = 0.0;
  double crossbar_coverage = 0.0;
  for (int bin = 0; bin < kBins; ++bin) {
    if (row_count[bin] < 3)
      continue;
    const double coverage = (row_max[bin] - row_min[bin]) / width;
    if (coverage < min_crossbar_coverage)
      continue;
    const double center = -height / 2.0 +
                          (static_cast<double>(bin) + 0.5) * height / kBins;
    if (!crossbar_found || std::abs(center) > std::abs(crossbar_y)) {
      crossbar_found = true;
      crossbar_y = center;
      crossbar_coverage = coverage;
    }
  }
  if (!crossbar_found)
    return std::nullopt;

  const double full_width = std::max(width, expected_width);
  const double full_height = std::max(height, expected_height);
  const double extension = (full_height - height) / 2.0;
  const double extension_sign = crossbar_y >= 0.0 ? -1.0 : 1.0;
  const Eigen::Vector3d visible_center =
      mean + x_mid * axis_x + y_mid * axis_y;
  const Eigen::Vector3d full_center =
      visible_center + extension_sign * extension * axis_y;
  Eigen::Vector3d frame_normal = axis_x.cross(axis_y).normalized();
  if (frame_normal.z() > 0.0)
    frame_normal = -frame_normal;

  const double plane_quality = std::clamp(
      1.0 - plane_rms / std::max(max_plane_rms, 1e-6), 0.0, 1.0);
  const double spacing = std::max(0.0, right_x - left_x);
  const double spacing_quality = std::exp(
      -std::abs(std::log(std::max(spacing, 1e-6) / expected_width)));
  const double post_quality = std::clamp(
      std::min(left_span, right_span) /
          std::max(0.5 * expected_height, min_post_length_m),
      0.0, 1.0);
  const double bar_quality = std::clamp(
      (crossbar_coverage - min_crossbar_coverage) /
          std::max(1e-6, 1.0 - min_crossbar_coverage),
      0.0, 1.0);
  const double score = 0.30 * plane_quality + 0.30 * spacing_quality +
                       0.25 * post_quality + 0.15 * bar_quality;
  SquareFrameEstimate estimate{full_center, frame_normal, full_width,
                               full_height, plane_rms, score, true};
  estimate.axis_x = axis_x;
  return estimate;
}

} // namespace racing_perception_cpp
