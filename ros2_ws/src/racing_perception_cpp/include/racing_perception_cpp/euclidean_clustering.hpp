#pragma once

/// @file euclidean_clustering.hpp
/// @brief Spatial-hash Euclidean clustering for filtered point clouds.

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace racing_perception_cpp {

struct CellKey {
  int64_t x, y, z;
  bool operator==(const CellKey &o) const {
    return x == o.x && y == o.y && z == o.z;
  }
};

struct CellKeyHash {
  std::size_t operator()(const CellKey &k) const {
    return static_cast<std::size_t>(k.x * 73856093 + k.y * 19349663 +
                                    k.z * 83492791);
  }
};

inline std::vector<std::vector<int>>
euclidean_cluster_indices(const std::vector<Eigen::Vector3d> &points,
                          double tolerance, int min_points = 1,
                          int max_points = 0) {
  const auto N = static_cast<int>(points.size());
  if (N == 0)
    return {};

  if (!std::isfinite(tolerance) || tolerance <= 0.0)
    throw std::invalid_argument("tolerance must be finite and positive");
  if (min_points < 1)
    throw std::invalid_argument("min_points must be at least one");
  if (max_points > 0 && max_points < min_points)
    throw std::invalid_argument(
        "max_points must be no smaller than min_points");

  // Gather finite indices
  std::vector<int> valid_indices;
  valid_indices.reserve(N);
  for (int i = 0; i < N; ++i) {
    if (points[i].allFinite())
      valid_indices.push_back(i);
  }
  if (valid_indices.empty())
    return {};

  // Spatial hash: assign each point to a cell
  const double inv_tol = 1.0 / tolerance;
  std::unordered_map<CellKey, std::vector<int>, CellKeyHash> buckets;
  for (int idx : valid_indices) {
    CellKey cell;
    cell.x = static_cast<int64_t>(std::floor(points[idx].x() * inv_tol));
    cell.y = static_cast<int64_t>(std::floor(points[idx].y() * inv_tol));
    cell.z = static_cast<int64_t>(std::floor(points[idx].z() * inv_tol));
    buckets[cell].push_back(idx);
  }

  const double tol_sq = tolerance * tolerance;
  std::vector<bool> visited(N, false);
  std::vector<std::vector<int>> clusters;

  // 26-neighbor offsets
  const int offsets[27][3] = {
      {-1, -1, -1}, {-1, -1, 0}, {-1, -1, 1}, {-1, 0, -1}, {-1, 0, 0},
      {-1, 0, 1},   {-1, 1, -1}, {-1, 1, 0},  {-1, 1, 1},  {0, -1, -1},
      {0, -1, 0},   {0, -1, 1},  {0, 0, -1},  {0, 0, 0},   {0, 0, 1},
      {0, 1, -1},   {0, 1, 0},   {0, 1, 1},   {1, -1, -1}, {1, -1, 0},
      {1, -1, 1},   {1, 0, -1},  {1, 0, 0},   {1, 0, 1},   {1, 1, -1},
      {1, 1, 0},    {1, 1, 1},
  };

  for (int seed : valid_indices) {
    if (visited[seed])
      continue;
    visited[seed] = true;

    std::deque<int> pending;
    pending.push_back(seed);
    std::vector<int> members;

    while (!pending.empty()) {
      int current = pending.front();
      pending.pop_front();
      members.push_back(current);

      CellKey cell;
      cell.x = static_cast<int64_t>(std::floor(points[current].x() * inv_tol));
      cell.y = static_cast<int64_t>(std::floor(points[current].y() * inv_tol));
      cell.z = static_cast<int64_t>(std::floor(points[current].z() * inv_tol));

      for (const auto &off : offsets) {
        CellKey neighbor_cell{cell.x + off[0], cell.y + off[1],
                              cell.z + off[2]};
        auto it = buckets.find(neighbor_cell);
        if (it == buckets.end())
          continue;

        for (int candidate : it->second) {
          if (visited[candidate])
            continue;
          const Eigen::Vector3d delta = points[candidate] - points[current];
          if (delta.squaredNorm() <= tol_sq) {
            visited[candidate] = true;
            pending.push_back(candidate);
          }
        }
      }
    }

    const int sz = static_cast<int>(members.size());
    if (sz < min_points)
      continue;
    if (max_points > 0 && sz > max_points)
      continue;
    std::sort(members.begin(), members.end());
    clusters.push_back(std::move(members));
  }

  // Sort by descending size, then by smallest index
  std::sort(clusters.begin(), clusters.end(),
            [](const std::vector<int> &a, const std::vector<int> &b) {
              if (a.size() != b.size())
                return a.size() > b.size();
              return a[0] < b[0];
            });

  return clusters;
}

} // namespace racing_perception_cpp
