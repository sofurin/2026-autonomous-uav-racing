#pragma once

/// @file timing_stats.hpp
/// @brief Small deterministic helpers for perception latency diagnostics.

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace racing_perception_cpp {

inline double latency_percentile_ms(std::vector<double> samples_ms,
                                    double quantile) {
  if (samples_ms.empty())
    throw std::invalid_argument("latency samples cannot be empty");
  if (quantile < 0.0 || quantile > 1.0)
    throw std::invalid_argument("latency quantile must be in [0, 1]");
  std::sort(samples_ms.begin(), samples_ms.end());
  const size_t rank =
      std::max<size_t>(1, static_cast<size_t>(std::ceil(
                              quantile * samples_ms.size())));
  return samples_ms[rank - 1];
}

} // namespace racing_perception_cpp
