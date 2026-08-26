#pragma once

#include "racing_perception_cpp/types.hpp"

#include <algorithm>
#include <cctype>
#include <optional>
#include <stdexcept>
#include <string>

namespace racing_perception_cpp {

inline std::string normalized_shape_name(std::string value) {
  const auto first = std::find_if_not(value.begin(), value.end(), [](char ch) {
    return std::isspace(static_cast<unsigned char>(ch));
  });
  const auto last = std::find_if_not(value.rbegin(), value.rend(), [](char ch) {
                      return std::isspace(static_cast<unsigned char>(ch));
                    }).base();
  if (first >= last)
    return "";
  std::string normalized(first, last);
  std::transform(
      normalized.begin(), normalized.end(), normalized.begin(), [](char ch) {
        return static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
      });
  return normalized;
}

inline std::optional<ObstacleKind>
parse_expected_gate_shape(const std::string &value) {
  const std::string normalized = normalized_shape_name(value);
  if (normalized.empty() || normalized == "unknown")
    return std::nullopt;
  if (normalized == "obs1" || normalized == "rectangle")
    return ObstacleKind::SquareFrame;
  if (normalized == "obs2" || normalized == "circle")
    return ObstacleKind::CircularRing;
  throw std::invalid_argument("unsupported expected gate shape: " + value);
}

inline std::string gate_shape_name(ObstacleKind kind) {
  switch (kind) {
  case ObstacleKind::SquareFrame:
    return "rectangle";
  case ObstacleKind::CircularRing:
    return "circle";
  }
  throw std::invalid_argument("unsupported obstacle kind");
}

inline bool
gate_matches_expected_shape(ObstacleKind kind,
                            const std::optional<ObstacleKind> &expected_kind) {
  return !expected_kind || kind == *expected_kind;
}

} // namespace racing_perception_cpp
