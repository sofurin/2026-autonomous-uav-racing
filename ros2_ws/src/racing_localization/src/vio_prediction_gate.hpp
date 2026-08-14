#pragma once

#include <cstddef>
#include <stdexcept>

class VioPredictionGate
{
public:
  explicit VioPredictionGate(const std::size_t required_consecutive_violations)
  : required_consecutive_violations_(required_consecutive_violations)
  {
    if (required_consecutive_violations_ == 0) {
      throw std::invalid_argument("required consecutive violations must be positive");
    }
  }

  bool observe_violation()
  {
    ++consecutive_violations_;
    return consecutive_violations_ >= required_consecutive_violations_;
  }

  void observe_healthy()
  {
    consecutive_violations_ = 0;
  }

  std::size_t consecutive_violations() const
  {
    return consecutive_violations_;
  }

private:
  std::size_t required_consecutive_violations_;
  std::size_t consecutive_violations_{0};
};
