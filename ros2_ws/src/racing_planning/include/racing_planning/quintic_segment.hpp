#pragma once

#include <array>

namespace racing_planning
{

struct TrajectoryState
{
  std::array<double, 3> position{};
  std::array<double, 3> velocity{};
  std::array<double, 3> acceleration{};
};

class QuinticSegment
{
public:
  QuinticSegment(
    const TrajectoryState & start, const TrajectoryState & finish,
    double duration_s);

  TrajectoryState sample(double time_s) const;
  double duration() const;

private:
  std::array<std::array<double, 6>, 3> coefficients_{};
  double duration_s_{0.0};
};

}  // namespace racing_planning
