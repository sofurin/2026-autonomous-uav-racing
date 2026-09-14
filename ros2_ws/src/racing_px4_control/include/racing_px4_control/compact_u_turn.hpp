#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace racing_px4_control
{
// Course-local coordinates: forward along row 1; right along takeoff-body
// right. Row 2 lies on takeoff-body RIGHT, independent of the later half-turn.
// This is a layout-prior POSITION reference, not an obstacle-free certificate.
class CompactUTurn
{
public:
  struct Sample {double forward; double right; double yaw;};

  CompactUTurn(double start, double finish, double width, double bulge,
    double speed, double acceleration, double yaw_rate)
  : start_(start), finish_(finish), width_(width), bulge_(bulge)
  {
    for (double value : {start, finish, width, bulge, speed, acceleration, yaw_rate}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("compact U-turn geometry and limits must be positive");
      }
    }
    // r(theta) = midpoint + A*[cos(theta),sin(theta)]. Frobenius norm
    // bounds both |dr/dtheta| and |d2r/dtheta2| on the entire half ellipse.
    const double radius_bound = std::hypot(0.5 * (finish - start), 0.5 * width, bulge);
    const double theta_speed = pi() * 1.875;
    const double theta_acceleration = pi() * 10.0 / std::sqrt(3.0);
    duration_ = std::max({0.5, radius_bound * theta_speed / speed,
      std::sqrt(radius_bound * (theta_speed * theta_speed + theta_acceleration) / acceleration),
      theta_speed / yaw_rate});
    if (!std::isfinite(duration_) || !std::isfinite(max_forward())) {
      throw std::invalid_argument("compact U-turn profile overflows");
    }
  }

  Sample sample(double elapsed) const
  {
    const double u = std::clamp(elapsed / duration_, 0.0, 1.0);
    const double s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
    const double theta = pi() * s;
    return {start_ + (finish_ - start_) * (1.0 - std::cos(theta)) / 2.0 +
      bulge_ * std::sin(theta), width_ * (1.0 - std::cos(theta)) / 2.0, theta};
  }

  double duration() const {return duration_;}
  double max_forward() const
  {return 0.5 * (start_ + finish_) + std::hypot(0.5 * (finish_ - start_), bulge_);}

private:
  static double pi() {return std::acos(-1.0);}
  double start_, finish_, width_, bulge_, duration_;
};
}  // namespace racing_px4_control
