#pragma once

#include <cstdint>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace racing_perception_cpp {

// Separates source-image ordering/epoch bounds from steady-clock expiry.
// No retained geometry is fresh after an epoch change or invalidation.
class PassageFreshnessGuard {
public:
  explicit PassageFreshnessGuard(double timeout_s) : timeout_s_(timeout_s) {
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0)
      throw std::invalid_argument("passage timeout must be finite and positive");
  }
  bool set_epoch(uint32_t epoch, double source_not_before_s) {
    if (!std::isfinite(source_not_before_s) || source_not_before_s < 0.0)
      throw std::invalid_argument("epoch source-time boundary must be finite and nonnegative");
    if (epoch_ && *epoch_ == epoch) return false;
    epoch_ = epoch;
    source_not_before_s_ = std::max(source_not_before_s_, source_not_before_s);
    invalidate();
    return true;
  }
  bool accept_frame(double source_stamp_s, double receive_steady_s) {
    if (!epoch_ || !std::isfinite(source_stamp_s) || source_stamp_s <= 0.0 ||
        source_stamp_s < source_not_before_s_ ||
        (last_source_s_ && source_stamp_s <= *last_source_s_) ||
        !std::isfinite(receive_steady_s) || receive_steady_s < 0.0 ||
        (last_receive_s_ && receive_steady_s < *last_receive_s_))
      return false;
    last_source_s_ = source_stamp_s;
    last_receive_s_ = receive_steady_s;
    valid_ = true;
    return true;
  }
  bool expired(double now_steady_s) const {
    return !valid_ || !last_receive_s_ || !std::isfinite(now_steady_s) ||
           now_steady_s < *last_receive_s_ ||
           now_steady_s - *last_receive_s_ > timeout_s_;
  }
  void invalidate() { valid_ = false; }

private:
  double timeout_s_;
  double source_not_before_s_ = 0.0;
  std::optional<uint32_t> epoch_;
  std::optional<double> last_source_s_, last_receive_s_;
  bool valid_ = false;
};

} // namespace racing_perception_cpp
