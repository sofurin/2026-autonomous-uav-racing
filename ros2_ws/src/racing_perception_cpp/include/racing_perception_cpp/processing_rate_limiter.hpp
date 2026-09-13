#pragma once
#include <cstdint>
#include <limits>
#include <optional>
namespace racing_perception_cpp {
// Keep a cadence instead of restarting the period on every accepted callback.
// Bounded early tolerance absorbs arrival jitter without increasing long-run rate.
class ProcessingRateLimiter {
 public:
  bool admit(int64_t now, int64_t period) {
    if (period<=0 || period>std::numeric_limits<int64_t>::max()/4 || now<0 ||
        now>std::numeric_limits<int64_t>::max()-2*period ||
        (last_ && now<*last_)) return false;
    if (due_ && now<*due_ && *due_-now>period/5) return false;
    if (!due_ || now-*due_>=period) due_=now+period;
    else *due_+=period;
    last_=now; return true;
  }
 private:
  std::optional<int64_t> due_,last_;
};
}
