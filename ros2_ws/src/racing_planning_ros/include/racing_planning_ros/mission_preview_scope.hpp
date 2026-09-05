#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace racing_planning_ros
{
// Mission events delimit independent, local previews only. A mission counter
// is not evidence of crossing a gate. The configured base source namespace and
// its successive values must be reserved for this node's lifetime by the caller.
class MissionPreviewScope final
{
public:
  enum class Status : uint8_t {WaitingForEpoch = 0, Active, ClockInvalid, SourceExhausted};

  explicit MissionPreviewScope(uint64_t base_source) : source_(base_source)
  {
    if (base_source == 0) throw std::invalid_argument("preview source must be nonzero");
  }

  // Return true exactly when cached outputs must be withdrawn/published anew.
  bool observe_time(int64_t now_ns)
  {
    if (blocked()) return false;
    if (now_ns < 0 || (last_now_ && now_ns < *last_now_)) {
      status_ = Status::ClockInvalid;
      return true;
    }
    last_now_ = now_ns;
    return false;
  }

  bool observe_epoch(uint32_t epoch, int64_t now_ns)
  {
    if (observe_time(now_ns)) return true;
    if (blocked() || (epoch_ && *epoch_ == epoch)) return false;
    epoch_ = epoch;
    return next(now_ns);
  }

  bool restart(int64_t now_ns)
  {
    if (observe_time(now_ns)) return true;
    return !blocked() && epoch_ && next(now_ns);
  }

  bool admits(int64_t source_ns, int64_t now_ns) const
  {
    return status_ == Status::Active && now_ns >= source_floor_ &&
           (!last_now_ || now_ns >= *last_now_) &&
           source_ns >= source_floor_ && source_ns <= now_ns;
  }

  Status status() const {return status_;}
  std::optional<uint32_t> epoch() const {return epoch_;}
  uint64_t generation() const {return generation_;}
  uint64_t source_instance() const {return status_ == Status::Active ? source_ : 0;}
  int64_t source_floor_ns() const {return source_floor_;}

private:
  bool blocked() const
  {
    return status_ == Status::ClockInvalid || status_ == Status::SourceExhausted;
  }
  bool next(int64_t now_ns)
  {
    source_floor_ = now_ns;
    if (source_ == std::numeric_limits<uint64_t>::max()) {
      status_ = Status::SourceExhausted;
      return true;
    }
    ++source_;
    ++generation_;
    status_ = Status::Active;
    return true;
  }
  Status status_{Status::WaitingForEpoch};
  uint64_t source_, generation_{0};
  int64_t source_floor_{0};
  std::optional<int64_t> last_now_{};
  std::optional<uint32_t> epoch_{};
};
}  // namespace racing_planning_ros
