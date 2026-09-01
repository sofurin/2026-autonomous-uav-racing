#pragma once

#include <builtin_interfaces/msg/time.hpp>

#include <cstdint>

namespace racing_planning_ros
{

// Reversible for every valid ROS 2 builtin Time with a nonnegative int32
// second count. Zero is reserved for "token unavailable"; clock origin maps
// to one. This is evidence identity only, never a clock-ordering authority.
inline std::uint64_t ros_event_time_token(
  const builtin_interfaces::msg::Time & stamp) noexcept
{
  constexpr std::uint32_t kNanosecondsPerSecond = 1000000000U;
  constexpr std::uint32_t kNanosecondBits = 30U;
  if (stamp.sec < 0 || stamp.nanosec >= kNanosecondsPerSecond) {
    return 0U;
  }
  const auto packed =
    (static_cast<std::uint64_t>(stamp.sec) << kNanosecondBits) |
    static_cast<std::uint64_t>(stamp.nanosec);
  return packed + 1U;
}

}  // namespace racing_planning_ros
