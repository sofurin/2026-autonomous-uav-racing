#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace racing_planning
{
namespace detail
{

// Allocation-free SHA-256 for canonical byte streams. Each object is
// single-use: any update after finish, any repeated finish, or any invalid
// update permanently fails that object closed.
class CanonicalSha256 final
{
public:
  CanonicalSha256() noexcept = default;

  bool update(const std::uint8_t * data, std::size_t size) noexcept;
  std::optional<std::array<std::uint8_t, 32>> finish() noexcept;

private:
  static constexpr std::size_t kBlockSize = 64U;

  void compress(const std::uint8_t * block) noexcept;
  void fail() noexcept;

  std::array<std::uint32_t, 8> state_{
    0x6a09e667U,
    0xbb67ae85U,
    0x3c6ef372U,
    0xa54ff53aU,
    0x510e527fU,
    0x9b05688cU,
    0x1f83d9abU,
    0x5be0cd19U};
  std::array<std::uint8_t, kBlockSize> buffer_{};
  std::uint64_t total_size_bytes_{0U};
  std::size_t buffered_size_{0U};
  bool finished_{false};
  bool failed_{false};
};

}  // namespace detail
}  // namespace racing_planning
