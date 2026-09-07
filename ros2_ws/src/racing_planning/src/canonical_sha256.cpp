#include "canonical_sha256.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>

namespace racing_planning
{
namespace detail
{
namespace
{

constexpr std::array<std::uint32_t, 64> kRoundConstants{{
  0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U,
  0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
  0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
  0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
  0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
  0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
  0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
  0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
  0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
  0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
  0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U,
  0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
  0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U,
  0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
  0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
  0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U}};

constexpr std::uint64_t kMaximumMessageBytes =
  std::numeric_limits<std::uint64_t>::max() / 8U;

constexpr std::uint32_t rotate_right(
  const std::uint32_t value, const unsigned int count) noexcept
{
  return (value >> count) | (value << (32U - count));
}

constexpr std::uint32_t choose(
  const std::uint32_t x, const std::uint32_t y,
  const std::uint32_t z) noexcept
{
  return (x & y) ^ (~x & z);
}

constexpr std::uint32_t majority(
  const std::uint32_t x, const std::uint32_t y,
  const std::uint32_t z) noexcept
{
  return (x & y) ^ (x & z) ^ (y & z);
}

constexpr std::uint32_t big_sigma_zero(const std::uint32_t value) noexcept
{
  return rotate_right(value, 2U) ^ rotate_right(value, 13U) ^
         rotate_right(value, 22U);
}

constexpr std::uint32_t big_sigma_one(const std::uint32_t value) noexcept
{
  return rotate_right(value, 6U) ^ rotate_right(value, 11U) ^
         rotate_right(value, 25U);
}

constexpr std::uint32_t small_sigma_zero(const std::uint32_t value) noexcept
{
  return rotate_right(value, 7U) ^ rotate_right(value, 18U) ^ (value >> 3U);
}

constexpr std::uint32_t small_sigma_one(const std::uint32_t value) noexcept
{
  return rotate_right(value, 17U) ^ rotate_right(value, 19U) ^ (value >> 10U);
}

std::uint32_t load_big_endian_word(const std::uint8_t * bytes) noexcept
{
  return (static_cast<std::uint32_t>(bytes[0]) << 24U) |
         (static_cast<std::uint32_t>(bytes[1]) << 16U) |
         (static_cast<std::uint32_t>(bytes[2]) << 8U) |
         static_cast<std::uint32_t>(bytes[3]);
}

void store_big_endian_word(
  const std::uint32_t value, std::uint8_t * bytes) noexcept
{
  bytes[0] = static_cast<std::uint8_t>(value >> 24U);
  bytes[1] = static_cast<std::uint8_t>(value >> 16U);
  bytes[2] = static_cast<std::uint8_t>(value >> 8U);
  bytes[3] = static_cast<std::uint8_t>(value);
}

void store_big_endian_length(
  const std::uint64_t value, std::uint8_t * bytes) noexcept
{
  for (std::size_t index = 0U; index < 8U; ++index) {
    const std::size_t shift = (7U - index) * 8U;
    bytes[index] = static_cast<std::uint8_t>(value >> shift);
  }
}

}  // namespace

bool CanonicalSha256::update(
  const std::uint8_t * data, const std::size_t size) noexcept
{
  if (finished_ || failed_) {
    fail();
    return false;
  }
  if (size > kMaximumMessageBytes ||
    static_cast<std::uint64_t>(size) >
    kMaximumMessageBytes - total_size_bytes_)
  {
    fail();
    return false;
  }
  if (size == 0U) {
    return true;
  }
  if (data == nullptr) {
    fail();
    return false;
  }

  total_size_bytes_ += static_cast<std::uint64_t>(size);
  const std::uint8_t * cursor = data;
  std::size_t remaining = size;

  if (buffered_size_ != 0U) {
    const std::size_t copied =
      std::min(kBlockSize - buffered_size_, remaining);
    std::memcpy(buffer_.data() + buffered_size_, cursor, copied);
    buffered_size_ += copied;
    cursor += copied;
    remaining -= copied;
    if (buffered_size_ == kBlockSize) {
      compress(buffer_.data());
      buffered_size_ = 0U;
    }
  }

  while (remaining >= kBlockSize) {
    compress(cursor);
    cursor += kBlockSize;
    remaining -= kBlockSize;
  }

  if (remaining != 0U) {
    std::memcpy(buffer_.data(), cursor, remaining);
    buffered_size_ = remaining;
  }
  return true;
}

std::optional<std::array<std::uint8_t, 32>> CanonicalSha256::finish() noexcept
{
  if (finished_ || failed_) {
    fail();
    return std::nullopt;
  }
  finished_ = true;

  buffer_[buffered_size_] = 0x80U;
  ++buffered_size_;
  if (buffered_size_ > 56U) {
    std::fill(
      buffer_.begin() + static_cast<std::ptrdiff_t>(buffered_size_),
      buffer_.end(), 0U);
    compress(buffer_.data());
    buffered_size_ = 0U;
  }
  std::fill(
    buffer_.begin() + static_cast<std::ptrdiff_t>(buffered_size_),
    buffer_.begin() + 56, 0U);
  const std::uint64_t bit_length = total_size_bytes_ * 8U;
  store_big_endian_length(bit_length, buffer_.data() + 56U);
  compress(buffer_.data());
  buffered_size_ = 0U;

  std::array<std::uint8_t, 32> digest{};
  for (std::size_t index = 0U; index < state_.size(); ++index) {
    store_big_endian_word(state_[index], digest.data() + index * 4U);
  }
  return digest;
}

void CanonicalSha256::compress(const std::uint8_t * block) noexcept
{
  std::array<std::uint32_t, 64> words{};
  for (std::size_t index = 0U; index < 16U; ++index) {
    words[index] = load_big_endian_word(block + index * 4U);
  }
  for (std::size_t index = 16U; index < words.size(); ++index) {
    words[index] = small_sigma_one(words[index - 2U]) + words[index - 7U] +
      small_sigma_zero(words[index - 15U]) + words[index - 16U];
  }

  std::uint32_t a = state_[0];
  std::uint32_t b = state_[1];
  std::uint32_t c = state_[2];
  std::uint32_t d = state_[3];
  std::uint32_t e = state_[4];
  std::uint32_t f = state_[5];
  std::uint32_t g = state_[6];
  std::uint32_t h = state_[7];

  for (std::size_t index = 0U; index < words.size(); ++index) {
    const std::uint32_t first = h + big_sigma_one(e) + choose(e, f, g) +
      kRoundConstants[index] + words[index];
    const std::uint32_t second = big_sigma_zero(a) + majority(a, b, c);
    h = g;
    g = f;
    f = e;
    e = d + first;
    d = c;
    c = b;
    b = a;
    a = first + second;
  }

  state_[0] += a;
  state_[1] += b;
  state_[2] += c;
  state_[3] += d;
  state_[4] += e;
  state_[5] += f;
  state_[6] += g;
  state_[7] += h;
}

void CanonicalSha256::fail() noexcept
{
  failed_ = true;
}

}  // namespace detail
}  // namespace racing_planning
