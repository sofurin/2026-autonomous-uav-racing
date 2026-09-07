#include "canonical_sha256.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace racing_planning
{
namespace detail
{
namespace
{

static_assert(std::is_nothrow_default_constructible_v<CanonicalSha256>);
static_assert(noexcept(std::declval<CanonicalSha256 &>().update(nullptr, 0U)));
static_assert(noexcept(std::declval<CanonicalSha256 &>().finish()));

std::string hexadecimal(const std::array<std::uint8_t, 32> & digest)
{
  constexpr std::array<char, 16> digits{{
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'a', 'b', 'c', 'd', 'e', 'f'}};
  std::string encoded(64U, '0');
  for (std::size_t index = 0U; index < digest.size(); ++index) {
    encoded[index * 2U] = digits[digest[index] >> 4U];
    encoded[index * 2U + 1U] = digits[digest[index] & 0x0fU];
  }
  return encoded;
}

bool update_text(
  CanonicalSha256 & hasher, const std::string_view text) noexcept
{
  return hasher.update(
    reinterpret_cast<const std::uint8_t *>(text.data()), text.size());
}

void expect_digest(
  CanonicalSha256 & hasher, const std::string_view expected)
{
  const auto result = hasher.finish();
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(hexadecimal(*result), expected);
}

TEST(CanonicalSha256Test, HashesEmptyMessage)
{
  CanonicalSha256 hasher{};

  expect_digest(
    hasher,
    "e3b0c44298fc1c149afbf4c8996fb924"
    "27ae41e4649b934ca495991b7852b855");
}

TEST(CanonicalSha256Test, HashesAbcThroughByteInterface)
{
  CanonicalSha256 hasher{};

  ASSERT_TRUE(update_text(hasher, "abc"));
  expect_digest(
    hasher,
    "ba7816bf8f01cfea414140de5dae2223"
    "b00361a396177a9cb410ff61f20015ad");
}

TEST(CanonicalSha256Test, HashesTwoBlockPaddingVectorAcrossUnevenChunks)
{
  constexpr std::string_view message{
    "abcdbcdecdefdefgefghfghighijhijk"
    "ijkljklmklmnlmnomnopnopq"};
  constexpr std::array<std::size_t, 8> chunk_sizes{{
    1U, 2U, 3U, 5U, 8U, 13U, 21U, 3U}};
  CanonicalSha256 hasher{};
  std::size_t offset = 0U;

  for (const std::size_t chunk_size : chunk_sizes) {
    ASSERT_LE(offset + chunk_size, message.size());
    ASSERT_TRUE(update_text(hasher, message.substr(offset, chunk_size)));
    offset += chunk_size;
  }
  ASSERT_EQ(offset, message.size());
  expect_digest(
    hasher,
    "248d6a61d20638b8e5c026930c3e6039"
    "a33ce45964ff2167f6ecedd419db06c1");
}

TEST(CanonicalSha256Test, HashesMillionAOfficialVectorIncrementally)
{
  std::array<std::uint8_t, 1000> chunk{};
  chunk.fill(static_cast<std::uint8_t>('a'));
  CanonicalSha256 hasher{};

  for (std::size_t index = 0U; index < 1000U; ++index) {
    ASSERT_TRUE(hasher.update(chunk.data(), chunk.size()));
  }
  expect_digest(
    hasher,
    "cdc76e5c9914fb9281a1c7e284d73e67"
    "f1809a48a497200e046d39ccc7112cd0");
}

TEST(CanonicalSha256Test, EmptyUpdatesAreAcceptedWithoutDereferencingNull)
{
  CanonicalSha256 hasher{};

  ASSERT_TRUE(hasher.update(nullptr, 0U));
  ASSERT_TRUE(update_text(hasher, std::string_view{}));
  expect_digest(
    hasher,
    "e3b0c44298fc1c149afbf4c8996fb924"
    "27ae41e4649b934ca495991b7852b855");
}

TEST(CanonicalSha256Test, NullNonemptyUpdatePermanentlyFailsClosed)
{
  CanonicalSha256 hasher{};

  EXPECT_FALSE(hasher.update(nullptr, 1U));
  EXPECT_FALSE(update_text(hasher, "abc"));
  EXPECT_FALSE(hasher.finish().has_value());
}

TEST(CanonicalSha256Test, UpdateAfterFinishPermanentlyFailsClosed)
{
  CanonicalSha256 hasher{};
  ASSERT_TRUE(update_text(hasher, "abc"));
  ASSERT_TRUE(hasher.finish().has_value());

  EXPECT_FALSE(hasher.update(nullptr, 0U));
  EXPECT_FALSE(hasher.finish().has_value());
}

TEST(CanonicalSha256Test, RepeatedFinishFailsClosed)
{
  CanonicalSha256 hasher{};
  ASSERT_TRUE(hasher.finish().has_value());

  EXPECT_FALSE(hasher.finish().has_value());
}

TEST(CanonicalSha256Test, UnrepresentableBitLengthFailsBeforeReadingInput)
{
  constexpr std::uint64_t maximum_message_bytes =
    std::numeric_limits<std::uint64_t>::max() / 8U;
  if constexpr (
    std::numeric_limits<std::size_t>::max() > maximum_message_bytes)
  {
    const std::uint8_t byte = 0U;
    CanonicalSha256 hasher{};

    EXPECT_FALSE(
      hasher.update(
        &byte, static_cast<std::size_t>(maximum_message_bytes + 1U)));
    EXPECT_FALSE(hasher.finish().has_value());
  }
}

}  // namespace
}  // namespace detail
}  // namespace racing_planning
