// SPDX-FileCopyrightText: 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_ROS_FIELD_INSTANCE_ID_HPP
#define TSDF_ESDF_ROS_FIELD_INSTANCE_ID_HPP

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>

namespace tsdf_esdf_ros
{

constexpr std::size_t kFieldInstanceIdMaxLength = 64u;
constexpr std::size_t kFieldInstanceSuffixLength = 32u;
constexpr std::size_t kFieldInstanceLabelMaxLength =
  kFieldInstanceIdMaxLength - 1u - kFieldInstanceSuffixLength;

// Call once when constructing a producer, not once per product. Preserve the
// whole label and reserve space for '-' plus a 128-bit hexadecimal incarnation.
// Entropy failures deliberately propagate rather than reuse a fixed identity.
inline std::string make_field_instance_id(const std::string & label)
{
  if (label.empty() || label.size() > kFieldInstanceLabelMaxLength) {
    throw std::invalid_argument(
      "field_instance_id label must contain 1..31 "
      "bytes (64-byte wire limit)");
  }

  std::random_device entropy;
  std::uniform_int_distribution<std::uint64_t> random_word;
  const auto time_nonce =
    static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::system_clock::now().time_since_epoch())
                                 .count());
  static std::atomic<std::uint64_t> invocation_nonce{0u};
  const std::array<std::uint64_t, 2> incarnation{{
    random_word(entropy) ^ time_nonce,
    random_word(entropy) ^ invocation_nonce.fetch_add(1u, std::memory_order_relaxed),
  }};

  constexpr char hex[] = "0123456789abcdef";
  std::string result = label + "-";
  result.reserve(label.size() + 1u + kFieldInstanceSuffixLength);
  for (const auto word : incarnation) {
    for (int shift = 60; shift >= 0; shift -= 4) {
      result.push_back(hex[(word >> shift) & 0x0fu]);
    }
  }
  return result;
}

}  // namespace tsdf_esdf_ros

#endif
