// Copyright 2026 Meet Gandhi
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef CUDA_BB_BENCHMARK__TEST_PATTERN_UTILS_HPP_
#define CUDA_BB_BENCHMARK__TEST_PATTERN_UTILS_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace cuda_bb_benchmark
{

/// \brief Resolve bytes per pixel for supported image encodings.
inline bool encoding_bytes_per_pixel(const std::string & encoding, std::size_t & bpp)
{
  if (encoding == "rgb8" || encoding == "bgr8") {
    bpp = 3u;
    return true;
  }
  if (encoding == "rgba8" || encoding == "bgra8") {
    bpp = 4u;
    return true;
  }
  if (encoding == "mono8" || encoding == "8UC1") {
    bpp = 1u;
    return true;
  }
  if (encoding == "mono16" || encoding == "16UC1") {
    bpp = 2u;
    return true;
  }
  return false;
}

/// \brief Validate image dimensions, encoding, row step, overflow, and actual payload size.
inline bool validate_image_layout(
  std::uint32_t width,
  std::uint32_t height,
  std::uint32_t step,
  const std::string & encoding,
  std::size_t actual_payload_size,
  std::size_t & expected_payload_size)
{
  expected_payload_size = 0;
  std::size_t bpp = 0;
  if (width == 0 || height == 0 || !encoding_bytes_per_pixel(encoding, bpp)) {
    return false;
  }
  const std::size_t max_sz = std::numeric_limits<std::size_t>::max();
  const std::size_t w = static_cast<std::size_t>(width);
  const std::size_t h = static_cast<std::size_t>(height);
  const std::size_t st = static_cast<std::size_t>(step);
  if (w > max_sz / bpp) {
    return false;
  }
  const std::size_t min_row_bytes = w * bpp;
  if (st < min_row_bytes || h > max_sz / st) {
    return false;
  }
  expected_payload_size = h * st;
  return (actual_payload_size == expected_payload_size);
}

/// \brief Encode a 64-bit sequence number in little-endian byte order.
inline void encode_u64_le(std::uint64_t seq, std::uint8_t out[8])
{
  for (std::size_t i = 0; i < 8; ++i) {
    out[i] = static_cast<std::uint8_t>((seq >> (i * 8u)) & 0xFFu);
  }
}

/// \brief Decode a 64-bit sequence number from little-endian byte order.
inline std::uint64_t decode_u64_le(const std::uint8_t in[8])
{
  std::uint64_t seq = 0;
  for (std::size_t i = 0; i < 8; ++i) {
    seq |= (static_cast<std::uint64_t>(in[i]) << (i * 8u));
  }
  return seq;
}

/// \brief Generate deterministic test byte for a given sequence and offset.
inline std::uint8_t generate_test_byte(std::size_t sequence, std::size_t index)
{
  return static_cast<std::uint8_t>((sequence * 37u + index * 17u + 11u) & 0xFFu);
}

/// \brief Generate uniform byte value for a sequence number.
inline std::uint8_t generate_sequence_byte(std::size_t sequence)
{
  return static_cast<std::uint8_t>((sequence * 37u + 11u) & 0xFFu);
}

/// \brief Fill host buffer with uniform byte and 64-bit LE sequence prefix.
inline void fill_host_uniform(std::uint8_t * data, std::size_t size, std::size_t sequence)
{
  if (data == nullptr) {
    return;
  }
  const std::uint8_t val = generate_sequence_byte(sequence);
  std::memset(data, static_cast<int>(val), size);
  if (size >= 8u) {
    encode_u64_le(static_cast<std::uint64_t>(sequence), data);
  }
}

/// \brief Fill host buffer with deterministic patterned bytes.
inline void fill_host_pattern(std::uint8_t * data, std::size_t size, std::size_t sequence)
{
  if (data == nullptr) {
    return;
  }
  for (std::size_t i = 0; i < size; ++i) {
    data[i] = generate_test_byte(sequence, i);
  }
}

/// \brief Verify host buffer against 64-bit LE sequence prefix and expected fill byte.
inline bool verify_host_uniform(
  const std::uint8_t * data, std::size_t size, std::size_t sequence)
{
  if (data == nullptr && size > 0) {
    return false;
  }
  std::size_t start_idx = 0;
  if (size >= 8u) {
    if (decode_u64_le(data) != static_cast<std::uint64_t>(sequence)) {
      return false;
    }
    start_idx = 8u;
  }
  const std::uint8_t expected = generate_sequence_byte(sequence);
  for (std::size_t i = start_idx; i < size; ++i) {
    if (data[i] != expected) {
      return false;
    }
  }
  return true;
}

/// \brief Verify host buffer against expected deterministic pattern.
inline bool verify_host_pattern(
  const std::uint8_t * data, std::size_t size, std::size_t sequence)
{
  if (data == nullptr && size > 0) {
    return false;
  }
  for (std::size_t i = 0; i < size; ++i) {
    if (data[i] != generate_test_byte(sequence, i)) {
      return false;
    }
  }
  return true;
}

}  // namespace cuda_bb_benchmark

#endif  // CUDA_BB_BENCHMARK__TEST_PATTERN_UTILS_HPP_
