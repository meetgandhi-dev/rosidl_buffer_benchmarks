#include <gtest/gtest.h>
#include <vector>
#include "cuda_bb_benchmark/sequence_tracker.hpp"
#include "cuda_bb_benchmark/test_pattern_utils.hpp"

using cuda_bb_benchmark::SequenceTracker;
using cuda_bb_benchmark::decode_u64_le;
using cuda_bb_benchmark::encode_u64_le;
using cuda_bb_benchmark::fill_host_uniform;
using cuda_bb_benchmark::validate_image_layout;
using cuda_bb_benchmark::verify_host_uniform;

TEST(CudaSequenceTrackerTest, NoMeasuredFrameLoss)
{
  SequenceTracker tracker(10, 300);
  for (std::size_t seq = 1; seq <= 10; ++seq) {
    EXPECT_FALSE(tracker.record(seq));
  }
  for (std::size_t seq = 11; seq <= 310; ++seq) {
    EXPECT_TRUE(tracker.record(seq));
  }
  const auto s = tracker.summarize(300);
  EXPECT_EQ(s.expected_frames, 300u);
  EXPECT_EQ(s.unique_received, 300u);
  EXPECT_EQ(s.lost_frames, 0u);
  EXPECT_EQ(s.duplicate_frames, 0u);
  EXPECT_EQ(s.out_of_order_frames, 0u);
  EXPECT_EQ(s.out_of_range_frames, 0u);
}

TEST(CudaSequenceTrackerTest, DetectsLeadingInteriorTrailingAndOutOfOrder)
{
  SequenceTracker tracker(10, 10);
  EXPECT_TRUE(tracker.record(12));
  EXPECT_TRUE(tracker.record(14));
  EXPECT_TRUE(tracker.record(13));
  for (std::size_t seq = 16; seq <= 19; ++seq) {
    EXPECT_TRUE(tracker.record(seq));
  }
  EXPECT_FALSE(tracker.record(12));
  EXPECT_FALSE(tracker.record(21));

  const auto s = tracker.summarize(10);
  EXPECT_EQ(s.expected_frames, 10u);
  EXPECT_EQ(s.unique_received, 7u);
  EXPECT_EQ(s.lost_frames, 3u);
  EXPECT_EQ(s.duplicate_frames, 1u);
  EXPECT_EQ(s.out_of_order_frames, 1u);
  EXPECT_EQ(s.out_of_range_frames, 1u);
}

TEST(CudaTestPatternTest, Encodes64BitSequenceWithout256Collision)
{
  std::uint8_t buf[8] = {0};
  const std::uint64_t big_seq = 0x123456789ABCDEF0ULL;
  encode_u64_le(big_seq, buf);
  EXPECT_EQ(decode_u64_le(buf), big_seq);

  // seq=11 and seq=267 have identical 8-bit generate_sequence_byte(), but must NOT collide
  std::vector<std::uint8_t> payload_11(128, 0);
  std::vector<std::uint8_t> payload_267(128, 0);
  fill_host_uniform(payload_11.data(), payload_11.size(), 11);
  fill_host_uniform(payload_267.data(), payload_267.size(), 267);

  EXPECT_TRUE(verify_host_uniform(payload_11.data(), payload_11.size(), 11));
  EXPECT_TRUE(verify_host_uniform(payload_267.data(), payload_267.size(), 267));
  EXPECT_FALSE(verify_host_uniform(payload_11.data(), payload_11.size(), 267));
  EXPECT_FALSE(verify_host_uniform(payload_267.data(), payload_267.size(), 11));

  // Corrupting a trailing byte must fail verification
  payload_267[127] ^= 0x01u;
  EXPECT_FALSE(verify_host_uniform(payload_267.data(), payload_267.size(), 267));
}

TEST(CudaImageLayoutTest, ValidatesDimensionsEncodingStepOverflowAndSize)
{
  std::size_t expected = 0;
  EXPECT_TRUE(validate_image_layout(1920, 1080, 5760, "rgb8", 6220800, expected));
  EXPECT_EQ(expected, 6220800u);

  EXPECT_FALSE(validate_image_layout(0, 1080, 5760, "rgb8", 0, expected));
  EXPECT_FALSE(validate_image_layout(1920, 0, 5760, "rgb8", 0, expected));
  EXPECT_FALSE(validate_image_layout(1920, 1080, 5760, "yuv422", 6220800, expected));
  EXPECT_FALSE(validate_image_layout(1920, 1080, 5759, "rgb8", 1080u * 5759u, expected));
  EXPECT_FALSE(validate_image_layout(1920, 1080, 5760, "rgb8", 6220799, expected));
  EXPECT_FALSE(validate_image_layout(0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, "rgba8", 16, expected));
}
