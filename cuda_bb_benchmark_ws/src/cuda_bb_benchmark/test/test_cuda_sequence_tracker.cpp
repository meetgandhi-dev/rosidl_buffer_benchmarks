#include <gtest/gtest.h>
#include "cuda_bb_benchmark/sequence_tracker.hpp"

using cuda_bb_benchmark::SequenceTracker;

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
  // Drop leading (11), reorder (14 before 13), drop interior (15), drop trailing (20)
  EXPECT_TRUE(tracker.record(12));
  EXPECT_TRUE(tracker.record(14));
  EXPECT_TRUE(tracker.record(13));
  for (std::size_t seq = 16; seq <= 19; ++seq) {
    EXPECT_TRUE(tracker.record(seq));
  }
  // Duplicate and out-of-range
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
