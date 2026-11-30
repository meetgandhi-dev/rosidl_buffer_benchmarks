#include <gtest/gtest.h>
#include "shmem_bb_benchmark/sequence_tracker.hpp"

using shmem_bb_benchmark::SequenceTracker;

TEST(SequenceTrackerTest, NoMeasuredFrameLoss)
{
  SequenceTracker tracker(10, 300);
  // Warm-up frames (1..10) are ignored by SequenceTracker
  for (std::size_t seq = 1; seq <= 10; ++seq) {
    EXPECT_FALSE(tracker.record(seq));
  }
  // All 300 measured frames (11..310)
  for (std::size_t seq = 11; seq <= 310; ++seq) {
    EXPECT_TRUE(tracker.record(seq));
  }
  const auto s = tracker.summarize(300);
  EXPECT_EQ(s.expected_frames, 300u);
  EXPECT_EQ(s.unique_received, 300u);
  EXPECT_EQ(s.lost_frames, 0u);
  EXPECT_EQ(s.duplicate_frames, 0u);
  EXPECT_EQ(s.out_of_range_frames, 0u);
  EXPECT_DOUBLE_EQ(s.frame_loss_pct, 0.0);
  EXPECT_EQ(s.first_seq, 11u);
  EXPECT_EQ(s.last_seq, 310u);
}

TEST(SequenceTrackerTest, DetectsLeadingInteriorAndTrailingDrops)
{
  SequenceTracker tracker(10, 300);
  // Drop leading (11, 12), interior (150), and trailing (309, 310)
  for (std::size_t seq = 13; seq <= 308; ++seq) {
    if (seq == 150) {
      continue;
    }
    EXPECT_TRUE(tracker.record(seq));
  }
  const auto s = tracker.summarize(300);
  EXPECT_EQ(s.expected_frames, 300u);
  EXPECT_EQ(s.unique_received, 295u);
  EXPECT_EQ(s.lost_frames, 5u);
  EXPECT_EQ(s.duplicate_frames, 0u);
  EXPECT_EQ(s.out_of_range_frames, 0u);
  EXPECT_NEAR(s.frame_loss_pct, (5.0 / 300.0) * 100.0, 1e-6);
}

TEST(SequenceTrackerTest, DetectsDuplicatesAndOutOfRangeWithoutMaskingLoss)
{
  SequenceTracker tracker(10, 10);
  for (std::size_t seq = 11; seq <= 19; ++seq) {
    EXPECT_TRUE(tracker.record(seq));
  }
  // Duplicate seq 15 and out-of-range seq 21 (instead of missing seq 20)
  EXPECT_FALSE(tracker.record(15));
  EXPECT_FALSE(tracker.record(21));

  const auto s = tracker.summarize(10);
  EXPECT_EQ(s.expected_frames, 10u);
  EXPECT_EQ(s.unique_received, 9u);
  EXPECT_EQ(s.lost_frames, 1u);
  EXPECT_EQ(s.duplicate_frames, 1u);
  EXPECT_EQ(s.out_of_range_frames, 1u);
}
