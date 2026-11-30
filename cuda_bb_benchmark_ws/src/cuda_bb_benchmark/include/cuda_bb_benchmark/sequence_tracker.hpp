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

#ifndef CUDA_BB_BENCHMARK__SEQUENCE_TRACKER_HPP_
#define CUDA_BB_BENCHMARK__SEQUENCE_TRACKER_HPP_

#include <algorithm>
#include <cstddef>
#include <set>

namespace cuda_bb_benchmark
{

struct SequenceSummary
{
  std::size_t expected_frames{0};
  std::size_t unique_received{0};
  std::size_t lost_frames{0};
  std::size_t duplicate_frames{0};
  std::size_t out_of_order_frames{0};
  std::size_t out_of_range_frames{0};
  double frame_loss_pct{0.0};
  std::size_t first_seq{0};
  std::size_t last_seq{0};
};

/// \brief Tracks measured-window sequence numbers to detect leading, interior, trailing,
/// duplicate, out-of-order, and out-of-range frames independently of warm-up messages.
class SequenceTracker
{
public:
  SequenceTracker(std::size_t warmup_messages, std::size_t max_messages)
  : warmup_messages_(warmup_messages),
    max_messages_(max_messages),
    expected_first_seq_(warmup_messages + 1),
    expected_last_seq_((max_messages > 0) ? (warmup_messages + max_messages) : 0)
  {}

  /// \brief Record an incoming sequence number.
  /// Returns true if it is a unique in-range measured frame; false if warm-up, duplicate, or out-of-range.
  bool record(std::size_t seq)
  {
    if (seq <= warmup_messages_) {
      return false;
    }
    if (max_messages_ > 0 && (seq < expected_first_seq_ || seq > expected_last_seq_)) {
      ++out_of_range_frames_;
      return false;
    }
    if (!seen_seqs_.insert(seq).second) {
      ++duplicate_frames_;
      return false;
    }
    if (seq < max_seen_seq_) {
      ++out_of_order_frames_;
    } else {
      max_seen_seq_ = seq;
    }
    return true;
  }

  SequenceSummary summarize(std::size_t pub_total_measured = 0) const
  {
    SequenceSummary s;
    s.unique_received = seen_seqs_.size();
    s.duplicate_frames = duplicate_frames_;
    s.out_of_order_frames = out_of_order_frames_;
    s.out_of_range_frames = out_of_range_frames_;
    if (!seen_seqs_.empty()) {
      s.first_seq = *seen_seqs_.begin();
      s.last_seq = *seen_seqs_.rbegin();
    }

    if (max_messages_ > 0) {
      s.expected_frames = max_messages_;
    } else if (pub_total_measured > 0) {
      s.expected_frames = pub_total_measured;
    } else if (!seen_seqs_.empty()) {
      s.expected_frames = s.last_seq - s.first_seq + 1;
    }

    s.lost_frames = (s.expected_frames > s.unique_received) ?
      (s.expected_frames - s.unique_received) : 0;
    s.frame_loss_pct = (s.expected_frames > 0) ?
      (100.0 * static_cast<double>(s.lost_frames) / static_cast<double>(s.expected_frames)) : 0.0;
    return s;
  }

  std::size_t unique_count() const {return seen_seqs_.size();}
  std::size_t duplicate_count() const {return duplicate_frames_;}
  std::size_t out_of_order_count() const {return out_of_order_frames_;}
  std::size_t out_of_range_count() const {return out_of_range_frames_;}

private:
  std::size_t warmup_messages_{0};
  std::size_t max_messages_{0};
  std::size_t expected_first_seq_{1};
  std::size_t expected_last_seq_{0};
  std::set<std::size_t> seen_seqs_;
  std::size_t max_seen_seq_{0};
  std::size_t duplicate_frames_{0};
  std::size_t out_of_order_frames_{0};
  std::size_t out_of_range_frames_{0};
};

}  // namespace cuda_bb_benchmark

#endif  // CUDA_BB_BENCHMARK__SEQUENCE_TRACKER_HPP_
