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

#ifndef CUDA_BB_BENCHMARK__CUDA_IMAGE_SUBSCRIBER_NODE_HPP_
#define CUDA_BB_BENCHMARK__CUDA_IMAGE_SUBSCRIBER_NODE_HPP_

#include <cuda_runtime.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "cuda_bb_benchmark/sequence_tracker.hpp"
#include "cuda_bb_benchmark/system_monitor.hpp"

namespace cuda_bb_benchmark
{

class CudaImageSubscriberNode : public rclcpp::Node
{
public:
  explicit CudaImageSubscriberNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  virtual ~CudaImageSubscriberNode();

  std::size_t get_received_count() const {return received_count_;}
  bool is_all_valid() const {return all_valid_;}

private:
  void image_callback(sensor_msgs::msg::Image::ConstSharedPtr msg);
  void pub_report_callback(std_msgs::msg::String::ConstSharedPtr msg);
  void finalize_benchmark();
  void write_summary_report(const std::string & backend, uint32_t width, uint32_t height);

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pub_report_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr report_wait_timer_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr count_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr backend_valid_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr content_valid_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr all_valid_pub_;

  cudaStream_t stream_{nullptr};
  int cuda_device_id_{0};

  std::string topic_name_{"test_cuda_image"};
  std::string result_prefix_{"cuda_test"};
  bool require_cuda_{true};
  bool use_cuda_{true};
  bool verify_content_{true};
  bool publish_diagnostics_{true};

  int max_messages_{0};
  int warmup_messages_{10};
  bool auto_exit_{false};
  double target_hz_{0.0};
  std::string latency_csv_path_{""};
  std::string summary_csv_path_{""};
  std::vector<double> latencies_ms_;  // Retained for backward compat (stores valid GPU-ready latencies)
  std::vector<double> callback_latencies_ms_;
  std::vector<double> buffer_ready_latencies_ms_;  // Publish-to-GPU-Ready latencies (Metric A)
  std::vector<double> e2e_buffer_ready_latencies_ms_;  // End-to-End GPU-Ready latencies (Metric B)
  std::vector<double> device_op_latencies_ms_;     // Valid H2D copy time (CPU) or import+sync time (CUDA)
  std::vector<double> raw_gpu_ready_ms_;           // Per-frame Metric A latency (-1.0 if GPU op failed)
  std::vector<double> raw_e2e_gpu_ready_ms_;       // Per-frame Metric B latency (-1.0 if GPU op failed)
  std::vector<double> raw_device_op_ms_;           // Per-frame device op time (-1.0 if GPU op failed)
  std::vector<std::size_t> raw_seqs_;              // Publisher sequence number per measured frame
  std::vector<bool> raw_layout_ok_;                // Image layout & size validity per measured frame
  std::vector<bool> raw_gpu_op_ok_;                // CUDA/buffer operation validity per measured frame
  std::vector<bool> raw_readback_ok_;              // Verification readback validity per measured frame
  std::vector<std::string> raw_content_status_;    // Content status (PASS/FAIL/SKIPPED/READBACK_ERROR)

  // Reusable destination GPU buffer for CPU-backed transport (allocated once, never per frame)
  void * gpu_dest_buffer_{nullptr};
  std::size_t gpu_dest_buffer_size_{0};

  std::size_t received_count_{0};
  bool all_valid_{true};
  bool summary_written_{false};
  std::string last_backend_{"cuda"};
  uint32_t last_width_{0};
  uint32_t last_height_{0};
  std::size_t last_payload_size_{0};
  std::size_t failed_layout_count_{0};
  std::size_t failed_gpu_ops_count_{0};
  std::size_t failed_verify_readback_count_{0};
  std::size_t failed_content_verify_count_{0};

  // Frame and sequence tracking for drop, duplicate, out-of-order, and out-of-range detection
  SequenceTracker seq_tracker_{10, 0};
  std::size_t last_seq_{0};
  std::size_t first_bench_seq_{0};
  std::size_t last_bench_seq_{0};
  std::size_t dropped_frames_{0};

  // Steady-clock throughput tracking
  std::chrono::steady_clock::time_point sub_first_recv_time_{};
  std::chrono::steady_clock::time_point sub_last_recv_time_{};
  int64_t pub_first_stamp_ns_{0};
  int64_t pub_last_stamp_ns_{0};

  // Telemetry from Publisher Report
  double pub_fps_{0.0};
  std::size_t pub_total_frames_{0};
  std::size_t pub_failed_ops_count_{0};
  std::size_t pub_successful_measured_{0};
  std::size_t pub_final_seq_{0};
  bool pub_cpu_available_{false};
  double pub_cpu_mean_pct_{0.0};
  double pub_cpu_max_pct_{0.0};
  bool pub_pss_available_{false};
  double pub_pss_mean_mb_{0.0};
  double pub_pss_peak_mb_{0.0};
  bool pub_report_received_{false};
  bool waiting_for_pub_report_{false};

  // System resource monitor
  SystemMonitor sys_monitor_;
};

}  // namespace cuda_bb_benchmark

#endif  // CUDA_BB_BENCHMARK__CUDA_IMAGE_SUBSCRIBER_NODE_HPP_
