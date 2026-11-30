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

#include "cuda_bb_benchmark/cuda_image_subscriber_node.hpp"

#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <numeric>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/subscription_options.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "cuda_buffer/cuda_buffer_api.hpp"
#include "cuda_bb_benchmark/test_pattern_utils.hpp"

namespace cuda_bb_benchmark
{

CudaImageSubscriberNode::CudaImageSubscriberNode(const rclcpp::NodeOptions & options)
: Node("cuda_image_subscriber", options)
{
  topic_name_ = declare_parameter<std::string>("topic", "test_cuda_image");
  result_prefix_ = declare_parameter<std::string>("result_prefix", "cuda_test");
  require_cuda_ = declare_parameter<bool>("require_cuda", true);
  use_cuda_ = declare_parameter<bool>("use_cuda", true);
  verify_content_ = declare_parameter<bool>("verify_content", true);
  publish_diagnostics_ = declare_parameter<bool>("publish_diagnostics", true);
  max_messages_ = declare_parameter<int>("max_messages", 0);
  warmup_messages_ = declare_parameter<int>("warmup_messages", 10);
  seq_tracker_ = SequenceTracker(
    static_cast<std::size_t>(std::max(0, warmup_messages_)),
    static_cast<std::size_t>(std::max(0, max_messages_)));
  auto_exit_ = declare_parameter<bool>("auto_exit", false);
  target_hz_ = declare_parameter<double>("target_hz", 0.0);
  latency_csv_path_ = declare_parameter<std::string>("latency_csv_path", "");
  summary_csv_path_ = declare_parameter<std::string>("summary_csv_path", "");
  cuda_device_id_ = declare_parameter<int>("cuda_device_id", 0);

  int history_depth = declare_parameter<int>("history_depth", 20);

  if (use_cuda_) {
    cudaError_t err = cudaSetDevice(cuda_device_id_);
    if (err != cudaSuccess) {
      RCLCPP_FATAL(
        get_logger(), "cudaSetDevice(%d) failed during subscriber initialization: %s",
        cuda_device_id_, cudaGetErrorString(err));
      throw std::runtime_error(std::string("cudaSetDevice failed: ") + cudaGetErrorString(err));
    }
    err = cudaStreamCreate(&stream_);
    if (err != cudaSuccess || stream_ == nullptr) {
      RCLCPP_FATAL(
        get_logger(), "cudaStreamCreate() failed during subscriber initialization: %s",
        cudaGetErrorString(err));
      throw std::runtime_error(std::string("cudaStreamCreate failed: ") + cudaGetErrorString(err));
    }
  }

  rclcpp::SubscriptionOptions sub_options;
  if (use_cuda_ && require_cuda_) {
    // Require CUDA zero-copy backend; reject fallback to CPU copies
    sub_options.acceptable_buffer_backends = "cuda";
  }

  subscription_ = create_subscription<sensor_msgs::msg::Image>(
    topic_name_, history_depth,
    std::bind(&CudaImageSubscriberNode::image_callback, this, std::placeholders::_1),
    sub_options);

  pub_report_sub_ = create_subscription<std_msgs::msg::String>(
    topic_name_ + "/pub_report", rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&CudaImageSubscriberNode::pub_report_callback, this, std::placeholders::_1));

  if (publish_diagnostics_) {
    count_pub_ = create_publisher<std_msgs::msg::UInt32>(result_prefix_ + "/count", 10);
    backend_valid_pub_ = create_publisher<std_msgs::msg::Bool>(
      result_prefix_ + "/backend_valid", 10);
    content_valid_pub_ = create_publisher<std_msgs::msg::Bool>(
      result_prefix_ + "/content_valid", 10);
    all_valid_pub_ = create_publisher<std_msgs::msg::Bool>(result_prefix_ + "/all_valid", 10);
  }

  if (auto_exit_ || max_messages_ > 0) {
    watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(500),
      [this]() {
        if (!callback_latencies_ms_.empty() && max_messages_ > 0 && !summary_written_) {
          if (subscription_->get_publisher_count() == 0u) {
            RCLCPP_INFO(
              get_logger(),
              "Publisher disconnected. Finalizing subscriber with %zu measured frames (%zu total received).",
              callback_latencies_ms_.size(), received_count_);
            finalize_benchmark();
          }
        }
      });
  }

  RCLCPP_INFO(
    get_logger(),
    "CudaImageSubscriberNode initialized: topic='%s', max_msgs=%d, warmup_msgs=%d, require_cuda=%s, verify_content=%s",
    topic_name_.c_str(), max_messages_, warmup_messages_,
    require_cuda_ ? "true" : "false",
    verify_content_ ? "true" : "false");
}

CudaImageSubscriberNode::~CudaImageSubscriberNode()
{
  sys_monitor_.stop();
  if (!summary_written_ && !callback_latencies_ms_.empty() && !summary_csv_path_.empty()) {
    write_summary_report(last_backend_, last_width_, last_height_);
  }
  // Synchronize the CUDA stream BEFORE freeing gpu_dest_buffer_ and destroying the stream
  if (stream_ != nullptr) {
    cudaStreamSynchronize(stream_);
  }
  if (gpu_dest_buffer_ != nullptr) {
    cudaFree(gpu_dest_buffer_);
    gpu_dest_buffer_ = nullptr;
    gpu_dest_buffer_size_ = 0;
  }
  if (stream_ != nullptr) {
    cudaStreamDestroy(stream_);
    stream_ = nullptr;
  }
}

void CudaImageSubscriberNode::pub_report_callback(std_msgs::msg::String::ConstSharedPtr msg)
{
  std::istringstream ss(msg->data);
  std::string token;
  while (std::getline(ss, token, ';')) {
    auto eq = token.find('=');
    if (eq != std::string::npos) {
      auto key = token.substr(0, eq);
      auto val = token.substr(eq + 1);
      try {
        if (key == "actual_pub_fps") pub_fps_ = std::stod(val);
        else if (key == "total_published") pub_total_frames_ = std::stoull(val);
        else if (key == "failed_pub_ops") pub_failed_ops_count_ = std::stoull(val);
        else if (key == "successful_measured_pub") pub_successful_measured_ = std::stoull(val);
        else if (key == "final_measured_seq") pub_final_seq_ = std::stoull(val);
        else if (key == "pub_cpu_avail") pub_cpu_available_ = (std::stoi(val) != 0);
        else if (key == "pub_cpu_mean") pub_cpu_mean_pct_ = std::stod(val);
        else if (key == "pub_cpu_max") pub_cpu_max_pct_ = std::stod(val);
        else if (key == "pub_pss_avail") pub_pss_available_ = (std::stoi(val) != 0);
        else if (key == "pub_pss_mean") pub_pss_mean_mb_ = std::stod(val);
        else if (key == "pub_pss_peak") pub_pss_peak_mb_ = std::stod(val);
      } catch (...) {}
    }
  }
  pub_report_received_ = true;
  if (waiting_for_pub_report_ && !summary_written_) {
    if (report_wait_timer_) {
      report_wait_timer_->cancel();
    }
    finalize_benchmark();
  }
}

void CudaImageSubscriberNode::finalize_benchmark()
{
  if (summary_written_) {
    return;
  }
  if (report_wait_timer_) {
    report_wait_timer_->cancel();
  }
  if (watchdog_timer_) {
    watchdog_timer_->cancel();
  }
  waiting_for_pub_report_ = false;
  write_summary_report(last_backend_, last_width_, last_height_);

  if (auto_exit_) {
    RCLCPP_INFO(get_logger(), "Auto-exit triggered. Shutting down subscriber.");
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    // Safety watchdog: ensure process terminates cleanly and does not hang on background threads
    std::thread([]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(2000));
      _exit(0);
    }).detach();
  }
}

void CudaImageSubscriberNode::image_callback(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  if (!rclcpp::ok()) {
    return;
  }

  const auto cb_entry_time = std::chrono::steady_clock::now();
  const int64_t cb_entry_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    cb_entry_time.time_since_epoch()).count();

  ++received_count_;

  const std::string backend = msg->data.get_backend_type();
  last_backend_ = backend;
  last_width_ = msg->width;
  last_height_ = msg->height;

  // Extract publisher steady_clock timestamp from header.stamp
  int64_t pub_steady_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
    static_cast<int64_t>(msg->header.stamp.nanosec);

  // Extract sequence number from frame_id (format: "frame_<seq>_<steady_ns>" or "cuda_frame_<seq>")
  std::size_t seq = received_count_;
  const auto first_underscore = msg->header.frame_id.find('_');
  int64_t e2e_start_ns = pub_steady_ns;
  if (first_underscore != std::string::npos) {
    const auto second_underscore = msg->header.frame_id.find('_', first_underscore + 1);
    const auto seq_str = (second_underscore != std::string::npos) ?
      msg->header.frame_id.substr(first_underscore + 1, second_underscore - first_underscore - 1) :
      msg->header.frame_id.substr(first_underscore + 1);
    try {
      seq = std::stoull(seq_str);
    } catch (...) {
      seq = received_count_;
    }
    if (second_underscore != std::string::npos) {
      try {
        const int64_t parsed_e2e = std::stoll(msg->header.frame_id.substr(second_underscore + 1));
        if (parsed_e2e > 0) {
          e2e_start_ns = parsed_e2e;
        }
      } catch (...) {}
    }
  }

  // Frame drop tracking
  if (last_seq_ > 0 && seq > last_seq_ + 1) {
    const std::size_t dropped = seq - last_seq_ - 1;
    dropped_frames_ += dropped;
    RCLCPP_WARN(
      get_logger(),
      "Frame drop detected: expected msg #%zu, got #%zu (%zu frame(s) lost)",
      last_seq_ + 1, seq, dropped);
  }
  last_seq_ = seq;

  const bool is_cuda_backend = (backend == "cuda");
  const bool is_cpu_backend = (backend == "cpu");
  const bool backend_valid =
    use_cuda_ ? (is_cuda_backend || (!require_cuda_ && is_cpu_backend)) : is_cpu_backend;
  if (!backend_valid) {
    all_valid_ = false;
    RCLCPP_WARN(
      get_logger(),
      "Message #%zu rejected: unsupported or disallowed backend '%s' (use_cuda=%s, require_cuda=%s)",
      received_count_, backend.c_str(),
      use_cuda_ ? "true" : "false", require_cuda_ ? "true" : "false");
  }

  // Buffer readiness & synchronization: both paths are measured until data is fully available on subscriber GPU
  int64_t buf_ready_steady_ns = cb_entry_steady_ns;
  double device_op_time_ms = 0.0;
  bool gpu_op_ok = true;
  std::optional<cuda_buffer_backend::ReadHandle> read_handle;
  const std::size_t payload_size = msg->data.size();
  last_payload_size_ = payload_size;

  std::size_t expected_payload_size = 0;
  const bool layout_ok = validate_image_layout(
    msg->width, msg->height, msg->step, msg->encoding, payload_size, expected_payload_size);
  if (!layout_ok) {
    all_valid_ = false;
    RCLCPP_ERROR(
      get_logger(),
      "Invalid image layout/size on msg #%zu: %ux%u step=%u encoding='%s' actual=%zu B expected=%zu B",
      received_count_, msg->width, msg->height, msg->step, msg->encoding.c_str(),
      payload_size, expected_payload_size);
  }

  if (backend == "cuda") {
    // CUDA path: native GPU buffer import without host staging
    const auto op_start = std::chrono::steady_clock::now();
    try {
      read_handle = cuda_buffer_backend::from_input_buffer(msg->data, stream_);
      if (!read_handle.has_value() || (payload_size > 0 && read_handle->get_ptr() == nullptr)) {
        gpu_op_ok = false;
        RCLCPP_ERROR(
          get_logger(),
          "CUDA buffer import returned null pointer for non-empty payload (%zu B) on msg #%zu",
          payload_size, received_count_);
      } else {
        cudaError_t sync_err = cudaStreamSynchronize(stream_);
        if (sync_err != cudaSuccess) {
          gpu_op_ok = false;
          RCLCPP_ERROR(
            get_logger(),
            "cudaStreamSynchronize failed after CUDA import on msg #%zu: %s",
            received_count_, cudaGetErrorString(sync_err));
        }
      }
    } catch (const std::exception & e) {
      gpu_op_ok = false;
      RCLCPP_ERROR(
        get_logger(),
        "Exception importing CUDA buffer on msg #%zu: %s",
        received_count_, e.what());
    }
    const auto gpu_ready_time = std::chrono::steady_clock::now();
    buf_ready_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      gpu_ready_time.time_since_epoch()).count();
    device_op_time_ms = std::chrono::duration<double, std::milli>(
      gpu_ready_time - op_start).count();
  } else if (backend == "cpu" && !use_cuda_) {
    // Pure CPU fallback path (Cases 3 & 4): keep payload on host memory without copying to GPU
    if (payload_size > 0 && msg->data.data() == nullptr) {
      gpu_op_ok = false;
      RCLCPP_ERROR(
        get_logger(),
        "Null host buffer pointer on CPU fallback path (msg #%zu)",
        received_count_);
    }
    const auto buf_ready_time = std::chrono::steady_clock::now();
    buf_ready_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      buf_ready_time.time_since_epoch()).count();
    device_op_time_ms = 0.0;
  } else if (backend == "cpu") {
    // CPU->GPU path (Case 1): copy payload from CPU host memory to destination GPU memory (H2D)
    // Allocate destination GPU buffer once (during warm-up) and reuse it across frames
    if (payload_size > gpu_dest_buffer_size_) {
      if (gpu_dest_buffer_ != nullptr) {
        if (stream_ != nullptr) {
          cudaStreamSynchronize(stream_);
        }
        cudaError_t free_err = cudaFree(gpu_dest_buffer_);
        if (free_err != cudaSuccess) {
          RCLCPP_ERROR(
            get_logger(),
            "cudaFree failed when resizing destination GPU buffer: %s",
            cudaGetErrorString(free_err));
        }
        gpu_dest_buffer_ = nullptr;
        gpu_dest_buffer_size_ = 0;
      }
      cudaError_t alloc_err = cudaMalloc(&gpu_dest_buffer_, payload_size);
      if (alloc_err != cudaSuccess || gpu_dest_buffer_ == nullptr) {
        gpu_op_ok = false;
        RCLCPP_ERROR(
          get_logger(),
          "cudaMalloc failed for CPU destination GPU buffer (%zu bytes): %s",
          payload_size, cudaGetErrorString(alloc_err));
      } else {
        gpu_dest_buffer_size_ = payload_size;
        RCLCPP_INFO(
          get_logger(),
          "Allocated reusable destination GPU buffer (%zu bytes) for CPU->GPU H2D path.",
          gpu_dest_buffer_size_);
      }
    }

    const auto op_start = std::chrono::steady_clock::now();
    if (gpu_op_ok && payload_size > 0) {
      if (gpu_dest_buffer_ == nullptr || msg->data.data() == nullptr) {
        gpu_op_ok = false;
        RCLCPP_ERROR(
          get_logger(),
          "Null host or device buffer pointer on CPU->GPU H2D copy (msg #%zu)",
          received_count_);
      } else {
        cudaError_t copy_err = cudaMemcpyAsync(
          gpu_dest_buffer_, msg->data.data(), payload_size,
          cudaMemcpyHostToDevice, stream_);
        if (copy_err != cudaSuccess) {
          gpu_op_ok = false;
          RCLCPP_ERROR(
            get_logger(),
            "cudaMemcpyAsync(H2D) failed on msg #%zu: %s",
            received_count_, cudaGetErrorString(copy_err));
        } else {
          cudaError_t sync_err = cudaStreamSynchronize(stream_);
          if (sync_err != cudaSuccess) {
            gpu_op_ok = false;
            RCLCPP_ERROR(
              get_logger(),
              "cudaStreamSynchronize failed after H2D copy on msg #%zu: %s",
              received_count_, cudaGetErrorString(sync_err));
          }
        }
      }
    }
    const auto gpu_ready_time = std::chrono::steady_clock::now();
    buf_ready_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      gpu_ready_time.time_since_epoch()).count();
    device_op_time_ms = std::chrono::duration<double, std::milli>(
      gpu_ready_time - op_start).count();
  } else {
    gpu_op_ok = false;
    RCLCPP_ERROR(
      get_logger(),
      "Unsupported backend '%s' on msg #%zu; rejecting GPU operation.",
      backend.c_str(), received_count_);
  }

  bool verification_readback_ok = true;
  std::string content_status = "SKIPPED";
  bool content_valid = true;
  if (verify_content_) {
    if (!layout_ok || !gpu_op_ok) {
      // Do not read back or verify if layout or CUDA/buffer operation failed
      verification_readback_ok = false;
      content_valid = false;
      content_status = "READBACK_ERROR";
    } else if (payload_size > 0) {
      try {
        if (backend == "cpu" && !use_cuda_) {
          const uint8_t * host_ptr = msg->data.data();
          if (host_ptr == nullptr) {
            verification_readback_ok = false;
            content_valid = false;
            content_status = "READBACK_ERROR";
            RCLCPP_ERROR(
              get_logger(),
              "No valid host pointer available for content verification on msg #%zu",
              received_count_);
          } else {
            content_valid = verify_host_seq_pattern(host_ptr, payload_size, seq);
            content_status = content_valid ? "PASS" : "FAIL";
          }
        } else {
          const void * gpu_src_ptr = (backend == "cuda") ?
            (read_handle.has_value() ? read_handle->get_ptr() : nullptr) :
            gpu_dest_buffer_;

          if (gpu_src_ptr == nullptr) {
            verification_readback_ok = false;
            content_valid = false;
            content_status = "READBACK_ERROR";
            RCLCPP_ERROR(
              get_logger(),
              "No valid GPU pointer available for content verification on msg #%zu",
              received_count_);
          } else {
            std::vector<uint8_t> host_buffer(payload_size);
            cudaError_t d2h_err = cudaMemcpyAsync(
              host_buffer.data(), gpu_src_ptr, payload_size,
              cudaMemcpyDeviceToHost, stream_);
            if (d2h_err != cudaSuccess) {
              verification_readback_ok = false;
              content_valid = false;
              content_status = "READBACK_ERROR";
              RCLCPP_ERROR(
                get_logger(),
                "cudaMemcpyAsync(D2H) failed during verification on msg #%zu: %s",
                received_count_, cudaGetErrorString(d2h_err));
            } else {
              cudaError_t sync_err = cudaStreamSynchronize(stream_);
              if (sync_err != cudaSuccess) {
                verification_readback_ok = false;
                content_valid = false;
                content_status = "READBACK_ERROR";
                RCLCPP_ERROR(
                  get_logger(),
                  "cudaStreamSynchronize failed during verification on msg #%zu: %s",
                  received_count_, cudaGetErrorString(sync_err));
              } else {
                content_valid = verify_host_seq_pattern(host_buffer.data(), payload_size, seq);
                content_status = content_valid ? "PASS" : "FAIL";
              }
            }
          }
        }
      } catch (const std::exception & e) {
        verification_readback_ok = false;
        content_valid = false;
        content_status = "READBACK_ERROR";
        RCLCPP_ERROR(
          get_logger(),
          "Exception verifying GPU buffer on msg #%zu: %s",
          received_count_, e.what());
      }
    } else {
      content_status = "PASS";
    }
  }

  if (!backend_valid || !layout_ok || !gpu_op_ok || !verification_readback_ok || !content_valid) {
    all_valid_ = false;
    if (content_status == "FAIL") {
      RCLCPP_ERROR(
        get_logger(), "Message #%zu content verification failed (64-bit seq/pattern mismatch)!",
        received_count_);
    }
  }

  // Consistent monotonic latency calculation via steady_clock
  const double cb_latency_ms = (cb_entry_steady_ns >= pub_steady_ns) ?
    static_cast<double>(cb_entry_steady_ns - pub_steady_ns) / 1000000.0 : 0.0;
  const double buf_ready_latency_ms = (buf_ready_steady_ns >= pub_steady_ns) ?
    static_cast<double>(buf_ready_steady_ns - pub_steady_ns) / 1000000.0 : 0.0;
  const double e2e_buf_ready_latency_ms = (buf_ready_steady_ns >= e2e_start_ns) ?
    static_cast<double>(buf_ready_steady_ns - e2e_start_ns) / 1000000.0 : buf_ready_latency_ms;

  const bool is_warmup = (warmup_messages_ > 0 && static_cast<int>(seq) <= warmup_messages_);

  if (is_warmup) {
    RCLCPP_INFO(
      get_logger(),
      "Received warm-up msg #%zu/%d (%zux%zu, %zu B, backend: '%s', cb_lat: %.3f ms, gpu_ready_lat: %.3f ms, op_time: %.3f ms, valid: %s) [ignored for benchmark]",
      seq, warmup_messages_, static_cast<std::size_t>(msg->width),
      static_cast<std::size_t>(msg->height), payload_size, backend.c_str(),
      cb_latency_ms, buf_ready_latency_ms, device_op_time_ms, (backend_valid && gpu_op_ok && content_valid) ? "YES" : "NO");
  } else {
    if (!seq_tracker_.record(seq)) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring duplicate or out-of-range measured frame seq #%zu (duplicates=%zu, out_of_range=%zu)",
        seq, seq_tracker_.duplicate_count(), seq_tracker_.out_of_range_count());
    } else {
      if (callback_latencies_ms_.empty()) {
        first_bench_seq_ = seq;
        sub_first_recv_time_ = cb_entry_time;
        pub_first_stamp_ns_ = pub_steady_ns;
        sys_monitor_.start(std::chrono::milliseconds(200), true);
      }
      last_bench_seq_ = seq;
      sub_last_recv_time_ = cb_entry_time;
      pub_last_stamp_ns_ = pub_steady_ns;

      // Callback-entry latency is recorded for every unique in-range measured frame
      callback_latencies_ms_.push_back(cb_latency_ms);
      raw_seqs_.push_back(seq);
      raw_layout_ok_.push_back(layout_ok);
      raw_gpu_op_ok_.push_back(backend_valid && gpu_op_ok);
      raw_readback_ok_.push_back(verification_readback_ok);
      raw_content_status_.push_back(content_status);
      if (!layout_ok) {
        ++failed_layout_count_;
      }
      if (backend_valid && layout_ok && gpu_op_ok) {
        buffer_ready_latencies_ms_.push_back(buf_ready_latency_ms);
        e2e_buffer_ready_latencies_ms_.push_back(e2e_buf_ready_latency_ms);
        latencies_ms_.push_back(buf_ready_latency_ms);
        device_op_latencies_ms_.push_back(device_op_time_ms);
        raw_gpu_ready_ms_.push_back(buf_ready_latency_ms);
        raw_e2e_gpu_ready_ms_.push_back(e2e_buf_ready_latency_ms);
        raw_device_op_ms_.push_back(device_op_time_ms);
      } else {
        if (!gpu_op_ok) {
          ++failed_gpu_ops_count_;
        }
        raw_gpu_ready_ms_.push_back(-1.0);
        raw_e2e_gpu_ready_ms_.push_back(-1.0);
        raw_device_op_ms_.push_back(-1.0);
      }
      if (verify_content_ && !verification_readback_ok) {
        ++failed_verify_readback_count_;
      }
      if (verify_content_ && content_status == "FAIL") {
        ++failed_content_verify_count_;
      }

      const std::size_t bench_idx = callback_latencies_ms_.size();

      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Received msg #%zu [BENCHMARK %zu/%d] (%zux%zu, %zu B, backend: '%s', cb_lat: %.3f ms, gpu_ready_lat: %.3f ms, op_time: %.3f ms, valid: %s)",
        seq, bench_idx, max_messages_, static_cast<std::size_t>(msg->width),
        static_cast<std::size_t>(msg->height), payload_size, backend.c_str(),
        cb_latency_ms, buf_ready_latency_ms, device_op_time_ms, (backend_valid && gpu_op_ok && content_valid) ? "YES" : "NO");
    }
  }

  if (publish_diagnostics_) {
    std_msgs::msg::UInt32 count_msg;
    count_msg.data = static_cast<std::uint32_t>(received_count_);
    count_pub_->publish(count_msg);

    std_msgs::msg::Bool backend_msg;
    backend_msg.data = backend_valid;
    backend_valid_pub_->publish(backend_msg);

    std_msgs::msg::Bool content_msg;
    content_msg.data = content_valid;
    content_valid_pub_->publish(content_msg);

    std_msgs::msg::Bool all_msg;
    all_msg.data = all_valid_ && backend_valid && gpu_op_ok && content_valid;
    all_valid_pub_->publish(all_msg);
  }

  const int total_expected = (max_messages_ > 0) ? (max_messages_ + warmup_messages_) : 0;
  const bool is_complete =
    (max_messages_ > 0 &&
    (static_cast<int>(callback_latencies_ms_.size()) >= max_messages_ ||
     static_cast<int>(received_count_) >= total_expected ||
     seq >= static_cast<std::size_t>(total_expected)));

  if (is_complete && !summary_written_ && !waiting_for_pub_report_) {
    // End subscriber resource measurement window at the last measured frame
    sys_monitor_.stop();

    if (pub_report_received_) {
      finalize_benchmark();
    } else {
      waiting_for_pub_report_ = true;
      report_wait_timer_ = create_wall_timer(
        std::chrono::milliseconds(2000),
        [this]() {
          if (report_wait_timer_) {
            report_wait_timer_->cancel();
          }
          if (!summary_written_) {
            RCLCPP_WARN(
              get_logger(),
              "Timed out waiting for publisher resource report after 2000 ms; finalizing with publisher metrics as N/A.");
            finalize_benchmark();
          }
        });
    }
  }
}

void CudaImageSubscriberNode::write_summary_report(
  const std::string & backend, uint32_t width, uint32_t height)
{
  if (summary_written_ || callback_latencies_ms_.empty()) {
    return;
  }
  summary_written_ = true;
  sys_monitor_.stop();
  const auto sys_summary = sys_monitor_.get_summary();

  struct LatencyStats
  {
    double min_ms{0.0};
    double max_ms{0.0};
    double p50_ms{0.0};
    double p95_ms{0.0};
    double p99_ms{0.0};
    double mean_ms{0.0};
    double std_dev_ms{0.0};
    std::size_t outliers_count{0};
  };

  auto calc_stats = [](const std::vector<double> & in_samples) -> LatencyStats {
    LatencyStats st;
    if (in_samples.empty()) {
      return st;
    }
    auto s = in_samples;
    std::sort(s.begin(), s.end());

    auto pct = [&s](double p) -> double {
      if (s.empty()) {return 0.0;}
      if (s.size() == 1) {return s[0];}
      double rank = p * static_cast<double>(s.size() - 1);
      std::size_t lower = static_cast<std::size_t>(rank);
      std::size_t upper = std::min(lower + 1, s.size() - 1);
      double weight = rank - static_cast<double>(lower);
      return s[lower] * (1.0 - weight) + s[upper] * weight;
    };

    st.min_ms = s.front();
    st.max_ms = s.back();
    st.p50_ms = pct(0.50);
    st.p95_ms = pct(0.95);
    st.p99_ms = pct(0.99);

    double sum = 0.0;
    for (double v : s) {
      sum += v;
    }
    st.mean_ms = sum / s.size();

    double sq_diff = 0.0;
    for (double v : s) {
      sq_diff += (v - st.mean_ms) * (v - st.mean_ms);
    }
    st.std_dev_ms = std::sqrt(sq_diff / s.size());

    const double thresh = st.mean_ms + 3.0 * st.std_dev_ms;
    for (double v : s) {
      if (v > thresh) {
        ++st.outliers_count;
      }
    }
    return st;
  };

  const auto cb_stats = calc_stats(callback_latencies_ms_);
  const auto br_stats = calc_stats(buffer_ready_latencies_ms_);
  const auto e2e_br_stats = calc_stats(e2e_buffer_ready_latencies_ms_);
  const auto op_stats = calc_stats(device_op_latencies_ms_);

  const std::size_t measured_frames = callback_latencies_ms_.size();
  const std::size_t size_bytes = (last_payload_size_ > 0) ?
    last_payload_size_ : (static_cast<std::size_t>(width) * height);

  // Measured-window sequence & frame-loss summary (detects leading, interior, trailing, dup, out-of-order, out-of-range)
  const auto seq_summary = seq_tracker_.summarize(pub_total_frames_);
  const std::size_t total_sent_in_window = (last_bench_seq_ >= first_bench_seq_) ?
    (last_bench_seq_ - first_bench_seq_ + 1) : measured_frames;
  const std::size_t total_published = seq_summary.expected_frames;
  const std::size_t lost_frames = seq_summary.lost_frames;
  const double frame_loss_pct = seq_summary.frame_loss_pct;
  const std::size_t duplicate_frames = seq_summary.duplicate_frames;
  const std::size_t out_of_order_frames = seq_summary.out_of_order_frames;
  const std::size_t out_of_range_frames = seq_summary.out_of_range_frames;

  // Actual Publishing FPS (prefer publisher report if available, else monotonic delta)
  const double pub_duration_s = (pub_last_stamp_ns_ > pub_first_stamp_ns_) ?
    static_cast<double>(pub_last_stamp_ns_ - pub_first_stamp_ns_) / 1e9 : 0.0;
  const double actual_pub_hz = (pub_fps_ > 0.0) ? pub_fps_ :
    ((pub_duration_s > 0.0 && total_sent_in_window > 1) ?
     static_cast<double>(total_sent_in_window - 1) / pub_duration_s : target_hz_);

  // Actual Receiving FPS (based on steady_clock subscriber receipt delta)
  const double sub_duration_s = std::chrono::duration<double>(
    sub_last_recv_time_ - sub_first_recv_time_).count();
  const double actual_recv_hz = (sub_duration_s > 0.0 && measured_frames > 1) ?
    static_cast<double>(measured_frames - 1) / sub_duration_s : 0.0;

  RCLCPP_INFO(get_logger(), "==========================================================================");
  RCLCPP_INFO(get_logger(), " BENCHMARK SUMMARY REPORT: backend='%s', %ux%u (%zu B)",
    backend.c_str(), width, height, size_bytes);
  RCLCPP_INFO(get_logger(), "--------------------------------------------------------------------------");
  RCLCPP_INFO(get_logger(), " Throughput:  Target: %.1f Hz | Actual Pub: %.2f FPS | Actual Recv: %.2f FPS",
    target_hz_, actual_pub_hz, actual_recv_hz);
  RCLCPP_INFO(get_logger(), " Frames:      Published: %zu | Received: %zu | Dropped: %zu (%.2f%% loss) | Dup: %zu | OOO: %zu | OOR: %zu | Warm-up: %d",
    total_published, measured_frames, lost_frames, frame_loss_pct, duplicate_frames, out_of_order_frames, out_of_range_frames, warmup_messages_);
  RCLCPP_INFO(get_logger(), " Failures:    Layout: %zu | GPU Op: %zu | Readback: %zu | Content Mismatch: %zu | Pub Ops: %zu (verify_content=%s)",
    failed_layout_count_, failed_gpu_ops_count_, failed_verify_readback_count_,
    failed_content_verify_count_, pub_failed_ops_count_, verify_content_ ? "true" : "false");
  RCLCPP_INFO(get_logger(), " Latency (ms):");
  RCLCPP_INFO(get_logger(), "   [1] Callback Entry Latency (Pub-to-Callback Entry):");
  RCLCPP_INFO(get_logger(), "     P50:  %.3f | P95: %.3f | P99: %.3f", cb_stats.p50_ms, cb_stats.p95_ms, cb_stats.p99_ms);
  RCLCPP_INFO(get_logger(), "     Mean: %.3f | Min: %.3f | Max: %.3f | StdDev: %.3f",
    cb_stats.mean_ms, cb_stats.min_ms, cb_stats.max_ms, cb_stats.std_dev_ms);
  RCLCPP_INFO(get_logger(), "     Outliers (> 3-sigma): %zu frame(s)", cb_stats.outliers_count);
  RCLCPP_INFO(get_logger(), "   [2] Publish-to-Ready Latency (Metric A: publish() -> Subscriber Ready):");
  RCLCPP_INFO(get_logger(), "     P50:  %.3f | P95: %.3f | P99: %.3f", br_stats.p50_ms, br_stats.p95_ms, br_stats.p99_ms);
  RCLCPP_INFO(get_logger(), "     Mean: %.3f | Min: %.3f | Max: %.3f | StdDev: %.3f",
    br_stats.mean_ms, br_stats.min_ms, br_stats.max_ms, br_stats.std_dev_ms);
  RCLCPP_INFO(get_logger(), "     Outliers (> 3-sigma): %zu frame(s)", br_stats.outliers_count);
  RCLCPP_INFO(get_logger(), "   [2b] End-to-End GPU-Ready Latency (Metric B: Pre-D2H -> Subscriber Ready):");
  RCLCPP_INFO(get_logger(), "     P50:  %.3f | P95: %.3f | P99: %.3f", e2e_br_stats.p50_ms, e2e_br_stats.p95_ms, e2e_br_stats.p99_ms);
  RCLCPP_INFO(get_logger(), "     Mean: %.3f | Min: %.3f | Max: %.3f | StdDev: %.3f",
    e2e_br_stats.mean_ms, e2e_br_stats.min_ms, e2e_br_stats.max_ms, e2e_br_stats.std_dev_ms);
  RCLCPP_INFO(get_logger(), "     Outliers (> 3-sigma): %zu frame(s)", e2e_br_stats.outliers_count);
  const char * op_name = (backend == "cuda") ?
    "CUDA Import & Stream Sync Overhead" : "CPU->GPU H2D cudaMemcpyAsync & Stream Sync Overhead";
  RCLCPP_INFO(get_logger(), "   [3] Device Operation [%s]:", op_name);
  RCLCPP_INFO(get_logger(), "     P50:  %.3f | P95: %.3f | P99: %.3f | Mean: %.3f | StdDev: %.3f",
    op_stats.p50_ms, op_stats.p95_ms, op_stats.p99_ms, op_stats.mean_ms, op_stats.std_dev_ms);
  RCLCPP_INFO(get_logger(), " System Resources:");
  if (pub_report_received_ && pub_cpu_available_) {
    RCLCPP_INFO(get_logger(), "   Publisher CPU:     Mean: %.1f%% | Peak: %.1f%%",
      pub_cpu_mean_pct_, pub_cpu_max_pct_);
  } else {
    RCLCPP_INFO(get_logger(), "   Publisher CPU:     N/A");
  }
  if (sys_summary.cpu_available) {
    RCLCPP_INFO(get_logger(), "   Subscriber CPU:    Mean: %.1f%% | Peak: %.1f%%",
      sys_summary.process_cpu_mean_pct, sys_summary.process_cpu_max_pct);
  } else {
    RCLCPP_INFO(get_logger(), "   Subscriber CPU:    N/A");
  }
  if (pub_report_received_ && pub_pss_available_) {
    RCLCPP_INFO(get_logger(), "   Publisher PSS:     Mean: %.1f MB | Peak: %.1f MB",
      pub_pss_mean_mb_, pub_pss_peak_mb_);
  } else {
    RCLCPP_INFO(get_logger(), "   Publisher PSS:     N/A");
  }
  if (sys_summary.pss_available) {
    RCLCPP_INFO(get_logger(), "   Subscriber PSS:    Mean: %.1f MB | Peak: %.1f MB",
      sys_summary.process_pss_mean_mb, sys_summary.process_pss_peak_mb);
  } else {
    RCLCPP_INFO(get_logger(), "   Subscriber PSS:    N/A");
  }
  if (sys_summary.gpu_available) {
    if (sys_summary.gpu_freq_available) {
      RCLCPP_INFO(get_logger(), "   GPU Util / Freq:   %.1f%% | %.0f MHz",
        sys_summary.gpu_util_mean_pct, sys_summary.gpu_freq_mean_mhz);
    } else {
      RCLCPP_INFO(get_logger(), "   GPU Utilization:   %.1f%%",
        sys_summary.gpu_util_mean_pct);
    }
  }
  if (sys_summary.emc_available) {
    RCLCPP_INFO(get_logger(), "   EMC Memory Ctrl:   %.1f%% | %.0f MHz",
      sys_summary.emc_util_mean_pct, sys_summary.emc_freq_mean_mhz);
  }
  RCLCPP_INFO(get_logger(), "==========================================================================");

  if (!summary_csv_path_.empty()) {
    bool write_header = true;
    {
      std::ifstream check_file(summary_csv_path_);
      if (check_file.good()) {
        check_file.seekg(0, std::ios::end);
        if (check_file.tellg() > 0) {
          write_header = false;
        }
      }
    }

    std::ofstream csv(summary_csv_path_, std::ios::app);
    if (csv.is_open()) {
      if (write_header) {
        csv << "backend,size_bytes,resolution,target_hz,actual_pub_fps,actual_recv_fps,"
            << "total_published_frames,total_received_frames,dropped_frames,frame_loss_pct,"
            << "duplicate_frames,out_of_order_frames,out_of_range_frames,"
            << "pub_failed_ops_count,pub_successful_measured,pub_final_seq,"
            << "failed_layout_count,failed_gpu_ops_count,failed_verify_readback_count,failed_content_verify_count,"
            << "cb_mean_latency_ms,cb_min_latency_ms,cb_p50_latency_ms,cb_p95_latency_ms,cb_p99_latency_ms,cb_max_latency_ms,cb_std_dev_ms,cb_outliers_3sigma_count,"
            << "br_mean_latency_ms,br_min_latency_ms,br_p50_latency_ms,br_p95_latency_ms,br_p99_latency_ms,br_max_latency_ms,br_std_dev_ms,br_outliers_3sigma_count,"
            << "e2e_br_mean_latency_ms,e2e_br_min_latency_ms,e2e_br_p50_latency_ms,e2e_br_p95_latency_ms,e2e_br_p99_latency_ms,e2e_br_max_latency_ms,e2e_br_std_dev_ms,e2e_br_outliers_3sigma_count,"
            << "device_op_mean_ms,device_op_p50_ms,device_op_p95_ms,device_op_p99_ms,device_op_std_dev_ms,"
            << "pub_cpu_mean_pct,pub_cpu_peak_pct,sub_cpu_mean_pct,sub_cpu_peak_pct,"
            << "pub_pss_mean_mb,pub_pss_peak_mb,sub_pss_mean_mb,sub_pss_peak_mb,"
            << "gpu_util_pct,gpu_freq_mhz,emc_util_pct,emc_freq_mhz\n";
      }
      csv << backend << ","
          << size_bytes << ","
          << width << "x" << height << ","
          << std::fixed << std::setprecision(1) << target_hz_ << ","
          << std::fixed << std::setprecision(2) << actual_pub_hz << ","
          << std::fixed << std::setprecision(2) << actual_recv_hz << ","
          << total_published << ","
          << measured_frames << ","
          << lost_frames << ","
          << std::fixed << std::setprecision(2) << frame_loss_pct << ","
          << duplicate_frames << ","
          << out_of_order_frames << ","
          << out_of_range_frames << ","
          << pub_failed_ops_count_ << ","
          << pub_successful_measured_ << ","
          << pub_final_seq_ << ","
          << failed_layout_count_ << ","
          << failed_gpu_ops_count_ << ","
          << failed_verify_readback_count_ << ","
          << failed_content_verify_count_ << ","
          << std::fixed << std::setprecision(3) << cb_stats.mean_ms << ","
          << std::fixed << std::setprecision(3) << cb_stats.min_ms << ","
          << std::fixed << std::setprecision(3) << cb_stats.p50_ms << ","
          << std::fixed << std::setprecision(3) << cb_stats.p95_ms << ","
          << std::fixed << std::setprecision(3) << cb_stats.p99_ms << ","
          << std::fixed << std::setprecision(3) << cb_stats.max_ms << ","
          << std::fixed << std::setprecision(3) << cb_stats.std_dev_ms << ","
          << cb_stats.outliers_count << ","
          << std::fixed << std::setprecision(3) << br_stats.mean_ms << ","
          << std::fixed << std::setprecision(3) << br_stats.min_ms << ","
          << std::fixed << std::setprecision(3) << br_stats.p50_ms << ","
          << std::fixed << std::setprecision(3) << br_stats.p95_ms << ","
          << std::fixed << std::setprecision(3) << br_stats.p99_ms << ","
          << std::fixed << std::setprecision(3) << br_stats.max_ms << ","
          << std::fixed << std::setprecision(3) << br_stats.std_dev_ms << ","
          << br_stats.outliers_count << ","
          << std::fixed << std::setprecision(3) << e2e_br_stats.mean_ms << ","
          << std::fixed << std::setprecision(3) << e2e_br_stats.min_ms << ","
          << std::fixed << std::setprecision(3) << e2e_br_stats.p50_ms << ","
          << std::fixed << std::setprecision(3) << e2e_br_stats.p95_ms << ","
          << std::fixed << std::setprecision(3) << e2e_br_stats.p99_ms << ","
          << std::fixed << std::setprecision(3) << e2e_br_stats.max_ms << ","
          << std::fixed << std::setprecision(3) << e2e_br_stats.std_dev_ms << ","
          << e2e_br_stats.outliers_count << ","
          << std::fixed << std::setprecision(3) << op_stats.mean_ms << ","
          << std::fixed << std::setprecision(3) << op_stats.p50_ms << ","
          << std::fixed << std::setprecision(3) << op_stats.p95_ms << ","
          << std::fixed << std::setprecision(3) << op_stats.p99_ms << ","
          << std::fixed << std::setprecision(3) << op_stats.std_dev_ms << ",";

      if (pub_report_received_ && pub_cpu_available_) {
        csv << std::fixed << std::setprecision(1) << pub_cpu_mean_pct_ << ","
            << std::fixed << std::setprecision(1) << pub_cpu_max_pct_ << ",";
      } else {
        csv << "N/A,N/A,";
      }

      if (sys_summary.cpu_available) {
        csv << std::fixed << std::setprecision(1) << sys_summary.process_cpu_mean_pct << ","
            << std::fixed << std::setprecision(1) << sys_summary.process_cpu_max_pct << ",";
      } else {
        csv << "N/A,N/A,";
      }

      if (pub_report_received_ && pub_pss_available_) {
        csv << std::fixed << std::setprecision(1) << pub_pss_mean_mb_ << ","
            << std::fixed << std::setprecision(1) << pub_pss_peak_mb_ << ",";
      } else {
        csv << "N/A,N/A,";
      }

      if (sys_summary.pss_available) {
        csv << std::fixed << std::setprecision(1) << sys_summary.process_pss_mean_mb << ","
            << std::fixed << std::setprecision(1) << sys_summary.process_pss_peak_mb << ",";
      } else {
        csv << "N/A,N/A,";
      }

      if (sys_summary.gpu_available) {
        csv << std::fixed << std::setprecision(1) << sys_summary.gpu_util_mean_pct << ",";
      } else {
        csv << "N/A,";
      }

      if (sys_summary.gpu_freq_available) {
        csv << std::fixed << std::setprecision(0) << sys_summary.gpu_freq_mean_mhz << ",";
      } else {
        csv << "N/A,";
      }

      if (sys_summary.emc_available) {
        csv << std::fixed << std::setprecision(1) << sys_summary.emc_util_mean_pct << ","
            << std::fixed << std::setprecision(0) << sys_summary.emc_freq_mean_mhz << "\n";
      } else {
        csv << "N/A,N/A\n";
      }
    }
  }

  if (!latency_csv_path_.empty()) {
    std::ofstream csv(latency_csv_path_);
    if (csv.is_open()) {
      const std::string ready_col = use_cuda_ ? "gpu_ready_latency_ms" : "host_ready_latency_ms";
      const std::string e2e_ready_col = use_cuda_ ? "e2e_gpu_ready_latency_ms" : "e2e_host_ready_latency_ms";
      csv << "frame,seq,size_bytes,backend,callback_latency_ms,device_op_ms,"
          << ready_col << "," << e2e_ready_col
          << ",layout_ok,gpu_op_ok,verification_readback_ok,content_status\n";
      for (std::size_t i = 0; i < callback_latencies_ms_.size(); ++i) {
        const std::size_t frame_seq = (i < raw_seqs_.size()) ? raw_seqs_[i] : (i + 1);
        const double op_ms = (i < raw_device_op_ms_.size()) ? raw_device_op_ms_[i] : -1.0;
        const double br_ms = (i < raw_gpu_ready_ms_.size()) ? raw_gpu_ready_ms_[i] : -1.0;
        const double e2e_br_ms = (i < raw_e2e_gpu_ready_ms_.size()) ? raw_e2e_gpu_ready_ms_[i] : -1.0;
        const bool l_ok = (i < raw_layout_ok_.size()) ? raw_layout_ok_[i] : false;
        const bool g_ok = (i < raw_gpu_op_ok_.size()) ? raw_gpu_op_ok_[i] : (op_ms >= 0.0 && br_ms >= 0.0);
        const bool r_ok = (i < raw_readback_ok_.size()) ? raw_readback_ok_[i] : true;
        const bool ok = (l_ok && g_ok && op_ms >= 0.0 && br_ms >= 0.0);
        const std::string c_status = (i < raw_content_status_.size()) ?
          raw_content_status_[i] : (verify_content_ ? "FAIL" : "SKIPPED");
        csv << (i + 1) << "," << frame_seq << "," << size_bytes << "," << backend << ","
            << std::fixed << std::setprecision(3) << callback_latencies_ms_[i] << ",";
        if (ok) {
          csv << std::fixed << std::setprecision(3) << op_ms << ","
              << std::fixed << std::setprecision(3) << br_ms << ","
              << std::fixed << std::setprecision(3) << e2e_br_ms << ",";
        } else {
          csv << "N/A,N/A,N/A,";
        }
        csv << (l_ok ? "1" : "0") << ","
            << (g_ok ? "1" : "0") << ","
            << (r_ok ? "1" : "0") << ","
            << c_status << "\n";
      }
    }
  }
}

}  // namespace cuda_bb_benchmark

RCLCPP_COMPONENTS_REGISTER_NODE(cuda_bb_benchmark::CudaImageSubscriberNode)
