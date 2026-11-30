# shmem_bb_benchmark

ROS 2 benchmarking and verification package for [`shmem_buffer_backend`](../shmem_buffer_backend) and [`shmem_buffer`](../shmem_buffer).

---

## 1. Nodes & Measurement Endpoint

- **Latency Endpoint**: SHMEM benchmarks report **callback-entry latency** (`t_cb_entry - t_pub`) alongside data-ready acquisition latency.
- **`shmem_image_publisher_node`**: Publishes `sensor_msgs::msg::Image` (`rgb8`, 3 bytes/pixel by default) using `shmem_buffer::allocate_buffer()` + `shmem_buffer::from_output_buffer()` when `use_shm:=true`, or CPU `rosidl::Buffer<uint8_t>` when `use_shm:=false` (using `std::unique_ptr` ownership transfer when `use_intra_process_comms` is enabled).
  - **History Depth & Memory Lifetime (`history_depth:=80`)**: In non-intra-process modes (`cpu_to_cpu`, `shmem_to_shmem`, `shmem_to_cpu_and_shmem`), the publisher retains the most recent `history_depth` (80) published `sensor_msgs::msg::Image` messages in `message_history_` to keep shared-memory backing allocations alive while subscribers map/read queued descriptors (matching the QoS depth of `80`). In `cpu_to_cpu` (`use_shm:=false`), retaining 80 × 6.22 MB (`1920x1080` `rgb8`) CPU buffers accounts for ~475 MiB of publisher PSS memory (`pub_pss_*`). In `composable_cpu_to_cpu`, `unique_ptr` ownership transfer bypasses `message_history_`. Do not reduce `history_depth` below subscriber queue needs without verifying SHMEM slot lifetime.
- **`shmem_image_subscriber_node`**: Subscribes with `acceptable_buffer_backends = "shmem"` when `use_shm && require_shmem`, accesses `read_handle->get_ptr()` for `"shmem"` or `msg->data.data()` for `"cpu"`, verifies payload bytes (`verify_content:=true`), and logs latency + process CPU%/PSS.

---

## 2. Launch Files

> **RMW requirement**: All launch files validate `RMW_IMPLEMENTATION` and support only `rmw_fastrtps_cpp` (`_fastrtps.csv`) and `rmw_zenoh_cpp` (`_zenoh.csv`).

### 2.1 `shmem_fallback_two_subs.launch.py`
Runs 1 SHMEM publisher (`use_shm:=true`) with configurable subscribers via `sub_mode`:
- `sub_mode:=both` (default): `subscriber_shared` (accesses shared backing allocation via descriptor) + `subscriber_fallback` (receives full payload via CPU fallback path)
- `sub_mode:=shmem`: only `subscriber_shared`
- `sub_mode:=cpu`: only `subscriber_fallback`

```bash
source install/setup.bash

# Parallel SHMEM + CPU fallback (1000 benchmark frames + 10 warm-up)
ros2 launch shmem_bb_benchmark shmem_fallback_two_subs.launch.py \
  width:=1920 height:=1080 rate:=30.0 max_msgs:=1000 sub_mode:=both
```

**Arguments**: `width` (`1920`), `height` (`1080`), `rate` (`30.0`), `max_msgs` (`1000`, `<= 0` falls back to `1000`), `warmup_msgs` (`10`), `history_depth` (`80`), `sub_mode` (`both`), `csv_path` (`/tmp/shmem_fallback_comparison_<rmw>.csv`), `shmem_latency_csv_path` (`""`), `fallback_latency_csv_path` (`""`).

### 2.2 `shmem_or_wire_pub_sub.launch.py`
Runs 1 publisher and 1 subscriber in separate processes in either `shared` (descriptor-based shared backing allocation via `shmem_buffer_backend`) or `wire` (CPU-backed RMW baseline; `shmem_buffer_backend` disabled, while Fast DDS retains its default built-in SHM + UDPv4 transports) mode:

```bash
# Descriptor-based SHMEM -> SHMEM
ros2 launch shmem_bb_benchmark shmem_or_wire_pub_sub.launch.py \
  width:=1920 height:=1080 rate:=30.0 mode:=shared max_msgs:=1000

# CPU -> CPU over RMW (SHMEM backend disabled)
ros2 launch shmem_bb_benchmark shmem_or_wire_pub_sub.launch.py \
  width:=1920 height:=1080 rate:=30.0 mode:=wire max_msgs:=1000
```

**Arguments**: `width` (`1920`), `height` (`1080`), `rate` (`30.0`), `mode` (`shared`), `max_msgs` (`1000`, `<= 0` falls back to `1000`), `warmup_msgs` (`10`), `history_depth` (`80`), `csv_path` (`/tmp/shmem_mode_results_<rmw>.csv`), `latency_csv_path` (`""`).

### 2.3 `shmem_composable_pub_sub.launch.py`
Runs both nodes inside the same `ComposableNodeContainer` (`component_container_mt`) with `use_intra_process_comms: True`, `use_shm: False`, and `std::unique_ptr` ownership-transfer handoff (native `rclcpp` intra-process communication, not an RMW transport scenario):

```bash
ros2 launch shmem_bb_benchmark shmem_composable_pub_sub.launch.py \
  width:=1920 height:=1080 rate:=30.0 max_msgs:=1000
```

**Arguments**: `width` (`1920`), `height` (`1080`), `rate` (`30.0`), `max_msgs` (`1000`, `<= 0` falls back to `1000`), `warmup_msgs` (`10`), `history_depth` (`80`), `csv_path` (`/tmp/shmem_composable_results_<rmw>.csv`), `latency_csv_path` (`""`).

---

## 3. Suite Runner (`run_benchmark.py`)

Runs all 4 SHMEM scenarios (`cpu_to_cpu`, `shmem_to_shmem`, `shmem_to_cpu_and_shmem`, `composable_cpu_to_cpu`) for `iterations` runs and writes one CSV per case (including per-iteration rows, `AVERAGE_PER_RUN`, and `POOLED_RESULTS`) in the current working directory:

```bash
ros2 run shmem_bb_benchmark run_benchmark.py \
  --resolution 1920x1080 --rate 30.0 --max-msgs 300 --iterations 5
```

---

## 4. CSV Schemas

- **Two-subscriber (`shmem_fallback_two_subs.launch.py`)**: `resolution, size_bytes, target_hz, actual_pub_fps, shmem_recv_fps, fallback_recv_fps, total_published_frames, shmem_received_frames, fallback_received_frames, shmem_dropped_frames, fallback_dropped_frames, shmem_loss_pct, fallback_loss_pct, shmem_p50_ms, fallback_p50_ms, shmem_p95_ms, fallback_p95_ms, shmem_p99_ms, fallback_p99_ms, shmem_mean_ms, fallback_mean_ms, shmem_min_ms, fallback_min_ms, shmem_max_ms, fallback_max_ms, shmem_std_ms, fallback_std_ms, shmem_outliers, fallback_outliers, shmem_dr_*, fallback_dr_*, pub_cpu_*, shmem_sub_cpu_*, fallback_sub_cpu_*, pub_pss_*, shmem_sub_pss_*, fallback_sub_pss_*`.
- **Single-mode (`shmem_or_wire_pub_sub.launch.py`, `shmem_composable_pub_sub.launch.py`)**: `backend, size_bytes, resolution, target_hz, actual_pub_fps, actual_recv_fps, total_published_frames, total_received_frames, dropped_frames, frame_loss_pct, failed_data_access_count, failed_content_verify_count, mean_latency_ms, min_latency_ms, p50_latency_ms, p95_latency_ms, p99_latency_ms, max_latency_ms, std_dev_ms, outliers_3sigma_count, data_ready_*, pub_cpu_*, sub_cpu_*, pub_pss_*, sub_pss_*`.
