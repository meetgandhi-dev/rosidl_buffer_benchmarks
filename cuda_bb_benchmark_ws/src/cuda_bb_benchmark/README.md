# cuda_bb_benchmark

ROS 2 benchmarking and verification package for [`cuda_buffer_backend`](../rosidl_buffer_backends/cuda_buffer_backend) and [`cuda_buffer`](../rosidl_buffer_backends/cuda_buffer).

---

## 1. Scenarios & Latency Endpoints

| Case | Scenario Name | Launch Configuration | Data Path & Endpoint |
| :--- | :--- | :--- | :--- |
| `cpu_to_cpu` | CPU-Staged Inter-Process (RMW) | `cuda_or_wire_pub_sub.launch.py mode:=wire` | Pub GPU→CPU (D2H) → RMW → Sub CPU→GPU (H2D) + GPU validation (**GPU-ready latency**) |
| `cuda_to_cuda` | CUDA → CUDA | `cuda_or_wire_pub_sub.launch.py mode:=cuda` | Inter-process CUDA IPC shared GPU allocation + GPU validation (**GPU-ready latency**) |
| `cuda_to_cpu_and_cuda` | CUDA → CUDA + CPU (Parallel) | `cuda_fallback_two_subs.launch.py sub_mode:=both` | CUDA sub: CUDA IPC + GPU validation (**GPU-ready**); CPU fallback sub: host validation, no H2D copy (**host-side completion**) |
| `composable_cpu_to_cpu` | CPU-Staged Intra-Process | `cuda_composable_pub_sub.launch.py` | Pub GPU→CPU (D2H) → `unique_ptr` intra-process handoff → Sub CPU→GPU (H2D) + GPU validation (**GPU-ready latency**) |

---

## 2. Launch Files

> **RMW requirement**: All launch files validate `RMW_IMPLEMENTATION` and support only `rmw_fastrtps_cpp` (`_fastrtps.csv`) and `rmw_zenoh_cpp` (`_zenoh.csv`).

### 2.1 `cuda_fallback_two_subs.launch.py`
Runs 1 CUDA publisher (`use_cuda:=true`) with configurable subscribers via `sub_mode`:
- `sub_mode:=both` (default): `cuda_subscriber` (CUDA IPC, GPU-ready latency) + `fallback_subscriber` (host CPU fallback without H2D copy, host-side completion latency)
- `sub_mode:=cuda`: only `cuda_subscriber`
- `sub_mode:=cpu`: only `fallback_subscriber`

```bash
source install/setup.bash

# Parallel CUDA + CPU fallback (1000 benchmark frames + 10 warm-up)
ros2 launch cuda_bb_benchmark cuda_fallback_two_subs.launch.py \
  width:=1920 height:=1080 rate:=30.0 max_msgs:=1000 sub_mode:=both
```

**Arguments**: `width` (`1920`), `height` (`1080`), `rate` (`30.0`), `max_msgs` (`1000`, `<= 0` falls back to `1000`), `warmup_msgs` (`10`), `history_depth` (`80`), `cuda_device_id` (`0`), `sub_mode` (`both`), `csv_path` (`/tmp/cuda_fallback_comparison_<rmw>.csv`), `cuda_latency_csv_path` (`""`), `fallback_latency_csv_path` (`""`).

### 2.2 `cuda_or_wire_pub_sub.launch.py`
Runs 1 publisher and 1 subscriber in separate processes:

```bash
# CUDA IPC shared GPU allocation
ros2 launch cuda_bb_benchmark cuda_or_wire_pub_sub.launch.py \
  width:=1920 height:=1080 rate:=30.0 mode:=cuda max_msgs:=1000

# CPU-Staged Inter-Process (RMW): Pub GPU->CPU -> RMW -> Sub CPU->GPU
ros2 launch cuda_bb_benchmark cuda_or_wire_pub_sub.launch.py \
  width:=1920 height:=1080 rate:=30.0 mode:=wire max_msgs:=1000
```

**Arguments**: `width` (`1920`), `height` (`1080`), `rate` (`30.0`), `mode` (`cuda`), `max_msgs` (`1000`, `<= 0` falls back to `1000`), `warmup_msgs` (`10`), `history_depth` (`80`), `cuda_device_id` (`0`), `csv_path` (`/tmp/cuda_mode_results_<rmw>.csv`), `latency_csv_path` (`""`).

### 2.3 `cuda_composable_pub_sub.launch.py`
Runs 1 publisher (`use_cuda:=false`, GPU→CPU D2H) and 1 subscriber (`use_cuda:=true`, CPU→GPU H2D + GPU validation) inside `component_container_mt` with `use_intra_process_comms: True` and `std::unique_ptr` ownership transfer (CPU-staged intra-process communication, not native CUDA intra-process communication):

```bash
ros2 launch cuda_bb_benchmark cuda_composable_pub_sub.launch.py \
  width:=1920 height:=1080 rate:=30.0 max_msgs:=1000
```

**Arguments**: `width` (`1920`), `height` (`1080`), `rate` (`30.0`), `max_msgs` (`1000`, `<= 0` falls back to `1000`), `warmup_msgs` (`10`), `history_depth` (`80`), `cuda_device_id` (`0`), `csv_path` (`/tmp/cuda_composable_results_<rmw>.csv`), `latency_csv_path` (`""`).

---

## 3. Suite Runner (`run_benchmark.py`)

Runs all 4 CUDA scenarios (`cpu_to_cpu`, `cuda_to_cuda`, `cuda_to_cpu_and_cuda`, `composable_cpu_to_cpu`) for `iterations` runs and writes one CSV per case (including per-iteration rows, `AVERAGE_PER_RUN`, and `POOLED_RESULTS`) in the current working directory:

```bash
ros2 run cuda_bb_benchmark run_benchmark.py \
  --resolution 1920x1080 --rate 30.0 --max-msgs 300 --iterations 5
```

---

## 4. CSV Schemas

- **Two-subscriber (`cuda_fallback_two_subs.launch.py`)**: `resolution, size_bytes, target_hz, actual_pub_fps, cuda_recv_fps, fallback_recv_fps, total_published_frames, cuda_received_frames, fallback_received_frames, cuda_dropped_frames, fallback_dropped_frames, cuda_loss_pct, fallback_loss_pct, cuda_cb_*, cuda_br_*, fallback_*, cuda_e2e_br_*, pub_cpu_*, cuda_sub_cpu_*, fallback_sub_cpu_*, pub_pss_*, cuda_sub_pss_*, fallback_sub_pss_*, gpu_util_pct, gpu_freq_mhz, emc_util_pct, emc_freq_mhz`. *(Note: `cuda_br_*` is Metric A Publish-to-GPU-Ready latency, `cuda_e2e_br_*` is Metric B End-to-End GPU-Ready latency, and `fallback_*` is host-side completion latency.)*
- **Single-mode (`cuda_or_wire_pub_sub.launch.py`, `cuda_composable_pub_sub.launch.py`)**: `backend, size_bytes, resolution, target_hz, actual_pub_fps, actual_recv_fps, total_published_frames, total_received_frames, dropped_frames, frame_loss_pct, failed_gpu_ops_count, failed_content_verify_count, cb_*, br_*, e2e_br_*, device_op_mean_ms, pub_cpu_*, sub_cpu_*, pub_pss_*, sub_pss_*, gpu_util_pct, gpu_freq_mhz, emc_util_pct, emc_freq_mhz`. *(Retained raw per-frame CSVs include `iteration, frame, seq` and `gpu_ready_latency_ms` / `e2e_gpu_ready_latency_ms` for GPU-enabled subscribers, or `host_ready_latency_ms` / `e2e_host_ready_latency_ms` for CPU fallback subscribers. `header.frame_id` carries benchmark metadata `"frame_<seq>"` or `"frame_<seq>_<e2e_start_ns>"`.)*
