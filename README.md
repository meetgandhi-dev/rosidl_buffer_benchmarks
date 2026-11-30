# ROS IDL Buffer Benchmarks (`rosidl_buffer_benchmarks`)

Benchmarking and verification suite for ROS 2 `rosidl` buffer backends, comparing **descriptor-based shared-allocation transports (`shmem_buffer_backend`, `cuda_buffer_backend`)** against CPU-backed RMW wire serialization and native `rclcpp` composable intra-process communication.

---

## 1. Repository Structure

```text
rosidl_buffer_benchmarks/
├── shmem_bb_benchmark_ws/          # Shared Memory (SHMEM) benchmark workspace
│   └── src/
│       ├── shmem_buffer_backend/   # Git submodule: shmem_buffer_backend
│       └── shmem_bb_benchmark/     # SHMEM nodes, launch files, run_benchmark.py
├── cuda_bb_benchmark_ws/           # CUDA IPC benchmark workspace
│   └── src/
│       ├── rosidl_buffer_backends/ # Git submodule: rosidl_buffer_backends
│       └── cuda_bb_benchmark/      # CUDA nodes, launch files, run_benchmark.py
└── README.md
```

- Launch files and detailed CSV schemas for each package:
  - [SHMEM Package & Launch Files Guide](shmem_bb_benchmark_ws/src/shmem_bb_benchmark/README.md)
  - [CUDA Package & Launch Files Guide](cuda_bb_benchmark_ws/src/cuda_bb_benchmark/README.md)

---

## 2. Prerequisites

- **Ubuntu 26.04 / 24.04** (`amd64` or `arm64`) with **ROS 2 Lyrical**
- **Supported RMW Implementations** (enforced by all launch files and `run_benchmark.py`):
  - `rmw_fastrtps_cpp` (default, tagged `_fastrtps.csv`; uses Fast DDS default built-in transports with native SHM + UDPv4 enabled by default—distinct from the `shmem_buffer` / `cuda_buffer` `rosidl` backends)
  - `rmw_zenoh_cpp` (requires `rmw_zenohd`, tagged `_zenoh.csv`)
- **For CUDA Benchmarks**: NVIDIA GPU + Driver and CUDA Toolkit >= 11.8

---

## 3. Methodology & Terminology

- **Terminology**:
  - **SHMEM**: Descriptor-based transport using a shared backing allocation (compatible paths serialize and transport descriptors rather than the full payload).
  - **CUDA**: CUDA IPC transport using a shared GPU allocation (avoids full-payload CPU staging between compatible processes).
  - **Composable**: `rclcpp` intra-process `unique_ptr` ownership-transfer communication (bypasses normal RMW transport when intra-process delivery is selected; treated as a separate ROS 2 communication reference, not another memory backend).
  - **CPU-Staged / Fallback**: Explicit GPU-to-CPU and/or CPU-to-GPU data movement, or full-payload serialization over RMW.
- **Monotonic Timing & Endpoints**:
  - Both publisher and subscriber sample `std::chrono::steady_clock` (`CLOCK_MONOTONIC`).
  - **Benchmark Timestamp Metadata**: `header.stamp` carries the publish `steady_clock` timestamp (`t_pub`), and `header.frame_id` carries benchmark-specific metadata (`"frame_<seq>"`, or `"frame_<seq>_<e2e_start_ns>"` in CUDA CPU-staged paths where `e2e_start_ns` is captured immediately before publisher-side D2H).
  - **Important Endpoint Distinction**:
    - **SHMEM** benchmarks report **callback-entry latency** (`t_cb_entry - t_pub`).
    - **CUDA** benchmarks report two GPU-ready metrics where applicable: **Metric A (Publish-to-GPU-Ready)** (`t_buf_ready - t_pub`, after GPU IPC import/sync or H2D copy) and **Metric B (End-to-End GPU-Ready)** (`t_buf_ready - t_e2e_start`, including publisher-side D2H for CPU-staged paths; equal to Metric A for CUDA IPC). In CUDA parallel mode (`CUDA -> CUDA + CPU`), the CPU fallback subscriber reports **host-side completion latency** (`host_ready_latency_ms` / `e2e_host_ready_latency_ms`, with no additional H2D copy).
    - Do not compare absolute SHMEM and CUDA latency values directly, and do not calculate cross-scenario speedup/ratios in benchmark outputs.
- **Payload & Validation**: `sensor_msgs/msg/Image` with default `rgb8` encoding (3 bytes/pixel; e.g. `1920x1080` = `6,220,800` B) and byte-level content verification (`verify_content: true`).
- **Warm-Up Exclusion**: Initial `10` frames are excluded from latency, throughput, and resource metrics.
- **Pooled Statistics & Raw CSV Retention**: `run_benchmark.py` retains per-frame raw CSVs (`*_raw.csv` / `*_<sub_role>_raw.csv`) with `iteration` and publisher `seq` for every scenario, and pools raw samples across all valid iterations to compute P50, P95, P99, Mean, Min, Max, StdDev, and 3-sigma outlier count (`AVERAGE_PER_RUN` and `POOLED_RESULTS`), alongside actual pub/recv FPS, frame loss, and validation failures.
- **Resource Monitoring**: Background `SystemMonitor` samples process CPU% (`(proc_cpu_time / wall_time) * 100 / online_cpus` every 200 ms) and PSS (`/proc/self/smaps_rollup` ~1 s), plus optional Jetson GPU/EMC telemetry for CUDA.

---

## 4. Build

Clone recursively (or initialize submodules with `git submodule update --init --recursive`):

```bash
# SHMEM workspace
cd shmem_bb_benchmark_ws
./install_deps.sh
./build.sh
source install/setup.bash
cd ..

# CUDA workspace (on CUDA-capable host)
cd cuda_bb_benchmark_ws
./install_deps.sh
./build.sh
source install/setup.bash
cd ..
```

---

## 5. Running Benchmarks (`run_benchmark.py`)

Both packages provide `run_benchmark.py` with identical CLI arguments:

| Argument | Default | Description |
| :--- | :--- | :--- |
| `--resolution` | `1920x1080` | Image dimensions `WIDTHxHEIGHT` |
| `--rate` | `30.0` | Publishing rate in Hz |
| `--max-msgs` | `300` | Measured frames per iteration (`<= 0` uses default `300`) |
| `-i` / `--iterations` | `5` | Number of iterations per benchmark scenario |

### 5.1 SHMEM Benchmark Suite (`shmem_bb_benchmark`)

```bash
source shmem_bb_benchmark_ws/install/setup.bash

# Default run (1920x1080 @ 30 Hz, 300 msgs, 5 iterations)
ros2 run shmem_bb_benchmark run_benchmark.py
```

Runs 4 scenarios and saves 4 CSVs in the current working directory (`shmem_<type>_<W>x<H>_<rate>hz_<max_msgs>msgs_<iterations>iter_<rmw>.csv`):

1. **`cpu_to_cpu` — CPU → CPU (Standalone)**: Standard inter-process CPU-to-CPU communication over RMW with SHMEM buffer backend disabled (note: Fast DDS may still use its native shared-memory transport).
2. **`shmem_to_shmem` — SHMEM → SHMEM**: Descriptor-based inter-process transport using a shared backing allocation, avoiding a full-payload copy between compatible processes.
3. **`shmem_to_cpu_and_shmem` — SHMEM → SHMEM + CPU (Parallel)**: One SHMEM publisher feeds two subscribers simultaneously; the compatible SHMEM subscriber accesses the shared backing allocation while the CPU subscriber receives the full payload via the fallback path.
4. **`composable_cpu_to_cpu` — Composable Intra-Process** *(separate ROS 2 communication reference)*: Both nodes run inside the same `ComposableNodeContainer` process using `rclcpp` `unique_ptr` ownership-transfer handoff with a CPU-backed message (SHMEM backend disabled; not an RMW transport scenario).

### 5.2 CUDA Benchmark Suite (`cuda_bb_benchmark`)

```bash
source cuda_bb_benchmark_ws/install/setup.bash

# Default run (1920x1080 @ 30 Hz, 300 msgs, 5 iterations)
ros2 run cuda_bb_benchmark run_benchmark.py

# Example with Zenoh RMW
RMW_IMPLEMENTATION=rmw_zenoh_cpp ros2 run cuda_bb_benchmark run_benchmark.py \
  --resolution 1920x1080 --rate 30.0 --max-msgs 300 --iterations 5
```

Runs 4 scenarios and saves 4 CSVs in the current working directory (`cuda_<type>_<W>x<H>_<rate>hz_<max_msgs>msgs_<iterations>iter_<rmw>.csv`):

1. **`cpu_to_cpu` — CPU-Staged Inter-Process (RMW)**: Publisher copies GPU → CPU (D2H), full payload is transported through RMW, subscriber copies CPU → GPU (H2D), and payload is validated on the GPU.
2. **`cuda_to_cuda` — CUDA → CUDA**: Inter-process CUDA IPC transport where the subscriber imports/accesses the shared GPU allocation, avoiding full-payload CPU staging between compatible processes, with GPU payload validation.
3. **`cuda_to_cpu_and_cuda` — CUDA → CUDA + CPU (Parallel)**: One CUDA publisher feeds two subscribers simultaneously; the CUDA subscriber uses CUDA IPC (GPU-ready latency, GPU validation) while the CPU fallback subscriber receives and validates host data without an additional H2D copy (host-side completion latency).
4. **`composable_cpu_to_cpu` — CPU-Staged Intra-Process** *(separate ROS 2 communication reference)*: Both nodes run inside the same `ComposableNodeContainer` process; publisher copies GPU → CPU (D2H), transfers ownership via `unique_ptr` intra-process handoff, and subscriber copies CPU → GPU (H2D) and validates on the GPU (CPU-staged intra-process communication, not native CUDA intra-process communication).

For individual launch files, node parameters, and CSV column schemas, see:
- [`shmem_bb_benchmark` README](shmem_bb_benchmark_ws/src/shmem_bb_benchmark/README.md)
- [`cuda_bb_benchmark` README](cuda_bb_benchmark_ws/src/cuda_bb_benchmark/README.md)
