#!/usr/bin/env python3
# Copyright 2026 Meet Gandhi
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Run the full CUDA benchmark suite across all 4 transport configurations:
  1. cpu_to_cpu          (standalone CPU -> CPU)
  2. cuda_to_cuda        (standalone CUDA -> CUDA)
  3. cuda_to_cpu         (standalone CUDA -> CPU fallback)
  4. cuda_to_cpu_and_cuda (parallel CUDA -> CPU + CUDA)

Each benchmark runs for the configured number of iterations and saves a unique
summary CSV (including per-iteration rows, AVERAGE_PER_RUN, and POOLED_RESULTS)
in the current working directory.
"""

import argparse
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


BENCHMARK_TYPES = [
    {
        'name': 'cpu_to_cpu',
        'label': 'CPU-Staged Inter-Process (RMW: Pub GPU->CPU, Sub CPU->GPU)',
        'launch': 'cuda_or_wire_pub_sub.launch.py',
        'kind': 'single',
        'mode_arg': ('mode', 'wire'),
        'expect_cu': False,
        'expect_fb': True,
    },
    {
        'name': 'cuda_to_cuda',
        'label': 'CUDA -> CUDA (CUDA IPC Shared GPU Allocation)',
        'launch': 'cuda_or_wire_pub_sub.launch.py',
        'kind': 'single',
        'mode_arg': ('mode', 'cuda'),
        'expect_cu': True,
        'expect_fb': False,
    },
    {
        'name': 'cuda_to_cpu_and_cuda',
        'label': 'CUDA -> CUDA + CPU (Parallel)',
        'launch': 'cuda_fallback_two_subs.launch.py',
        'kind': 'two_subs',
        'mode_arg': ('sub_mode', 'both'),
        'expect_cu': True,
        'expect_fb': True,
    },
    {
        'name': 'composable_cpu_to_cpu',
        'label': 'CPU-Staged Intra-Process (rclcpp unique_ptr: Pub GPU->CPU, Sub CPU->GPU)',
        'launch': 'cuda_composable_pub_sub.launch.py',
        'kind': 'single',
        'mode_arg': None,
        'expect_cu': False,
        'expect_fb': True,
    },
]


def get_rmw_short_name():
    rmw = os.environ.get('RMW_IMPLEMENTATION', '').strip()
    if not rmw:
        try:
            import rclpy
            rmw = rclpy.get_rmw_implementation_identifier()
        except Exception:
            rmw = ''
    rmw_map = {
        'rmw_fastrtps_cpp': 'fastrtps',
        'rmw_zenoh_cpp': 'zenoh',
    }
    if rmw not in rmw_map:
        print(
            f"ERROR: Unsupported RMW_IMPLEMENTATION '{rmw or '<unknown>'}'. "
            "Only rmw_fastrtps_cpp and rmw_zenoh_cpp are supported.",
            file=sys.stderr,
        )
        sys.exit(1)
    return rmw_map[rmw]


def parse_resolution(res_str: str):
    """Parse 'WIDTHxHEIGHT' string into (width, height) integers."""
    try:
        parts = res_str.lower().split('x')
        if len(parts) == 2:
            w, h = int(parts[0]), int(parts[1])
            if w > 0 and h > 0:
                return w, h
    except Exception:
        pass
    raise argparse.ArgumentTypeError(
        f"Invalid resolution '{res_str}'. Expected format: WIDTHxHEIGHT (e.g. 1920x1080)")


def validate_iterations(val_str: str):
    try:
        val = int(val_str)
        if val >= 1:
            return val
    except ValueError:
        pass
    raise argparse.ArgumentTypeError(
        f"Invalid iteration count '{val_str}'. Must be an integer >= 1.")


def parse_float(val):
    if val is None or val == 'N/A' or val == '':
        return None
    try:
        return float(val)
    except (ValueError, TypeError):
        return None


def parse_int(val):
    if val is None or val == 'N/A' or val == '':
        return None
    try:
        return int(float(val))
    except (ValueError, TypeError):
        return None


def calc_pooled_stats(samples):
    """Compute P50, P95, P99, mean, and population std dev matching C++ calc_stats."""
    if not samples:
        return None
    s = sorted(samples)
    n = len(s)

    def pct(p):
        if n == 1:
            return s[0]
        rank = p * (n - 1)
        lower = int(rank)
        upper = min(lower + 1, n - 1)
        weight = rank - lower
        return s[lower] * (1.0 - weight) + s[upper] * weight

    mean_v = sum(s) / n
    sq_diff = sum((v - mean_v) ** 2 for v in s)
    std_v = math.sqrt(sq_diff / n)
    return {
        'count': n,
        'p50': pct(0.50),
        'p95': pct(0.95),
        'p99': pct(0.99),
        'mean': mean_v,
        'std': std_v,
        'min': s[0],
        'max': s[-1],
        'outliers': sum(1 for v in s if std_v > 0.0 and v > mean_v + 3.0 * std_v),
    }


def run_launch_with_timeout(cmd, timeout_s, sigint_grace_s=5.0, sigterm_grace_s=3.0):
    """Run ros2 launch in its own process group; escalate SIGINT -> SIGTERM -> SIGKILL on timeout."""
    proc = subprocess.Popen(cmd, start_new_session=True)
    try:
        rc = proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        for sig, wait_s in (
            (signal.SIGINT, sigint_grace_s),
            (signal.SIGTERM, sigterm_grace_s),
        ):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(timeout=wait_s)
                break
            except subprocess.TimeoutExpired:
                continue
        else:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait()
        raise
    if rc != 0:
        raise subprocess.CalledProcessError(rc, cmd)


def load_raw_latency_csv(path, value_col, ok_col='gpu_op_ok'):
    """Fail-closed loader for raw per-frame CSV.

    Returns (total_rows, valid_samples, seqs, bad_layout, bad_gpu, bad_readback,
             pass_content, fail_content, skipped_content, readback_err_content, bad_seq, col_err).
    """
    if not path or not os.path.exists(path):
        return None, [], [], 0, 0, 0, 0, 0, 0, 0, 0, 'raw CSV file missing'
    required_cols = {
        'frame', 'seq', 'size_bytes', 'backend',
        'callback_latency_ms', 'device_op_ms',
        value_col, 'layout_ok', 'gpu_op_ok',
        'verification_readback_ok', 'content_status',
    }
    total_rows = 0
    valid_samples = []
    seqs = []
    bad_layout = 0
    bad_gpu = 0
    bad_readback = 0
    pass_content = 0
    fail_content = 0
    skipped_content = 0
    readback_err_content = 0
    bad_seq = 0
    try:
        with open(path, 'r', newline='') as f:
            reader = csv.DictReader(f)
            if not reader.fieldnames or not required_cols.issubset(set(reader.fieldnames)):
                missing = sorted(required_cols - set(reader.fieldnames or []))
                return None, [], [], 0, 0, 0, 0, 0, 0, 0, 0, f'missing raw CSV column(s): {missing}'
            for row in reader:
                total_rows += 1
                seq_val = parse_int(row.get('seq'))
                if seq_val is None or seq_val <= 0:
                    bad_seq += 1
                else:
                    seqs.append(seq_val)

                if (row.get('layout_ok') or '').strip() != '1':
                    bad_layout += 1

                if (row.get('gpu_op_ok') or '').strip() != '1':
                    bad_gpu += 1

                if (row.get('verification_readback_ok') or '').strip() != '1':
                    bad_readback += 1

                c_str = (row.get('content_status') or '').strip().upper()
                if c_str == 'PASS':
                    pass_content += 1
                elif c_str == 'SKIPPED':
                    skipped_content += 1
                elif c_str == 'READBACK_ERROR':
                    readback_err_content += 1
                else:
                    fail_content += 1

                if ok_col is not None and (row.get(ok_col) or '').strip() != '1':
                    continue
                val = parse_float(row.get(value_col))
                if val is not None:
                    valid_samples.append(val)
    except Exception as exc:
        return None, [], [], 0, 0, 0, 0, 0, 0, 0, 0, f'error reading raw CSV: {exc}'
    return (
        total_rows, valid_samples, seqs,
        bad_layout, bad_gpu, bad_readback,
        pass_content, fail_content, skipped_content, readback_err_content,
        bad_seq, None,
    )


def validate_iteration_subscriber(
    role_label, recv_frames, expected_msgs, mean_ms,
    dropped, dups, ooo, oor, failed_layout, failed_gpu, failed_readback, failed_verify,
    raw_path, ready_col, e2e_col=None,
    pub_failed_ops=None, pub_succ_measured=None, pub_final_seq=None,
    warmup_msgs=10, verification_mode='correctness',
):
    """Fail-closed validation of one subscriber's iteration results and publisher telemetry."""
    if verification_mode not in ('correctness', 'performance'):
        return f"invalid verification_mode '{verification_mode}'", [], []

    (
        total_raw, samples, seqs,
        bad_layout, bad_gpu, bad_readback,
        pass_content, fail_content, skipped_content, readback_err_content,
        bad_seq, col_err,
    ) = load_raw_latency_csv(raw_path, ready_col, 'gpu_op_ok')
    if col_err is not None:
        return f"{role_label} {col_err}", samples, []

    e2e_samples = []
    if e2e_col:
        _, e2e_samples, _, _, _, _, _, _, _, _, _, e2e_err = load_raw_latency_csv(
            raw_path, e2e_col, 'gpu_op_ok')
        if e2e_err is not None:
            return f"{role_label} Metric B {e2e_err}", samples, e2e_samples

    if recv_frames is None or recv_frames != expected_msgs or mean_ms is None:
        return (
            f"{role_label} incomplete (received={recv_frames}, expected={expected_msgs})",
            samples, e2e_samples,
        )
    if any(v is None for v in (dropped, dups, ooo, oor)):
        return (
            f"{role_label} missing sequence counter(s) in summary CSV",
            samples, e2e_samples,
        )
    if dropped != 0 or dups != 0 or ooo != 0 or oor != 0 or bad_seq != 0:
        return (
            f"{role_label} sequence error (dropped={dropped}, dup={dups}, ooo={ooo}, oor={oor}, bad_seq={bad_seq})",
            samples, e2e_samples,
        )
    if any(v is None for v in (failed_layout, failed_gpu, failed_readback, failed_verify)):
        return (
            f"{role_label} missing failure counter(s) in summary CSV",
            samples, e2e_samples,
        )
    if failed_layout != 0 or bad_layout != 0:
        return (
            f"{role_label} layout failure (summary={failed_layout}, raw={bad_layout})",
            samples, e2e_samples,
        )
    if failed_gpu != 0 or bad_gpu != 0:
        return (
            f"{role_label} GPU/buffer op failure (summary={failed_gpu}, raw={bad_gpu})",
            samples, e2e_samples,
        )
    if failed_readback != 0 or bad_readback != 0 or readback_err_content != 0:
        return (
            f"{role_label} verification readback error (summary={failed_readback}, raw_rb={bad_readback}, status_err={readback_err_content})",
            samples, e2e_samples,
        )
    if failed_verify != 0 or fail_content != 0:
        return (
            f"{role_label} content verification failed (summary={failed_verify}, raw_fail={fail_content})",
            samples, e2e_samples,
        )
    if verification_mode == 'correctness':
        if pass_content != expected_msgs or skipped_content != 0:
            return (
                f"{role_label} correctness mode requires all PASS (pass={pass_content}, skipped={skipped_content}, expected={expected_msgs})",
                samples, e2e_samples,
            )
    else:
        if skipped_content != expected_msgs or pass_content != 0:
            return (
                f"{role_label} performance mode requires all SKIPPED (skipped={skipped_content}, pass={pass_content}, expected={expected_msgs})",
                samples, e2e_samples,
            )
    if pub_failed_ops is None or pub_succ_measured is None or pub_final_seq is None:
        return (
            f"{role_label} missing publisher telemetry in summary CSV",
            samples, e2e_samples,
        )
    if pub_failed_ops != 0:
        return (
            f"{role_label} publisher failure (failed_pub_ops={pub_failed_ops})",
            samples, e2e_samples,
        )
    if pub_succ_measured != expected_msgs:
        return (
            f"{role_label} publisher measured count mismatch ({pub_succ_measured} != {expected_msgs})",
            samples, e2e_samples,
        )
    if total_raw is None or total_raw != expected_msgs or len(samples) != expected_msgs:
        return (
            f"{role_label} raw sample count mismatch (raw={total_raw}, valid={len(samples)}, expected={expected_msgs})",
            samples, e2e_samples,
        )
    if e2e_col and len(e2e_samples) != expected_msgs:
        return (
            f"{role_label} Metric B sample count mismatch (e2e={len(e2e_samples)}, expected={expected_msgs})",
            samples, e2e_samples,
        )
    expected_seqs = list(range(warmup_msgs + 1, warmup_msgs + expected_msgs + 1))
    if seqs != expected_seqs:
        return (
            f"{role_label} raw sequence mismatch (count={len(seqs)}, expected={warmup_msgs + 1}..{warmup_msgs + expected_msgs})",
            samples, e2e_samples,
        )
    if pub_final_seq != expected_seqs[-1]:
        return (
            f"{role_label} final sequence mismatch (pub_final={pub_final_seq}, expected={expected_seqs[-1]})",
            samples, e2e_samples,
        )
    return None, samples, e2e_samples


def append_raw_csv(src_path, dst_path, iteration, iteration_status):
    """Append raw per-frame CSV rows to dst_path with 'iteration' and 'iteration_status' columns."""
    if not src_path or not os.path.exists(src_path):
        return
    with open(src_path, 'r', newline='') as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            return
        fieldnames = ['iteration', 'iteration_status'] + [
            c for c in reader.fieldnames if c not in ('iteration', 'iteration_status')
        ]
        rows = list(reader)
    if not rows:
        return
    write_header = not os.path.exists(dst_path) or os.path.getsize(dst_path) == 0
    with open(dst_path, 'a', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()
        for r in rows:
            out = dict(r)
            out['iteration'] = str(iteration)
            out['iteration_status'] = iteration_status
            writer.writerow(out)


def compute_average_row(rows, header, kind, is_both):
    avg_row = {}
    for col in header:
        values = []
        is_numeric = True
        for r in rows:
            v = r.get(col, '')
            if v == 'N/A' or v == '' or 'x' in str(v).lower():
                is_numeric = False
                break
            try:
                values.append(float(v))
            except ValueError:
                is_numeric = False
                break

        if is_numeric and values:
            mean_v = sum(values) / len(values)
            if 'fps' in col or 'pct' in col or 'util' in col or 'pss' in col or 'mb' in col:
                avg_row[col] = f"{mean_v:.2f}"
            elif 'ms' in col:
                avg_row[col] = f"{mean_v:.3f}"
            elif 'frames' in col or 'count' in col or 'outliers' in col:
                avg_row[col] = f"{mean_v:.1f}"
            else:
                avg_row[col] = f"{mean_v:.2f}"
        else:
            sample_val = rows[0].get(col, 'N/A') if rows else 'N/A'
            if all(r.get(col) == sample_val for r in rows):
                avg_row[col] = sample_val
            else:
                avg_row[col] = 'N/A'

    return avg_row


def build_pooled_row(avg_row, header, kind, cu_stats, fb_stats, e2e_cu_stats):
    pooled_row = {col: 'N/A' for col in header}
    for col in ('backend', 'resolution', 'size_bytes', 'target_hz'):
        if col in avg_row:
            pooled_row[col] = avg_row[col]

    if kind == 'single':
        st = cu_stats if cu_stats is not None else fb_stats
        if st is not None:
            pooled_row['br_p50_latency_ms'] = f"{st['p50']:.3f}"
            pooled_row['br_p95_latency_ms'] = f"{st['p95']:.3f}"
            pooled_row['br_p99_latency_ms'] = f"{st['p99']:.3f}"
            pooled_row['br_mean_latency_ms'] = f"{st['mean']:.3f}"
            pooled_row['br_min_latency_ms'] = f"{st['min']:.3f}"
            pooled_row['br_max_latency_ms'] = f"{st['max']:.3f}"
            pooled_row['br_std_dev_ms'] = f"{st['std']:.3f}"
            pooled_row['br_outliers_3sigma_count'] = str(st['outliers'])
        if e2e_cu_stats is not None and 'e2e_br_mean_latency_ms' in header:
            pooled_row['e2e_br_p50_latency_ms'] = f"{e2e_cu_stats['p50']:.3f}"
            pooled_row['e2e_br_p95_latency_ms'] = f"{e2e_cu_stats['p95']:.3f}"
            pooled_row['e2e_br_p99_latency_ms'] = f"{e2e_cu_stats['p99']:.3f}"
            pooled_row['e2e_br_mean_latency_ms'] = f"{e2e_cu_stats['mean']:.3f}"
            pooled_row['e2e_br_min_latency_ms'] = f"{e2e_cu_stats['min']:.3f}"
            pooled_row['e2e_br_max_latency_ms'] = f"{e2e_cu_stats['max']:.3f}"
            pooled_row['e2e_br_std_dev_ms'] = f"{e2e_cu_stats['std']:.3f}"
            pooled_row['e2e_br_outliers_3sigma_count'] = str(e2e_cu_stats['outliers'])
        return pooled_row

    if cu_stats is not None:
        pooled_row['cuda_br_p50_ms'] = f"{cu_stats['p50']:.3f}"
        pooled_row['cuda_br_p95_ms'] = f"{cu_stats['p95']:.3f}"
        pooled_row['cuda_br_p99_ms'] = f"{cu_stats['p99']:.3f}"
        pooled_row['cuda_br_mean_ms'] = f"{cu_stats['mean']:.3f}"
        pooled_row['cuda_br_min_ms'] = f"{cu_stats['min']:.3f}"
        pooled_row['cuda_br_max_ms'] = f"{cu_stats['max']:.3f}"
        pooled_row['cuda_br_std_ms'] = f"{cu_stats['std']:.3f}"
        pooled_row['cuda_br_outliers'] = str(cu_stats['outliers'])

    if e2e_cu_stats is not None and 'cuda_e2e_br_mean_ms' in header:
        pooled_row['cuda_e2e_br_p50_ms'] = f"{e2e_cu_stats['p50']:.3f}"
        pooled_row['cuda_e2e_br_p95_ms'] = f"{e2e_cu_stats['p95']:.3f}"
        pooled_row['cuda_e2e_br_p99_ms'] = f"{e2e_cu_stats['p99']:.3f}"
        pooled_row['cuda_e2e_br_mean_ms'] = f"{e2e_cu_stats['mean']:.3f}"
        pooled_row['cuda_e2e_br_min_ms'] = f"{e2e_cu_stats['min']:.3f}"
        pooled_row['cuda_e2e_br_max_ms'] = f"{e2e_cu_stats['max']:.3f}"
        pooled_row['cuda_e2e_br_std_ms'] = f"{e2e_cu_stats['std']:.3f}"
        pooled_row['cuda_e2e_br_outliers'] = str(e2e_cu_stats['outliers'])

    if fb_stats is not None:
        pooled_row['fallback_p50_ms'] = f"{fb_stats['p50']:.3f}"
        pooled_row['fallback_p95_ms'] = f"{fb_stats['p95']:.3f}"
        pooled_row['fallback_p99_ms'] = f"{fb_stats['p99']:.3f}"
        pooled_row['fallback_mean_ms'] = f"{fb_stats['mean']:.3f}"
        pooled_row['fallback_min_ms'] = f"{fb_stats['min']:.3f}"
        pooled_row['fallback_max_ms'] = f"{fb_stats['max']:.3f}"
        pooled_row['fallback_std_ms'] = f"{fb_stats['std']:.3f}"
        pooled_row['fallback_outliers'] = str(fb_stats['outliers'])

    return pooled_row


def run_benchmark_type(cfg, width, height, rate, max_msgs, iterations, rmw_tag, verification_mode='correctness'):
    b_name = cfg['name']
    b_label = cfg['label']
    kind = cfg['kind']
    expect_cu = cfg['expect_cu']
    expect_fb = cfg['expect_fb']
    is_both = expect_cu and expect_fb
    verify_flag = 'true' if verification_mode == 'correctness' else 'false'

    rate_tag = f"{rate:g}".replace('.', 'p')
    stem = f"cuda_{b_name}_{width}x{height}_{rate_tag}hz_{max_msgs}msgs_{iterations}iter_{rmw_tag}"
    out_filename = f"{stem}.csv"
    out_path = Path.cwd() / out_filename

    raw_out_paths = {}
    if kind == 'single':
        raw_out_paths['single'] = Path.cwd() / f"{stem}_raw.csv"
    else:
        if expect_cu:
            raw_out_paths['cuda'] = Path.cwd() / f"{stem}_cuda_raw.csv"
        if expect_fb:
            raw_out_paths['fallback'] = Path.cwd() / f"{stem}_fallback_raw.csv"
    for rp in raw_out_paths.values():
        if rp.exists():
            rp.unlink()

    print("\n" + "#" * 90)
    print(f" BENCHMARK: {b_label} ({b_name})")
    print(f" Resolution: {width}x{height} | Rate: {rate:.1f} Hz | Max Msgs: {max_msgs} | Iterations: {iterations}")
    print(f" Output CSV: {out_path}")
    print("#" * 90)

    valid_rows = []
    excluded_iterations = []
    pooled_cu_samples = []
    pooled_fb_samples = []
    pooled_e2e_cu_samples = []
    header = None

    for it in range(1, iterations + 1):
        print(f"\n>>> [{b_name}] Iteration {it}/{iterations}...")
        with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}.csv', delete=False) as f:
            tmp_path = f.name

        single_lat_path = ''
        cu_lat_path = ''
        fb_lat_path = ''
        if kind == 'single':
            with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}_raw.csv', delete=False) as f:
                single_lat_path = f.name
        else:
            if expect_cu:
                with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}_cu_raw.csv', delete=False) as f:
                    cu_lat_path = f.name
            if expect_fb:
                with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}_fb_raw.csv', delete=False) as f:
                    fb_lat_path = f.name

        cmd = [
            'ros2', 'launch', 'cuda_bb_benchmark', cfg['launch'],
            f'width:={width}',
            f'height:={height}',
            f'rate:={rate:.1f}',
            f'max_msgs:={max_msgs}',
            f'csv_path:={tmp_path}',
            f'verify_content:={verify_flag}',
        ]
        if cfg['mode_arg'] is not None:
            mode_key, mode_val = cfg['mode_arg']
            cmd.append(f'{mode_key}:={mode_val}')
        if single_lat_path:
            cmd.append(f'latency_csv_path:={single_lat_path}')
        if cu_lat_path:
            cmd.append(f'cuda_latency_csv_path:={cu_lat_path}')
        if fb_lat_path:
            cmd.append(f'fallback_latency_csv_path:={fb_lat_path}')

        iter_status = 'FAILED: unknown'
        iter_timeout = max(60.0, (max_msgs / max(0.1, rate)) * 3.0 + 30.0)
        try:
            run_launch_with_timeout(cmd, iter_timeout)

            if not os.path.exists(tmp_path):
                iter_status = 'FAILED: summary CSV missing'
                excluded_iterations.append((it, 'summary CSV missing'))
                continue

            with open(tmp_path, 'r', newline='') as f:
                reader = csv.DictReader(f)
                header = reader.fieldnames
                iter_rows = list(reader)

            if not iter_rows:
                iter_status = 'FAILED: summary CSV empty'
                excluded_iterations.append((it, 'summary CSV empty'))
                continue

            row = dict(iter_rows[-1])
            row['iteration'] = str(it)

            excl_reason = None
            iter_cu_samples = []
            iter_fb_samples = []
            iter_e2e_cu_samples = []

            if kind == 'single':
                role_label = 'CUDA subscriber' if expect_cu else 'CPU-Staged subscriber'
                excl_reason, samples, iter_e2e_cu_samples = validate_iteration_subscriber(
                    role_label=role_label,
                    recv_frames=parse_int(row.get('total_received_frames')),
                    expected_msgs=max_msgs,
                    mean_ms=parse_float(row.get('br_mean_latency_ms')),
                    dropped=parse_int(row.get('dropped_frames')),
                    dups=parse_int(row.get('duplicate_frames')),
                    ooo=parse_int(row.get('out_of_order_frames')),
                    oor=parse_int(row.get('out_of_range_frames')),
                    failed_layout=parse_int(row.get('failed_layout_count')),
                    failed_gpu=parse_int(row.get('failed_gpu_ops_count')),
                    failed_readback=parse_int(row.get('failed_verify_readback_count')),
                    failed_verify=parse_int(row.get('failed_content_verify_count')),
                    raw_path=single_lat_path,
                    ready_col='gpu_ready_latency_ms',
                    e2e_col='e2e_gpu_ready_latency_ms',
                    pub_failed_ops=parse_int(row.get('pub_failed_ops_count')),
                    pub_succ_measured=parse_int(row.get('pub_successful_measured')),
                    pub_final_seq=parse_int(row.get('pub_final_seq')),
                    verification_mode=verification_mode,
                )
                if excl_reason is None:
                    if expect_cu:
                        iter_cu_samples = samples
                    else:
                        iter_fb_samples = samples
            else:
                pub_failed_ops = parse_int(row.get('pub_failed_ops_count'))
                pub_succ_measured = parse_int(row.get('pub_successful_measured'))
                pub_final_seq = parse_int(row.get('pub_final_seq'))
                if expect_cu:
                    excl_reason, iter_cu_samples, iter_e2e_cu_samples = validate_iteration_subscriber(
                        role_label='CUDA subscriber',
                        recv_frames=parse_int(row.get('cuda_received_frames')),
                        expected_msgs=max_msgs,
                        mean_ms=parse_float(row.get('cuda_br_mean_ms')),
                        dropped=parse_int(row.get('cuda_dropped_frames')),
                        dups=parse_int(row.get('cuda_duplicates')),
                        ooo=parse_int(row.get('cuda_out_of_order')),
                        oor=parse_int(row.get('cuda_out_of_range')),
                        failed_layout=parse_int(row.get('cuda_failed_layout')),
                        failed_gpu=parse_int(row.get('cuda_failed_gpu_ops')),
                        failed_readback=parse_int(row.get('cuda_failed_readback')),
                        failed_verify=parse_int(row.get('cuda_failed_verify')),
                        raw_path=cu_lat_path,
                        ready_col='gpu_ready_latency_ms',
                        e2e_col='e2e_gpu_ready_latency_ms',
                        pub_failed_ops=pub_failed_ops,
                        pub_succ_measured=pub_succ_measured,
                        pub_final_seq=pub_final_seq,
                        verification_mode=verification_mode,
                    )

                if excl_reason is None and expect_fb:
                    excl_reason, iter_fb_samples, _ = validate_iteration_subscriber(
                        role_label='CPU fallback subscriber',
                        recv_frames=parse_int(row.get('fallback_received_frames')),
                        expected_msgs=max_msgs,
                        mean_ms=parse_float(row.get('fallback_mean_ms')),
                        dropped=parse_int(row.get('fallback_dropped_frames')),
                        dups=parse_int(row.get('fallback_duplicates')),
                        ooo=parse_int(row.get('fallback_out_of_order')),
                        oor=parse_int(row.get('fallback_out_of_range')),
                        failed_layout=parse_int(row.get('fallback_failed_layout')),
                        failed_gpu=parse_int(row.get('fallback_failed_gpu_ops')),
                        failed_readback=parse_int(row.get('fallback_failed_readback')),
                        failed_verify=parse_int(row.get('fallback_failed_verify')),
                        raw_path=fb_lat_path,
                        ready_col='host_ready_latency_ms',
                        e2e_col=None,
                        pub_failed_ops=pub_failed_ops,
                        pub_succ_measured=pub_succ_measured,
                        pub_final_seq=pub_final_seq,
                        verification_mode=verification_mode,
                    )

            if excl_reason is not None:
                iter_status = f'FAILED: {excl_reason}'
                print(f"Excluding Iteration {it}: {excl_reason}")
                excluded_iterations.append((it, excl_reason))
                continue

            iter_status = 'VALID'
            valid_rows.append(row)
            pooled_cu_samples.extend(iter_cu_samples)
            pooled_fb_samples.extend(iter_fb_samples)
            pooled_e2e_cu_samples.extend(iter_e2e_cu_samples)

        except subprocess.TimeoutExpired:
            reason = f"launch timed out after {iter_timeout:.0f}s (process group killed)"
            iter_status = f'FAILED: {reason}'
            print(f"Error during [{b_name}] iteration {it}: {reason}")
            excluded_iterations.append((it, reason))
        except subprocess.CalledProcessError as err:
            reason = f"launch exited with status {err.returncode}"
            iter_status = f'FAILED: {reason}'
            print(f"Error during [{b_name}] iteration {it}: {err}")
            excluded_iterations.append((it, reason))
        finally:
            if kind == 'single':
                append_raw_csv(single_lat_path, raw_out_paths['single'], it, iter_status)
            else:
                if expect_cu:
                    append_raw_csv(cu_lat_path, raw_out_paths['cuda'], it, iter_status)
                if expect_fb:
                    append_raw_csv(fb_lat_path, raw_out_paths['fallback'], it, iter_status)
            for p in (tmp_path, single_lat_path, cu_lat_path, fb_lat_path):
                if p and os.path.exists(p):
                    os.unlink(p)

        if it < iterations:
            time.sleep(1.0)

    if not valid_rows or not header:
        print(f"ERROR: [{b_name}] produced no valid iterations.")
        return {
            'name': b_name,
            'label': b_label,
            'ok': False,
            'csv_path': None,
            'raw_csv_paths': [str(p) for p in raw_out_paths.values() if p.exists()],
            'valid_count': 0,
            'excluded': excluded_iterations,
            'cu_stats': None,
            'fb_stats': None,
            'e2e_cu_stats': None,
        }

    cu_stats = calc_pooled_stats(pooled_cu_samples) if expect_cu else None
    fb_stats = calc_pooled_stats(pooled_fb_samples) if expect_fb else None
    e2e_cu_stats = calc_pooled_stats(pooled_e2e_cu_samples) if pooled_e2e_cu_samples else None

    avg_row = compute_average_row(valid_rows, header, kind, is_both)
    avg_row['iteration'] = 'AVERAGE_PER_RUN'

    pooled_row = build_pooled_row(avg_row, header, kind, cu_stats, fb_stats, e2e_cu_stats)
    pooled_row['iteration'] = 'POOLED_RESULTS'

    full_header = ['iteration'] + [h for h in header if h != 'iteration']
    with open(out_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=full_header)
        writer.writeheader()
        for r in valid_rows:
            writer.writerow({k: r.get(k, '') for k in full_header})
        writer.writerow({k: avg_row.get(k, '') for k in full_header})
        writer.writerow({k: pooled_row.get(k, '') for k in full_header})

    suite_ok = (len(valid_rows) == iterations and len(excluded_iterations) == 0)
    print(f"\n[{b_name}] Summary saved to: {out_path}")
    return {
        'name': b_name,
        'label': b_label,
        'ok': suite_ok,
        'csv_path': str(out_path),
        'raw_csv_paths': [str(p) for p in raw_out_paths.values()],
        'valid_count': len(valid_rows),
        'excluded': excluded_iterations,
        'cu_stats': cu_stats,
        'fb_stats': fb_stats,
        'e2e_cu_stats': e2e_cu_stats,
        'is_both': is_both,
    }


def main():
    parser = argparse.ArgumentParser(
        description="Run all 4 CUDA benchmark types and save uniquely named summary CSVs in CWD."
    )
    parser.add_argument(
        '--max-msgs', '--max_msgs', dest='max_msgs', type=int, default=300,
        help="Number of benchmark messages per iteration (default: 300)"
    )
    parser.add_argument(
        '--rate', type=float, default=30.0,
        help="Publishing rate in Hz (default: 30.0)"
    )
    parser.add_argument(
        '--resolution', type=parse_resolution, default='1920x1080',
        help="Image resolution WxH (default: 1920x1080)"
    )
    parser.add_argument(
        '-i', '--iterations', '--num-iterations', dest='iterations',
        type=validate_iterations, default=5,
        help="Number of iterations per benchmark type (default: 5)"
    )
    parser.add_argument(
        '--verification-mode', dest='verification_mode',
        choices=['correctness', 'performance'], default='correctness',
        help="Verification mode: 'correctness' (verify_content=true, requires PASS) or 'performance' (verify_content=false, requires SKIPPED)"
    )

    args = parser.parse_args()
    rmw_tag = get_rmw_short_name()
    if args.max_msgs <= 0:
        args.max_msgs = 300
    width, height = args.resolution

    print("=" * 90)
    print(" CUDA BENCHMARK SUITE")
    print(f" Resolution: {width}x{height} | Rate: {args.rate:.1f} Hz | Max Msgs: {args.max_msgs} | Iterations: {args.iterations} | RMW: {rmw_tag} | Mode: {args.verification_mode}")
    if rmw_tag == 'fastrtps':
        print(" Fast DDS Transport: Default built-in transports (native SHM + UDPv4 enabled by default; distinct from CUDA IPC buffer backend)")
    print(f" Output Directory: {Path.cwd()}")
    print("=" * 90)

    results = []
    for cfg in BENCHMARK_TYPES:
        res = run_benchmark_type(
            cfg, width, height, args.rate, args.max_msgs, args.iterations, rmw_tag, args.verification_mode)
        results.append(res)
        time.sleep(1.0)

    print("\n" + "=" * 90)
    print(" CUDA BENCHMARK SUITE SUMMARY (POOLED RESULTS, BR = Buffer-Ready)")
    print(" Endpoints: CUDA = GPU-Ready Latency | CPU-Staged = GPU-Ready (after H2D) | Parallel CPU = Host-Side Completion")
    print("=" * 90)
    any_failed = False
    for res in results:
        if not res['ok']:
            any_failed = True
            print(f" [FAILED] [{res['valid_count']}/{args.iterations} runs] {res['label']} | Excluded: {res['excluded']}")
            if res.get('csv_path'):
                print(f"   CSV  : {res['csv_path']}")
            if res.get('raw_csv_paths'):
                print(f"   Raw  : {', '.join(res['raw_csv_paths'])}")
            continue
        parts = []
        if res['cu_stats'] is not None:
            s = res['cu_stats']
            parts.append(
                f"CUDA Pub-to-GPU-Ready [Metric A](n={s['count']}): P50={s['p50']:.3f} P95={s['p95']:.3f} "
                f"P99={s['p99']:.3f} Mean={s['mean']:.3f} Std={s['std']:.3f} ms Outliers={s['outliers']}"
            )
        if res['fb_stats'] is not None:
            s = res['fb_stats']
            fb_label = "Host-Ready" if res.get('is_both') else "CPU-Staged Pub-to-GPU-Ready [Metric A]"
            parts.append(
                f"{fb_label}(n={s['count']}): P50={s['p50']:.3f} P95={s['p95']:.3f} "
                f"P99={s['p99']:.3f} Mean={s['mean']:.3f} Std={s['std']:.3f} ms Outliers={s['outliers']}"
            )
        if res.get('e2e_cu_stats') is not None:
            s = res['e2e_cu_stats']
            parts.append(
                f"End-to-End GPU-Ready [Metric B](n={s['count']}): P50={s['p50']:.3f} P95={s['p95']:.3f} "
                f"P99={s['p99']:.3f} Mean={s['mean']:.3f} Std={s['std']:.3f} ms Outliers={s['outliers']}"
            )
        print(f" [{res['valid_count']}/{args.iterations} runs] {res['label']}")
        if res['excluded']:
            excl_str = '; '.join(f"iter {it}: {reason}" for it, reason in res['excluded'])
            print(f"   Excl : {excl_str}")
        print(f"   Stats: {' | '.join(parts)}")
        print(f"   CSV  : {res['csv_path']}")
        if res.get('raw_csv_paths'):
            print(f"   Raw  : {', '.join(res['raw_csv_paths'])}")
    print("=" * 90 + "\n")

    if any_failed:
        sys.exit(1)


if __name__ == '__main__':
    main()
