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
Run the full SHMEM benchmark suite across all 4 transport configurations:
  1. cpu_to_cpu            (standalone CPU -> CPU)
  2. shmem_to_shmem        (standalone SHMEM -> SHMEM)
  3. shmem_to_cpu          (standalone SHMEM -> CPU fallback)
  4. shmem_to_cpu_and_shmem (parallel SHMEM -> CPU + SHMEM)

Each benchmark runs for the configured number of iterations and saves a unique
summary CSV (including per-iteration rows, AVERAGE_PER_RUN, and POOLED_RESULTS)
in the current working directory.
"""

import argparse
import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time


BENCHMARK_TYPES = [
    {
        'name': 'cpu_to_cpu',
        'label': 'CPU -> CPU (Standalone over RMW; SHMEM disabled)',
        'launch': 'shmem_or_wire_pub_sub.launch.py',
        'kind': 'single',
        'mode_arg': ('mode', 'wire'),
        'expect_shm': False,
        'expect_fb': True,
    },
    {
        'name': 'shmem_to_shmem',
        'label': 'SHMEM -> SHMEM (Descriptor-Based Shared Allocation)',
        'launch': 'shmem_or_wire_pub_sub.launch.py',
        'kind': 'single',
        'mode_arg': ('mode', 'shared'),
        'expect_shm': True,
        'expect_fb': False,
    },
    {
        'name': 'shmem_to_cpu_and_shmem',
        'label': 'SHMEM -> SHMEM + CPU (Parallel)',
        'launch': 'shmem_fallback_two_subs.launch.py',
        'kind': 'two_subs',
        'mode_arg': ('sub_mode', 'both'),
        'expect_shm': True,
        'expect_fb': True,
    },
    {
        'name': 'composable_cpu_to_cpu',
        'label': 'Composable Intra-Process (rclcpp unique_ptr, SHMEM disabled)',
        'launch': 'shmem_composable_pub_sub.launch.py',
        'kind': 'single',
        'mode_arg': None,
        'expect_shm': False,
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


def load_raw_latency_csv(path, value_col='callback_latency_ms', ok_col=None):
    """Load raw per-frame latency CSV and return (total_rows, samples, seqs, bad_access, bad_content)."""
    if not path or not os.path.exists(path):
        return None, [], [], 0, 0
    total_rows = 0
    samples = []
    seqs = []
    bad_access = 0
    bad_content = 0
    try:
        with open(path, 'r', newline='') as f:
            reader = csv.DictReader(f)
            for row in reader:
                total_rows += 1
                seq_val = parse_int(row.get('seq'))
                if seq_val is not None:
                    seqs.append(seq_val)
                if row.get('data_access_ok', '1').strip() != '1':
                    bad_access += 1
                if row.get('content_valid', '1').strip() != '1':
                    bad_content += 1
                if ok_col is not None and row.get(ok_col, '').strip() != '1':
                    continue
                val = parse_float(row.get(value_col))
                if val is not None:
                    samples.append(val)
    except Exception:
        return None, [], [], 0, 0
    return total_rows, samples, seqs, bad_access, bad_content


def validate_iteration_subscriber(
    role_label, recv_frames, expected_msgs, mean_ms,
    dropped, dups, oor, failed_access, failed_verify, raw_path,
):
    """Strictly validate one subscriber's iteration results against expected_msgs."""
    total_raw, samples, seqs, bad_access, bad_content = load_raw_latency_csv(
        raw_path, 'callback_latency_ms', ok_col=None)
    if recv_frames is None or recv_frames != expected_msgs or mean_ms is None:
        return (
            f"{role_label} incomplete (received={recv_frames}, expected={expected_msgs})",
            samples,
        )
    if (dropped or 0) != 0 or (dups or 0) != 0 or (oor or 0) != 0:
        return (
            f"{role_label} sequence error (dropped={dropped}, dup={dups}, out_of_range={oor})",
            samples,
        )
    if (failed_access or 0) != 0 or (failed_verify or 0) != 0 or bad_access != 0 or bad_content != 0:
        return (
            f"{role_label} validation failure (data_access={failed_access}/{bad_access}, content={failed_verify}/{bad_content})",
            samples,
        )
    if total_raw is None or total_raw != expected_msgs or len(samples) != expected_msgs:
        return (
            f"{role_label} raw sample count mismatch (raw={total_raw}, valid={len(samples)}, expected={expected_msgs})",
            samples,
        )
    if len(seqs) != expected_msgs or len(set(seqs)) != expected_msgs or (max(seqs) - min(seqs) + 1) != expected_msgs:
        return (
            f"{role_label} raw sequence range invalid (unique={len(set(seqs))}, expected={expected_msgs})",
            samples,
        )
    return None, samples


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


def build_pooled_row(avg_row, header, kind, shm_stats, fb_stats, is_both):
    pooled_row = {col: 'N/A' for col in header}
    for col in ('backend', 'resolution', 'size_bytes', 'target_hz'):
        if col in avg_row:
            pooled_row[col] = avg_row[col]

    if kind == 'single':
        st = shm_stats if shm_stats is not None else fb_stats
        if st is not None:
            pooled_row['p50_latency_ms'] = f"{st['p50']:.3f}"
            pooled_row['p95_latency_ms'] = f"{st['p95']:.3f}"
            pooled_row['p99_latency_ms'] = f"{st['p99']:.3f}"
            pooled_row['mean_latency_ms'] = f"{st['mean']:.3f}"
            pooled_row['min_latency_ms'] = f"{st['min']:.3f}"
            pooled_row['max_latency_ms'] = f"{st['max']:.3f}"
            pooled_row['std_dev_ms'] = f"{st['std']:.3f}"
            pooled_row['outliers_3sigma_count'] = str(st['outliers'])
        return pooled_row

    if shm_stats is not None:
        pooled_row['shmem_p50_ms'] = f"{shm_stats['p50']:.3f}"
        pooled_row['shmem_p95_ms'] = f"{shm_stats['p95']:.3f}"
        pooled_row['shmem_p99_ms'] = f"{shm_stats['p99']:.3f}"
        pooled_row['shmem_mean_ms'] = f"{shm_stats['mean']:.3f}"
        pooled_row['shmem_min_ms'] = f"{shm_stats['min']:.3f}"
        pooled_row['shmem_max_ms'] = f"{shm_stats['max']:.3f}"
        pooled_row['shmem_std_ms'] = f"{shm_stats['std']:.3f}"
        pooled_row['shmem_outliers'] = str(shm_stats['outliers'])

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


def run_benchmark_type(cfg, width, height, rate, max_msgs, iterations, rmw_tag):
    b_name = cfg['name']
    b_label = cfg['label']
    kind = cfg['kind']
    expect_shm = cfg['expect_shm']
    expect_fb = cfg['expect_fb']
    is_both = expect_shm and expect_fb

    rate_tag = f"{rate:g}".replace('.', 'p')
    stem = f"shmem_{b_name}_{width}x{height}_{rate_tag}hz_{max_msgs}msgs_{iterations}iter_{rmw_tag}"
    out_filename = f"{stem}.csv"
    out_path = Path.cwd() / out_filename

    raw_out_paths = {}
    if kind == 'single':
        raw_out_paths['single'] = Path.cwd() / f"{stem}_raw.csv"
    else:
        if expect_shm:
            raw_out_paths['shmem'] = Path.cwd() / f"{stem}_shmem_raw.csv"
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
    pooled_shm_samples = []
    pooled_fb_samples = []
    header = None

    for it in range(1, iterations + 1):
        print(f"\n>>> [{b_name}] Iteration {it}/{iterations}...")
        with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}.csv', delete=False) as f:
            tmp_path = f.name

        single_lat_path = ''
        shm_lat_path = ''
        fb_lat_path = ''
        if kind == 'single':
            with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}_raw.csv', delete=False) as f:
                single_lat_path = f.name
        else:
            if expect_shm:
                with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}_shm_raw.csv', delete=False) as f:
                    shm_lat_path = f.name
            if expect_fb:
                with tempfile.NamedTemporaryFile(suffix=f'_{b_name}_it_{it}_fb_raw.csv', delete=False) as f:
                    fb_lat_path = f.name

        cmd = [
            'ros2', 'launch', 'shmem_bb_benchmark', cfg['launch'],
            f'width:={width}',
            f'height:={height}',
            f'rate:={rate:.1f}',
            f'max_msgs:={max_msgs}',
            f'csv_path:={tmp_path}',
        ]
        if cfg['mode_arg'] is not None:
            mode_key, mode_val = cfg['mode_arg']
            cmd.append(f'{mode_key}:={mode_val}')
        if single_lat_path:
            cmd.append(f'latency_csv_path:={single_lat_path}')
        if shm_lat_path:
            cmd.append(f'shmem_latency_csv_path:={shm_lat_path}')
        if fb_lat_path:
            cmd.append(f'fallback_latency_csv_path:={fb_lat_path}')

        iter_status = 'FAILED: unknown'
        iter_timeout = max(60.0, (max_msgs / max(0.1, rate)) * 3.0 + 30.0)
        try:
            subprocess.run(cmd, check=True, timeout=iter_timeout)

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
            iter_shm_samples = []
            iter_fb_samples = []

            if kind == 'single':
                role_label = 'SHMEM subscriber' if expect_shm else 'Subscriber'
                excl_reason, samples = validate_iteration_subscriber(
                    role_label=role_label,
                    recv_frames=parse_int(row.get('total_received_frames')),
                    expected_msgs=max_msgs,
                    mean_ms=parse_float(row.get('mean_latency_ms')),
                    dropped=parse_int(row.get('dropped_frames')),
                    dups=parse_int(row.get('duplicate_frames')),
                    oor=parse_int(row.get('out_of_range_frames')),
                    failed_access=parse_int(row.get('failed_data_access_count')),
                    failed_verify=parse_int(row.get('failed_content_verify_count')),
                    raw_path=single_lat_path,
                )
                if excl_reason is None:
                    if expect_shm:
                        iter_shm_samples = samples
                    else:
                        iter_fb_samples = samples
            else:
                if expect_shm:
                    excl_reason, iter_shm_samples = validate_iteration_subscriber(
                        role_label='SHMEM subscriber',
                        recv_frames=parse_int(row.get('shmem_received_frames')),
                        expected_msgs=max_msgs,
                        mean_ms=parse_float(row.get('shmem_mean_ms')),
                        dropped=parse_int(row.get('shmem_dropped_frames')),
                        dups=parse_int(row.get('shmem_duplicates')),
                        oor=parse_int(row.get('shmem_out_of_range')),
                        failed_access=parse_int(row.get('shmem_failed_access')),
                        failed_verify=parse_int(row.get('shmem_failed_verify')),
                        raw_path=shm_lat_path,
                    )

                if excl_reason is None and expect_fb:
                    excl_reason, iter_fb_samples = validate_iteration_subscriber(
                        role_label='CPU fallback subscriber',
                        recv_frames=parse_int(row.get('fallback_received_frames')),
                        expected_msgs=max_msgs,
                        mean_ms=parse_float(row.get('fallback_mean_ms')),
                        dropped=parse_int(row.get('fallback_dropped_frames')),
                        dups=parse_int(row.get('fallback_duplicates')),
                        oor=parse_int(row.get('fallback_out_of_range')),
                        failed_access=parse_int(row.get('fallback_failed_access')),
                        failed_verify=parse_int(row.get('fallback_failed_verify')),
                        raw_path=fb_lat_path,
                    )

            if excl_reason is not None:
                iter_status = f'FAILED: {excl_reason}'
                print(f"Excluding Iteration {it}: {excl_reason}")
                excluded_iterations.append((it, excl_reason))
                continue

            iter_status = 'VALID'
            valid_rows.append(row)
            pooled_shm_samples.extend(iter_shm_samples)
            pooled_fb_samples.extend(iter_fb_samples)

        except subprocess.TimeoutExpired:
            reason = f"launch timed out after {iter_timeout:.0f}s"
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
                if expect_shm:
                    append_raw_csv(shm_lat_path, raw_out_paths['shmem'], it, iter_status)
                if expect_fb:
                    append_raw_csv(fb_lat_path, raw_out_paths['fallback'], it, iter_status)
            for p in (tmp_path, single_lat_path, shm_lat_path, fb_lat_path):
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
            'shm_stats': None,
            'fb_stats': None,
        }

    shm_stats = calc_pooled_stats(pooled_shm_samples) if expect_shm else None
    fb_stats = calc_pooled_stats(pooled_fb_samples) if expect_fb else None

    avg_row = compute_average_row(valid_rows, header, kind, is_both)
    avg_row['iteration'] = 'AVERAGE_PER_RUN'

    pooled_row = build_pooled_row(avg_row, header, kind, shm_stats, fb_stats, is_both)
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
        'shm_stats': shm_stats,
        'fb_stats': fb_stats,
        'is_both': is_both,
    }


def main():
    parser = argparse.ArgumentParser(
        description="Run all 4 SHMEM benchmark types and save uniquely named summary CSVs in CWD."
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

    args = parser.parse_args()
    rmw_tag = get_rmw_short_name()
    if args.max_msgs <= 0:
        args.max_msgs = 300
    width, height = args.resolution

    print("=" * 90)
    print(" SHMEM BENCHMARK SUITE")
    print(f" Resolution: {width}x{height} | Rate: {args.rate:.1f} Hz | Max Msgs: {args.max_msgs} | Iterations: {args.iterations} | RMW: {rmw_tag}")
    if rmw_tag == 'fastrtps':
        print(" Fast DDS Transport: Default built-in transports (native SHM + UDPv4 enabled by default; distinct from SHMEM buffer backend)")
    print(f" Output Directory: {Path.cwd()}")
    print("=" * 90)

    results = []
    for cfg in BENCHMARK_TYPES:
        res = run_benchmark_type(
            cfg, width, height, args.rate, args.max_msgs, args.iterations, rmw_tag)
        results.append(res)
        time.sleep(1.0)

    print("\n" + "=" * 90)
    print(" SHMEM BENCHMARK SUITE SUMMARY (POOLED RESULTS)")
    print(" Endpoint: Callback-Entry Latency (t_cb_entry - t_pub)")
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
        if res['shm_stats'] is not None:
            s = res['shm_stats']
            parts.append(
                f"SHMEM(n={s['count']}): P50={s['p50']:.3f} P95={s['p95']:.3f} "
                f"P99={s['p99']:.3f} Mean={s['mean']:.3f} Std={s['std']:.3f} ms"
            )
        if res['fb_stats'] is not None:
            s = res['fb_stats']
            parts.append(
                f"CPU(n={s['count']}): P50={s['p50']:.3f} P95={s['p95']:.3f} "
                f"P99={s['p99']:.3f} Mean={s['mean']:.3f} Std={s['std']:.3f} Outliers={s['outliers']} ms"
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
