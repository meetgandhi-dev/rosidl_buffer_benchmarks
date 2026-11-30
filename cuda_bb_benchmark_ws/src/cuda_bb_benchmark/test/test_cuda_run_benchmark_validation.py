import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

SCRIPT_PATH = Path(__file__).resolve().parents[1] / 'scripts' / 'run_benchmark.py'
SPEC = importlib.util.spec_from_file_location('cuda_run_benchmark', SCRIPT_PATH)
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)


def _write_raw_csv(path, rows, ready_col='gpu_ready_latency_ms', e2e_col='e2e_gpu_ready_latency_ms', cols=None):
    fieldnames = cols or [
        'frame', 'seq', 'size_bytes', 'backend',
        'callback_latency_ms', 'device_op_ms',
        ready_col, e2e_col,
        'layout_ok', 'gpu_op_ok', 'verification_readback_ok', 'content_status',
    ]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in rows:
            w.writerow(r)


def _make_rows(count, ready_col='gpu_ready_latency_ms', e2e_col='e2e_gpu_ready_latency_ms',
               backend='cuda', content_status='PASS'):
    return [
        {
            'frame': i + 1,
            'seq': 11 + i,
            'size_bytes': 6220800,
            'backend': backend,
            'callback_latency_ms': '0.500',
            'device_op_ms': '0.200',
            ready_col: f'{1.0 + (i % 5) * 0.1:.3f}',
            e2e_col: f'{2.0 + (i % 5) * 0.1:.3f}',
            'layout_ok': '1',
            'gpu_op_ok': '1',
            'verification_readback_ok': '1',
            'content_status': content_status,
        }
        for i in range(count)
    ]


class TestCudaRunBenchmarkValidation(unittest.TestCase):
    def test_correctness_and_performance_modes(self):
        with tempfile.TemporaryDirectory() as td:
            pass_csv = Path(td) / 'pass.csv'
            skip_csv = Path(td) / 'skip.csv'
            _write_raw_csv(pass_csv, _make_rows(300, content_status='PASS'))
            _write_raw_csv(skip_csv, _make_rows(300, content_status='SKIPPED'))

            # Correctness mode accepts PASS, rejects SKIPPED
            err, samples, e2e = MOD.validate_iteration_subscriber(
                'CUDA subscriber', 300, 300, 1.2, 0, 0, 0, 0, 0, 0, 0, 0,
                str(pass_csv), 'gpu_ready_latency_ms', 'e2e_gpu_ready_latency_ms',
                pub_failed_ops=0, pub_succ_measured=300, pub_final_seq=310,
                verification_mode='correctness',
            )
            self.assertIsNone(err)
            self.assertEqual(len(samples), 300)
            self.assertEqual(len(e2e), 300)

            err, _, _ = MOD.validate_iteration_subscriber(
                'CUDA subscriber', 300, 300, 1.2, 0, 0, 0, 0, 0, 0, 0, 0,
                str(skip_csv), 'gpu_ready_latency_ms', 'e2e_gpu_ready_latency_ms',
                pub_failed_ops=0, pub_succ_measured=300, pub_final_seq=310,
                verification_mode='correctness',
            )
            self.assertIsNotNone(err)
            self.assertIn('requires all PASS', err)

            # Performance mode accepts SKIPPED, rejects PASS
            err, samples, _ = MOD.validate_iteration_subscriber(
                'CUDA subscriber', 300, 300, 1.2, 0, 0, 0, 0, 0, 0, 0, 0,
                str(skip_csv), 'gpu_ready_latency_ms', 'e2e_gpu_ready_latency_ms',
                pub_failed_ops=0, pub_succ_measured=300, pub_final_seq=310,
                verification_mode='performance',
            )
            self.assertIsNone(err)
            self.assertEqual(len(samples), 300)

            err, _, _ = MOD.validate_iteration_subscriber(
                'CUDA subscriber', 300, 300, 1.2, 0, 0, 0, 0, 0, 0, 0, 0,
                str(pass_csv), 'gpu_ready_latency_ms', 'e2e_gpu_ready_latency_ms',
                pub_failed_ops=0, pub_succ_measured=300, pub_final_seq=310,
                verification_mode='performance',
            )
            self.assertIsNotNone(err)
            self.assertIn('requires all SKIPPED', err)

    def test_all_four_statuses_and_malformed_csv_fields(self):
        with tempfile.TemporaryDirectory() as td:
            raw_path = Path(td) / 'raw.csv'
            retained = Path(td) / 'retained_raw.csv'

            # FAIL content status rejected in both modes
            rows = _make_rows(10, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms', 'cpu', 'PASS')
            rows[3]['content_status'] = 'FAIL'
            _write_raw_csv(raw_path, rows, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms')
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 10, 10, 1.0, 0, 0, 0, 0, 0, 0, 0, 0,
                str(raw_path), 'host_ready_latency_ms', None, 0, 10, 20, 10, 'correctness')
            self.assertIsNotNone(err)
            self.assertIn('content verification failed', err)

            # READBACK_ERROR rejected even in performance mode
            rows = _make_rows(10, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms', 'cpu', 'SKIPPED')
            rows[2]['verification_readback_ok'] = '0'
            rows[2]['content_status'] = 'READBACK_ERROR'
            _write_raw_csv(raw_path, rows, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms')
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 10, 10, 1.0, 0, 0, 0, 0, 0, 0, 0, 0,
                str(raw_path), 'host_ready_latency_ms', None, 0, 10, 20, 10, 'performance')
            self.assertIsNotNone(err)
            self.assertIn('readback error', err)

            # Layout failure rejected
            rows = _make_rows(10, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms', 'cpu', 'SKIPPED')
            rows[0]['layout_ok'] = '0'
            _write_raw_csv(raw_path, rows, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms')
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 10, 10, 1.0, 0, 0, 0, 0, 0, 0, 0, 0,
                str(raw_path), 'host_ready_latency_ms', None, 0, 10, 20, 10, 'performance')
            self.assertIsNotNone(err)
            self.assertIn('layout failure', err)

            # Malformed / empty seq rejected
            rows = _make_rows(10, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms', 'cpu', 'PASS')
            rows[1]['seq'] = ''
            _write_raw_csv(raw_path, rows, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms')
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 10, 10, 1.0, 0, 0, 0, 0, 0, 0, 0, 0,
                str(raw_path), 'host_ready_latency_ms', None, 0, 10, 20, 10, 'correctness')
            self.assertIsNotNone(err)
            self.assertIn('bad_seq=1', err)

            # Missing required column rejected
            bad_cols_csv = Path(td) / 'missing_col.csv'
            with open(bad_cols_csv, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=['frame', 'seq', 'host_ready_latency_ms'])
                w.writeheader()
                w.writerow({'frame': 1, 'seq': 11, 'host_ready_latency_ms': '1.0'})
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 1, 1, 1.0, 0, 0, 0, 0, 0, 0, 0, 0,
                str(bad_cols_csv), 'host_ready_latency_ms', None, 0, 1, 11, 10, 'correctness')
            self.assertIsNotNone(err)
            self.assertIn('missing raw CSV column', err)

            # Failed raw retention preserves rows with iteration_status
            MOD.append_raw_csv(str(raw_path), str(retained), 1, 'FAILED: bad_seq')
            with open(retained, 'r', newline='') as f:
                out_rows = list(csv.DictReader(f))
            self.assertEqual(len(out_rows), 10)
            self.assertEqual(out_rows[0]['iteration'], '1')
            self.assertEqual(out_rows[0]['iteration_status'], 'FAILED: bad_seq')


if __name__ == '__main__':
    unittest.main()
