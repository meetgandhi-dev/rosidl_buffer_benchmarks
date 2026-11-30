import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

SCRIPT_PATH = Path(__file__).resolve().parents[1] / 'scripts' / 'run_benchmark.py'
SPEC = importlib.util.spec_from_file_location('cuda_run_benchmark', SCRIPT_PATH)
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)


def _write_raw_csv(path, rows, ready_col='gpu_ready_latency_ms', e2e_col='e2e_gpu_ready_latency_ms'):
    fieldnames = [
        'frame', 'seq', 'size_bytes', 'backend',
        'callback_latency_ms', 'device_op_ms',
        ready_col, e2e_col, 'gpu_op_ok', 'content_valid',
    ]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in rows:
            w.writerow(r)


class TestCudaRunBenchmarkValidation(unittest.TestCase):
    def test_valid_300_msgs_and_reconstruct_metrics(self):
        with tempfile.TemporaryDirectory() as td:
            raw_path = Path(td) / 'raw.csv'
            rows = [
                {
                    'frame': i + 1,
                    'seq': 11 + i,
                    'size_bytes': 6220800,
                    'backend': 'cuda',
                    'callback_latency_ms': '0.500',
                    'device_op_ms': '0.200',
                    'gpu_ready_latency_ms': f'{1.0 + (i % 5) * 0.1:.3f}',
                    'e2e_gpu_ready_latency_ms': f'{2.0 + (i % 5) * 0.1:.3f}',
                    'gpu_op_ok': '1',
                    'content_valid': 'PASS',
                }
                for i in range(300)
            ]
            _write_raw_csv(raw_path, rows)

            err, samples, e2e = MOD.validate_iteration_subscriber(
                role_label='CUDA subscriber',
                recv_frames=300,
                expected_msgs=300,
                mean_ms=1.2,
                dropped=0,
                dups=0,
                ooo=0,
                oor=0,
                failed_gpu=0,
                failed_verify=0,
                raw_path=str(raw_path),
                ready_col='gpu_ready_latency_ms',
                e2e_col='e2e_gpu_ready_latency_ms',
                pub_failed_ops=0,
                pub_succ_measured=300,
                pub_final_seq=310,
            )
            self.assertIsNone(err)
            self.assertEqual(len(samples), 300)
            self.assertEqual(len(e2e), 300)
            self.assertAlmostEqual(MOD.calc_pooled_stats(samples)['mean'], 1.2, places=6)
            self.assertAlmostEqual(MOD.calc_pooled_stats(e2e)['mean'], 2.2, places=6)

    def test_rejects_pub_failure_gpu_failure_ooo_and_retains_failed_raw(self):
        with tempfile.TemporaryDirectory() as td:
            raw_path = Path(td) / 'raw.csv'
            retained = Path(td) / 'retained_raw.csv'
            rows = [
                {
                    'frame': i + 1,
                    'seq': 11 + i,
                    'size_bytes': 6220800,
                    'backend': 'cpu',
                    'callback_latency_ms': '0.500',
                    'device_op_ms': '0.000',
                    'host_ready_latency_ms': '0.600',
                    'e2e_host_ready_latency_ms': '0.600',
                    'gpu_op_ok': '1',
                    'content_valid': 'PASS',
                }
                for i in range(10)
            ]
            _write_raw_csv(raw_path, rows, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms')

            # Reject publisher failure
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 10, 10, 0.6, 0, 0, 0, 0, 0, 0,
                str(raw_path), 'host_ready_latency_ms', None,
                pub_failed_ops=1, pub_succ_measured=10, pub_final_seq=20,
            )
            self.assertIsNotNone(err)
            self.assertIn('publisher failure', err)

            # Reject missing publisher telemetry (fail-closed)
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 10, 10, 0.6, 0, 0, 0, 0, 0, 0,
                str(raw_path), 'host_ready_latency_ms', None,
                pub_failed_ops=None, pub_succ_measured=None, pub_final_seq=None,
            )
            self.assertIsNotNone(err)
            self.assertIn('missing publisher telemetry', err)

            # Reject SKIPPED content verification
            rows[0]['content_valid'] = 'SKIPPED'
            _write_raw_csv(raw_path, rows, 'host_ready_latency_ms', 'e2e_host_ready_latency_ms')
            err, _, _ = MOD.validate_iteration_subscriber(
                'CPU fallback', 10, 10, 0.6, 0, 0, 0, 0, 0, 0,
                str(raw_path), 'host_ready_latency_ms', None,
                pub_failed_ops=0, pub_succ_measured=10, pub_final_seq=20,
            )
            self.assertIsNotNone(err)
            self.assertIn('content_skipped=1', err)

            MOD.append_raw_csv(str(raw_path), str(retained), 1, f'FAILED: {err}')
            with open(retained, 'r', newline='') as f:
                out_rows = list(csv.DictReader(f))
            self.assertEqual(len(out_rows), 10)
            self.assertEqual(out_rows[0]['iteration'], '1')
            self.assertIn('FAILED:', out_rows[0]['iteration_status'])


if __name__ == '__main__':
    unittest.main()
