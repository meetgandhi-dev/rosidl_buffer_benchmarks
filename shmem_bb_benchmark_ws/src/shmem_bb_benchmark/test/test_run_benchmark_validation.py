import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

SCRIPT_PATH = Path(__file__).resolve().parents[1] / 'scripts' / 'run_benchmark.py'
SPEC = importlib.util.spec_from_file_location('shmem_run_benchmark', SCRIPT_PATH)
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)


def _write_raw_csv(path, rows):
    fieldnames = [
        'frame', 'seq', 'size_bytes', 'backend',
        'callback_latency_ms', 'data_ready_latency_ms',
        'data_access_ok', 'content_valid',
    ]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in rows:
            w.writerow(r)


class TestRunBenchmarkValidation(unittest.TestCase):
    def test_valid_300_msgs_and_reconstruct_stats(self):
        with tempfile.TemporaryDirectory() as td:
            raw_path = Path(td) / 'raw.csv'
            rows = [
                {
                    'frame': i + 1,
                    'seq': 11 + i,
                    'size_bytes': 6220800,
                    'backend': 'shmem',
                    'callback_latency_ms': f'{1.0 + (i % 5) * 0.1:.3f}',
                    'data_ready_latency_ms': f'{1.1 + (i % 5) * 0.1:.3f}',
                    'data_access_ok': '1',
                    'content_valid': '1',
                }
                for i in range(300)
            ]
            _write_raw_csv(raw_path, rows)

            err, samples = MOD.validate_iteration_subscriber(
                role_label='SHMEM subscriber',
                recv_frames=300,
                expected_msgs=300,
                mean_ms=1.2,
                dropped=0,
                dups=0,
                oor=0,
                failed_access=0,
                failed_verify=0,
                raw_path=str(raw_path),
            )
            self.assertIsNone(err)
            self.assertEqual(len(samples), 300)

            stats = MOD.calc_pooled_stats(samples)
            self.assertEqual(stats['count'], 300)
            self.assertAlmostEqual(stats['mean'], 1.2, places=6)
            self.assertEqual(stats['outliers'], 0)

    def test_rejects_incomplete_or_sequence_or_validation_failures(self):
        with tempfile.TemporaryDirectory() as td:
            raw_path = Path(td) / 'raw.csv'
            rows = [
                {
                    'frame': i + 1,
                    'seq': 11 + i,
                    'size_bytes': 6220800,
                    'backend': 'shmem',
                    'callback_latency_ms': '1.000',
                    'data_ready_latency_ms': '1.050',
                    'data_access_ok': '1',
                    'content_valid': '1',
                }
                for i in range(10)
            ]
            _write_raw_csv(raw_path, rows)

            # Incomplete count
            err, _ = MOD.validate_iteration_subscriber(
                'SHMEM subscriber', 9, 10, 1.0, 1, 0, 0, 0, 0, str(raw_path))
            self.assertIsNotNone(err)
            self.assertIn('incomplete', err)

            # Content failure
            err, _ = MOD.validate_iteration_subscriber(
                'SHMEM subscriber', 10, 10, 1.0, 0, 0, 0, 0, 1, str(raw_path))
            self.assertIsNotNone(err)
            self.assertIn('validation failure', err)

            # Missing sequence inside raw CSV (gap 11..14, 16..21)
            rows[4]['seq'] = 21
            _write_raw_csv(raw_path, rows)
            err, _ = MOD.validate_iteration_subscriber(
                'SHMEM subscriber', 10, 10, 1.0, 0, 0, 0, 0, 0, str(raw_path))
            self.assertIsNotNone(err)
            self.assertIn('sequence range invalid', err)

    def test_retains_failed_iteration_raw_data(self):
        with tempfile.TemporaryDirectory() as td:
            src1 = Path(td) / 'it1.csv'
            src2 = Path(td) / 'it2.csv'
            dst = Path(td) / 'retained_raw.csv'
            _write_raw_csv(src1, [{
                'frame': 1, 'seq': 11, 'size_bytes': 100, 'backend': 'shmem',
                'callback_latency_ms': '1.000', 'data_ready_latency_ms': '1.100',
                'data_access_ok': '1', 'content_valid': '1',
            }])
            _write_raw_csv(src2, [{
                'frame': 1, 'seq': 11, 'size_bytes': 100, 'backend': 'shmem',
                'callback_latency_ms': '2.000', 'data_ready_latency_ms': 'N/A',
                'data_access_ok': '0', 'content_valid': '0',
            }])
            MOD.append_raw_csv(str(src1), str(dst), 1, 'VALID')
            MOD.append_raw_csv(str(src2), str(dst), 2, 'FAILED: validation failure')

            with open(dst, 'r', newline='') as f:
                out_rows = list(csv.DictReader(f))
            self.assertEqual(len(out_rows), 2)
            self.assertEqual(out_rows[0]['iteration'], '1')
            self.assertEqual(out_rows[0]['iteration_status'], 'VALID')
            self.assertEqual(out_rows[1]['iteration'], '2')
            self.assertIn('FAILED:', out_rows[1]['iteration_status'])


if __name__ == '__main__':
    unittest.main()
