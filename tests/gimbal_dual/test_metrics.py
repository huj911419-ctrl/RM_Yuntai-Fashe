import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[2] / "tools/gimbal/analyze.py"
spec = importlib.util.spec_from_file_location("gimbal_analyze", MODULE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class MetricsTests(unittest.TestCase):
    def write(self, path, values):
        with path.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=module.REQUIRED)
            writer.writeheader()
            for i, measured in enumerate(values):
                writer.writerow(dict(time_s=i * 0.01, axis=0, target_rad=1, reference_rad=1,
                    measured_rad=measured, target_rate_rad_s=0, measured_rate_rad_s=0,
                    torque_nm=0.2, saturated=int(i == 0), temperature_c=30,
                    fault=0, enabled=1))

    def test_known_metrics(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "log.csv"
            self.write(path, [0, 0.5, 1.2, 1, 1])
            out = module.analyze(path, "simulation", step=(0, 0, 1))["axes"]["0"]
            self.assertAlmostEqual(out["target_rmse_rad"], (1.29 / 5) ** 0.5)
            self.assertAlmostEqual(out["overshoot_rad"], 0.2)
            self.assertEqual(out["latency_s"], 0.01)
            self.assertEqual(out["settling_s"], 0.03)
            self.assertEqual(out["saturation_ratio"], 0.2)
            self.assertIsNone(out["feedback_sequence_gaps"])
            self.assertIsNone(out["control_interval_std_ms"])

    def test_reject_nan_and_unlabelled(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "log.csv"
            self.write(path, [float("nan")])
            with self.assertRaises(ValueError):
                module.analyze(path, "hardware")
            with self.assertRaises(ValueError):
                module.analyze(path, "unknown")

    def test_optional_measurements_and_sequence_wrap(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "log.csv"
            self.write(path, [0, 0.5, 1])
            with path.open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            columns = ["control_interval_ms", "feedback_sequence", "integral_nm"]
            for row, interval, sequence in zip(rows, (2, 4, 2), (0xFFFFFFFE, 0, 0)):
                row.update(control_interval_ms=interval, feedback_sequence=sequence, integral_nm=-0.1)
            with path.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(module.REQUIRED) + columns)
                writer.writeheader()
                writer.writerows(rows)
            out = module.analyze(path, "simulation")["axes"]["0"]
            self.assertEqual(out["feedback_sequence_gaps"], 1)
            self.assertEqual(out["control_interval_max_ms"], 4)
            self.assertAlmostEqual(out["integral_rmse_nm"], 0.1)


if __name__ == "__main__":
    unittest.main()
