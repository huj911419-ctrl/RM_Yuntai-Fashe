"""Metrics semantics independent of the controller: no 'null means success'."""
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('suite', Path(__file__).resolve().parents[2] / 'tools/gimbal/run_virtual_suite.py')
suite = importlib.util.module_from_spec(spec)
spec.loader.exec_module(suite)


class Metrics(unittest.TestCase):
    def rows(self, values):
        return [{'time_s': 3.9 + i * 0.1, 'measured_rad': v, 'enabled': 1} for i, v in enumerate(values)]

    def test_unsettled_is_not_zero(self):
        m = suite.step_metrics(self.rows([0] * 20), 0.3)
        self.assertIsNone(m['settling_s'])
        self.assertIsNone(m['response_90pct_s'])
        self.assertEqual(m['overshoot_rad'], 0)

    def test_crossing_and_final_dwell(self):
        rows = self.rows([0, 0.1, 0.3, 0.4, 0.3, 0.3, 0.3, 0.3, 0.3])
        m = suite.step_metrics(rows, 0.3)
        self.assertAlmostEqual(m['overshoot_rad'], 0.1)
        self.assertAlmostEqual(m['response_90pct_s'], 0.1)
        self.assertAlmostEqual(m['settling_s'], 0.3)
        m = suite.step_metrics(self.rows([0, 0.1, 0.1, 0.3]), 0.3)
        self.assertIsNone(m['settling_s'])

    def test_stop_dwell_restarts(self):
        rows = self.rows([0, 0.1, 0, 0, 0])
        stop = suite.first_stable(rows, lambda r: r['measured_rad'] == 0, 0.15)
        self.assertAlmostEqual(stop, 4.1)


if __name__ == '__main__':
    unittest.main()
