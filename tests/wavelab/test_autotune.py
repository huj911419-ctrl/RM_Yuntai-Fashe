#!/usr/bin/env python3
"""Offline gain search contracts; never opens a device."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from wavelab.autotune import (assess, default_plan, load_plan, run_autotune,
                              run_case, select_result, validate_plan)

BINARY = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else ROOT / "build/host-tests/tuning_runner"


class PlanTests(unittest.TestCase):
    def test_explicit_float32_grid_and_budget(self):
        plan = validate_plan(default_plan("friction"), "friction")
        self.assertNotEqual(plan["baseline"]["kp"], .6)
        for value in (0, 129, True):
            bad = default_plan("friction")
            bad["max_candidates"] = value
            with self.assertRaises(ValueError):
                validate_plan(bad, "friction")
        bad = default_plan("gimbal")
        bad["max_candidates"] = 4
        with self.assertRaises(ValueError):
            validate_plan(bad, "gimbal")

    def test_hardware_keys_and_unsafe_or_missing_numbers_rejected(self):
        for field, value in (("torque_limit_nm", 99), ("hardware_confirmed", True)):
            plan = default_plan("gimbal")
            plan["grid"][field] = [value]
            with self.assertRaises(ValueError):
                validate_plan(plan, "gimbal")
        for value in (float("nan"), float("inf"), True, -1, 500, 10**1000):
            plan = default_plan("gimbal")
            plan["grid"]["angle_kp_s"] = [value]
            with self.assertRaises(ValueError):
                validate_plan(plan, "gimbal")
        for values in ([], [1., 1.], [1., 1.000000001]):
            plan = default_plan("friction")
            plan["grid"]["kp"] = values
            with self.assertRaises(ValueError):
                validate_plan(plan, "friction")
        plan = default_plan("friction")
        del plan["limits"]["tail_rmse"]
        with self.assertRaises(ValueError):
            validate_plan(plan, "friction")

    def test_no_hardware_claim_or_cross_profile(self):
        plan = default_plan("friction")
        plan["synthetic"] = False
        with self.assertRaises(ValueError):
            validate_plan(plan, "friction")
        with self.assertRaises(ValueError):
            validate_plan(default_plan("friction"), "gimbal")

    def test_duplicate_plan_keys(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "plan.json"
            path.write_text('{"schema": 1, "schema": 2}')
            with self.assertRaises(ValueError):
                load_plan(path)

    def test_validation_failure_retains_baseline_not_second_best(self):
        def case(score, eligible=True):
            return {"train": {"assessment": {"eligible": True, "score": score}},
                    "validation": {"assessment": {"eligible": eligible, "score": score}}}
        baseline = case(1.)
        winner = case(.5, False)
        self.assertIs(select_result(baseline, winner, 1.05)[0], baseline)
        winner = case(1.2)
        self.assertIs(select_result(baseline, winner, 1.05)[0], baseline)
        baseline["validation"]["assessment"]["eligible"] = False
        winner["validation"]["assessment"]["eligible"] = False
        self.assertIsNone(select_result(baseline, winner, 1.05)[0])

    def test_every_limit_is_a_hard_rejection(self):
        limits = default_plan("friction")["limits"]
        for key in limits:
            metrics = {name: 0 for name in limits}
            metrics[key] = limits[key] * 1.01
            result = assess(metrics, limits)
            self.assertFalse(result["eligible"])
            self.assertIn(key, result["rejected_by"])

    def test_missing_and_false_metrics_are_not_zero_success(self):
        good = dict(synthetic=True, hardware_io=False, profile="friction", scenario="train",
                    samples=7500, duration_s=8, rmse=1., peak_error=2., overshoot=0., tail_rmse=.1,
                    saturation_ratio=0., peak_output=200.)
        variants = []
        for key in ("rmse", "tail_rmse", "peak_error", "overshoot", "saturation_ratio", "peak_output"):
            item = copy.deepcopy(good)
            del item[key]
            variants.append(item)
            item = copy.deepcopy(good)
            item[key] = False
            variants.append(item)
        variants.extend([good | {"samples": 0}, good | {"peak_output": 2000.}, good | {"hardware_io": True}])
        for data in variants:
            completed = subprocess.CompletedProcess([], 0, json.dumps(data), "")
            with patch("wavelab.autotune.subprocess.run", return_value=completed):
                with self.assertRaises(ValueError):
                    run_case(BINARY, "friction", default_plan("friction")["baseline"], "train")


class ProductionRunnerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not BINARY.is_file():
            raise RuntimeError(f"host tuning_runner is required: {BINARY}")

    def test_two_profiles_search_and_export_reproducibly(self):
        with tempfile.TemporaryDirectory() as temporary:
            for profile, count in (("friction", 9), ("gimbal", 36)):
                output = Path(temporary) / profile
                report = run_autotune(profile, output, BINARY)
                self.assertTrue(report["complete"])
                self.assertTrue(report["accepted"])
                self.assertEqual(len(report["cases"]), count)
                self.assertTrue(report["synthetic"])
                self.assertFalse(report["hardware_io"])
                self.assertFalse(report["applied_to_device"])
                self.assertFalse(report["hardware_approved"])
                self.assertEqual(len(report["wave_sessions"]), 4)
                for path in report["wave_sessions"]:
                    manifest = json.loads(Path(path).read_text())
                    self.assertTrue(manifest["metadata"]["synthetic"])
                    self.assertTrue((Path(path).parent / "samples.csv").is_file())
                    self.assertEqual(manifest["profile"], "cascade_pid" if profile == "gimbal" else "pid")
                baseline = report["baseline"]["train"]["metrics"]
                repeat = run_case(BINARY, profile, report["baseline"]["gains"], "train")
                self.assertEqual(baseline, repeat)
                with self.assertRaises(FileExistsError):
                    run_autotune(profile, output, BINARY)

    def test_all_candidates_rejected_yields_no_recommendation(self):
        plan = default_plan("friction")
        plan["grid"] = {key: [value] for key, value in plan["baseline"].items()}
        plan["limits"]["rmse"] = .00001
        with tempfile.TemporaryDirectory() as temporary:
            report = run_autotune("friction", Path(temporary) / "rejected", BINARY, plan)
            self.assertTrue(report["complete"])
            self.assertFalse(report["accepted"])
            self.assertIsNone(report["selection"])
            self.assertEqual(len(report["wave_sessions"]), 2)

    def test_runner_failure_preserves_failed_report(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "failed"
            with patch("wavelab.autotune.run_case", side_effect=ValueError("no samples")):
                with self.assertRaisesRegex(ValueError, "evidence kept"):
                    run_autotune("gimbal", output, BINARY)
            report = json.loads((output / "report.json").read_text())
            self.assertFalse(report["complete"])
            self.assertIsNone(report["selection"])
            self.assertEqual(report["error"], "no samples")

    def test_c_runner_rejects_nonfinite_gain_duration_and_trace_overwrite(self):
        for args in (("gimbal", "nan", ".2", ".1", "train", "8"),
                     ("gimbal", "4", ".2", ".1", "train", "100"),
                     ("friction", ".6", ".4", ".01", "train", "8")):
            completed = subprocess.run([str(BINARY), *args], capture_output=True)
            self.assertNotEqual(completed.returncode, 0)
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "trace.csv"
            path.write_text("original evidence")
            with self.assertRaises(subprocess.CalledProcessError):
                run_case(BINARY, "friction", default_plan("friction")["baseline"], "train", path)
            self.assertEqual(path.read_text(), "original evidence")


if __name__ == "__main__":
    unittest.main()
