"""Synthetic single-pulse and recorder integrity checks. No serial access."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

TOOLS = Path(__file__).resolve().parents[2] / "tools/gimbal"
sys.path.insert(0, str(TOOLS))
import autotune_yaw as sweep
from yaw_step_metrics import FIELDS, MASK, analyze


class StepMetrics(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "pulse.csv"

    def write(self, direction=1, hold=210, changes=None):
        # A stale pre-trigger sample, two movement ticks and one braking tick.
        # Both timestamp and feedback counter wrap during this trial.
        rows = []
        for i in range(4 + hold):
            r = dict.fromkeys(FIELDS, 0)
            ref = [50, 10, 60, 95, 100][min(i, 4)]
            pos = [200, -2, 30, 60, 65, 115, 93, 102][min(i, 7)]
            r.update(idx=i, t_ms=((MASK - 9 + 2*i) & MASK) if i else MASK - 10000,
                     ht_fb_cnt=(MASK - 3 + i) & MASK, ht_mode=28, flags=7 if i == 2 else 5,
                     ch0_milli=-direction * 400 if i in (1, 2) else 0,
                     y_ref_mrad=direction * ref, y_imu_mrad=direction * pos,
                     y_vref=direction * [0, 50, 100, 50, 0][min(i, 4)],
                     y_jvel=-6500 if i == 0 else -1600 if i == 2 else 0)
            r.update((changes or {}).get(i, {}))
            rows.append(r)
        with self.path.open("w", newline="") as out:
            out.write(f"# YREC_INFO,count={len(rows)},trig=3,trig_ms={rows[3]['t_ms']}\n")
            out.write("# GTUNE_Y,kp_m=6500\n")
            writer = csv.DictWriter(out, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)

    def test_direction_lag_rebound_and_wrap(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                self.write(direction=sign)
                m = analyze(self.path)
                self.assertTrue(m["valid"])
                self.assertEqual(m["discarded_rows"], 1)
                self.assertEqual(m["delta_ref_mrad"], sign * 90)
                self.assertEqual(m["initial_error_mrad"], sign * 12)
                self.assertEqual(m["overshoot_mrad"], 15)
                self.assertEqual(m["overshoot_ms"], 0)
                self.assertAlmostEqual(m["overshoot_pct"], 100 * 15 / 90)
                self.assertEqual(m["rebound_mrad"], 7)
                self.assertEqual(m["max_retreat_mrad"], 22)
                self.assertEqual(m["lag_mrad"], 35)
                self.assertEqual(m["settle_ms"], 6)
                self.assertEqual(m["sat_ticks"], 1)
                self.assertEqual(m["peak_jvel_mrad_s"], 1600)
                self.assertEqual(m["tail_rms_mrad"], 2.0)

    def test_no_overshoot_on_shortfall(self):
        self.write(changes={i: {"y_imu_mrad": 98} for i in range(5, 214)})
        m = analyze(self.path)
        self.assertEqual(m["overshoot_mrad"], 0)
        self.assertIsNone(m["overshoot_ms"])
        self.assertEqual(m["rebound_mrad"], 0)
        self.assertEqual(m["max_retreat_mrad"], 0)
        self.assertIsNone(m["retreat_peak_ms"])

    def test_retreat_before_crossing(self):
        for sign in (-1, 1):
            self.write(direction=sign, changes={5: {"y_imu_mrad": 94 * sign},
                                                6: {"y_imu_mrad": 83 * sign}})
            m = analyze(self.path)
            self.assertEqual(m["overshoot_mrad"], 2)
            self.assertEqual(m["rebound_mrad"], 0)
            self.assertEqual(m["max_retreat_mrad"], 11)
            self.assertEqual((m["retreat_peak_ms"], m["retreat_trough_ms"]), (0, 2))

    def test_hold_duration_and_late_excursion(self):
        self.write(hold=153)
        self.assertIsNone(analyze(self.path)["settle_ms"])  # 298 ms of in-band evidence
        self.write(hold=154)
        self.assertEqual(analyze(self.path)["settle_ms"], 6)
        self.write(changes={200: {"y_imu_mrad": 94}})
        m = analyze(self.path)
        self.assertIsNone(m["settled_at_ms"])
        self.assertAlmostEqual(m["tail_rms_mrad"], ((149*4 + 36)/150)**0.5)

    def test_corruption_and_multiple_pulses(self):
        for change in ({"idx": 50}, {"y_vref": -1}, {"ch0_milli": 500}):
            self.write(changes={10: change})
            with self.assertRaises(ValueError):
                analyze(self.path)
        self.write(changes={10: {"ht_fb_cnt": 1, "flags": 13}, 11: {"t_ms": 14}})
        m = analyze(self.path)
        self.assertFalse(m["valid"])
        self.assertEqual(m["fb_gaps"], 2)
        self.assertEqual(m["fault_ticks"], 1)
        self.assertEqual(m["dt_errors"], 2)
        self.assertIsNone(m["settle_ms"])

    def test_sweep_report_and_weights(self):
        self.write(changes={0: {"ch0_milli": -400, "flags": 13}})
        m = sweep._metrics(str(self.path), -400, 4)
        self.assertEqual(m["discarded_rows"], 1)
        self.assertEqual(m["travel_mrad"], 117)
        self.assertEqual(m["max_abs_error_mrad"], 35)
        self.assertEqual(m["overshoot_mrad"], 15)
        self.assertEqual(m["sig_zc"], 2)
        active = ((12**2 + 30**2)/2)**0.5
        score = sweep._score(m)
        self.assertAlmostEqual(score, 6 + 8*35 + 60*2 + 5*active + 30*2)
        report = self.path.with_name("report.csv")
        sweep._write_report(report, [(score, "trial", ["y_kp=6.5"], m)])
        with report.open(encoding="utf-8") as f:
            row = next(csv.DictReader(f))
        for field in ("delta_ref_mrad", "overshoot_mrad", "rebound_mrad", "lag_mrad",
                      "max_abs_error_mrad", "settle_ms", "peak_jvel_mrad_s"):
            self.assertEqual(row[field], str(m[field]))
        self.assertIn("最大绝对误差=35mrad", sweep._summary(m))
        self.write(hold=153)
        self.assertIsNone(sweep._metrics(self.path, -400, 4)["settle_ms"])
        self.assertIsNone(sweep._metrics(self.path, -400, 4)["s300_5"])
        self.write(hold=154)
        self.assertEqual(sweep._metrics(self.path, -400, 4)["s300_5"], 6)

    def test_sweep_rejects_invalid_trial_before_scoring(self):
        for change in ({"ht_fb_cnt": 1}, {"t_ms": 14}, {"flags": 13}, {"ht_mode": 0}):
            with self.subTest(change=change):
                self.write(changes={10: change})
                with self.assertRaisesRegex(RuntimeError, "invalid capture"):
                    sweep._metrics(self.path, -400, 4)
        self.write()
        for args in [(400, 4), (-400, 6)]:
            with self.assertRaisesRegex(RuntimeError, "unexpected pulse"):
                sweep._metrics(self.path, *args)

    @patch.object(sweep, "_query_lines")
    def test_lost_ack_does_not_repeat_motion(self, query):
        query.side_effect = [["YREC_INFO,state=4,seq=1"], []]
        with self.assertRaisesRegex(RuntimeError, "without retry"):
            sweep._capture(None, "trial", -400, 60)
        self.assertEqual(query.call_count, 2)
        self.assertEqual(query.call_args.args[1], "ytrial pulse -400 60")
        self.assertEqual(query.call_args.kwargs["retries"], 0)

    @patch.object(sweep.time, "sleep")
    @patch.object(sweep, "_export_yrec")
    @patch.object(sweep, "_query_lines")
    def test_require_new_unchanged_sequence(self, query, export, sleep):
        before = ["YREC_INFO,state=4,seq=18"]
        after = ["YREC_INFO,state=4,seq=19"]
        pulse = [["[OK] YTRIAL pulse queued ch0=-400 ms=60"], ["YTRIAL,state=0,abort=0"]]
        query.side_effect = [before, *pulse, before]
        with self.assertRaisesRegex(RuntimeError, "expected YREC seq"):
            sweep._capture(None, "trial", -400, 60)
        export.assert_not_called()
        query.side_effect = [before, *pulse, after, ["YREC_INFO,state=4,seq=20"]]
        with self.assertRaisesRegex(RuntimeError, "changed during export"):
            sweep._capture(None, "trial", -400, 60)
        query.side_effect = [before, *pulse, after, after]
        info, rows = sweep._capture(None, "trial", -400, 60)
        self.assertEqual(info["seq"], "19")
        self.assertIs(rows, export.return_value)

    def test_cli(self):
        self.write()
        result = subprocess.run([sys.executable, str(TOOLS / "yaw_step_metrics.py"), str(self.path)],
                                check=True, text=True, capture_output=True)
        rows = list(csv.DictReader(result.stdout.splitlines()))
        self.assertEqual(rows[0]["overshoot_mrad"], "15")


if __name__ == "__main__":
    unittest.main()
