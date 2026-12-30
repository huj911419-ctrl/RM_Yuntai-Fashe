"""Host-only YREC replay tests. No radio, hardware or local recordings needed."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/gimbal"))
import replay_yaw as replay


class ReplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.path = Path(tmp.name) / "pulse.csv"
        cls.binary = Path(tmp.name) / "controller"
        replay.build(cls.binary)

    def write(self, duration=60, sign=1):
        # Start from rest. Tail held at final position, encoder and IMU
        # both fixed. Mimic the recorder's stale or clipped pretrigger ring.
        ticks = duration // 2
        speed, pos = 0, 0
        rows = []
        for k in range(min(0, 127 - ticks), 768):
            i = k - (127 - ticks)
            moving = 0 <= i < ticks
            new = min(1671, speed + 44) if moving else max(0, speed - 64)
            pos += (new + speed) * 0.001
            speed = new
            if k < 0:
                continue
            row = dict.fromkeys(replay.step.FIELDS, 0)
            row.update(idx=k, t_ms=k * 2 + (0 if i < 0 else 5000), ht_fb_cnt=k,
                       ch0_milli=-600 * sign if moving else 0, y_vref=speed * sign,
                       y_ref_mrad=int(pos) * sign, ht_mode=28, flags=5)
            rows.append(row)
        with self.path.open("w", newline="") as out:
            out.write("# YREC_INFO,count=768,trig=127,trig_ms=5254,kp_m=6500,slew_m=85000,bff=0,acc_m=22000\n")
            out.write("# GTUNE_Y,kp_m=6500,slew_m=85000,bff=0,btau_ms=0,nf_m=2450,"
                      "nzn_m=259,nzd_m=949,aff_m=45,rtau_ms=59,ki_m=0\n")
            out.write(f"# PULSE,ch0={-600 * sign},duration_ms={duration}\n")
            w = csv.DictWriter(out, fieldnames=replay.step.FIELDS)
            w.writeheader()
            w.writerows(rows)

    def test_stale_prefix_and_sign(self):
        results = []
        for sign in (1, -1):
            self.write(sign=sign)
            trace = []
            m = replay.replay(self.path, self.binary, trace)
            self.assertEqual(m["dropped_prefix"], 97)
            self.assertEqual(m["ramp_ticks_added"], 0)
            self.assertEqual(len(trace), 671)
            self.assertEqual(m["y_rtau"], 0.060)
            self.assertAlmostEqual(m["original_max_accel_ff_jump_mrad_s"], 2430, places=2)
            self.assertLessEqual(m["shaped_max_accel_ff_jump_mrad_s"], 102.01)
            self.assertLess(m["shaped_abs_slew_area_mrad"], m["original_abs_slew_area_mrad"])
            self.assertLess(m["shaped_reverse_mrad_s"], m["original_reverse_mrad_s"])
            for key in ("original_cmd", "shaped_cmd"):
                self.assertLessEqual(max(abs(b[key] - a[key]) for a, b in zip(trace, trace[1:])), 170.01)
            results.append(m)
        for key in ("original_slew_area_mrad", "shaped_slew_area_mrad", "original_reverse_mrad_s"):
            self.assertAlmostEqual(results[0][key], results[1][key])

    def test_clipped_start_and_settings(self):
        self.write(272)
        trace = []
        m = replay.replay(self.path, self.binary, trace)
        self.assertEqual(len(trace), 768)
        self.assertEqual(m["ramp_ticks_added"], 9)
        self.assertGreater(m["original_slew_ticks"], m["original_visible_slew_ticks"])
        self.assertLessEqual(m["shaped_max_accel_ff_jump_mrad_s"], 102.01)
        self.assertLess(m["shaped_repush_mrad_s"], m["original_repush_mrad_s"])
        self.path.write_text(self.path.read_text().replace("aff_m=45", "aff_m=14"))
        self.assertEqual(replay.metadata(self.path)[0]["y_aff"], 0.015)
        with self.path.open("a") as out:
            out.write("# GTUNE_SET,y_aff=0.014\n")
        self.assertEqual(replay.metadata(self.path)[0]["y_aff"], 0.014)

    def test_zero_feedforward_bypass(self):
        self.write()
        self.path.write_text(self.path.read_text().replace("aff_m=45", "aff_m=0"))
        trace = []
        m = replay.replay(self.path, self.binary, trace)
        self.assertEqual(m["shaped_max_accel_ff_jump_mrad_s"], 0.0)
        self.assertTrue(all(row["original_cmd"] == row["shaped_cmd"] for row in trace))

    def test_mismatched_pulse(self):
        self.write()
        self.path.write_text(self.path.read_text().replace("duration_ms=60", "duration_ms=62"))
        with self.assertRaisesRegex(ValueError, "PULSE"):
            replay.replay(self.path, self.binary)


if __name__ == "__main__":
    unittest.main()
