"""Mutate real production formatter output, not an independently invented format."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/friction"))
import analyze_log as log

BINARY = Path(sys.argv.pop(1)).resolve()


class AnalyzerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "production.txt"
            subprocess.run([str(BINARY), "--sample", str(path)], check=True, capture_output=True)
            cls.text = path.read_text()
        end = cls.text.index("FRMETA_END,")
        end = cls.text.index("\n", end)+1
        cls.header = cls.text[:end]
        cls.base = {}
        for line in cls.text[end:].splitlines():
            parts = line.split(",")
            if parts[0] in log.SCHEMA:
                name = parts[0]
                key = f"FW{parts[2]}" if name == "FW" else name
                cls.base[key] = log.row(name, parts[1:])

    def frame(self, seq=1, ms=1000, actual=999125, target=1000000, **overrides):
        parts = []
        for key, original in self.base.items():
            kind = "FW" if key.startswith("FW") else key
            values = dict(original, seq=seq)
            if kind == "FS":
                values.update(emit_ms=ms, sample_ms=ms, age_ms=0, sample_id=seq)
            if kind == "FW":
                values.update(actual_mrpm=actual, target_mrpm=target, ref_mrpm=target,
                              track_mrpm=target-actual, final_mrpm=target-actual)
            values.update(overrides.get(key, {}))
            parts.append(",".join([kind] + [str(values[n]) for n in log.SCHEMA[kind].split(",")]))
        return "\n".join(parts)+"\n"

    def report(self, frames):
        return log.analyze(self.header+frames)

    def test_real_formatter(self):
        r = log.analyze(self.text)
        self.assertEqual(r["quality_issues"], [])
        self.assertEqual(r["analyzed_frames"], 1)
        for wheel in r["segments"][0]["wheels"]:
            self.assertAlmostEqual(wheel["tracking_rmse_rpm"], .875)
            self.assertEqual(wheel["usable_samples"], 1)
            self.assertIsNone(wheel["observed_settling_after_reference_ms"])

    def test_known_transient(self):
        actual = [0, 200000, 600000, 900000, 990000, 1005000, 1002000]+[1000000]*20
        r = self.report("".join(self.frame(i+1, 1000+20*i, v) for i, v in enumerate(actual)))
        wheel = r["segments"][0]["wheels"][0]
        self.assertEqual(r["quality_issues"], [])
        self.assertAlmostEqual(wheel["tracking_rmse_rpm"], (sum(((1000000-v)/1000)**2 for v in actual)/len(actual))**.5)
        self.assertEqual(wheel["observed_settling_after_reference_ms"], 80)
        self.assertEqual(r["segments"][0]["max_observed_gap_ms"], 20)
        self.assertFalse(r["automatic_acceptance"])

    def test_all_exclusion_flags(self):
        for changes in ({"FS": {"fresh": 0}}, {"FS": {"fault": 4}}, {"FS": {"active_fault": 4}},
                        {"FS": {"rearm": 1}}, {"FS": {"step_ms": 1000}},
                        {"FS": {"cmd_age_ms": 10000}}, {"FW1": {"valid": 0}},
                        {"FW1": {"finite": 0}}, {"FW1": {"clip": 1}},
                        {"FW1": {"fb_age_ms": 10000}}, {"FS": {"online_mask": 6}}):
            with self.subTest(changes=changes):
                r = self.report(self.frame(**changes))
                self.assertEqual(r["quality_issues"], [])
                self.assertEqual(r["segments"][0]["wheels"][0]["usable_samples"], 0)
                self.assertIsNone(r["segments"][0]["wheels"][0]["tracking_rmse_rpm"])

    def test_disabled(self):
        r = self.report(self.frame(FS={"enabled_mask": 6}, FW1={"en": 0}))
        self.assertEqual(r["segments"][0]["wheels"][0]["usable_samples"], 0)

    def test_incomplete_and_bad_rows(self):
        frame = self.frame()
        for prefix in ("FM,", "FT,", "FW,1,2,", "FE,"):
            with self.subTest(prefix=prefix):
                bad = "\n".join(line for line in frame.splitlines() if not line.startswith(prefix))
                r = self.report(bad)
                self.assertEqual(r["analyzed_frames"], 0)
                self.assertTrue(r["quality_issues"])
        for overrides in ({"FE": {"complete": 0}}, {"FW1": {"wheel": 2}}, {"FW1": {"finite": 2}},
                          {"FW1": {"actual_mrpm": "nan"}}, {"FW1": {"final_mrpm": 999999}},
                          {"FM": {"seq": 999}}, {"FS": {"emit_ms": 1234}}):
            with self.subTest(overrides=overrides):
                r = self.report(self.frame(**overrides))
                self.assertEqual(r["analyzed_frames"], 0)
                self.assertTrue(r["quality_issues"])

    def test_metadata_incomplete_unsupported(self):
        for header in (self.header.replace("complete=1", "complete=0"),
                       self.header.replace("schema=1", "schema=2"),
                       self.header.replace("speed_pid_conditional_v1", "unknown_policy"),
                       self.header.replace("speed_mrpm/1000", "speed_mrpm/100"),
                       self.header.replace("kp_u=2100000", "kp_u=2100000,kp_u=9"),
                       "\n".join(line for line in self.header.splitlines() if not line.startswith("FRPID,wheel=3"))+"\n"):
            with self.subTest(header=header[-120:]):
                r = log.analyze(header+self.frame())
                self.assertEqual(r["analyzed_frames"], 0)
                self.assertTrue(r["quality_issues"])

    def test_duplicates_and_clock_reversal(self):
        for second in (self.frame(), self.frame(2, 999), self.frame(2, 1000), self.frame(2, 1020, FS={"sample_id": 1})):
            r = self.report(self.frame()+second)
            self.assertEqual(r["analyzed_frames"], 1)
            self.assertTrue(r["quality_issues"])

    def test_uint32_wrap(self):
        r = self.report(self.frame(0xffffffff, 0xfffffff0)+self.frame(0, 4))
        self.assertEqual(r["quality_issues"], [])
        self.assertEqual(r["analyzed_frames"], 2)
        self.assertEqual(r["segments"][0]["span_ms"], 20)

    def test_gaps_and_drop_counters(self):
        for second in (self.frame(3, 1040), self.frame(2, 1100), self.frame(2, 1020, FE={"dropped_lines": 1})):
            r = self.report(self.frame()+second)
            self.assertEqual(len(r["segments"]), 2)
            self.assertTrue(r["quality_issues"])
            self.assertTrue(all(s["span_ms"] == 0 for s in r["segments"]))

    def test_target_and_source_split(self):
        for second in (self.frame(2, 1020, target=2000000), self.frame(2, 1020, FM={"owner_epoch": 2})):
            r = self.report(self.frame()+second)
            self.assertEqual(len(r["segments"]), 2)
            self.assertFalse(r["quality_issues"])
        for source in ("RTT", "USB", "REMOTE", "VOFA", "NONE", "UNKNOWN"):
            self.assertFalse(self.report(self.frame(FM={"owner_now": source}))["quality_issues"])

    def test_revision_and_session(self):
        for old, new, fs in (("revision=0", "revision=1", {"revision": 1}),
                             ("session=1", "session=2", {})):
            r = log.analyze(self.header+self.frame()+self.header.replace(old, new)+self.frame(2, 1020, FS=fs))
            self.assertEqual(len(r["segments"]), 2)
            self.assertEqual(r["quality_issues"], [])
        r = log.analyze(self.header+self.frame()+self.header.replace("kp_u=2100000", "kp_u=3100000")+self.frame(2, 1020))
        self.assertTrue(r["quality_issues"])

    def test_missing_frame_breaks_settling(self):
        r = self.report(self.frame()+self.frame(2, 1020).replace("FW,2,1,", "FW,2,2,")+self.frame(3, 1040))
        self.assertEqual(r["analyzed_frames"], 2)
        self.assertEqual(len(r["segments"]), 2)
        self.assertTrue(r["quality_issues"])

    def test_cli_preserves_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            path, out = Path(directory)/"raw.txt", Path(directory)/"report.json"
            path.write_text(self.text)
            markdown = Path(directory)/"report.md"
            command = [sys.executable, str(ROOT/"tools/friction/analyze_log.py"), str(path), "--markdown", str(markdown), "--output", str(out)]
            self.assertEqual(subprocess.run(command, capture_output=True).returncode, 0)
            self.assertIn("0.875", markdown.read_text())
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            self.assertEqual(path.read_text(), self.text)
            self.assertNotEqual(subprocess.run(command[:-1]+[str(path)], capture_output=True).returncode, 0)


if __name__ == "__main__":
    unittest.main()
