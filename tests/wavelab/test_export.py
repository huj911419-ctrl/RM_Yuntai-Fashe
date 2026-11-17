"""Offline recorder-to-WaveLab tests; generated records are explicitly synthetic."""
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from wavelab.export_session import export_session


def friction(times=None, revisions=None, invalid=(), schema=2):
    times = times or list(range(100, 106))
    metadata = (f"[scope] schema={schema} available=1 first=1 next={len(times)+1} frozen=1 manual=1 "
                "pending=0 trigger=0 fault=0 post=0 armed=1\n"
                "[scope_units] rpm_scale=1000 raw_scale=1 period_ms=1 capacity=256 "
                "feedback_timeout_ms=50 command_timeout_ms=250 max_step_ms=5\n")
    text = ""
    for start in range(0, len(times), 2):
        text += metadata
        for i in range(start, min(start + 2, len(times))):
            seq, stamp = i + 1, times[i]
            revision = revisions[i] if revisions is not None else 7
            text += (f"[fscope] seq={seq} t={stamp} sample={seq} revision={revision} gen=1 age=1 step=1 fault=0 active=0\n"
                     f"[fscope_state] seq={seq} request=7 enabled=7 online=7 ready=7 phase=2 source=1 epoch=2 rearm=0\n")
            for wheel in (1, 2, 3):
                flags = 17 if seq in invalid else 19
                text += (f"[fscope_w] seq={seq} wheel={wheel} rx={stamp} target=1100000 ref=1000000 rpm=999125 "
                         f"out=40 p=25 i=15 d=0 iq=-21 temp=30 flags={flags}\n")
                if schema == 2:
                    text += (f"[fscope_rx] seq={seq} wheel={wheel} count={seq} reject=0 ecd=2 "
                             "rpm_raw=999 iq_raw=-21 dir=1\n")
        text += f"[scope_end] start={start+1} complete=1\n"
    return text


def gimbal(times=None, invalid=(), references=None):
    times = times or list(range(100, 160, 10))
    text = ""
    for start in range(0, len(times), 4):
        text += (f"[record] schema=1 first=1 next={len(times)+1} overwritten=0 frozen=1 "
                 "trigger=1 fault=2 period_ms=10 post=0 armed=1\n")
        for i in range(start, min(start + 4, len(times))):
            seq, flags = i + 1, 3 if i + 1 in invalid else 7
            reference = references[i] if references is not None else 5
            text += f"[rec] seq={seq} t={times[i]} ref={reference} fault=0 flags={flags} mode=1 enabled=3 running=3\n"
            for axis in (0, 1):
                text += (f"[rec_axis] seq={seq} axis={axis} target=1000000 measured=900000 "
                         "rate_ref=200000 rate=100000 torque=300000 integral=20000 sat=0\n")
        text += f"[record_end] start={start+1} complete=1\n"
    return text


class ExportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.source = self.directory / "input.txt"
        self.output = self.directory / "output"

    def convert(self, kind, text, synthetic=True):
        self.source.write_text(text, encoding="utf-8")
        return export_session(kind, self.source, self.output, synthetic)

    @staticmethod
    def rows(path):
        with path.with_name("samples.csv").open(newline="") as stream:
            return list(csv.DictReader(stream))

    def test_friction_units_raw_preservation_and_provenance(self):
        text = friction()
        paths = self.convert("friction", text)
        self.assertEqual(len(paths), 3)
        self.assertEqual((self.output / "source.txt").read_bytes(), self.source.read_bytes())
        for path in paths:
            manifest = json.loads(path.read_text())
            self.assertEqual(manifest["profile"], "pid")
            self.assertEqual(manifest["signals"]["feedback"]["unit"], "rpm")
            self.assertEqual(manifest["signals"]["output"]["unit"], "C620_raw")
            self.assertTrue(manifest["metadata"]["synthetic"])
            self.assertFalse(manifest["metadata"]["hardware_validated"])
            self.assertEqual(manifest["metadata"]["source_sha256"], hashlib.sha256(self.source.read_bytes()).hexdigest())
            self.assertEqual(manifest["parameters"], {})
            rows = self.rows(path)
            self.assertEqual(len(rows), 6)
            self.assertEqual(float(rows[0]["feedback"]), 999.125)
            self.assertEqual(float(rows[-1]["elapsed_ms"]), 5)
            self.assertEqual(float(rows[0]["feedback_current"]), -21)

    def test_schema_one_does_not_invent_raw_feedback(self):
        paths = self.convert("friction", friction(schema=1))
        self.assertNotIn("unfiltered_physical_rpm", self.rows(paths[0])[0])

    def test_gimbal_motion_does_not_invent_inner_reference(self):
        paths = self.convert("gimbal", gimbal())
        self.assertEqual(len(paths), 2)
        for path in paths:
            manifest = json.loads(path.read_text())
            self.assertEqual(manifest["profile"], "motion")
            self.assertNotIn("inner_ref", manifest["signals"])
            self.assertEqual(manifest["signals"]["velocity_ref"]["unit"], "rad/s")
            self.assertIn("not servo inner-loop", manifest["signals"]["velocity_ref"]["description"])
            self.assertEqual(float(self.rows(path)[0]["control_output"]), .3)
            self.assertEqual(float(self.rows(path)[0]["velocity_ref"]), .2)

    def test_invalid_points_split_and_remain_in_evidence(self):
        paths = self.convert("friction", friction(list(range(100, 107)), invalid=(4,)))
        self.assertEqual(len(paths), 6)
        self.assertTrue(all(len(self.rows(path)) == 3 for path in paths))
        report = json.loads((self.output / "conversion.json").read_text())
        self.assertEqual(len(report["excluded"]), 3)
        self.assertTrue(all(item["sequence"] == 4 for item in report["excluded"]))
        self.assertIn("flags=17", (self.output / "source.txt").read_text())

    def test_time_gaps_and_configuration_changes_split(self):
        for kind, text, count in (
                ("friction", friction([100, 101, 102, 105, 106, 107]), 6),
                ("friction", friction(revisions=[7, 7, 7, 8, 8, 8]), 6),
                ("gimbal", gimbal([100, 110, 120, 150, 160, 170]), 4),
                ("gimbal", gimbal(references=[5, 5, 5, 6, 6, 6]), 4)):
            with self.subTest(kind=kind, text=text[-80:]):
                self.output = self.directory / f"output-{len(list(self.directory.glob('output*')))}"
                paths = self.convert(kind, text)
                self.assertEqual(len(paths), count)
                self.assertTrue(all(len(self.rows(path)) == 3 for path in paths))
                report = json.loads((self.output / "conversion.json").read_text())
                self.assertTrue(report["boundaries"])

    def test_uint32_time_wrap_is_unwrapped_without_pc_clock(self):
        paths = self.convert("friction", friction([0xfffffffd, 0xfffffffe, 0xffffffff, 0, 1, 2]))
        self.assertEqual([int(row["elapsed_ms"]) for row in self.rows(paths[0])], list(range(6)))

    def test_same_timestamp_is_not_a_continuous_wave(self):
        paths = self.convert("friction", friction([100, 101, 102, 102, 103, 104]))
        self.assertEqual(len(paths), 6)
        for path in paths:
            times = [int(row["elapsed_ms"]) for row in self.rows(path)]
            self.assertTrue(all(b > a for a, b in zip(times, times[1:])))

    def test_short_invalid_records_report_without_fake_session(self):
        paths = self.convert("gimbal", gimbal(invalid=(3, 6)))
        self.assertEqual(paths, [])
        report = json.loads((self.output / "conversion.json").read_text())
        self.assertEqual(len(report["short_segments"]), 4)
        self.assertEqual(len(report["excluded"]), 4)
        self.assertTrue((self.output / "source.txt").exists())

    def test_incomplete_live_malformed_or_changed_ring_is_rejected(self):
        cases = [("friction", friction().replace("frozen=1", "frozen=0")),
                 ("friction", friction().replace("pending=0", "pending=1")),
                 ("friction", friction().rsplit("[scope_end]", 1)[0]),
                 ("gimbal", gimbal().replace("frozen=1", "frozen=0")),
                 ("gimbal", gimbal().replace("start=5", "start=4")),
                 ("gimbal", gimbal().replace("next=7", "next=8")),
                 ("gimbal", gimbal().replace("fault=0", "fault=-1")),
                 ("gimbal", gimbal().replace("fault=0", "fault=4294967296")),
                 ("gimbal", gimbal().replace("ref=5", "ref=5 junk")),
                 ("gimbal", gimbal().rsplit("[record_end]", 1)[0])]
        for kind, text in cases:
            with self.subTest(kind=kind, text=text[-80:]), self.assertRaises(ValueError):
                self.convert(kind, text)
            self.assertFalse(self.output.exists())

    def test_existing_output_and_invalid_origin_rejected(self):
        self.convert("friction", friction())
        with self.assertRaises(FileExistsError):
            export_session("friction", self.source, self.output, True)
        with self.assertRaises(ValueError):
            export_session("friction", self.source, self.directory / "new", None)

    def test_recorded_origin_remains_unverified(self):
        paths = self.convert("gimbal", gimbal(), synthetic=False)
        metadata = json.loads(paths[0].read_text())["metadata"]
        self.assertFalse(metadata["synthetic"])
        self.assertFalse(metadata["hardware_validated"])
        self.assertEqual(metadata["source_origin"], "declared_device_record_unverified")

    def test_cli_requires_explicit_origin(self):
        self.source.write_text(friction())
        command = [sys.executable, str(ROOT / "tools/wavelab/export_session.py"), "--kind", "friction",
                   "--input", str(self.source), "--output", str(self.output)]
        self.assertEqual(subprocess.run(command, capture_output=True).returncode, 2)
        result = subprocess.run(command + ["--synthetic"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(len(result.stdout.splitlines()), 3)

    @unittest.skipUnless(os.environ.get("FRICTION_FORMATTER"), "optional production formatter executable")
    def test_production_friction_formatter(self):
        subprocess.run([os.environ["FRICTION_FORMATTER"], "--scope-sample", str(self.source)], check=True, capture_output=True)
        paths = export_session("friction", self.source, self.output, True)
        self.assertEqual(len(paths), 3)

    @unittest.skipUnless(os.environ.get("WAVELAB_ROOT"), "optional installed WaveLab contract/service")
    def test_actual_wavelab_contract_and_analysis(self):
        sys.path.insert(0, os.environ["WAVELAB_ROOT"])
        from workbench.contract import validate_manifest
        from workbench.service import analyze_project
        from workbench.tuning import build_tuning_request
        for kind, text in (("friction", friction()), ("gimbal", gimbal())):
            self.output = self.directory / kind
            for path in self.convert(kind, text):
                self.assertEqual(validate_manifest(json.loads(path.read_text())), [])
                session = analyze_project(path)
                self.assertEqual(len(session.time_s), 6)
                request = build_tuning_request(session)
                self.assertTrue(request["experiment"]["provenance"]["synthetic"])
                self.assertTrue(request["unknowns"])


if __name__ == "__main__":
    unittest.main()
