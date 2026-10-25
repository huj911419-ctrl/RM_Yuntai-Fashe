"""Regression: reports must not claim stress seeds that CTest never executed."""
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location(
    "verify_offline", Path(__file__).resolve().parents[1] / "verify_offline.py")
VERIFY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(VERIFY)


class OfflineReportTests(unittest.TestCase):
    def test_analysis_tools_are_fingerprinted(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "tools").mkdir()
            tool = root / "tools" / "analysis.py"
            tool.write_text("version = 1\n")
            with patch.object(VERIFY, "REPO", root):
                old = VERIFY.fingerprint()
                tool.write_text("version = 2\n")
                new = VERIFY.fingerprint()
            self.assertEqual(old["files"], 1)
            self.assertNotEqual(old["sha256"], new["sha256"])

    def parse(self, cases):
        return VERIFY.read_test_results(io.StringIO(f"<testsuite>{cases}</testsuite>"))

    def test_seed_comes_from_execution_not_case_name(self):
        tests = self.parse('''
            <testcase name="control_stress"><system-out>Reproducible stress seed=7
PASS</system-out></testcase>
            <testcase name="control_stress_seed_20260929"/>
            <testcase name="unrelated"><system-out>Reproducible stress seed=8</system-out></testcase>
        ''')
        self.assertEqual(tests[0], {"name": "control_stress", "status": "passed", "seed": 7})
        self.assertNotIn("seed", tests[1])
        self.assertNotIn("seed", tests[2])

    def test_failed_seed_retains_failed_status_and_skipped_is_not_executed(self):
        tests = self.parse('''
            <testcase name="control_stress"><failure/><system-out>Reproducible stress seed=9</system-out></testcase>
            <testcase name="control_stress_skip"><skipped/><system-out>Reproducible stress seed=10</system-out></testcase>
            <testcase name="control_stress_notrun" status="notrun"/>
            <testcase name="control_stress_error"><error/></testcase>
        ''')
        self.assertEqual(tests[0]["status"], "failed")
        self.assertEqual(tests[0]["seed"], 9)
        self.assertEqual([test["status"] for test in tests[1:]], ["skipped", "skipped", "failed"])
        self.assertTrue(all("seed" not in test for test in tests[1:]))

    def test_empty_report_does_not_claim_default_seeds(self):
        for tests in ([], self.parse('<testcase name="attitude"/>')):
            with self.subTest(tests=tests), tempfile.TemporaryDirectory() as directory:
                report = {"result": "FAIL", "started_utc": "fixture", "sources": {"sha256": "fixture"},
                          "build_removed": True, "steps": [], "tests": tests}
                VERIFY.write_report(Path(directory), report)
                text = (Path(directory) / "report.md").read_text(encoding="utf-8")
                self.assertIn("无执行记录", text)
                self.assertNotIn("20260929", text)
                self.assertNotIn("4294967295", text)
                self.assertEqual(json.loads((Path(directory) / "report.json").read_text())["tests"], tests)


if __name__ == "__main__":
    unittest.main()
