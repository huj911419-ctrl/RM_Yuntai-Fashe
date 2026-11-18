"""Qt integration with fake USB and offline simulations; never enumerate devices."""
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from PySide6 import QtWidgets as W
from wavelab.panel import ProjectPanel
from wavelab.parameters import Snapshot, bits_of
from test_parameters import Board
from test_export import friction


class Device(Board):
    def __enter__(self): return self
    def __exit__(self, *_): pass


class Window(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.tabs = W.QTabWidget()
        self.wave_page = W.QWidget()
        self.tabs.addTab(self.wave_page, "wave")
        self.loaded = None

    def load_path(self, path): self.loaded = path


class PanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.sequence = 0
        def output(label):
            self.sequence += 1
            return Path(self.temp.name) / f"{self.sequence}-{label}"
        self.output_patch = patch("wavelab.panel.new_output", side_effect=output)
        self.output_patch.start(); self.addCleanup(self.output_patch.stop)
        self.window = Window()
        self.panel = ProjectPanel(self.window)
        self.addCleanup(self.window.close)

    def finish(self):
        deadline = time.monotonic() + 30
        while self.panel.busy() and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(.005)
        self.app.processEvents()
        self.assertFalse(self.panel.busy(), self.panel.log.toPlainText())

    def read_device(self, device):
        self.panel.port.setEditText("test-no-device")
        with patch("serial.Serial", return_value=device) as serial_open:
            self.panel.read_button.click(); self.finish()
            self.assertTrue(serial_open.call_args.kwargs["exclusive"])
        self.assertIsNotNone(self.panel.baseline, self.panel.log.toPlainText())

    def test_open_and_switch_never_connect(self):
        with patch("serial.Serial", side_effect=AssertionError("unexpected device IO")):
            self.assertEqual(self.panel.table.rowCount(), 13)
            self.assertFalse(self.panel.apply_button.isEnabled())
            self.panel.set_sessions([Path(self.temp.name) / 'previous' / 'manifest.json'])
            self.panel.profile.setCurrentIndex(1)
            self.assertEqual(self.panel.table.rowCount(), 6)
            self.assertEqual(self.panel.sessions.count(), 0)
            self.assertFalse(self.panel.open_button.isEnabled())
            self.assertFalse(self.panel.apply_button.isEnabled())

    def test_cancel_preserves_sessions_but_failed_import_clears_them(self):
        old = Path(self.temp.name) / 'previous' / 'manifest.json'
        self.panel.set_sessions([old])
        with patch.object(W.QFileDialog, 'getOpenFileName', return_value=('', '')):
            self.panel.import_button.click()
        self.assertEqual(self.panel.manifests, [old])
        missing = Path(self.temp.name) / 'missing.txt'
        with patch.object(W.QFileDialog, 'getOpenFileName', return_value=(str(missing), '')), \
                patch.object(W.QInputDialog, 'getItem', return_value=('合成/仿真记录', True)):
            self.panel.import_button.click()
            self.finish()
        self.assertIn('失败', self.panel.log.toPlainText())
        self.assertEqual(self.panel.sessions.count(), 0)
        self.assertFalse(self.panel.open_button.isEnabled())
        self.panel.open_button.click()
        self.assertIsNone(self.window.loaded)

    def test_read_edit_apply_and_port_invalidates_baseline(self):
        device = Device(); self.read_device(device)
        self.panel.editors[1].setText("0.7")
        self.assertFalse(any(c.startswith("param begin") for c in device.commands))
        with patch("serial.Serial", return_value=device):
            self.panel.apply_button.click(); self.finish()
        self.assertEqual(self.panel.baseline.bits[1], bits_of(.7))
        self.assertEqual(self.panel.baseline.revision, 5)
        self.assertTrue(list(Path(self.temp.name).glob("*-apply/readback.json")))
        self.panel.port.setEditText("another-no-device")
        self.assertIsNone(self.panel.baseline)
        self.assertFalse(self.panel.apply_button.isEnabled())

    def test_failure_clears_baseline_and_records_unknown_outcome(self):
        device = Device(); self.read_device(device)
        device.bad_readback = True
        self.panel.editors[1].setText("0.7")
        with patch("serial.Serial", return_value=device):
            self.panel.apply_button.click(); self.finish()
        self.assertIsNone(self.panel.baseline)
        self.assertFalse(self.panel.apply_button.isEnabled())
        self.assertEqual(sum(c.startswith("param commit") for c in device.commands), 1)
        reports = list(Path(self.temp.name).glob("*-apply/result.json"))
        self.assertEqual(len(reports), 1)
        self.assertIn('"complete": false', reports[0].read_text())

    def test_candidate_file_roundtrip_is_review_only(self):
        device = Device(); self.read_device(device)
        baseline = self.panel.baseline
        self.panel.editors[1].setText("0.7")
        self.panel.save_button.click()
        path = next(Path(self.temp.name).glob("*-candidate/candidate.json"))
        self.panel.reset_button.click()
        self.assertEqual(self.panel.editors[1].text(), "1")
        with patch.object(W.QFileDialog, "getOpenFileName", return_value=(str(path), "JSON")), \
                patch("serial.Serial", side_effect=AssertionError("file import opened serial")):
            self.panel.load_button.click()
        self.assertEqual(self.panel.editors[1].text(), "0.7")
        self.assertEqual(self.panel.baseline, baseline)
        path.write_text(path.read_text().replace('"friction"', '"gimbal"'))
        self.panel.reset_button.click()
        with patch.object(W.QFileDialog, "getOpenFileName", return_value=(str(path), "JSON")):
            self.panel.load_button.click()
        self.assertEqual(self.panel.editors[1].text(), "1")
        self.assertFalse(any(c.startswith("param begin") for c in device.commands))

    def test_offline_search_never_writes_candidates_or_opens_serial(self):
        for profile in (0, 1):
            self.panel.profile.setCurrentIndex(profile)
            values = ([300.] + [1., 2., 0., 1500.] * 3) if profile == 0 else [8., .4, .1] * 2
            baseline = Snapshot(self.panel.kind(), "fixture", "fixture", 7,
                                tuple(bits_of(v) for v in values))
            self.panel.ready(baseline)
            before = [editor.text() for editor in self.panel.editors]
            with patch("serial.Serial", side_effect=AssertionError("offline search opened serial")):
                self.panel.auto_button.click(); self.finish()
            self.assertEqual(self.panel.baseline, baseline)
            self.assertEqual([editor.text() for editor in self.panel.editors], before)
            self.assertTrue(self.panel.manifests, self.panel.log.toPlainText())
            self.panel.open_button.click()
            self.assertTrue(self.window.loaded.is_file())

    def test_frozen_capture_uses_no_freeze_or_motion_command(self):
        self.panel.port.setEditText("test-no-device")
        def collect(device, emit):
            emit("synthetic fixture capture")
            return {"complete": True, "scope_text": friction()}
        with patch("serial.Serial", return_value=Device()), \
                patch("friction.capture_scope.collect", side_effect=collect) as capture:
            self.panel.capture_button.click(); self.finish()
        self.assertEqual(len(capture.call_args.args), 2)
        self.assertEqual(capture.call_args.kwargs, {})
        self.assertEqual(len(self.panel.manifests), 3, self.panel.log.toPlainText())
        self.assertFalse(self.panel.apply_button.isEnabled())


if __name__ == "__main__": unittest.main()
