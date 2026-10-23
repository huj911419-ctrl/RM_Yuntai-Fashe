from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"tools"))
from friction.scope import parse,analyze,csv_text
from friction.capture_scope import collect
from usb_capture import CaptureError
from usb_console import allowed_command
BINARY=Path(sys.argv.pop(1)).resolve()
RUNTIME_BINARY=Path(sys.argv.pop(1)).resolve()


class Device:
    def __init__(self,text,profile="friction_bench",live=False,missing=False,reset=False):
        self.pages=text[text.index("[scope]"):].split("[scope]")[1:]
        self.pages=["[scope]"+page for page in self.pages]
        self.profile,self.live,self.missing,self.reset=profile,live,missing,reset
        self.pending=bytearray(); self.commands=[]; self.tick=0.
    def write(self,data):
        command=data.decode().strip(); self.commands.append(command); response=""
        if command=="stream off": response="[OK] stream=0\n"
        elif command=="version": response=f"[firmware] profile={self.profile} build=test\n"
        elif command in ("scope","scope freeze"):
            if command=="scope freeze": self.live=False
            response="\n".join(self.pages[0].splitlines()[:2])+"\n[scope_end] start=0 complete=1\n"
        elif command.startswith("scope "):
            index=int(command.split()[1]); response=self.pages[0 if index==1 else 1]
            if self.missing: response=response.replace("[fscope] seq=1 ","[scope_missing] seq=1 ")
            if self.reset and index==3: response=response.replace("next=4","next=3")
        if self.live: response=response.replace("frozen=1","frozen=0").replace("manual=1","manual=0")
        self.pending.extend(response.encode()); return len(data)
    def read(self,size):
        self.tick+=.01
        block=bytes(self.pending[:min(size,61)]); del self.pending[:len(block)]; return block
    def clock(self): return self.tick


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"scope.txt"
            subprocess.run([str(BINARY),"--scope-sample",str(path)],check=True,capture_output=True)
            cls.text=path.read_text()
            subprocess.run([str(RUNTIME_BINARY),"--rx-sample",str(path)],check=True,capture_output=True)
            cls.runtime_text=path.read_text()
    def test_metrics_and_feedback_timestamps(self):
        r=analyze(self.text)
        self.assertEqual(r["samples"],3); self.assertEqual(r["duration_ms"],2)
        for w in r["wheels"]:
            self.assertEqual(w["valid_samples"],3); self.assertAlmostEqual(w["tracking_rmse_rpm"],.875)
            self.assertEqual(w["feedback_timestamp_changes"],1)
            self.assertEqual(w["rx_diagnostics"]["frames_between_snapshots"],0)
            self.assertEqual(w["rx_diagnostics"]["raw_samples_retained"],1)
            self.assertAlmostEqual(w["rx_diagnostics"]["raw_filtered_difference_rmse_rpm"],.875)
        csv=csv_text(self.text)
        self.assertEqual(len(csv.splitlines()),10); self.assertIn("999.125",csv)
        self.assertIn("unfiltered_physical_rpm",csv)
    def test_real_callback_task_formatter_same_ms_burst(self):
        r=analyze(self.runtime_text)
        self.assertEqual(r["samples"],3)
        for w in r["wheels"]:
            self.assertEqual(w["feedback_timestamp_changes"],1)
            rx=w["rx_diagnostics"]
            self.assertEqual(rx["frames_between_snapshots"],4)
            self.assertEqual(rx["unretained_intermediate_frames"],3)
            self.assertEqual(rx["max_frames_per_interval"],4)
            self.assertEqual(rx["raw_samples_retained"],2)
            self.assertEqual(rx["unchanged_intervals"],1)
            self.assertEqual(rx["rejected_frames_between_snapshots"],int(w["wheel"]==1))
            self.assertAlmostEqual(rx["raw_filtered_difference_rmse_rpm"],106.0660307921,places=6)
        device=Device(self.runtime_text)
        result=collect(device,lambda _:None,clock=device.clock)
        self.assertEqual(result["wheels"],r["wheels"])
    def test_old_schema_has_no_invented_raw_data(self):
        old="\n".join(line.replace("schema=2","schema=1") for line in self.text.splitlines()
                      if not line.startswith("[fscope_rx]"))+"\n"
        r=analyze(old)
        self.assertTrue(all(w["rx_diagnostics"] is None for w in r["wheels"]))
        self.assertEqual(len(csv_text(old).splitlines()),10)
        device=Device(old)
        self.assertTrue(collect(device,lambda _:None,clock=device.clock)["complete"])
    def test_counter_wrap_and_first_baseline(self):
        lines=[]
        for line in self.text.splitlines():
            if line.startswith("[fscope_rx]"):
                value=4294967295 if "seq=1 " in line else 0
                line=line.replace("count=5",f"count={value}").replace("reject=0",f"reject={value}")
            lines.append(line)
        for w in analyze("\n".join(lines))["wheels"]:
            self.assertEqual(w["rx_diagnostics"]["frames_between_snapshots"],1)
            self.assertEqual(w["rx_diagnostics"]["rejected_frames_between_snapshots"],1)
            self.assertEqual(w["rx_diagnostics"]["raw_samples_retained"],2)
    def test_raw_completeness_and_consistency(self):
        raw=next(line for line in self.text.splitlines() if line.startswith("[fscope_rx] seq=2 wheel=1 "))
        cases=(self.text.replace(raw,""),self.text.replace(raw,raw+"\n"+raw),
               self.text.replace(raw,raw.replace("count=5","count=4")),
               self.text.replace(raw,raw.replace("count=5","count=2147483653")),
               self.text.replace(raw,raw.replace("rpm_raw=1000","rpm_raw=1001")),
               self.text.replace(raw,raw.replace("dir=1","dir=-1")),
               self.text.replace("iq_raw=-32768","iq_raw=32768"),
               self.text.replace("ecd=8191","ecd=8192"),self.text.replace("dir=1","dir=0"),
               self.text.replace("schema=2","schema=3"),self.text.replace("schema=2","schema=1"))
        for bad in cases:
            with self.subTest(bad=bad[-100:]),self.assertRaises(ValueError): analyze(bad)
    def test_invalid_excluded(self):
        for bad in (self.text.replace("flags=23","flags=21").replace("flags=19","flags=17"),
                    self.text.replace("flags=23","flags=7").replace("flags=19","flags=3"),
                    self.text.replace("fault=0 active=0","fault=4 active=4"),
                    self.text.replace("rx=100","rx=0")):
            r=analyze(bad)
            self.assertTrue(all(w["tracking_rmse_rpm"] is None for w in r["wheels"]))
    def test_truncated_missing_replayed_or_malformed(self):
        cases=(self.text.split("[scope_end]")[0],self.text+self.text,
               self.text.replace("complete=1","complete=0"),
               self.text.replace("rpm=999125","rpm=999125.5"),
               self.text.replace("flags=23","flags=23 flags=0"),
               self.text.replace("[fscope_w] seq=1 wheel=2","[fscope_w] seq=1 wheel=1"),
               self.text.replace("frozen=1","frozen=0"),
               self.text.replace("t=101","t=99"),
               self.text.replace("rpm_scale=1000","rpm_scale=1"))
        for bad in cases:
            with self.subTest(bad=bad[-80:]),self.assertRaises(ValueError): analyze(bad)
    def test_same_ms_fault_is_explicit(self):
        r=analyze(self.text.replace("t=101","t=100"))
        self.assertEqual(r["same_ms_intervals"],1)
    def test_freeze_only_explicit_and_separate(self):
        d=Device(self.text)
        result=collect(d,lambda _:None,clock=d.clock)
        self.assertTrue(result["complete"]); self.assertEqual(result["samples"],3)
        self.assertNotIn("scope freeze",d.commands)
        self.assertTrue(all(allowed_command(c,"friction") for c in d.commands if c!="\x18"))
        self.assertFalse(allowed_command("scope freeze","gimbal"))
        self.assertFalse(allowed_command("scope reset","friction"))
        self.assertFalse(allowed_command("scope 4294967296","friction"))
        d=Device(self.text,live=True)
        with self.assertRaises(CaptureError): collect(d,lambda _:None,clock=d.clock)
        d=Device(self.text,live=True)
        self.assertTrue(collect(d,lambda _:None,freeze=True,clock=d.clock)["freeze_requested"])
        self.assertEqual(d.commands.count("scope freeze"),1)
    def test_wrong_board_loss_reset(self):
        for d in (Device(self.text,profile="gimbal_observe"),Device(self.text,missing=True),Device(self.text,reset=True)):
            with self.assertRaises(CaptureError): collect(d,lambda _:None,freeze=True,clock=d.clock)
            self.assertEqual(d.commands.count("version"),1)
            if d.profile!="friction_bench": self.assertNotIn("scope freeze",d.commands)
    def test_saved_scope_cli(self):
        with tempfile.TemporaryDirectory() as folder:
            path,out=Path(folder)/"scope.txt",Path(folder)/"report.json"
            path.write_text(self.text)
            cmd=[sys.executable,str(ROOT/"tools/friction/scope.py"),str(path),"--output",str(out)]
            self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)


if __name__=="__main__": unittest.main()
