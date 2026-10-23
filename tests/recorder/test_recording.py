import copy
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from gimbal.recording import parse, analyze, step_metrics
from gimbal.capture_records import collect
from usb_capture import CaptureError


def sample(n, measured=0, flags=7, time=None):
    return f'[rec] seq={n} t={n*10 if time is None else time} ref=1 fault=0 flags={flags} mode=1 enabled=3 running=3\n' + ''.join(
        f'[rec_axis] seq={n} axis={i} target=1000000 measured={measured} rate_ref=0 rate=0 torque=100000 integral=0 sat={i}\n' for i in (0, 1))

INFO = '[record] schema=1 first=1 next=5 overwritten=0 frozen=1 trigger=1 fault=2 period_ms=10 post=0\n'

def capture(*chunks):
    return ''.join(INFO + ''.join(chunks[n:n+4]) + f'[record_end] start={n+1} complete=1\n' for n in range(0,len(chunks),4))

class Device:
    def __init__(self, profile='gimbal_observe', missing=False):
        self.profile, self.missing = profile, missing
        self.pending = bytearray(); self.commands = []; self.tick = 0.
    def write(self, data):
        c = data.decode().strip(); self.commands.append(c)
        response = ''
        if c == 'stream off': response = '[OK] stream=0\n'
        if c == 'version': response = f'[firmware] profile={self.profile} build=test\n'
        if c == 'record': response = INFO + '[record_end] start=0 complete=1\n'
        if c == 'record 1': response = INFO + (''.join(sample(n) for n in range(1,5)) if not self.missing else '[record_missing] seq=1\n') + '[record_end] start=1 complete=1\n'
        self.pending.extend(response.encode()); return len(data)
    def read(self, size):
        self.tick += .01
        block = bytes(self.pending[:min(size, 73)]); del self.pending[:len(block)]; return block
    def clock(self): return self.tick

class LiveDevice(Device):
    def __init__(self, fail=None):
        super().__init__(); self.fail=fail; self.pages=0; self.waits=0
    def wait(self, seconds): self.tick+=seconds; self.waits+=1
    def read(self, size):
        self.tick+=.002
        block=bytes(self.pending[:size]); del self.pending[:len(block)]; return block
    def write(self, data):
        command=data.decode().strip()
        if not command.startswith('record'): return super().write(data)
        self.commands.append(command)
        end=int(self.tick*100)+1
        if command!='record': self.pages+=1
        if self.pages>=2 and self.fail=='reset': end=1
        first=max(1,end-256)
        meta=f'[record] schema=1 first={first} next={end} overwritten={first-1} frozen=0 trigger=0 fault=0 period_ms=10 post=0\n'
        start=0 if command=='record' else int(command.split()[1])
        rows=''
        if start:
            rows=''.join(sample(n) for n in range(start,min(start+4,end)))
            if self.fail=='overrun' and self.pages>=2: rows=f'[record_missing] seq={start}\n'
        response=meta+rows+f'[record_end] start={start} complete=1\n'
        self.pending.extend(response.encode()); return len(data)

class Tests(unittest.TestCase):
    def test_metrics(self):
        rows, infos = parse(capture(sample(1), sample(2, 500000)))
        m = analyze(rows, infos)
        self.assertAlmostEqual(m['axes'][0]['rmse_rad'], math.sqrt(.625))
        self.assertEqual(m['axes'][1]['saturation_ratio'], 1)
        self.assertEqual(m['axes'][0]['peak_error_rad'], 1)
    def test_invalid_not_zero_error(self):
        rows, infos = parse(capture(sample(1, flags=0)))
        self.assertIsNone(analyze(rows, infos)['axes'][0]['rmse_rad'])
    def test_truncation_duplicate_and_wrong_schema(self):
        for text in (capture(sample(1),sample(1)), INFO+sample(1), INFO+sample(1).split('[rec_axis]')[0], INFO.replace('schema=1','schema=2')+sample(1), INFO+sample(1)+'[record_missing] seq=2'):
            with self.assertRaises(ValueError): parse(text)
    def test_time_wrap_and_gaps(self):
        rows, info = parse(capture(sample(1,time=4294967290), sample(3,time=14)))
        m = analyze(rows, info)
        self.assertEqual(m['duration_ms'], 20); self.assertEqual(m['sequence_gaps'], 1)
    def test_malformed_numbers_and_unfinished_page(self):
        good=capture(sample(1))
        for text in (good.replace('target=1000000','target=1000000.5'),good.replace('flags=7','flags=7 flags=0'),good.replace('complete=1','complete=0'),good.split('[record_end]')[0]):
            with self.assertRaises(ValueError):parse(text)
    def test_known_step(self):
        text = capture(*(sample(n, min(n*100000,1000000)) for n in range(1,41)))
        rows,_ = parse(text)
        m = step_metrics(rows, 0, 0, 0, 1)
        self.assertEqual(m['response_90_ms'], 80); self.assertEqual(m['settling_ms'],90)
        self.assertEqual(m['overshoot_percent'], 0)
        bad=copy.deepcopy(rows); bad[15]['ref']=2
        self.assertFalse(step_metrics(bad,0,0,0,1)['available'])
    def test_frozen_export(self):
        d=Device(); report=collect(d,lambda _:None,clock=d.clock)
        self.assertEqual(report['samples'],4); self.assertTrue(report['complete'])
        self.assertEqual(d.commands[-2:],['record','record 1'])
    def test_continuous_export_and_bounded_polling(self):
        d=LiveDevice()
        report=collect(d,lambda _:None,seconds=.4,clock=d.clock,wait=d.wait)
        self.assertGreater(report['samples'],20); self.assertEqual(report['sequence_gaps'],0)
        self.assertGreater(d.waits,0)
        self.assertFalse(report['recorder']['frozen'])
    def test_live_reset_and_overrun_abort(self):
        for failure in ('reset','overrun'):
            d=LiveDevice(failure)
            with self.assertRaises(CaptureError):collect(d,lambda _:None,seconds=.4,clock=d.clock,wait=d.wait)
            self.assertEqual(d.commands.count('version'),1)
    def test_wrong_board_and_missing(self):
        for d in (Device('friction_bench'),Device(missing=True)):
            with self.assertRaises(CaptureError): collect(d,lambda _:None,clock=d.clock)
        d=Device('friction_bench')
        with self.assertRaises(CaptureError): collect(d,lambda _:None,clock=d.clock)
        self.assertNotIn('record',d.commands)

if __name__=='__main__': unittest.main()
