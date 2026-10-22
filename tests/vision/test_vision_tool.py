import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from vision.vision_tool import pack,unpack,generate,inspect,replay,load
RUNNER=Path(sys.argv.pop(1)) if len(sys.argv)>1 else ROOT/'build/host-tests/vision_replay'

class Tests(unittest.TestCase):
    def test_cross_language_protocol(self):
        rows=[{'arrival_ms':0,'frame_hex':pack(255,-.3,.12,-.7).hex()}]
        report=replay(rows,RUNNER)
        self.assertEqual(report['wire_valid'],1)
        self.assertEqual(report['last_wire']['sequence'],255)
        self.assertAlmostEqual(report['last_wire']['yaw_rad'],-.3,places=6)
        self.assertAlmostEqual(report['last_wire']['pitch_rad'],.12,places=6)
        self.assertAlmostEqual(report['last_wire']['yaw_rate_rad_s'],-.7,places=6)
        self.assertEqual(unpack(bytes.fromhex(rows[0]['frame_hex']))['can_shoot'],0)
    def test_wire_mutations(self):
        good=pack(1,.1,.05,.3)
        for index in range(len(good)):
            bad=bytearray(good); bad[index]^=1
            with self.assertRaises(ValueError):unpack(bad)
        bad=bytearray(good); bad[-1]^=1
        self.assertEqual(replay([{'arrival_ms':0,'frame_hex':bad.hex()}],RUNNER)['wire_valid'],0)
    def test_moving_targets_real_runtime(self):
        for scenario in ('fixed','ramp','sine','reverse'):
            with self.subTest(scenario=scenario):
                rows=generate(scenario=scenario)
                self.assertEqual(inspect(rows)['errors'],[])
                report=replay(rows,RUNNER)
                self.assertTrue(report['ran_both_axes']); self.assertEqual(report['final_fault'],0)
                self.assertGreater(report['torque_frames'],1000)
                self.assertGreater(report['samples'],1000)
                self.assertLess(report['axes'][0]['rmse_rad'],.1)
                self.assertLess(report['axes'][1]['rmse_rad'],.1)
    def test_delay_drop_and_frequency(self):
        for hz in (.2,.8,1.5):
            report=replay(generate(frequency=hz,delay_ms=40,drop_every=5),RUNNER)
            self.assertTrue(report['ran_both_axes']); self.assertFalse(report['restart_without_off'])
            self.assertEqual(report['final_fault'],0)
    def test_loss_and_crc_recovery_stay_disabled(self):
        for opts in ({'loss_from_ms':4500,'loss_to_ms':5000},{'corrupt_every':200}):
            report=replay(generate(scenario='fixed',**opts),RUNNER)
            self.assertTrue(report['ran_both_axes']); self.assertGreater(report['fault_first_ms'],3000)
            self.assertTrue(report['final_fault'] & 256); self.assertFalse(report['restart_without_off'])
    def test_file_limits(self):
        rows=generate(duration_ms=4000)
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'frames.jsonl'; p.write_text('\n'.join(json.dumps(x) for x in rows))
            self.assertEqual(load(p),rows)
            rows[2]['arrival_ms']=-1; p.write_text('\n'.join(json.dumps(x) for x in rows))
            with self.assertRaises(ValueError):load(p)
        for args in ({'frequency':float('nan')},{'period_ms':0},{'duration_ms':100000},{'loss_from_ms':500,'loss_to_ms':400}):
            with self.assertRaises(ValueError): generate(**args)

if __name__=='__main__':unittest.main()
