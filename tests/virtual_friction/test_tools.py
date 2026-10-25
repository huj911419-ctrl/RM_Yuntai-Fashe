from pathlib import Path
import json
import subprocess
import sys
import tempfile
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from friction.run_virtual_trials import run,summarize
BINARY=Path(sys.argv.pop(1)).resolve()
class Tests(unittest.TestCase):
    def test_determinism_and_metrics(self):
        a=run(BINARY,1,1,0)
        self.assertEqual(a,run(BINARY,1,1,0))
        self.assertEqual(len(a['stages']),9)
        self.assertGreater(summarize(a)['tracking_rmse_rpm'],0)
        self.assertEqual([r['samples'] for r in a['stages']],[3500]*3+[4500]*3+[3500]*3)
        self.assertTrue(all(r['settling_ms'] is not None for r in a['stages']))
    def test_incomplete_stages_are_not_zero_error(self):
        a=run(BINARY,1,1,1)
        self.assertTrue(a['trial_fault'])
        for row in a['stages'][3:]:
            self.assertEqual(row['samples'],0)
            self.assertIsNone(row['rmse_rpm']); self.assertIsNone(row['saturation_ratio'])
    def test_invalid_arguments_and_output_overwrite(self):
        for args in (['3','1','0'],['1','0','0'],['1','1','nan'],['1','1','-1']):
            self.assertEqual(subprocess.run([str(BINARY),*args],capture_output=True).returncode,2)
        with tempfile.TemporaryDirectory() as folder:
            trace=Path(folder)/'trace.csv'
            run(BINARY,1,1,0,trace)
            before=trace.read_bytes()
            with self.assertRaises(subprocess.CalledProcessError): run(BINARY,1,1,0,trace)
            self.assertEqual(trace.read_bytes(),before)
    def test_full_sweep(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'new'
            cmd=[sys.executable,str(ROOT/'tools/friction/run_virtual_trials.py'),'--binary',str(BINARY),'--output',str(output)]
            subprocess.run(cmd,check=True,capture_output=True)
            r=json.loads((output/'report.json').read_text())
            self.assertTrue(r['complete']); self.assertEqual(len(r['cases']),12); self.assertEqual(len(r['faults']),7)
            self.assertGreater(r['saturation_stress']['stages'][3]['saturation_ratio'],.5)
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
if __name__=='__main__': unittest.main()
