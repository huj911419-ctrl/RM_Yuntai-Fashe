from pathlib import Path
import csv
import io
import json
import math
import subprocess
import sys
import tempfile
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from friction.identify_model import identify,metadata
from friction.run_virtual_trials import run
BINARY=Path(sys.argv.pop(1)).resolve()
META={'schema':1,'source':'synthetic','time_unit':'s','rate_unit':'rad/s','command_unit':'raw',
      'signal':'unfiltered','timing_verified':True,'same_coordinate_frame':True,'max_gap_s':.002,'friction_scale_rad_s':.1}
class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            trace=Path(folder)/'trace.csv'; run(BINARY,1,1,0,trace)
            out=io.StringIO(); writer=csv.writer(out); writer.writerow(['time_s','rate_rad_s','command_raw','valid'])
            for row in csv.DictReader(io.StringIO(trace.read_text())):
                # Fit the continuous moving segment; this model omits breakaway stiction.
                if row['enabled']!='7' or float(row['truth1_rpm'])<=100:
                    continue
                writer.writerow([int(row['time_ms'])/1000,float(row['truth1_rpm'])*math.tau/60,row['command1_raw'],1])
            cls.text=out.getvalue()
    def test_recovers_assumed_ratios_not_physical_calibration(self):
        r=identify(self.text,META)
        for name,expected in [('a_rad_s2_per_raw',.5),('b_per_s',.4),('c_rad_s2',20.)]:
            self.assertAlmostEqual(r[name],expected,delta=expected*.001)
        self.assertLess(r['validation_delta_rate_rmse_rad_s'],1e-5)
        self.assertFalse(r['hardware_validated']); self.assertFalse(r['automatic_parameter_apply'])
        self.assertEqual(r['issues'],[])
    def test_invalid_data_and_metadata(self):
        lines=self.text.splitlines()
        cases=['\n'.join(lines[:100]),'\n'.join(lines[:2]+lines[1:]),
               self.text.replace(',1\r\n',',0\r\n',1),self.text.replace('0.02,','nan,',1)]
        for bad in cases:
            with self.assertRaises(ValueError): identify(bad,META)
        for key,value in [('timing_verified',False),('same_coordinate_frame',False),('rate_unit','rpm'),('signal','filtered'),('schema',True)]:
            with self.assertRaises(ValueError): identify(self.text,META|{key:value})
        with self.assertRaises(ValueError): metadata(json.dumps(META)[:-1]+',"schema":1}')
    def test_zero_excitation_rejected(self):
        text='time_s,rate_rad_s,command_raw,valid\n'+''.join(f'{i*.001},0,0,1\n' for i in range(1000))
        with self.assertRaises(ValueError): identify(text,META)
    def test_collinear_and_extreme_inputs_rejected(self):
        text='time_s,rate_rad_s,command_raw,valid\n'+''.join(f'{i*.001},100,1,1\n' for i in range(1000))
        with self.assertRaises(ValueError): identify(text,META)
        text='time_s,rate_rad_s,command_raw,valid\n'+''.join(f'{i*1e300},1,1e300,1\n' for i in range(1000))
        with self.assertRaises(ValueError): identify(text,META|{'max_gap_s':1e301})
    def test_cli_never_overwrites(self):
        with tempfile.TemporaryDirectory() as folder:
            base=Path(folder); data=base/'input.csv'; meta=base/'meta.json'; output=base/'report.json'
            data.write_text(self.text); meta.write_text(json.dumps(META))
            cmd=[sys.executable,str(ROOT/'tools/friction/identify_model.py'),str(data),'--metadata',str(meta),'--output',str(output)]
            self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,2)
            self.assertEqual(data.read_text(),self.text.replace('\r\n','\n'))
if __name__=='__main__': unittest.main()
