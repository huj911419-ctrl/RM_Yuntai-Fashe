import copy
from pathlib import Path
import json
import sys
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from gimbal.check_profile import validate

class Tests(unittest.TestCase):
    def setUp(self): self.p=json.loads((ROOT/'docs/gimbal/hardware-profile.json').read_text())
    def test_production_stays_uncommissioned(self):
        before=copy.deepcopy(self.p); r=validate(self.p)
        self.assertEqual(self.p,before); self.assertGreater(len(r['missing']),80)
        self.assertEqual(r['invalid'],[]); self.assertFalse(r['output_authorized'])
    def test_bad_numbers_ids_and_units(self):
        for key,value in (('pmax_rad',float('nan')),('tmax_nm',True),('esc_id',2047),('master_id',0),('driver_timeout_ms',101),('positive_direction',0),('can_bus','CAN2')):
            with self.subTest(key=key):
                p=copy.deepcopy(self.p); p['axes']['yaw'][key]=value
                self.assertTrue(validate(p)['invalid'])
    def test_cross_fields(self):
        self.p['axes']['yaw'].update(esc_id=1,master_id=2)
        self.p['axes']['pitch'].update(esc_id=2,master_id=3,mechanical_min_rad=0,mechanical_max_rad=1,soft_margin_rad=.6)
        r=validate(self.p)
        self.assertTrue(any('collision' in x for x in r['invalid']))
        self.assertTrue(any('interval' in x for x in r['invalid']))
    def test_right_handed_mount(self):
        self.p['imu_installation']['body_axis_mapping']=[-2,1,3]
        self.assertEqual(validate(self.p)['invalid'],[])
        self.p['imu_installation']['body_axis_mapping']=[2,1,3]
        self.assertTrue(any('reflection' in x for x in validate(self.p)['invalid']))
    def test_output_and_wire_contract(self):
        self.p['physical_output_enabled']=True
        self.p['vision']['sample_timestamp_in_existing_packet']=True
        self.p['vision']['physical_port']='UART5'
        self.assertEqual(len(validate(self.p)['invalid']),3)
    def test_wrong_container(self):
        self.assertTrue(validate([])['invalid'])
        self.p['axes']=[]; self.p['vision']=False
        self.assertTrue(validate(self.p)['invalid'])

if __name__=='__main__':unittest.main()
