import copy
from pathlib import Path
import json
import sys
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from gimbal.check_profile import validate, COMMON, EXTRA, POSITIVE, NONNEGATIVE

class Tests(unittest.TestCase):
    def setUp(self): self.p=json.loads((ROOT/'docs/gimbal/hardware-profile.json').read_text())
    def test_production_stays_uncommissioned(self):
        before=copy.deepcopy(self.p); r=validate(self.p)
        self.assertEqual(self.p,before); self.assertGreater(len(r['missing']),80)
        self.assertEqual(r['invalid'],[]); self.assertFalse(r['output_authorized'])
    def test_bad_numbers_ids_and_units(self):
        for key,value in (('pmax_rad',float('nan')),('tmax_nm',True),('esc_id',2047),('master_id',0),('driver_timeout_ms',0),('positive_direction',0),('can_bus','CAN2')):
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
    def test_complete_synthetic_record_is_not_permission(self):
        # Pure schema fixture; these invented numbers never enter the real record.
        self.p['physical_board_revision']='SYNTHETIC'
        self.p['imu_installation'].update(rigidly_on_pitch_platform=True, installation_confirmed=True,
            reference_session_policy_confirmed=True, body_axis_mapping=[1,2,3])
        for index,name in enumerate(('yaw','pitch')):
            a=self.p['axes'][name]
            for key in COMMON | EXTRA[name]:
                a[key]=1 if key in POSITIVE else 0 if key in NONNEGATIVE else 1
            a.update(model_suffix='SYNTHETIC',firmware='SYNTHETIC',can_bus='CAN1',confirmed_mode='MIT',
                esc_id=index+1,master_id=index+17,unlimited_rotation_confirmed=True,positive_direction=1)
            if name=='pitch': a.update(mechanical_min_rad=-1,mechanical_max_rad=1,soft_margin_rad=.1)
        self.p['vision'].update(physical_port='SYNTHETIC_UART',pin_binding='SYNTHETIC',baud_rate=115200,
            angle_units='rad',rate_units='rad/s',relative_inertial_frame_agreed=True,sequence_session_agreed=True)
        result=validate(self.p)
        self.assertTrue(result['record_complete'], result)
        self.assertFalse(result['output_authorized'])
    def test_wrong_container(self):
        self.assertTrue(validate([])['invalid'])
        self.p['axes']=[]; self.p['vision']=False
        self.assertTrue(validate(self.p)['invalid'])

if __name__=='__main__':unittest.main()
