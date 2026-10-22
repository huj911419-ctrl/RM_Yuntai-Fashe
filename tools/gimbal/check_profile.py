#!/usr/bin/env python3
"""Audit a hardware measurement record. Never generates firmware or authorizes output.
Exit 0: record complete/consistent; 2: missing/invalid fields. --allow-incomplete
allows missing measurements (not invalid values) for normal offline CI use.
"""
import argparse
import json
import math
from pathlib import Path

POSITIVE = {'pmax_rad', 'vmax_rad_s', 'tmax_nm', 'safe_motor_torque_nm', 'safe_joint_torque_nm',
    'driver_current_limit_a', 'motor_rad_per_joint_rad', 'joint_inertia_kg_m2', 'angle_kp_s', 'rate_kp_nm_s',
    'maximum_rate_rad_s', 'acceleration_rad_s2', 'deceleration_rad_s2', 'maximum_temperature_c',
    'maximum_tracking_error_rad', 'maximum_measured_rate_rad_s'}
NONNEGATIVE = {'encoder_wrap_rad', 'damping_nm_s_per_rad', 'coulomb_friction_nm', 'rate_ki_nm',
    'integral_limit_nm', 'feedback_cutoff_hz'}
COMMON = POSITIVE | NONNEGATIVE | {'esc_id','master_id','positive_direction','driver_timeout_ms','model_suffix','firmware','can_bus','confirmed_mode'}
EXTRA = {'yaw': {'encoder_zero_rad','unlimited_rotation_confirmed'},
         'pitch': {'horizontal_encoder_zero_rad','mechanical_min_rad','mechanical_max_rad','soft_margin_rad','gravity_gain_nm','gravity_offset_rad','gravity_limit_nm'}}


def numeric(value):
    return type(value) in (int, float) and abs(value) < 1e100 and math.isfinite(value)


def validate(p):
    missing, invalid = [], []
    def err(path, why): invalid.append(f'{path}: {why}')
    def need(mapping, key, path):
        v = mapping.get(key)
        if v is None: missing.append(path)
        return v
    if not isinstance(p, dict): return {'missing': [], 'invalid': ['root must be an object'], 'record_complete': False, 'output_authorized': False}
    if type(p.get('schema_version')) is not int or p.get('schema_version') != 1: err('schema_version','must be 1')
    if p.get('auto_loaded') is not False: err('auto_loaded','measurement record must not auto-load')
    if p.get('physical_output_enabled') is not False: err('physical_output_enabled','this offline workflow requires false')
    revision = need(p, 'physical_board_revision','physical_board_revision')
    if revision is not None and (not isinstance(revision,str) or not revision.strip()): err('physical_board_revision','nonempty measured revision required')
    mount = p.get('imu_installation',{})
    if not isinstance(mount,dict): mount={}; err('imu_installation','object required')
    for key in ('rigidly_on_pitch_platform','installation_confirmed','reference_session_policy_confirmed'):
        if mount.get(key) is not True: missing.append('imu_installation.'+key)
        if mount.get(key) is not None and type(mount[key]) is not bool: err('imu_installation.'+key,'boolean required')
    mapping = need(mount,'body_axis_mapping','imu_installation.body_axis_mapping')
    if mapping is not None:
        if not isinstance(mapping,list) or len(mapping)!=3 or any(type(v) is not int for v in mapping) or sorted(abs(v) for v in mapping)!=[1,2,3]:
            err('imu_installation.body_axis_mapping','signed permutation of 1,2,3 required')
        else:
            perm=[abs(v)-1 for v in mapping]
            inv=sum(perm[i]>perm[j] for i in range(3) for j in range(i+1,3))
            if (-1)**inv * math.prod(1 if v>0 else -1 for v in mapping)!=1:
                err('imu_installation.body_axis_mapping','reflection is not a right-handed rotation')
    axes=p.get('axes',{})
    if not isinstance(axes,dict): axes={}; err('axes','object required')
    ids=[]
    for name in ('yaw','pitch'):
        a=axes.get(name,{})
        if not isinstance(a,dict): a={}; err('axes.'+name,'object required')
        base='axes.'+name+'.'
        for key in sorted(COMMON | EXTRA[name]):
            value=need(a,key,base+key)
            if value is None: continue
            if key in {'model_suffix','firmware'}:
                if not isinstance(value,str) or not value.strip(): err(base+key,'nonempty string required')
            elif key == 'can_bus':
                if value!='CAN1': err(base+key,'current dual adapter owns CAN1 only')
            elif key == 'confirmed_mode':
                if value!='MIT': err(base+key,'MIT mode readback required')
            elif key == 'unlimited_rotation_confirmed':
                if value is not True: err(base+key,'limited Yaw requires explicit limit schema and firmware review')
            elif not numeric(value): err(base+key,'finite number required; bool is not a measurement')
            elif key in POSITIVE and value<=0: err(base+key,'must be positive')
            elif key in NONNEGATIVE and value<0: err(base+key,'must be nonnegative')
            elif key in ('esc_id','master_id'):
                if type(value) is not int or not (0 if key=='esc_id' else 1)<=value<0x7ff: err(base+key,'standard ID below reserved 0x7ff required')
                else: ids.append((base+key,value))
            elif key=='positive_direction' and (type(value) is not int or value not in (-1,1)): err(base+key,'must be +1 or -1')
            elif key=='driver_timeout_ms' and (type(value) is not int or not 1<=value<2**31): err(base+key,'positive watchdog interval below half-wrap required; not the software command lease')
            elif key in ('soft_margin_rad','gravity_limit_nm') and value<0: err(base+key,'must be nonnegative')
        def allnum(*ks): return all(numeric(a.get(k)) for k in ks)
        def pair(low,high,description):
            if allnum(low,high) and a[low]>a[high]: err(base+low,description)
        pair('safe_motor_torque_nm','tmax_nm','exceeds protocol TMAX')
        pair('integral_limit_nm','safe_joint_torque_nm','exceeds total joint torque budget')
        pair('maximum_rate_rad_s','maximum_measured_rate_rad_s','commanded speed exceeds feedback protection')
        if allnum('safe_motor_torque_nm','safe_joint_torque_nm','motor_rad_per_joint_rad') and a['safe_joint_torque_nm']>a['safe_motor_torque_nm']*a['motor_rad_per_joint_rad']:
            err(base+'safe_joint_torque_nm','unreachable from motor torque budget and ratio (before losses)')
        if allnum('safe_motor_torque_nm','tmax_nm') and a['safe_motor_torque_nm']<a['tmax_nm']/4095:
            err(base+'safe_motor_torque_nm','below one MIT torque half-step budget')
        if allnum('safe_joint_torque_nm','motor_rad_per_joint_rad','tmax_nm') and a['motor_rad_per_joint_rad']>0 and a['safe_joint_torque_nm']/a['motor_rad_per_joint_rad']<a['tmax_nm']/4095:
            err(base+'safe_joint_torque_nm','below MIT torque quantization budget')
        if allnum('encoder_wrap_rad','pmax_rad') and a['encoder_wrap_rad']>2*a['pmax_rad']: err(base+'encoder_wrap_rad','exceeds protocol position span')
        if numeric(a.get('maximum_temperature_c')) and a['maximum_temperature_c']>255: err(base+'maximum_temperature_c','exceeds feedback representation')
        if name=='pitch':
            if allnum('mechanical_min_rad','mechanical_max_rad','soft_margin_rad') and not a['mechanical_min_rad']+2*a['soft_margin_rad']<a['mechanical_max_rad']:
                err(base+'soft_margin_rad','limits must leave a nonempty safe interval')
            pair('gravity_limit_nm','safe_joint_torque_nm','gravity term exceeds total joint torque budget')
    for i,(path,value) in enumerate(ids):
        if any(other==value for _,other in ids[:i]): err(path,'CAN ID collision within dual application')
    vision=p.get('vision',{})
    if not isinstance(vision,dict): vision={}; err('vision','object required')
    for key in ('physical_port','angle_units','rate_units','baud_rate','pin_binding'):
        value=need(vision,key,'vision.'+key)
        if value is None: continue
        if key=='angle_units' and value not in ('rad','deg'): err('vision.'+key,'rad or deg required')
        elif key=='rate_units' and value not in ('rad/s','deg/s'): err('vision.'+key,'rad/s or deg/s required')
        elif key=='baud_rate' and (type(value) is not int or value<=0): err('vision.'+key,'positive integer required')
        elif key in ('physical_port','pin_binding') and (not isinstance(value,str) or not value.strip()): err('vision.'+key,'nonempty binding required')
    if vision.get('physical_port')=='UART5': err('vision.physical_port','UART5 belongs to DBUS')
    for key in ('relative_inertial_frame_agreed','sequence_session_agreed'):
        if vision.get(key) is not True: missing.append('vision.'+key)
    for key in ('pitch_rate_in_existing_packet','acceleration_in_existing_packet','sample_timestamp_in_existing_packet'):
        if vision.get(key) is not False: err('vision.'+key,'existing 34-byte packet cannot supply this field')
    return {'schema':1, 'record_complete':not missing and not invalid, 'missing':missing, 'invalid':invalid,
        'output_authorized':False, 'firmware_modified':False,
        'note':'Record consistency only; C initialization, physical confirmation and commissioning remain required. No firmware generation or output permission.'}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('profile',type=Path)
    p.add_argument('--allow-incomplete',action='store_true')
    p.add_argument('--output',type=Path)
    a=p.parse_args()
    try:
        report=validate(json.loads(a.profile.read_text(encoding='utf-8'),parse_constant=lambda x: (_ for _ in ()).throw(ValueError('nonfinite JSON'))))
        text=json.dumps(report,ensure_ascii=False,indent=2)+'\n'
        if a.output:
            with a.output.open('x',encoding='utf-8') as f:f.write(text)
        print(text,end='')
        return 0 if not report['invalid'] and (a.allow_incomplete or report['record_complete']) else 2
    except (ValueError,OSError) as e: p.exit(2,str(e)+'\n')

if __name__=='__main__': raise SystemExit(main())
