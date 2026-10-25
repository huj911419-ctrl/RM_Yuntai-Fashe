#!/usr/bin/env python3
"""Run bounded trials through the real firmware sources and assumed virtual wheels. No device IO."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools'))
from friction.identify_model import identify
FAULT_NAMES = {1: 'feedback_loss', 2: 'can_enqueue_failure', 3: 'overtemperature',
               4: 'task_gap', 5: 'lease_loss', 6: 'abort', 7: 'numeric_feedback'}


def run(binary, tuning, inertia, scenario, trace=None):
    args = [str(Path(binary).resolve()), str(tuning), str(inertia), str(scenario)]
    if trace is not None:
        args.append(str(trace))
    result = subprocess.run(args, text=True, capture_output=True, timeout=20, check=True)
    data = json.loads(result.stdout, parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
    if not data['assumed_model_not_measured'] or data['final_enabled'] != 0:
        raise ValueError('simulation evidence invalid')
    if scenario in (0, 8, 9) and data['trial_fault']:
        raise ValueError('nominal trial faulted')
    if scenario in FAULT_NAMES and not (1500 <= data['fault_ms'] <= 1530 and data['trial_fault']):
        raise ValueError('fault not caught inside expected simulation window')
    return data


def summarize(case):
    rows = [r for r in case['stages'] if r['samples']]
    samples = sum(r['samples'] for r in rows)
    return {'tuning': case['tuning'], 'inertia_factor': case['inertia_factor'], 'disturbed': case['scenario'] == 8,
            'tracking_rmse_rpm': math.sqrt(sum(r['rmse_rpm']**2*r['samples'] for r in rows)/samples),
            'peak_rpm': max(r['peak_rpm'] for r in rows), 'overshoot_rpm': max(r['overshoot_rpm'] for r in rows),
            'saturation_sample_ratio': sum(r['saturation_ratio']*r['samples'] for r in rows)/samples,
            'initial_wheel1_response_ms': rows[0]['response_ms'],
            'initial_wheel1_settling_ms': rows[0]['settling_ms']}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--binary', type=Path, default=ROOT/'build/host-tests/friction_virtual')
    p.add_argument('--output', required=True, type=Path, help='new folder only')
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    result = {'complete': False, 'hardware_io': False, 'measured_motor_parameters': False}
    try:
        cases = []
        for disturbed in (False, True):
            for inertia in (1, 2):
                for tuning in (0, 1, 2):
                    trace = a.output/'nominal-trace.csv' if (not disturbed and inertia == 1 and tuning == 1) else None
                    case = run(a.binary, tuning, inertia, 8 if disturbed else 0, trace)
                    cases.append(case)
        faults = {name: run(a.binary, 1, 1, scenario) for scenario, name in FAULT_NAMES.items()}
        saturation = run(a.binary, 2, 2, 9)
        model_data = a.output/'model-input.csv'
        # This conversion is valid only for synchronized simulation truth and
        # delivered virtual CAN commands. Do not apply it to real task telemetry.
        with (a.output/'nominal-trace.csv').open() as source, model_data.open('x', newline='') as target:
            writer = csv.writer(target)
            writer.writerow(['time_s', 'rate_rad_s', 'command_raw', 'valid'])
            for row in csv.DictReader(source):
                if row['enabled'] == '7' and float(row['truth1_rpm']) > 100:
                    writer.writerow([int(row['time_ms'])/1000, float(row['truth1_rpm'])*math.tau/60, row['command1_raw'], 1])
        meta = {'schema': 1, 'source': 'synthetic', 'time_unit': 's', 'rate_unit': 'rad/s', 'command_unit': 'raw',
                'signal': 'unfiltered', 'timing_verified': True, 'same_coordinate_frame': True,
                'max_gap_s': .002, 'friction_scale_rad_s': .1}
        (a.output/'model-metadata.json').write_text(json.dumps(meta, indent=2)+'\n')
        fit = identify(model_data.read_text(), meta)
        (a.output/'model-fit.json').write_text(json.dumps(fit, indent=2, allow_nan=False)+'\n')
        result.update(complete=True, cases=cases, comparisons=[summarize(c) for c in cases], faults=faults,
                      saturation_stress=saturation,
                      synthetic_model_fit=fit,
                      executable_sha256=hashlib.sha256(a.binary.read_bytes()).hexdigest(),
                      model={'assumed': True, 'inertia_kg_m2': '.0002 * factor * (1 + .05 * wheel_index)',
                             'damping_Nm_s_per_rad': .00008, 'coulomb_Nm': .004, 'torque_Nm_per_raw': .0001,
                             'command_limit_raw': 1500, 'assumed_drive_watchdog_ms': 20,
                             'disturbed': '5 ms sensor delay, every 7th feedback dropped, deterministic 1.5 RPM noise, .02 Nm 100 ms load pulse'},
                      note='Profiles vary Kp, Ki AND ramp together; do not attribute differences to a single parameter. No gains are applied to hardware.')
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        result['error'] = str(error)
    (a.output/'report.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    if not result['complete']:
        p.exit(2, result['error']+'\n')
    lines = ['# Assumed virtual friction trials', '', 'No hardware evidence; same production task, PID and CAN encoding/decoding.', '',
             '| Profile | Inertia × | Delay/noise/drop | RMSE RPM | Peak RPM | Overshoot RPM | Saturation samples | First response ms | First settling ms |',
             '| --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for x in result['comparisons']:
        lines.append(f"| {x['tuning']} | {x['inertia_factor']} | {x['disturbed']} | {x['tracking_rmse_rpm']:.3f} | {x['peak_rpm']:.3f} | {x['overshoot_rpm']:.3f} | {x['saturation_sample_ratio']:.5f} | {x['initial_wheel1_response_ms']} | {x['initial_wheel1_settling_ms']} |")
    lines += ['', 'Raw per-stage/per-wheel metrics, fault masks and timing are in report.json. Null means unobserved, not zero.', '']
    (a.output/'report.md').write_text('\n'.join(lines))
    print(f"12 assumed-model performance cases, {len(faults)} faults and 1 saturation stress case completed; no device IO")


if __name__ == '__main__':
    main()
