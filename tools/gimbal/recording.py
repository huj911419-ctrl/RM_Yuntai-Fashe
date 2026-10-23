#!/usr/bin/env python3
"""Analyze schema-1 read-only recorder text; no serial IO. All axes use SI units."""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import re


def fields(line):
    pairs = re.findall(r'\b([a-z_]+)=(-?\d+)(?=\s|$)', line)
    values = {key: int(value) for key, value in pairs}
    if len(values) != len(pairs): raise ValueError('duplicate numeric field')
    return values


def parse(text):
    samples, axes, infos = {}, {}, []
    page_open, page_samples = False, 0
    for line in text.splitlines():
        if '[record_missing]' in line or '[BUSY]' in line or 'complete=0' in line:
            raise ValueError('capture contains missing/overwritten rows or incomplete output')
        if '[record]' in line:
            if page_open: raise ValueError('missing page completion marker')
            page_open, page_samples = True, 0
            f = fields(line)
            if f.get('schema') != 1:
                raise ValueError('unsupported recorder schema')
            infos.append(f)
        elif '[record_end]' in line:
            end = fields(line)
            if not page_open or end.get('complete') != 1 or end.get('start', -1) < 0 or not 0 <= page_samples <= 4 or (end['start'] == 0 and page_samples):
                raise ValueError('invalid page completion marker')
            page_open = False
        elif '[rec]' in line:
            if not page_open: raise ValueError('sample outside completed page')
            page_samples += 1
            f = fields(line)
            if set(f) != {'seq', 't', 'ref', 'fault', 'flags', 'mode', 'enabled', 'running'}:
                raise ValueError('malformed sample header')
            if f['seq'] in samples:
                raise ValueError('duplicate sequence; possible reboot or concatenated captures')
            samples[f['seq']] = f
        elif '[rec_axis]' in line:
            if not page_open: raise ValueError('axis outside completed page')
            f = fields(line)
            if set(f) != {'seq', 'axis', 'target', 'measured', 'rate_ref', 'rate', 'torque', 'integral', 'sat'}:
                raise ValueError('malformed axis row')
            key = f['seq'], f['axis']
            if f['axis'] not in (0, 1) or key in axes or f['sat'] not in (0, 1):
                raise ValueError('duplicate or invalid axis')
            axes[key] = f
    if page_open: raise ValueError('truncated page; completion marker missing')
    if not samples or not infos:
        raise ValueError('no schema header or samples')
    if len(axes) != 2 * len(samples):
        raise ValueError('incomplete/extra axis rows')
    elapsed, previous = 0, None
    rows = []
    for seq, s in samples.items():
        if not (1 <= seq < 2**32 and 0 <= s['t'] < 2**32 and 0 <= s['ref'] < 2**32):
            raise ValueError('invalid sequence/time/reference')
        if s['flags'] & ~7 or s['flags'] < 0 or s['mode'] not in (0, 1, 2) or not 0 <= s['enabled'] <= 3 or not 0 <= s['running'] <= 3:
            raise ValueError('invalid sample flags/mode/masks')
        if previous is not None:
            delta = (s['t'] - previous['t']) & 0xffffffff
            if seq <= previous['seq'] or not 0 < delta < 2**31:
                raise ValueError('reordered sequence or repeated/backwards timestamp')
            elapsed += delta
        s = dict(s, elapsed_ms=elapsed, axes=[])
        for axis in (0, 1):
            if (seq, axis) not in axes:
                raise ValueError('missing axis row')
            a = axes[seq, axis]
            if any(abs(a[k]) > 2147483647 for k in ('target', 'measured', 'rate_ref', 'rate', 'torque', 'integral')):
                raise ValueError('invalid signed fixed-point value')
            s['axes'].append({k: a[k] / 1e6 for k in ('target', 'measured', 'rate_ref', 'rate', 'torque', 'integral')} | {'sat': a['sat']})
        rows.append(s)
        previous = s
    return rows, infos


def step_metrics(rows, axis, start_ms, initial, final, tolerance=0.02, dwell_ms=200):
    """Explicit experiment window only. Rising/falling steps; no inferred setpoint."""
    if not all(math.isfinite(v) for v in (start_ms, initial, final, tolerance)) or initial == final or not 0 < tolerance < 1:
        raise ValueError('invalid step specification')
    window = [r for r in rows if r['elapsed_ms'] >= start_ms]
    if not window or len({r['ref'] for r in window}) != 1 or any(r['flags'] != 7 or r['fault'] or not r['running'] & (1 << axis) for r in window):
        return {'available': False, 'reason': 'window not continuously valid/running in one reference'}
    if any(b['seq'] != a['seq'] + 1 or b['elapsed_ms'] - a['elapsed_ms'] > 20 for a, b in zip(window, window[1:])):
        return {'available': False, 'reason': 'gaps in experiment window'}
    progress = [(r['elapsed_ms'] - start_ms, (r['axes'][axis]['measured'] - initial) / (final - initial)) for r in window]
    def cross(level):
        return next((t for t, p in progress if p >= level), None)
    t10, t90 = cross(.1), cross(.9)
    last_out = max((i for i, (_, p) in enumerate(progress) if abs(p - 1) > tolerance), default=-1)
    candidate = last_out + 1
    settled = progress[candidate][0] if candidate < len(progress) and progress[-1][0] - progress[candidate][0] >= dwell_ms else None
    return {'available': True, 'response_90_ms': t90, 'rise_10_90_ms': None if t10 is None or t90 is None else t90 - t10,
            'settling_ms': settled, 'overshoot_percent': max(0., max(p for _, p in progress) - 1) * 100,
            'settling_band_fraction': tolerance, 'required_dwell_ms': dwell_ms}


def analyze(rows, infos):
    gaps = sum(b['seq'] - a['seq'] - 1 for a, b in zip(rows, rows[1:]))
    periods = [b['elapsed_ms'] - a['elapsed_ms'] for a, b in zip(rows, rows[1:])]
    out = {'schema': 1, 'samples': len(rows), 'duration_ms': rows[-1]['elapsed_ms'], 'sequence_gaps': gaps,
           'invalid_samples': sum(r['flags'] != 7 for r in rows), 'fault_samples': sum(bool(r['fault']) for r in rows),
           'reference_changes': sum(a['ref'] != b['ref'] for a, b in zip(rows, rows[1:])),
           'record_intervals_over_20ms': sum(dt > 20 for dt in periods), 'maximum_record_interval_ms': max(periods, default=None),
           'fault_bits_seen': sorted({r['fault'] for r in rows if r['fault']}), 'axes': [], 'recorder': infos[-1],
           'note': '10 ms decimated software snapshots; torque is requested, not measured. No physical acceptance; control timing comes from timing query.'}
    for axis in (0, 1):
        valid = [r['axes'][axis] for r in rows if r['flags'] == 7 and not r['fault'] and r['running'] & (1 << axis)]
        errors = [a['target'] - a['measured'] for a in valid]
        out['axes'].append({'axis': axis, 'valid_running_samples': len(valid), 'rmse_rad': math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
            'peak_error_rad': max(map(abs, errors), default=None), 'saturation_ratio': sum(a['sat'] for a in valid)/len(valid) if valid else None,
            'peak_requested_torque_nm': max((abs(a['torque']) for a in valid), default=None),
            'step_response': 'not inferred; specify known step experiment with --step-start-ms/--step-from/--step-to'})
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('input', type=Path)
    p.add_argument('--output', type=Path)
    p.add_argument('--step-start-ms', type=float)
    p.add_argument('--step-from', type=float)
    p.add_argument('--step-to', type=float)
    p.add_argument('--axis', type=int, choices=(0, 1), default=0)
    a = p.parse_args()
    try:
        rows, infos = parse(a.input.read_text(encoding='utf-8'))
        report = analyze(rows, infos)
        spec = (a.step_start_ms, a.step_from, a.step_to)
        if any(v is not None for v in spec):
            if any(v is None for v in spec): raise ValueError('provide all three step arguments')
            report['axes'][a.axis]['step_response'] = step_metrics(rows, a.axis, *spec)
        text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
        if a.output:
            with a.output.open('x', encoding='utf-8') as f: f.write(text)
        print(text, end='')
    except (ValueError, OSError) as e:
        p.exit(2, f'Invalid recording: {e}\n')

if __name__ == '__main__':
    main()
