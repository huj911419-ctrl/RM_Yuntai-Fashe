#!/usr/bin/env python3
"""File-only fit of d(w)/dt = a*u - b*w - c*tanh(w/v). Never writes firmware parameters."""
import argparse
import csv
import io
import json
import math
from pathlib import Path


def unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('duplicate metadata key')
        result[key] = value
    return result


def metadata(text):
    m = json.loads(text, object_pairs_hook=unique)
    expected = {'schema', 'source', 'time_unit', 'rate_unit', 'command_unit', 'signal',
                'timing_verified', 'same_coordinate_frame', 'max_gap_s', 'friction_scale_rad_s'}
    if not isinstance(m, dict) or set(m) != expected or type(m['schema']) is not int or m['schema'] != 1:
        raise ValueError('unknown/incomplete metadata')
    if m['source'] not in ('synthetic', 'hardware') or (m['time_unit'], m['rate_unit'], m['command_unit'], m['signal']) != ('s', 'rad/s', 'raw', 'unfiltered'):
        raise ValueError('unsupported units or filtered feedback')
    if m['timing_verified'] is not True or m['same_coordinate_frame'] is not True:
        raise ValueError('rate/command time and coordinates must be independently confirmed')
    for key in ('max_gap_s', 'friction_scale_rad_s'):
        if type(m[key]) not in (int, float) or not math.isfinite(m[key]) or m[key] <= 0:
            raise ValueError('invalid timing/model scale')
    return m


def solve(matrix, rhs):
    a = [list(row)+[rhs[i]] for i, row in enumerate(matrix)]
    pivots = []
    for col in range(3):
        pivot = max(range(col, 3), key=lambda i: abs(a[i][col]))
        a[col], a[pivot] = a[pivot], a[col]
        value = a[col][col]
        if abs(value) < 1e-10:
            raise ValueError('insufficient independent excitation / singular model')
        pivots.append(abs(value))
        a[col] = [x/value for x in a[col]]
        for row in range(3):
            if row != col:
                factor = a[row][col]
                a[row] = [x-factor*y for x, y in zip(a[row], a[col])]
    return [row[3] for row in a], min(pivots)


def identify(text, m, window_samples=20):
    # Revalidate callers as strictly as CLI input.
    m = metadata(json.dumps(m, allow_nan=False))
    if type(window_samples) is not int or not 2 <= window_samples <= 1000:
        raise ValueError('window must contain 2..1000 sample intervals')
    reader = csv.DictReader(io.StringIO(text))
    if reader.fieldnames != ['time_s', 'rate_rad_s', 'command_raw', 'valid']:
        raise ValueError('CSV columns must be time_s,rate_rad_s,command_raw,valid')
    samples = []
    for row in reader:
        if None in row or row['valid'] != '1':
            raise ValueError('invalid/incomplete sample; supply a continuous valid segment')
        t, w, u = (float(row[key]) for key in ('time_s', 'rate_rad_s', 'command_raw'))
        if not all(math.isfinite(x) for x in (t, w, u)):
            raise ValueError('nonfinite sample')
        if samples and not 0 < t-samples[-1][0] <= m['max_gap_s']:
            raise ValueError('duplicate/reversed clock or unmodelled gap')
        samples.append((t, w, u))
    windows = []
    for start in range(0, len(samples)-window_samples, window_samples):
        end = start+window_samples
        x = [0., 0., 0.]
        for i in range(start, end):
            t, w, u = samples[i]
            dt = samples[i+1][0]-t
            for j, value in enumerate((u, -w, -math.tanh(w/m['friction_scale_rad_s']))):
                x[j] += value*dt
        y = samples[end][1]-samples[start][1]
        if not all(math.isfinite(v) for v in x+[y]):
            raise ValueError('model integral overflow')
        windows.append((x, y))
    if len(windows) < 30:
        raise ValueError('at least 30 complete integration windows required')
    cut = int(len(windows)*.7)
    train, validation = windows[:cut], windows[cut:]
    scale = [math.hypot(*(x[j] for x, _ in train)) for j in range(3)]
    if any(not math.isfinite(x) or x < 1e-12 for x in scale):
        raise ValueError('zero excitation in model regressor')
    gram = [[sum(x[i]/scale[i]*x[j]/scale[j] for x, _ in train) for j in range(3)] for i in range(3)]
    rhs = [sum(x[j]/scale[j]*y for x, y in train) for j in range(3)]
    normalized, min_pivot = solve(gram, rhs)
    coefficient = [normalized[j]/scale[j] for j in range(3)]
    def error(rows):
        result = math.hypot(*(sum(c*v for c, v in zip(coefficient, x))-y for x, y in rows))/math.sqrt(len(rows))
        if not math.isfinite(result):
            raise ValueError('model residual overflow')
        return result
    if not all(math.isfinite(v) for v in coefficient):
        raise ValueError('model coefficient overflow')
    issues = []
    if coefficient[0] <= 0 or coefficient[1] < 0 or coefficient[2] < 0:
        issues.append('nonpassive coefficient; check frame, timing, model and excitation')
    if min_pivot < 1e-4:
        issues.append('strongly correlated regressors; estimates are sensitive')
    return {'schema': 1, 'source': m['source'], 'hardware_validated': False, 'automatic_parameter_apply': False,
            'samples': len(samples), 'train_windows': len(train), 'validation_windows': len(validation),
            'unused_tail_intervals': (len(samples)-1) % window_samples,
            'a_rad_s2_per_raw': coefficient[0], 'b_per_s': coefficient[1], 'c_rad_s2': coefficient[2],
            'train_delta_rate_rmse_rad_s': error(train), 'validation_delta_rate_rmse_rad_s': error(validation),
            'normalized_min_pivot': min_pivot, 'issues': issues,
            'note': 'Local integrated rate-change fit with command held over each interval. Not free-run prediction, calibration, gain tuning or competition acceptance. a=torque_per_raw/J, b=damping/J, c=friction/J; cannot identify these physical values separately without independent measurements.'}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('input', type=Path)
    p.add_argument('--metadata', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--window-samples', type=int, default=20)
    a = p.parse_args()
    try:
        result = identify(a.input.read_text(), metadata(a.metadata.read_text()), a.window_samples)
        encoded = json.dumps(result, indent=2, allow_nan=False)+'\n'
        with a.output.open('x') as f:
            f.write(encoded)
    except (ValueError, TypeError, OSError) as error:
        p.exit(2, str(error)+'\n')


if __name__ == '__main__':
    main()
