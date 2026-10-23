#!/usr/bin/env python3
"""Read-only gimbal recorder export. Explicit serial port; never reconnect/replay.
Default exports a frozen fault ring. --seconds captures new live samples instead.
"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from usb_capture import Reader, CaptureError, PROFILES
from gimbal.recording import fields, parse, analyze


def collect(device, emit, seconds=0., clock=time.monotonic, wait=time.sleep):
    reader = Reader(device, emit, clock)
    reader.synchronize()
    reader.send('stream off')
    reader.until(lambda s: '[OK] stream=0' in s, allow_banner=True)
    reader.quiet(allow_banner=True)
    reader.send('version')
    banner = reader.until(lambda s: s.startswith('[firmware]'), allow_banner=True)
    if not any(f'profile={p} ' in banner + ' ' for p in PROFILES['gimbal']):
        raise CaptureError('firmware mismatch; recorder is gimbal-only')
    reader.quiet()

    def query(command, start):
        begin = len(reader.lines)
        reader.send(command)
        reader.until(lambda s: s == f'[record_end] start={start} complete=1')
        lines = reader.lines[begin:]
        info = [fields(s) for s in lines if s.startswith('[record]')]
        required = {'schema', 'first', 'next', 'overwritten', 'frozen', 'trigger', 'fault', 'period_ms', 'post'}
        if len(info) != 1 or not required <= info[0].keys():
            raise CaptureError('incomplete recorder metadata')
        meta = info[0]
        if meta['schema'] != 1 or not 1 <= meta['first'] <= meta['next'] <= 0xffffffff or meta['next'] - meta['first'] > 256 or meta['frozen'] not in (0, 1) or not 0 <= meta['post'] <= 16 or meta['period_ms'] != 10 or any(v < 0 for v in meta.values()):
            raise CaptureError('invalid recorder metadata')
        if any('[record_missing]' in s for s in lines):
            raise CaptureError('ring overwritten during export; incomplete recording')
        return info[0]

    info = query('record', 0)
    deadline = clock() + seconds
    if not seconds and not info['frozen']:
        raise CaptureError('ring is live; use --seconds for live capture or export after fault freeze')
    sequence = info['next'] if seconds and not info['frozen'] else info['first']
    end = info['next']
    while True:
        if sequence < end:
            before = sequence
            info = query(f'record {sequence}', sequence)
            sequence = min(sequence + 4, info['next'])
            if sequence <= before:
                raise CaptureError('recorder reset or failed to advance')
        elif not seconds or info['frozen'] or clock() >= deadline:
            break
        else:
            wait(0.005)  # Bound idle polling without changing the board sampling clock.
            info = query('record', 0)
            if info['first'] > sequence or info['next'] < sequence:
                raise CaptureError('recorder overwritten/reset during live capture')
            end = info['next']
    rows, infos = parse('\n'.join(reader.lines))
    if seconds == 0 and (len(rows) != end - infos[0]['first'] or rows[-1]['seq'] != end - 1):
        raise CaptureError('incomplete frozen export')
    return analyze(rows, infos) | {'firmware_banner': banner, 'complete': True}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', required=True)
    p.add_argument('--seconds', type=float, default=0., help='0=frozen fault export; 0.1..600=continuous live capture')
    p.add_argument('--output', type=Path, required=True, help='new output directory')
    a = p.parse_args()
    if a.seconds != 0 and not 0.1 <= a.seconds <= 600: p.error('seconds must be 0 or 0.1..600')
    try:
        import serial
        a.output.mkdir(parents=True, exist_ok=False)
    except (ImportError, OSError) as e:
        p.exit(2, str(e) + '\n')
    report = {'complete': False, 'port': a.port, 'time': datetime.now().astimezone().isoformat(), 'motor_commands_sent': False}
    code = 1
    try:
        with (a.output / 'records.txt').open('x', encoding='utf-8') as f:
            def emit(line):
                f.write(line + '\n'); f.flush()
            with serial.Serial(a.port, baudrate=115200, timeout=.02, write_timeout=.2) as device:
                report.update(collect(device, emit, a.seconds))
        code = 0
    except (OSError, ValueError, CaptureError) as e:
        report['error'] = str(e)
    except KeyboardInterrupt:
        report['error'] = 'operator interrupted'; code = 130
    (a.output / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return code

if __name__ == '__main__':
    raise SystemExit(main())
