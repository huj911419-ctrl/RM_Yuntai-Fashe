#!/usr/bin/env python3
"""Capture a bounded, read-only USB diagnosis for ONE explicitly selected application.

Future hardware use only; no motor, parameter, calibration or flash commands.
Optional dependency: pyserial. Tests inject a byte transport and never open a port.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import time

PROFILES = {'gimbal': {'gimbal_observe', 'gimbal_controlled'}, 'friction': {'friction_bench'}}
GIMBAL_QUERIES = ('check', 'rc', 'imu', 'can', 'motors', 'vision', 'faults', 'timing')


class CaptureError(RuntimeError):
    pass


class Reader:
    def __init__(self, device, emit, clock):
        self.device = device
        self.emit = emit
        self.clock = clock
        self.partial = bytearray()
        self.lines = []

    def read_lines(self):
        block = self.device.read(512)
        self.partial.extend(block)
        if len(self.partial) > 32768:
            raise CaptureError('unterminated/oversized device output')
        decoded = []
        while b'\n' in self.partial:
            line, _, rest = self.partial.partition(b'\n')
            self.partial = bytearray(rest)
            text = line.rstrip(b'\r').decode('utf-8', errors='replace')
            self.emit(text)
            self.lines.append(text)
            decoded.append(text)
        return bool(block), decoded

    def send(self, command):
        self.emit(f'[PC -> board] {command}')
        data = (command + '\n').encode('ascii')
        if self.device.write(data) != len(data):
            raise CaptureError('partial command write; capture stopped, nothing replayed')

    def synchronize(self):
        # TextConsole rejects control bytes through the next newline. A bare
        # newline could execute a previous terminal's unfinished control line.
        self.emit('[PC] discard unfinished input before read-only queries')
        data = b'\x18\n'
        if self.device.write(data) != len(data):
            raise CaptureError('partial synchronization write; capture stopped')

    def until(self, predicate, *, allow_banner=False, timeout=8.0):
        deadline = self.clock() + timeout
        while self.clock() < deadline:
            _, lines = self.read_lines()
            matched = None
            for line in lines:
                self.validate(line, allow_banner)
                if predicate(line):
                    matched = line
            if matched is not None:
                return matched
        raise CaptureError('response timeout; capture is incomplete, check USB/task/firmware')

    @staticmethod
    def validate(line, allow_banner):
        if '[BUSY]' in line or 'complete=0' in line or line.startswith('[ERR]'):
            raise CaptureError(f'incomplete response: {line}')
        if not allow_banner and line.startswith('[firmware]'):
            raise CaptureError('firmware banner changed during capture; possible reset/reconnect')

    def quiet(self, *, allow_banner=False):
        deadline = self.clock() + 2.0
        last_data = self.clock()
        while self.clock() < deadline:
            had_data, lines = self.read_lines()
            for line in lines:
                self.validate(line, allow_banner)
            if had_data:
                last_data = self.clock()
            elif self.clock() - last_data >= 0.15:
                if self.partial:
                    raise CaptureError('truncated device line')
                return
        raise CaptureError('continuous output did not stop; close competing terminals and retry')


def collect(device, profile, emit=print, clock=time.monotonic):
    if profile not in PROFILES:
        raise ValueError('choose gimbal or friction explicitly')
    reader = Reader(device, emit, clock)
    reader.synchronize()
    reader.send('stream off')  # Presentation only; never changes motor authorization.
    reader.until(lambda s: '[OK] stream=0' in s, allow_banner=True)
    reader.quiet(allow_banner=True)
    reader.send('version')
    banner = reader.until(lambda s: s.startswith('[firmware]'), allow_banner=True)
    match = re.search(r'\bprofile=([^ ]+)', banner)
    actual = match[1] if match else None
    if actual not in PROFILES[profile]:
        raise CaptureError(f'firmware mismatch: expected {profile}, received {actual!r}; no application queries sent')
    reader.quiet()
    responses = {}
    commands = ['status raw', *(GIMBAL_QUERIES if profile == 'gimbal' else ()), 'events']
    for command in commands:
        start = len(reader.lines)
        reader.send(command)
        if command == 'status raw':
            done = lambda s: bool(re.fullmatch(r'=== end #\d+ complete=1 ===', s))
        elif command == 'events':
            done = lambda s: s == '[events] DISABLED' or s == '=== end events complete=1 ==='
        else:
            marker = f'=== end gimbal {command} complete=1 ==='
            done = lambda s, marker=marker: s == marker
        reader.until(done)
        reader.quiet()
        responses[command] = reader.lines[start:]
    return {'complete': True, 'expected_profile': profile, 'firmware_profile': actual,
            'firmware_banner': banner, 'responses': responses,
            'note': 'Read-only snapshot capture; not hardware acceptance. Periodic display left off; stream on restores it.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='explicit /dev/serial/by-id/... or COM port; never auto-selects')
    parser.add_argument('--profile', required=True, choices=PROFILES, help='keep gimbal and friction evidence separate')
    parser.add_argument('--output', type=Path, help='new evidence directory; existing directories are not overwritten')
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.error('optional dependency missing: python3 -m pip install pyserial')
    folder = args.output or Path('logs') / args.profile / datetime.now().strftime('%Y%m%d-%H%M%S')
    try:
        folder.mkdir(parents=True, exist_ok=False)
    except OSError as error:
        parser.error(str(error))
    report = {'complete': False, 'expected_profile': args.profile, 'port': args.port,
              'host_time': datetime.now().astimezone().isoformat(), 'motor_commands_sent': False}
    result = 1
    try:
        with (folder / 'capture.txt').open('w', encoding='utf-8') as log:
            def emit(line):
                log.write(f'{datetime.now().astimezone().isoformat(timespec="milliseconds")} {line}\n')
                log.flush()
                print(line, flush=True)
            with serial.Serial(args.port, baudrate=115200, timeout=0.05, write_timeout=0.2) as device:
                report.update(collect(device, args.profile, emit))
        result = 0
    except (OSError, CaptureError) as error:
        report['error'] = str(error)
        print(f'Capture incomplete: {error}', flush=True)
    except KeyboardInterrupt:
        report['error'] = 'operator interrupted capture'
        result = 130
    finally:
        (folder / 'capture.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'Evidence: {folder}; complete={report["complete"]}; periodic display remains off (stream on restores it).')
    return result


if __name__ == '__main__':
    raise SystemExit(main())
