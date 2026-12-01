import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]

def module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'tools' / f'{name}.py')
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    return loaded

capture = module('usb_capture')
terminal = module('usb_console')

class Device:
    def __init__(self, profile='gimbal_observe', fail=None, events_disabled=False):
        self.profile, self.fail, self.events_disabled = profile, fail, events_disabled
        self.tick = 0.0
        self.pending = bytearray()
        self.commands = []
        self.syncs = 0

    def write(self, data):
        if data == b'\x18\n':
            self.syncs += 1
            return 1 if self.fail == 'sync' else len(data)
        command = data.decode().strip()
        self.commands.append(command)
        if self.fail == 'partial' and command == 'version':
            return len(data) - 1
        if command == 'stream off':
            response = '[OK] stream=0\r\n'
        elif command == 'version':
            response = f'[firmware] profile={self.profile} console=2 build=fixture\r\n[units] 毫弧度\r\n'
        elif command == 'status raw':
            response = '=== status #1 ===\n[device] fixture\n=== end #1 complete=1 ===\n'
        elif command in capture.GIMBAL_QUERIES:
            if self.fail == command:
                response = f'=== end gimbal {command} complete=0 ===\n'
            elif self.fail == 'timeout':
                response = ''
            elif self.fail == 'busy':
                response = '[BUSY] draining\n'
            elif self.fail == 'reset':
                response = f'[firmware] profile={self.profile} console=2 build=fixture\n'
            else:
                response = f'[fixture] {command}\n=== end gimbal {command} complete=1 ===\n'
                if self.fail == 'trailing_error':
                    response += '[ERR] trailing failure\n'
                elif self.fail == 'truncated':
                    response += 'unfinished line'
        elif command == 'events':
            response = '[events] DISABLED\n' if self.events_disabled else '=== end events complete=1 ===\n'
        else:
            response = ''
        self.pending.extend(response.encode())
        return len(data)

    def read(self, capacity):
        self.tick += 0.05
        # Splits UTF-8 codepoints and end markers across arbitrary transfer boundaries.
        n = min(capacity, 7, len(self.pending))
        result = bytes(self.pending[:n])
        del self.pending[:n]
        return result

    def clock(self):
        return self.tick

class CaptureTests(unittest.TestCase):
    def collect(self, device, profile='gimbal'):
        return capture.collect(device, profile, lambda _: None, device.clock)

    def test_gimbal_complete_and_whitelist(self):
        d = Device()
        result = self.collect(d)
        self.assertTrue(result['complete'])
        self.assertEqual(d.syncs, 1)
        self.assertEqual(set(result['responses']), {'status raw', 'events', *capture.GIMBAL_QUERIES})
        self.assertTrue(all(terminal.allowed_command(c, 'gimbal') for c in d.commands if c))
        self.assertFalse(any(c.startswith(('run', 'set', 'enable', 'calibrate', 'reset')) for c in d.commands))

    def test_lqr_terminal_query(self):
        self.assertTrue(terminal.allowed_command('lqr', 'gimbal'))
        self.assertTrue(terminal.allowed_command('lqr imu', 'gimbal'))
        self.assertFalse(terminal.allowed_command('lqr imu 1', 'gimbal'))
        self.assertFalse(terminal.allowed_command('lqr imu', 'friction'))
        self.assertFalse(terminal.allowed_command('lqr 1', 'gimbal'))
        self.assertFalse(terminal.allowed_command('lqr', 'friction'))

    def test_wrong_application_stops_before_specific_queries(self):
        d = Device('friction_bench')
        with self.assertRaisesRegex(capture.CaptureError, 'mismatch'):
            self.collect(d)
        self.assertEqual(d.commands, ['stream off', 'version'])

    def test_friction_stays_separate(self):
        d = Device('friction_bench', events_disabled=True)
        result = self.collect(d, 'friction')
        self.assertEqual(set(result['responses']), {'status raw', 'events'})
        self.assertFalse(set(capture.GIMBAL_QUERIES) & set(d.commands))

    def test_failed_partial_timeout_busy_and_reset_are_not_success(self):
        for fail in ('partial', 'motors', 'timeout', 'busy', 'reset', 'trailing_error', 'truncated'):
            with self.subTest(fail=fail):
                d = Device(fail=fail)
                with self.assertRaises(capture.CaptureError):
                    self.collect(d)
                self.assertNotIn('events', d.commands)
                self.assertEqual(d.commands.count('version'), 1)  # No reconnect/replay.

    def test_incomplete_sync_sends_no_queries(self):
        d = Device(fail='sync')
        with self.assertRaisesRegex(capture.CaptureError, 'synchronization'):
            self.collect(d)
        self.assertEqual(d.commands, [])

    def test_split_utf8_and_bounded_lines(self):
        d = Device()
        lines = []
        capture.collect(d, 'gimbal', lines.append, d.clock)
        self.assertIn('[units] 毫弧度', lines)
        reader = capture.Reader(d, lambda _: None, d.clock)
        reader.partial = bytearray(b'x' * 32769)
        with self.assertRaisesRegex(capture.CaptureError, 'oversized'):
            reader.read_lines()

    def test_application_command_filter(self):
        self.assertTrue(terminal.allowed_command('status raw', 'gimbal'))
        self.assertTrue(terminal.allowed_command('check', 'gimbal'))
        self.assertFalse(terminal.allowed_command('check', 'friction'))
        self.assertFalse(terminal.allowed_command('log 1', 'gimbal'))
        self.assertTrue(terminal.allowed_command('log 1', 'friction'))
        self.assertTrue(terminal.allowed_command('status detail', 'friction'))
        self.assertFalse(terminal.allowed_command('status detail', 'gimbal'))
        for command in ('run 1', 'enable', 'clear', 'calibrate', 'reset', 'motors; run 1', 'period 99999999'):
            self.assertFalse(terminal.allowed_command(command))

if __name__ == '__main__':
    unittest.main()
