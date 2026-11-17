"""Protocol failure tests use an in-memory board, never a serial device."""
import sys
import unittest
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from wavelab.parameters import (ParameterClient, ProtocolError, OutcomeUnknown,
                               bits_of, crc_of, fields_of, candidate_bits)


class Board:
    def __init__(self):
        self.words = [bits_of(x) for x in [300.] + [1., 2., 0., 1500.] * 3]
        self.revision = 4
        self.input = bytearray()
        self.commands = []
        self.corrupt_crc = False
        self.queued_only = False
        self.bad_token = False
        self.bad_readback = False
        self.app = "friction_bench"
        self.uid = "11111111-22222222-33333333"
        self.response_filter = lambda command, response: response
        self.short_write = None

    def write(self, data):
        command = data.decode().strip()
        self.commands.append(command)
        parts = command.split()
        response = ""
        if command == "stream off":
            response = "[OK] stream=0"
        elif command == "version":
            response = f"[firmware] profile={self.app} console=2 build=fixture\n[USB] help"
        elif command == "status raw":
            response = (f"=== status #1 profile={self.app} uptime_ms=100 ===\n"
                        f"[board] uid={self.uid}\n=== end #1 complete=1 ===")
        elif command == "param info":
            response = "PARAM INFO schema=1 profile=friction count=13 revision=4 storage=RAM"
        elif command == "param read":
            crc = crc_of(self.words) ^ int(self.corrupt_crc)
            response = f"PARAM SNAP revision={self.revision} count=13 crc={crc:08x}\n"
            response += "\n".join(f"PARAM VALUE index={i} bits={w:08x}" for i, w in enumerate(self.words))
            response += f"\nPARAM END revision={self.revision} crc={crc:08x}"
        elif parts[:2] == ["param", "begin"]:
            self.token = int(parts[2]); self.staged = self.words.copy()
            response = f"PARAM BEGIN token={self.token} result=STAGING"
        elif parts[:2] == ["param", "field"]:
            self.staged[int(parts[3])] = int(parts[4], 16)
            response = f"PARAM FIELD token={self.token} index={parts[3]} result=OK"
        elif parts[:2] == ["param", "commit"]:
            if not self.queued_only:
                self.words = self.staged.copy(); self.revision += 1
                if self.bad_readback:
                    self.words[1] = bits_of(3.)
            response = f"PARAM COMMIT token={self.token + int(self.bad_token)} result=QUEUED"
        elif parts[:2] == ["param", "state"]:
            result = "QUEUED" if self.queued_only else "APPLIED"
            response = f"PARAM STATE token={self.token} result={result} revision={self.revision}"
        response = self.response_filter(command, response)
        if response:
            self.input.extend((response + "\n").encode())
        # A short write may still have delivered COMMIT; emulate that uncertainty.
        return len(data) - 1 if self.short_write == command else len(data)

    def read(self, length):
        # Deliberately split every line across reads.
        length = min(length, 7)
        data = bytes(self.input[:length]); del self.input[:length]
        return data


class ParametersTest(unittest.TestCase):
    def client(self):
        board = Board(); client = ParameterClient(board, "friction", timeout=.2)
        client.connect()
        return board, client

    def assert_poisoned(self, board, client):
        self.assertTrue(client.poisoned)
        commands = list(board.commands)
        for operation in (client.read, client.connect):
            with self.assertRaises(ProtocolError):
                operation()
        self.assertEqual(board.commands, commands, "failed connection sent another command")

    def test_roundtrip_and_no_actuator_commands(self):
        board, client = self.client()
        baseline = client.read(); values = baseline.values; values[1] = .3
        actual = client.apply(baseline, values)
        self.assertEqual(actual.bits[1], bits_of(.3))
        self.assertEqual(actual.revision, 5)
        self.assertEqual(sum(c.startswith("param commit ") for c in board.commands), 1)
        self.assertTrue(all(c.startswith("param ") or c in (
            "\x18", "version", "status raw", "stream off") for c in board.commands))

    def test_identity_rejected_before_parameters(self):
        board = Board(); board.app = "j4310"
        client = ParameterClient(board, "friction", timeout=.2)
        with self.assertRaises(ProtocolError):
            client.connect()
        self.assertFalse(any(c.startswith("param ") for c in board.commands))
        self.assert_poisoned(board, client)

    def test_changed_revision_rejected_before_begin(self):
        board, client = self.client(); baseline = client.read(); board.revision += 1
        with self.assertRaises(ProtocolError):
            client.apply(baseline, baseline.values)
        self.assertFalse(any(c.startswith("param begin ") for c in board.commands))
        self.assert_poisoned(board, client)

    def test_crc_reject(self):
        board, client = self.client(); board.corrupt_crc = True
        with self.assertRaises(ProtocolError): client.read()
        self.assert_poisoned(board, client)

    def test_status_requires_matching_complete_envelope(self):
        mutations = {
            "no header": lambda text: "\n".join(text.splitlines()[1:]),
            "no footer": lambda text: "\n".join(text.splitlines()[:-1]),
            "wrong sequence": lambda text: text.replace("end #1", "end #2"),
            "incomplete": lambda text: text.replace("complete=1", "complete=0"),
            "false substring": lambda text: text.replace("complete=1", "complete=10"),
            "duplicate complete": lambda text: text.replace("complete=1", "complete=1 complete=0"),
            "wrong profile": lambda text: text.replace("profile=friction_bench", "profile=gimbal_controlled"),
            "duplicate header": lambda text: text.splitlines()[0] + "\n" + text,
            "invalid uptime": lambda text: text.replace("uptime_ms=100", "uptime_ms=4294967296"),
        }
        for name, mutate in mutations.items():
            with self.subTest(name=name):
                board = Board()
                board.response_filter = lambda command, text: mutate(text) if command == "status raw" else text
                client = ParameterClient(board, "friction", timeout=.2)
                with self.assertRaises(ProtocolError): client.connect()
                self.assertFalse(any(c.startswith("param ") for c in board.commands))
                self.assert_poisoned(board, client)

    def test_status_uid_must_be_valid_unique_and_inside_report(self):
        mutations = {
            "malformed": lambda text: text.replace("11111111-", "1111111z-"),
            "missing": lambda text: "\n".join(line for line in text.splitlines() if not line.startswith("[board]")),
            "duplicate": lambda text: text.replace("\n=== end", "\n[board] uid=44444444-55555555-66666666\n=== end"),
            "duplicate key": lambda text: text.replace("\n=== end", " uid=44444444-55555555-66666666\n=== end"),
            "outside": lambda text: "\n".join([text.splitlines()[1], text.splitlines()[0], text.splitlines()[2]]),
        }
        for name, mutate in mutations.items():
            with self.subTest(name=name):
                board = Board()
                board.response_filter = lambda command, text: mutate(text) if command == "status raw" else text
                client = ParameterClient(board, "friction", timeout=.2)
                with self.assertRaises(ProtocolError): client.connect()
                self.assertFalse(any(c.startswith("param ") for c in board.commands))
                self.assert_poisoned(board, client)

    def test_other_uid_baseline_is_rejected_before_write(self):
        board, client = self.client()
        baseline = replace(client.read(), uid="44444444-55555555-66666666")
        commands = list(board.commands)
        with self.assertRaises(ProtocolError): client.apply(baseline, baseline.values)
        self.assertEqual(board.commands, commands)
        self.assert_poisoned(board, client)

    def test_snapshot_missing_end_is_not_evidence(self):
        board, client = self.client()
        board.response_filter = lambda command, text: "\n".join(text.splitlines()[:-1]) if command == "param read" else text
        with self.assertRaisesRegex(ProtocolError, "超时"): client.read()
        self.assert_poisoned(board, client)

    def test_snapshot_missing_duplicate_or_out_of_order_fields(self):
        mutations = {
            "missing": lambda lines: lines[:1] + lines[2:],
            "duplicate": lambda lines: lines[:2] + lines[1:],
            "out of order": lambda lines: lines[:1] + [lines[2], lines[1]] + lines[3:],
        }
        for name, mutate in mutations.items():
            with self.subTest(name=name):
                board, client = self.client()
                board.response_filter = lambda command, text: "\n".join(mutate(text.splitlines())) if command == "param read" else text
                with self.assertRaises(ProtocolError): client.read()
                self.assert_poisoned(board, client)

    def test_reboot_interrupts_identity_and_snapshot(self):
        reboot = "[firmware] profile=friction_bench console=2 build=fixture\n"
        for during in ("status raw", "param read"):
            with self.subTest(during=during):
                board = Board(); client = ParameterClient(board, "friction", timeout=.2)
                board.response_filter = lambda command, text: reboot + text if command == during else text
                with self.assertRaises(ProtocolError):
                    client.connect()
                    client.read()
                self.assert_poisoned(board, client)

    def test_short_read_command_write_poisoned(self):
        board, client = self.client(); board.short_write = "param read"
        with self.assertRaisesRegex(ProtocolError, "未完整发送"): client.read()
        self.assert_poisoned(board, client)

    def test_short_commit_write_is_unknown_and_never_retried(self):
        board, client = self.client(); baseline = client.read()
        values = baseline.values; values[1] = .5
        def short_commit(command, response):
            if command.startswith("param commit "):
                board.short_write = command
            return response
        board.response_filter = short_commit
        with self.assertRaises(OutcomeUnknown): client.apply(baseline, values)
        self.assertEqual(board.revision, baseline.revision + 1)
        self.assertEqual(sum(c.startswith("param commit ") for c in board.commands), 1)
        self.assert_poisoned(board, client)

    def test_negative_reply_and_mismatched_ack_poisoned_before_commit(self):
        for fault in ("negative reply", "wrong token", "wrong field index"):
            with self.subTest(fault=fault):
                board, client = self.client(); baseline = client.read()
                def corrupt_ack(command, response):
                    if command.startswith("param begin "):
                        if fault == "negative reply": return "PARAM ERROR code=BUSY"
                        if fault == "wrong token": return "PARAM BEGIN token=0 result=STAGING"
                    if fault == "wrong field index" and command.startswith("param field "):
                        return response.replace("index=0", "index=1")
                    return response
                board.response_filter = corrupt_ack
                values = baseline.values; values[1] = .5
                with self.assertRaises(ProtocolError): client.apply(baseline, values)
                self.assertFalse(any(c.startswith("param commit ") for c in board.commands))
                self.assert_poisoned(board, client)

    def test_schema_and_version_tail_errors_poisoned(self):
        for fault in ("schema", "version tail"):
            with self.subTest(fault=fault):
                board = Board(); client = ParameterClient(board, "friction", timeout=.2)
                def corrupt_handshake(command, response):
                    if fault == "schema" and command == "param info":
                        return response.replace("schema=1", "schema=2")
                    if fault == "version tail" and command == "version":
                        return response + "\nPARAM END revision=1 crc=00000000"
                    return response
                board.response_filter = corrupt_handshake
                with self.assertRaises(ProtocolError): client.connect()
                self.assert_poisoned(board, client)

    def test_no_change_does_not_commit(self):
        board, client = self.client(); baseline = client.read()
        self.assertEqual(client.apply(baseline, baseline.values), baseline)
        self.assertFalse(any(c.startswith("param begin ") for c in board.commands))

    def test_unknown_commit_is_not_retried(self):
        for fault in ("queued_only", "bad_token", "bad_readback"):
            with self.subTest(fault=fault):
                board, client = self.client(); baseline = client.read()
                setattr(board, fault, True)
                values = baseline.values; values[1] = .5
                with self.assertRaises(OutcomeUnknown): client.apply(baseline, values)
                self.assert_poisoned(board, client)
                self.assertEqual(sum(c.startswith("param commit ") for c in board.commands), 1)

    def test_numeric_and_duplicate_fields(self):
        for value in (True, float("nan"), float("inf"), 1e100, 1e-100):
            with self.assertRaises(ProtocolError): bits_of(value)
        with self.assertRaises(ProtocolError): fields_of("PARAM INFO count=13 count=6", "PARAM INFO")
        with self.assertRaises(ProtocolError): candidate_bits("gimbal", [0.] * 6)
        self.assertEqual(crc_of([bits_of(1.)]), 0xaca16a6a)


if __name__ == "__main__":
    unittest.main()
