"""Python client against the actual portable C protocol, using local pipes only."""
import os
from pathlib import Path
import select
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from wavelab.parameters import ParameterClient, ProtocolError, crc_of

BINARY = Path(sys.argv.pop(1)) if len(sys.argv) > 1 else ROOT / "build/host-tests/parameter_link_fixture"


class Pipe:
    def __init__(self):
        self.process = subprocess.Popen([str(BINARY)], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, bufsize=0)

    def write(self, value):
        return self.process.stdin.write(value)

    def read(self, count):
        ready, _, _ = select.select([self.process.stdout], [], [], .02)
        return os.read(self.process.stdout.fileno(), count) if ready else b""

    def close(self):
        self.process.stdin.close()
        self.process.wait(timeout=3)
        self.process.stdout.close()


class CProtocolTest(unittest.TestCase):
    def client(self, pipe):
        client = ParameterClient(pipe, "friction")
        # Fixture tests only the production parameter protocol, not USB identity.
        client.uid = "fixture"; client.firmware = "C protocol fixture"
        return client

    def test_real_parser_staging_revision_crc_and_apply(self):
        pipe = Pipe()
        self.addCleanup(pipe.close)
        client = self.client(pipe)
        baseline = client.read()
        values = baseline.values; values[1] = .7; values[5] = .9
        actual = client.apply(baseline, values)
        self.assertEqual(actual.revision, baseline.revision + 1)
        self.assertEqual(actual.values[0], baseline.values[0])
        self.assertNotEqual(actual.bits[1], baseline.bits[1])
        pipe.write(b"!run\n")
        values[1] = 1.2
        with self.assertRaisesRegex(ProtocolError, "BUSY"):
            client.apply(actual, values)
        self.assertTrue(client.poisoned)
        with self.assertRaises(ProtocolError): client.read()
        self.assertEqual(self.client(pipe).read(), actual)

    def test_expired_transaction_does_not_change_active_values(self):
        pipe = Pipe(); self.addCleanup(pipe.close)
        client = self.client(pipe)
        baseline = client.read()
        client._write(f"param begin 42 {baseline.revision} {crc_of(baseline.bits):08x}")
        client._ack("BEGIN", 42, "STAGING")
        pipe.write(b"!expire\n")
        client._write("param commit 42")
        with self.assertRaisesRegex(ProtocolError, "EXPIRED"):
            client._ack("COMMIT", 42, "QUEUED")
        self.assertTrue(client.poisoned)
        with self.assertRaises(ProtocolError): client.read()
        self.assertEqual(self.client(pipe).read(), baseline)


if __name__ == "__main__": unittest.main()
