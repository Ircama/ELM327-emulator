import logging
import socket
import subprocess
import unittest
from unittest import mock

from elm import bluetooth


class Client:
    """Fake client socket recording the timeouts set around each write."""

    def __init__(self, error=None):
        self.error = error
        self.timeouts = []
        self.written = b""

    def settimeout(self, value):
        self.timeouts.append(value)

    def sendall(self, data):
        if self.error:
            raise self.error
        self.written += data

    def close(self):
        pass


def backend():
    result = object.__new__(bluetooth._SocketRFCOMMBackend)
    result.timeout = 0.2
    result._client = None
    result._channel = 3
    result._name = "ELM327"
    return result


def sdptool(listing, returncode=0, stderr=""):
    """Patch the BlueZ sdptool utility; the calls are appended to a list."""
    calls = []

    def run(cmd, **kwargs):
        calls.append(cmd[1:])
        out = listing if cmd[1] == "browse" else "registered"
        return subprocess.CompletedProcess(cmd, returncode, out, stderr)

    patches = (mock.patch.object(bluetooth, "IS_LINUX", True),
               mock.patch.object(bluetooth.os.path, "exists",
                                 return_value=True),
               mock.patch.object(bluetooth.subprocess, "run", run))
    return calls, patches


class BluetoothLinkTests(unittest.TestCase):
    def test_write_has_its_own_timeout(self):
        bt = backend()
        bt._client = Client()
        self.assertEqual(bt.send(b"OK"), 2)
        self.assertEqual(
            bt._client.timeouts, [bluetooth.WRITE_TIMEOUT, bt.timeout])

    def test_drop_during_write_is_reported_once(self):
        bt = backend()
        bt._client = Client(socket.timeout("stalled"))
        self.assertEqual(bt.send(b"OK"), 0)
        self.assertFalse(bt.connected)
        serial = object.__new__(bluetooth.BluetoothSerial)
        serial.backend = bt
        self.assertTrue(serial.take_dropped())
        self.assertFalse(serial.take_dropped())

    def test_sdp_record_is_removed(self):
        bt = backend()
        calls, patches = sdptool(
            "Service Name: Other\nService RecHandle: 0x10008\n\n"
            "Service Name: ELM327\nService RecHandle: 0x10009\n")
        with patches[0], patches[1], patches[2]:
            bt._publish_sdp()
            bt._remove_sdp()
        self.assertEqual(calls[0][0], "add")
        self.assertEqual(calls[-1], ["del", "0x10009"])

    def test_sdp_failure_is_reported(self):
        bt = backend()
        calls, patches = sdptool("", 1, "not supported")
        with patches[0], patches[1], patches[2], \
                self.assertLogs(level=logging.WARNING) as logs:
            bt._publish_sdp()
        self.assertIn("not supported", logs.output[0])
        self.assertIsNone(bt._sdp_handle)


if __name__ == "__main__":
    unittest.main()
