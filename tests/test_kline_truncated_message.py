import logging
import unittest
from unittest import mock

from elm import Elm
from elm import kline


class Clock:
    now = 1000.0

    def time(self):
        return self.now


clock = Clock()


class FakePort:
    """Serial port returning a list of reads; b"" is a silence."""

    def __init__(self, emulator, reads):
        self.emulator = emulator
        self.reads = list(reads)
        self.written = []

    @property
    def in_waiting(self):
        return 0

    def read(self, _size):
        clock.now += 0.02  # the read timeout
        if not self.reads:
            self.emulator.threadState = self.emulator.THREAD.STOPPED
            return b""
        return self.reads.pop(0)

    def write(self, data):
        self.written.append(bytes(data))

    def close(self):
        pass


def message(data):
    data = bytes.fromhex(data)
    return data + bytes([sum(data) & 0xFF])


class KLineTruncatedMessageTests(unittest.TestCase):
    def run_server(self, reads):
        emulator = Elm()
        emulator.logger = logging.getLogger()  # set by run()
        emulator.set_sorted_obd_msg("car")
        emulator.threadState = emulator.THREAD.ACTIVE
        port = FakePort(emulator, reads)
        server = kline.KLineServer(emulator, "test")
        with mock.patch.object(kline, "time", clock), \
                mock.patch.object(kline.serial, "Serial", return_value=port):
            server.run()
        return port.written

    def test_request_after_truncated_message(self):
        answer = message("86 F1 33 41 00 BE 3F A8 13")
        request = message("C2 33 F1 01 00")
        written = self.run_server(
            [request[:4]] + [b""] * 5 + [request] + [b""] * 5 + [request])
        self.assertEqual(written.count(answer), 2)

    def test_slow_bytes_are_one_message(self):
        request = message("C2 33 F1 01 00")
        written = self.run_server([bytes([byte]) for byte in request])
        self.assertIn(message("86 F1 33 41 00 BE 3F A8 13"), written)


if __name__ == "__main__":
    unittest.main()
