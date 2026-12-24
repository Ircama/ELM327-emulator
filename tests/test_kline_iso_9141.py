import logging
import unittest

from elm import Elm
from elm import kline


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


class KLineIso9141Tests(unittest.TestCase):
    def ask(self, request):
        emulator = Elm()
        emulator.logger = logging.getLogger()  # set by run()
        emulator.set_sorted_obd_msg("car")
        server = kline.KLineServer(emulator, "test")
        server.fd = FakePort(emulator, [])
        for byte in request:
            server.process_byte(byte)
        if server.rx:  # silence ending an ISO 9141-2 message
            server.handle_message()
        return server.fd.written

    def test_iso_9141_request(self):
        self.assertEqual(self.ask(message("68 6A F1 01 00")),
                         [message("48 6B 10 41 00 BE 3F A8 13")])

    def test_iso_14230_request(self):
        self.assertEqual(self.ask(message("C2 33 F1 01 00")),
                         [message("86 F1 33 41 00 BE 3F A8 13")])

    def test_iso_14230_request_to_another_address(self):
        self.assertEqual(self.ask(message("C2 6A F1 01 00")), [])


if __name__ == "__main__":
    unittest.main()
