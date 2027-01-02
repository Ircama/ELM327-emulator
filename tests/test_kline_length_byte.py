import logging
import unittest

from elm import Elm
from elm import kline


class Recorder(kline.KLineServer):
    def write(self, data):
        self.sent += bytes(data)


def message(data):
    data = bytes.fromhex(data)
    return data + bytes([sum(data) & 0xFF])


class KLineLengthByteTests(unittest.TestCase):
    def setUp(self):
        emulator = Elm()
        emulator.logger = logging.getLogger()  # set by run()
        emulator.set_sorted_obd_msg("car")
        self.server = Recorder(emulator, "test")

    def ask(self, *requests):
        self.server.sent = b""
        for byte in b"".join(requests):
            self.server.process_byte(byte)
        return self.server.sent

    def test_request_with_length_byte(self):
        answer = message("86 F1 33 41 00 BE 3F A8 13")
        for request in ("80 33 F1 02 01 00", "C0 33 F1 02 01 00"):
            self.assertEqual(
                self.ask(message(request), message("C2 33 F1 01 00")),
                answer * 2)

    def test_long_request(self):
        # 64 bytes: the first length which does not fit in the format byte
        data = "2E F1 90" + " 41" * 61
        self.server.emulator.answer["TEST"] = "<answer>6E F1 90</answer>"
        self.server.emulator.sortedOBDMsg.insert(0, ("TEST", {
            "Request": "^" + data.replace(" ", "") + "$",
            "Descr": "Long request", "Response": ""}))
        self.assertEqual(self.ask(message("80 33 F1 40 " + data)),
                         message("83 F1 33 6E F1 90"))

    def test_long_answer(self):
        for length, header, sent in (
                (63, "BF F1 33", 63), (64, "80 F1 33 40", 64),
                (255, "80 F1 33 FF", 255), (256, "80 F1 33 FF", 255)):
            data = " 5A" * length
            self.server.emulator.answer["SPEED"] = f"<answer>{data}</answer>"
            self.assertEqual(self.ask(message("C2 33 F1 01 0D")),
                             message(header + " 5A" * sent))


if __name__ == "__main__":
    unittest.main()
