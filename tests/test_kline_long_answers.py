import logging
import unittest
from unittest import mock

from elm import Elm
from elm import kline, obd_message


class Recorder(kline.KLineServer):
    def send_message(self, target, source, data):
        self.sent.append(bytes(data).hex(" ").upper())


class KLineLongAnswerTests(unittest.TestCase):
    def ask(self, request):
        emulator = Elm()
        emulator.logger = logging.getLogger()  # set by run()
        emulator.set_sorted_obd_msg("car")
        server = Recorder(emulator, "test")
        server.sent = []
        with mock.patch.object(kline, "KLINE_MESSAGE_GAP", 0):
            server.answer(0xF1, 0x33, bytes.fromhex(request))
        return server.sent

    def test_dtcs(self):
        for dtcs, expected in (
                ([], ["43 00 00 00 00 00 00"]),
                (["0143"], ["43 01 43 00 00 00 00"]),
                (["0143", "0196", "0234"], ["43 01 43 01 96 02 34"]),
                (["0143", "0196", "0234", "0300"],
                 ["43 01 43 01 96 02 34", "43 03 00 00 00 00 00"])):
            with mock.patch.object(obd_message, "DTC_STORED", dtcs):
                self.assertEqual(self.ask("03"), expected)

    def test_dtcs_with_count(self):
        self.assertEqual(
            kline.split_answer(bytearray.fromhex("43 01 01 43")),
            [bytes.fromhex("43 01 43 00 00 00 00")])

    def test_vin(self):
        self.assertEqual(self.ask("09 02"), [
            "49 02 01 00 00 00 57", "49 02 02 50 30 5A 5A",
            "49 02 03 5A 39 39 5A", "49 02 04 54 53 33 39",
            "49 02 05 30 30 30 30"])
        self.assertEqual(self.ask("09 01"), ["49 01 05"])

    def test_cvn(self):
        self.assertEqual(self.ask("09 06"), [
            "49 06 01 69 53 CD 4B", "49 06 02 61 1F 6E F2"])

    def test_supported_info_types(self):
        answer, = self.ask("09 00")
        self.assertRegex(answer, r"^49 00 01( [0-9A-F]{2}){4}$")

    def test_short_answer(self):
        self.assertEqual(self.ask("01 00"), ["41 00 BE 3F A8 13"])


if __name__ == "__main__":
    unittest.main()
