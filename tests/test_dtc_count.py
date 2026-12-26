import logging
import unittest
from unittest import mock

from elm import Elm
from elm import obd_message


def ask(*requests, scenario="car"):
    """Send the requests to a new emulator and return the last answer."""
    emulator = Elm()
    emulator.logger = logging.getLogger()  # set by run()
    emulator.set_sorted_obd_msg(scenario)
    answer = None
    with mock.patch("elm.elm.time.sleep"):
        for request in requests:
            header, data, response = emulator.handle_request(request)
            answer = None if response is None else emulator.handle_response(
                response, request_header=header, request_data=data)
    return answer


class DtcCountTests(unittest.TestCase):
    def test_number_of_dtcs(self):
        for request, name in (("03", "DTC_STORED"), ("07", "DTC_PENDING"),
                              ("0A", "DTC_PERMANENT")):
            sid = "4" + request[1]
            for dtcs, expected in (
                    ([], "06 %s 00"),
                    (["0143"], "06 %s 01 01 43"),
                    (["0143", "0196"], "06 %s 02 01 43 01 96")):
                size = "%02X" % (2 + 2 * len(dtcs))
                with mock.patch.object(obd_message, name, dtcs):
                    self.assertEqual(
                        ask("ATH1", request).split("\r")[0].strip(),
                        "7E8 " + size + (expected % sid)[2:])

    def test_multiple_frames(self):
        with mock.patch.object(
                obd_message, "DTC_STORED", ["0143", "0196", "0234"]):
            self.assertEqual(
                ask("ATH1", "03"),
                "7E8 10 08 43 03 01 43 01 96 \r"
                "7E8 21 02 34 00 00 00 00 00 \r\r>")


if __name__ == "__main__":
    unittest.main()
