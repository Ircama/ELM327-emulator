import logging
import unittest
from unittest import mock

from elm import Elm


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


class MultilineHeadersOffTests(unittest.TestCase):
    def test_formatted(self):
        self.assertEqual(ask("0906"), "00B\r"
                                      "0: 49 06 02 69 53 CD \r"
                                      "1: 4B 61 1F 6E F2 00 00 \r\r>")

    def test_without_spaces(self):
        self.assertEqual(ask("ATS0", "0906"), "00B\r"
                                              "0: 4906026953CD\r"
                                              "1: 4B611F6EF20000\r\r>")

    def test_headers_on(self):
        self.assertEqual(ask("ATH1", "0906"),
                         "7E8 10 0B 49 06 02 69 53 CD \r"
                         "7E8 21 4B 61 1F 6E F2 00 00 \r\r>")

    def test_without_automatic_formatting(self):
        self.assertEqual(ask("ATCAF0", "020906"),
                         "10 0B 49 06 02 69 53 CD \r"
                         "21 4B 61 1F 6E F2 00 00 \r\r>")

    def test_single_frame(self):
        self.assertEqual(ask("0105"), "41 05 5F \r\r>")


if __name__ == "__main__":
    unittest.main()
