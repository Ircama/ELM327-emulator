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


class WarmStartTests(unittest.TestCase):
    def test_settings_are_reset(self):
        self.assertEqual(ask("ATH1", "ATS0", "ATWS", "0105"),
                         "41 05 5F \r\r>")

    def test_answer(self):
        self.assertEqual(ask("ATWS"), "\r\rELM327 v1.5\r\r>")


if __name__ == "__main__":
    unittest.main()
