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


class Mode06Tests(unittest.TestCase):
    def test_supported_mids(self):
        for scenario in ("default", "car"):
            for request, expected in (("0600", "46 00 C0 00 00 01"),
                                      ("0620", "46 20 80 00 80 01"),
                                      ("06A0", "46 A0 F8 00 00 00")):
                self.assertEqual(
                    ask(request, scenario=scenario).split("\r")[0].strip(),
                    expected)


if __name__ == "__main__":
    unittest.main()
