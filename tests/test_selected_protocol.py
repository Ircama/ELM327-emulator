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


class SelectedProtocolTests(unittest.TestCase):
    def test_selected_protocol(self):
        for command, number, description in (
                ("ATI", "A6", "AUTO, ISO 15765-4 (CAN 11/500)"),
                ("ATSP0", "A6", "AUTO, ISO 15765-4 (CAN 11/500)"),
                ("ATSP00", "A6", "AUTO, ISO 15765-4 (CAN 11/500)"),
                ("ATSPA6", "A6", "AUTO, ISO 15765-4 (CAN 11/500)"),
                ("ATSP3A", "A6", "AUTO, ISO 15765-4 (CAN 11/500)"),
                ("ATSP6", "6", "ISO 15765-4 (CAN 11/500)"),
                ("ATTP6", "6", "ISO 15765-4 (CAN 11/500)"),
                ("ATSP3", "3", "ISO 9141-2"),
                ("ATSPA", "A", "SAE J1939 (CAN 29/250)")):
            self.assertNotIn("?", ask(command))
            self.assertEqual(ask(command, "ATDPN"), number + "\r\r>")
            self.assertEqual(ask(command, "ATDP"), description + "\r\r>")


if __name__ == "__main__":
    unittest.main()
