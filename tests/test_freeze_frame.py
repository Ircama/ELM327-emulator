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


class FreezeFrameTests(unittest.TestCase):
    def test_frame_number(self):
        for request in ("020C", "020C00", "020C001"):
            self.assertEqual(ask(request), "7F 02 12 \r\r>")
        for request in ("0202", "020200"):
            self.assertEqual(ask(request), "42 02 00 00 00 \r\r>")

    def test_other_frames_are_not_stored(self):
        self.assertEqual(ask("020C01"), "NO DATA\r\r>")


if __name__ == "__main__":
    unittest.main()
