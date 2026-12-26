import unittest
from unittest import mock

from elm import Elm
from elm.interpreter import get_device_name


class DeviceNameTests(unittest.TestCase):
    def test_no_pty_with_other_interfaces(self):
        for arguments, expected in (
                ({"net_port": 35000}, "TCP/IP network port 35000."),
                ({"slcan_port": "COM8"}, "COM8"),
                ({"kline_port": "COM9"}, "COM9")):
            emulator = Elm(**arguments)
            with mock.patch.object(emulator, "get_pty") as get_pty:
                self.assertIn(expected, get_device_name(emulator))
            get_pty.assert_not_called()

    def test_pty(self):
        emulator = Elm()
        with mock.patch.object(emulator, "get_pty", return_value="/dev/pts/9"):
            self.assertEqual(get_device_name(emulator), "/dev/pts/9")


if __name__ == "__main__":
    unittest.main()
