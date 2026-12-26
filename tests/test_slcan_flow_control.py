import logging
import unittest
from unittest import mock

from elm import Elm
from elm import slcan


class SlcanFlowControlTests(unittest.TestCase):
    def setUp(self):
        emulator = Elm()
        emulator.logger = logging.getLogger()  # set by run()
        emulator.set_sorted_obd_msg("car")
        self.sent = []
        self.server = slcan.SlcanServer(emulator, "test")
        self.server.send_frame = (
            lambda can_id, data: self.sent.append("%s %02X" % (can_id, data[0])))
        self.server.process_frame("7E0", [0x02, 0x09, 0x02])  # VIN
        self.assertEqual(self.sent, ["7E8 10"])

    def flow_control(self, *data, can_id="7E0"):
        self.sent.clear()
        with mock.patch("elm.slcan.time.sleep") as sleep:
            self.server.process_frame(can_id, list(data))
        self.pauses = [call.args[0] for call in sleep.call_args_list]
        return self.sent

    def test_continue(self):
        self.assertEqual(self.flow_control(0x30, 0, 0), ["7E8 21", "7E8 22"])
        self.assertEqual(self.pauses, [])

    def test_wait(self):
        self.assertEqual(self.flow_control(0x31, 0, 0), [])
        self.assertEqual(self.flow_control(0x30, 0, 0), ["7E8 21", "7E8 22"])

    def test_abort(self):
        self.assertEqual(self.flow_control(0x32, 0, 0), [])
        self.assertEqual(self.flow_control(0x30, 0, 0), [])

    def test_block_size(self):
        self.assertEqual(self.flow_control(0x30, 1, 0), ["7E8 21"])
        self.assertEqual(self.flow_control(0x30, 1, 0), ["7E8 22"])
        self.assertIsNone(self.server.awaiting_fc)

    def test_separation_time(self):
        self.assertEqual(self.flow_control(0x30, 0, 20), ["7E8 21", "7E8 22"])
        self.assertEqual(self.pauses, [0.02])

    def test_other_ecu(self):
        self.assertEqual(self.flow_control(0x30, 0, 0, can_id="7E1"), [])


if __name__ == "__main__":
    unittest.main()
