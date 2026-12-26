import unittest

from elm import Elm
from elm import slcan


class SlcanSequenceNumberTests(unittest.TestCase):
    def requests(self, length, *pci):
        """Send a long request and return the assembled ones."""
        server = slcan.SlcanServer(Elm(), "test")
        server.send_frame = lambda can_id, data: None
        received = []
        server.answer = lambda can_id, payload: received.append(bytes(payload))
        server.process_frame("7E0", [0x10, length] + [0] * 6)
        for number in pci:
            server.process_frame("7E0", [number] + [number] * 7)
        return received

    def test_right_order(self):
        self.assertEqual(self.requests(20, 0x21, 0x22),
                         [bytes(6) + b"\x21" * 7 + b"\x22" * 7])

    def test_wrong_order(self):
        self.assertEqual(self.requests(20, 0x22, 0x21), [])
        self.assertEqual(self.requests(13, 0x25), [])

    def test_more_than_16_frames(self):
        pci = [0x20 | (number & 0x0F) for number in range(1, 21)]
        self.assertEqual(len(self.requests(146, *pci)), 1)


if __name__ == "__main__":
    unittest.main()
