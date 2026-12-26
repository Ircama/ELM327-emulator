import unittest
from unittest import mock

from elm import Elm
from elm import kline


class KLineSlowInitTests(unittest.TestCase):
    def send(self, data):
        server = kline.KLineServer(Elm(), "test")
        server.fd = mock.Mock()
        for byte in bytes.fromhex(data):
            server.process_byte(byte)
        return server, [
            call.args[0].hex() for call in server.fd.write.call_args_list]

    def test_complete_initialization(self):
        for address in ("33", "00"):
            self.assertEqual(self.send(address + "F7")[1], ["550808", "cc"])

    def test_f7_is_only_an_acknowledge_after_the_address(self):
        server, written = self.send("F7")
        self.assertEqual(written, [])
        self.assertEqual(server.rx, [0xF7])  # first byte of a message


if __name__ == "__main__":
    unittest.main()
