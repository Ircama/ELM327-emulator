import socket
import unittest

from elm import Elm


class Dead:
    def sendall(self, data):
        raise ConnectionResetError("gone")


class WriteDroppedClientTests(unittest.TestCase):
    def test_rest_of_answer_not_sent_to_next_client(self):
        emulator = Elm(net_port=0)
        self.assertTrue(emulator.socket_server())
        self.addCleanup(emulator.sock_inet.close)
        port = emulator.sock_inet.getsockname()[1]
        nxt = socket.create_connection(("127.0.0.1", port))
        self.addCleanup(nxt.close)
        nxt.settimeout(0.5)
        emulator.sock_conn = Dead()
        emulator.sock_addr = ("x", 1)
        emulator.write_to_device(b"first part\r")  # drops the session
        emulator.write_to_device(b"rest of answer\r")  # must be discarded
        with self.assertRaises(socket.timeout):
            nxt.recv(100)


if __name__ == "__main__":
    unittest.main()
