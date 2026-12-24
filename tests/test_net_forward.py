import socket
import unittest

from elm import Elm


class NetForwardTests(unittest.TestCase):
    def test_forward_without_local_tcp_server(self):
        """-H/-N must work when the emulator itself is not using -n."""
        with socket.create_server(("127.0.0.1", 0)) as remote:
            remote.settimeout(5)
            emulator = Elm(
                forward_net_host="127.0.0.1",
                forward_net_port=remote.getsockname()[1],
                forward_timeout=0.1)
            # No reply from the remote host within the timeout: returns None
            self.assertIsNone(emulator.send_receive_forward(b"2299AA\r"))
            self.addCleanup(emulator.fw_sock_inet.close)
            conn, _ = remote.accept()
            with conn:
                self.assertEqual(conn.recv(100), b"2299AA\r")
                conn.sendall(b"62 99 AA\r")
                self.assertEqual(
                    emulator.send_receive_forward(None), "62 99 AA\r")


if __name__ == "__main__":
    unittest.main()
