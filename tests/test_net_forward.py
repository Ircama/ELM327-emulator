import logging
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

    def test_unknown_request_forwarded_once(self):
        """The line is sent to the OBD-II interface once, not twice."""
        with socket.create_server(("127.0.0.1", 0)) as remote:
            remote.settimeout(5)
            emulator = Elm(
                forward_net_host="127.0.0.1",
                forward_net_port=remote.getsockname()[1],
                forward_timeout=0.1)
            emulator.logger = logging.getLogger()  # set by run()
            emulator.set_sorted_obd_msg("car")
            chars = iter(b"AT XYZ\r")
            emulator.read_from_device = lambda n: bytes([next(chars)])
            cmd = emulator.normalized_read_line()
            self.addCleanup(emulator.fw_sock_inet.close)
            emulator.handle_request(cmd)
            conn, _ = remote.accept()
            with conn:
                conn.settimeout(0.3)
                self.assertEqual(conn.recv(100), b"AT XYZ\r")
                with self.assertRaises(socket.timeout):
                    conn.recv(100)

    def test_serial_answer_is_decoded(self):
        class Serial:
            def write(self, data):
                pass

            def read(self, n):
                return b"NO DATA\r\r>"

        emulator = Elm(forward_serial_port="COMx")
        emulator.fw_serial_fd = Serial()
        self.assertEqual(
            emulator.send_receive_forward(b"2299AA\r"), "NO DATA\r\r>")

    def test_closed_network_link_is_reopened(self):
        with socket.create_server(("127.0.0.1", 0)) as remote:
            remote.settimeout(5)
            emulator = Elm(
                forward_net_host="127.0.0.1",
                forward_net_port=remote.getsockname()[1],
                forward_timeout=0.5)
            emulator.net_client()
            conn, _ = remote.accept()
            conn.close()
            self.assertIs(emulator.send_receive_forward(b"ATI\r"), False)
            self.assertIsNone(emulator.fw_sock_inet)  # reopened next time
            self.assertIsNone(emulator.send_receive_forward(None))
            self.addCleanup(emulator.fw_sock_inet.close)
            remote.accept()[0].close()


if __name__ == "__main__":
    unittest.main()
