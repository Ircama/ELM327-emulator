import os
import socket
import time
import unittest
from unittest import mock

from elm import Elm


class FakeSerial:
    """Serial port which is read until it is closed."""

    def __init__(self, *_args, **_kwargs):
        self.closed = False

    def read(self, _size):
        while not self.closed:
            time.sleep(0.01)
        raise OSError("closed")

    def write(self, _data):
        pass

    def reset_input_buffer(self):
        pass

    reset_output_buffer = cancel_read = reset_input_buffer

    def close(self):
        self.closed = True


def wait_active(emulator):
    while emulator.threadState == emulator.THREAD.STARTING:
        time.sleep(0.01)
    time.sleep(0.1)


class TerminateTests(unittest.TestCase):
    def test_tcp_server_can_be_reused(self):
        with socket.create_server(("127.0.0.1", 0)) as free:
            port = free.getsockname()[1]
        emulator = Elm(net_port=port)
        for _ in range(2):
            with emulator:
                wait_active(emulator)
                thread = emulator.thread
                client = socket.create_connection(("127.0.0.1", port), 5)
                self.addCleanup(client.close)
                client.sendall(b"ATI\r")
                answer = b""
                while not answer.endswith(b">"):
                    answer += client.recv(100)
                self.assertIn(b"ELM327", answer)
            try:
                self.assertEqual(client.recv(100), b"")
            except ConnectionError:
                pass  # closed as well
            self.assertFalse(thread.is_alive())
            with self.assertRaises(OSError):
                socket.create_connection(("127.0.0.1", port), 1)

    def test_serial_port_is_closed(self):
        with mock.patch("elm.elm.serial.Serial", FakeSerial):
            emulator = Elm(serial_port="test")
            with emulator:
                wait_active(emulator)
                thread, port = emulator.thread, emulator.serial_fd
                self.assertFalse(port.closed)
        self.assertTrue(port.closed)
        self.assertFalse(thread.is_alive())
        self.assertIsNone(emulator.serial_fd)

    @unittest.skipIf(os.name == "nt", "no pty on Windows")
    def test_pty_can_be_reused(self):
        emulator = Elm()
        for _ in range(2):
            with emulator:
                wait_active(emulator)
                self.assertTrue(os.path.exists(emulator.get_pty()))


if __name__ == "__main__":
    unittest.main()
