import socket
import time
import unittest
from unittest import mock

from elm import Elm
from elm import bluetooth


class TcpBackend(bluetooth._SocketRFCOMMBackend):
    """The socket backend, using a TCP server instead of RFCOMM."""

    def __init__(self, name, _channel):
        self._listen = socket.create_server(("127.0.0.1", 0))
        self._address, self._channel = self._listen.getsockname()
        self._client = None
        self._name = name
        self.timeout = 0.2


class BluetoothReconnectTests(unittest.TestCase):
    def ask(self, client, request):
        client.sendall(request + b"\r")
        answer = b""
        while not answer.endswith(b">"):
            answer += client.recv(100)
        return answer

    def test_second_client(self):
        with mock.patch.object(bluetooth, "platform_backend",
                               return_value="linux"), \
                mock.patch.object(bluetooth, "_SocketRFCOMMBackend",
                                  TcpBackend), \
                Elm(bluetooth_port="ELM327") as emulator:
            while emulator.threadState == emulator.THREAD.STARTING:
                time.sleep(0.01)
            address = ("127.0.0.1", emulator.bt_fd.channel)
            for _ in range(2):
                with socket.create_connection(address, 5) as client:
                    self.assertEqual(self.ask(client, b"ATE0"),
                                     b"ATE0\rOK\r\r>")  # echo is on again
                    self.assertEqual(self.ask(client, b"ATI"),
                                     b"ELM327 v1.5\r\r>")


if __name__ == "__main__":
    unittest.main()
