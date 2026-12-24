import logging
import socket
import time
import unittest
from unittest import mock

from elm import Elm, Tasks
from elm import kline, slcan


class SlowTask(Tasks):
    """Task which needs 0.3 seconds to complete."""

    def run(self, cmd, *_):
        if time.time() < self.time_started + 0.3:
            return self.NA('78'), Tasks.RETURN.CONTINUE, None
        return self.PA(' 00'), Tasks.RETURN.TERMINATE, None


def prepare(emulator):
    emulator.logger = logging.getLogger()  # set by run()
    emulator.threadState = emulator.THREAD.ACTIVE
    emulator.plugins = {"task_slow": mock.Mock(Task=SlowTask)}
    emulator.sortedOBDMsg = [("SLOW", {
        "Request": "^3101FF00$", "Descr": "Slow", "Task": "task_slow"}),
        *emulator.sortedOBDMsg]


class ResponsePendingTests(unittest.TestCase):
    def test_elm327(self):
        with socket.create_server(("127.0.0.1", 0)) as free:
            port = free.getsockname()[1]
        with Elm(net_port=port) as emulator:
            while emulator.threadState == emulator.THREAD.STARTING:
                time.sleep(0.01)
            prepare(emulator)
            with socket.create_connection(("127.0.0.1", port), 5) as client:
                for request, expected in (
                        (b"ATE0", b"ATE0\rOK\r\r>"),
                        (b"3101FF00", b"7F 31 78 \r71 01 00 \r\r>"),
                        (b"ATCAF0", b"OK\r\r>"),
                        (b"043101FF00",
                         b"03 7F 31 78 \r03 71 01 00 \r\r>"),
                        (b"0105", b"NO DATA\r\r>")):  # still with ATCAF0
                    client.sendall(request + b"\r")
                    answer = b""
                    while not answer.endswith(b">"):
                        answer += client.recv(100)
                    self.assertEqual(answer, expected)

    def test_slcan(self):
        emulator = Elm()
        prepare(emulator)
        server = slcan.SlcanServer(emulator, "test")
        sent = []
        server.send_frame = lambda can_id, data: sent.append(
            (can_id, bytes(data).hex()))
        server.answer("7E0", [0x31, 0x01, 0xFF, 0x00])
        self.assertEqual(sent, [("7E8", "037f3178"), ("7E8", "03710100")])

    def test_kline(self):
        emulator = Elm()
        prepare(emulator)
        server = kline.KLineServer(emulator, "test")
        sent = []
        server.send_message = lambda target, source, data: sent.append(
            bytes(data).hex())
        server.answer(0xF1, 0x33, bytes.fromhex("3101FF00"))
        self.assertEqual(sent, ["7f3178", "710100"])


if __name__ == "__main__":
    unittest.main()
