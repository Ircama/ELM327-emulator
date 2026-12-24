import socket
import unittest

from elm import Elm


class MissingPromptTests(unittest.TestCase):
    def test_every_input_gets_a_prompt(self):
        with socket.create_server(("127.0.0.1", 0)) as free:
            port = free.getsockname()[1]
        with Elm(net_port=port) as emulator:
            while emulator.threadState == emulator.THREAD.STARTING:
                pass
            client = socket.create_connection(("127.0.0.1", port), 5)
            self.addCleanup(client.close)
            for request, expected in (
                    ("ATE0", "OK"),
                    ("A ", "?"),
                    ("0 ", "?"),
                    ("AT$", "?"),
                    ("01-00", "?"),
                    ("A T I", "ELM327 v1.5"),
                    ("ATCAF0", "OK"),
                    ("0", "?"),
                    ("0901", "NO DATA"),  # wrong length
                    ("2101", "NO DATA")):  # unexpected consecutive frame
                client.sendall(request.encode() + b"\r")
                answer = b""
                while not answer.endswith(b">"):
                    answer += client.recv(100)
                self.assertEqual(
                    answer.replace(b"ATE0\r", b"").decode().split("\r")[0],
                    expected, request)


if __name__ == "__main__":
    unittest.main()
