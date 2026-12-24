import contextlib
import importlib.util
import io
import unittest
from unittest import mock

HAS_OBD = importlib.util.find_spec("obd") is not None


class Message:
    def __init__(self, raw):
        self.text = raw

    def raw(self):
        return self.text


@unittest.skipUnless(HAS_OBD, "python-OBD is not installed")
class ObdDictionaryTests(unittest.TestCase):
    def generate(self, command, raw, value=None, arguments=()):
        """Run the generator with a single command and return its output."""
        import obd
        import obd_dictionary
        connection = mock.Mock(supported_commands={command})
        connection.query.side_effect = lambda query: mock.Mock(
            messages=[Message(raw)] if query is command else [], value=value)
        with mock.patch.object(obd, "OBD", return_value=connection), \
                mock.patch("sys.argv", ["obd_dictionary", "-i", "test",
                                        *arguments]), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            obd_dictionary.obd_dictionary()
        namespace = {}
        exec(output.getvalue(), namespace)
        return namespace["ObdMessage"]["car"]

    def test_request_without_spaces(self):
        import obd
        command = obd.OBDCommand("ELM_TEST", "Test", b"AT DP", 0, None)
        car = self.generate(command, "AUTO", arguments=["-t"])
        self.assertEqual(car["ELM_TEST"]["Request"], "^ATDP[0123456]?$")


if __name__ == "__main__":
    unittest.main()
