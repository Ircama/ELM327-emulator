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

    def test_temperature(self):
        import obd
        car = self.generate(obd.commands.COOLANT_TEMP, "7E80341055F",
                            obd.Unit.Quantity(55, obd.Unit.celsius))
        self.assertEqual(
            car["COOLANT_TEMP"]["Response"],
            "<header>7E8</header><size>03</size><data>41 05 5F</data>")


if __name__ == "__main__":
    unittest.main()
