import unittest

from elm import Elm


class IsoTpLongAnswerTests(unittest.TestCase):
    def first_frame(self, length, **counters):
        emulator = Elm()
        emulator.counters.update(counters)
        return emulator.handle_response(
            "<answer>" + "AA " * length + "</answer>",
            request_header="7E0").split("\r")[0].strip()

    def test_headers_on(self):
        for length, pci in ((8, "10 08"), (255, "10 FF"), (256, "11 00"),
                            (300, "11 2C"), (4095, "1F FF")):
            self.assertEqual(
                self.first_frame(length, cmd_use_header=True),
                "7E8 " + pci + " AA AA AA AA AA AA")

    def test_headers_off_without_formatting(self):
        self.assertEqual(
            self.first_frame(300, cmd_use_header=False, cmd_caf=False),
            "11 2C AA AA AA AA AA AA")


if __name__ == "__main__":
    unittest.main()
