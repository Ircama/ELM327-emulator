import unittest

from elm import Elm
from elm.interpreter import Edit


class EditMultiFrameTests(unittest.TestCase):
    def edit(self, pid, position, data):
        emulator = Elm()
        emulator.scenario = "car"
        self.assertTrue(Edit(emulator, pid).answer(position, data))
        return emulator.answer[pid]

    def test_first_frame(self):
        self.assertEqual(
            self.edit("CVN", 4, "AA"),
            "<header>7E8</header><size>10</size><data>0B 49 06 02 AA 53 CD"
            "</data><header>7E8</header><size>21</size><data>4B 61 1F 6E F2 "
            "00 00</data>")

    def test_across_frames(self):
        self.assertEqual(
            self.edit("CVN", 6, "AA BB"),
            "<header>7E8</header><size>10</size><data>0B 49 06 02 69 53 AA"
            "</data><header>7E8</header><size>21</size><data>BB 61 1F 6E F2 "
            "00 00</data>")

    def test_single_frame(self):
        self.assertIn("<data>41 05 AA</data>",
                      self.edit("COOLANT_TEMP", 2, "AA"))

    def test_too_long(self):
        emulator = Elm()
        emulator.scenario = "car"
        self.assertFalse(Edit(emulator, "CVN").answer(13, "AA BB"))


if __name__ == "__main__":
    unittest.main()
