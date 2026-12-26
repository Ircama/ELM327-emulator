import unittest
from unittest import mock

from elm import Elm
from elm import kline, slcan


class PauseCpuTests(unittest.TestCase):
    def test_sleep_while_paused(self):
        for module, server_class in ((kline, kline.KLineServer),
                                     (slcan, slcan.SlcanServer)):
            emulator = Elm()
            emulator.threadState = emulator.THREAD.PAUSED

            def stop(_seconds):
                emulator.threadState = emulator.THREAD.STOPPED

            with mock.patch.object(module.serial, "Serial"), \
                    mock.patch.object(module.time, "sleep",
                                      side_effect=stop) as sleep:
                server_class(emulator, "test").run()
            sleep.assert_called_once()


if __name__ == "__main__":
    unittest.main()
