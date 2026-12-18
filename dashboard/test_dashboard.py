import contextlib
import importlib.util
import io
from pathlib import Path
import tempfile
import threading
import unittest
from unittest import mock


spec = importlib.util.spec_from_file_location(
    "obd_dashboard", Path(__file__).with_name("obd-II-dashboard.py")
)
dashboard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dashboard)


class DashboardRecordingTests(unittest.TestCase):
    def run_dashboard(self, fail_write=False):
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp, "settings.json")
            good = Path(tmp, "good.csv")
            bad = Path(tmp, "bad.csv")
            args = ["dashboard", "--record", f"0D={good}"]
            if fail_write:
                args += ["--record", f"0D={bad}"]
            sample_written = threading.Event()
            write_failed = threading.Event()
            real_writer = dashboard.csv.writer

            def writer_for(file):
                writer = real_writer(file)

                def write_row(row):
                    if row[2] == "0D" and Path(file.name) == bad:
                        write_failed.set()
                        raise OSError("disk full")
                    writer.writerow(row)
                    if row[2] == "0D":
                        sample_written.set()

                return mock.Mock(writerow=write_row)

            def run_ui(_callback):
                self.assertTrue(sample_written.wait(3), "No CSV sample was produced")
                if fail_write:
                    self.assertTrue(write_failed.wait(3), "The disk failure was not exercised")

            stdout = io.StringIO()
            stderr = io.StringIO()
            with mock.patch.object(dashboard, "CONFIG_PATH", str(config)), \
                 mock.patch.object(dashboard, "ELM327") as adapter, \
                 mock.patch.object(dashboard.curses, "wrapper", side_effect=run_ui), \
                 mock.patch.object(dashboard.csv, "writer", side_effect=writer_for), \
                 mock.patch.object(dashboard.sys, "argv", args), \
                 contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                adapter.return_value.read_pid.return_value = b"\x33\x00"
                adapter.return_value.read_voltage.return_value = 13.6
                status = dashboard.main()
                adapter.return_value.close.assert_called_once()

            self.assertTrue(config.is_file())
            self.assertIn(",0D,Speed,51,km/h", good.read_text(encoding="utf-8"))
            self.assertIn(f"recorded 0D \u2192 {good}", stdout.getvalue())
            if fail_write:
                self.assertEqual(status, 1)
                self.assertIn(f"CSV recording failed for {bad}: disk full", stderr.getvalue())
                self.assertNotIn(str(bad), stdout.getvalue())
            else:
                self.assertEqual(status, 0)
                self.assertEqual(stderr.getvalue(), "")

    def test_quit_waits_for_poller_and_saves_recording(self):
        self.run_dashboard()

    def test_csv_write_error_reports_failure_without_losing_other_recordings(self):
        self.run_dashboard(fail_write=True)

    def test_close_error_is_preserved(self):
        path = str(Path("recording.csv").absolute())
        recorder = dashboard.Recorder(dashboard.Settings())
        with mock.patch.object(dashboard.os, "makedirs"), \
             mock.patch.object(dashboard.os.path, "exists", return_value=False), \
             mock.patch.object(dashboard.csv, "writer"), \
             mock.patch("builtins.open") as open_file:
            open_file.return_value.close.side_effect = OSError("close failed")
            recorder.add({"0D"}, path)
            recorder.close()

        self.assertEqual(str(recorder.errors[path]), "close failed")
