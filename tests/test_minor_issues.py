import contextlib
import io
import unittest
from unittest import mock

from elm import Elm
from elm.interpreter import Interpreter


class MinorIssueTests(unittest.TestCase):
    def setUp(self):
        self.emulator = Elm(net_port=35000)
        self.interpreter = Interpreter.__new__(Interpreter)
        self.interpreter.emulator = self.emulator
        self.interpreter.color_active = False

    def output(self, command, argument):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            command(argument)
        return output.getvalue()

    def test_resume_does_not_open_a_pty(self):
        self.emulator.sock_inet = mock.Mock()
        with mock.patch.object(self.emulator, "get_pty") as get_pty:
            self.assertIn("35000", self.output(self.interpreter.do_resume, ""))
        get_pty.assert_not_called()

    def test_comment_without_colors(self):
        self.assertEqual(
            self.interpreter.precmd("scenario car # comment"), "scenario car ")
        self.assertEqual(
            self.interpreter.precmd("echo a \\# b"), "echo a \\# b")

    def test_choice_weights(self):
        for argument in ("sequential 0", "sequential -1", "random 0 0",
                         "random 1 -1"):
            self.output(self.interpreter.do_choice, argument)
            self.assertEqual(self.emulator.choice_weights, [1], argument)
        self.output(self.interpreter.do_choice, "random 0 1")
        self.assertEqual(self.emulator.choice_weights, [0, 1])

    def test_two_positive_answers(self):
        answer = self.emulator.handle_response(
            "<pos_answer> 01</pos_answer><pos_answer> 02</pos_answer>",
            request_header="7E0", request_data="22F190")
        self.assertEqual(answer.split("\r")[:2],
                         ["62 F1 90 01 ", "62 F1 90 02 "])


if __name__ == "__main__":
    unittest.main()
