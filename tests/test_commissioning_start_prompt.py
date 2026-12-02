"""Real pipe input and synthetic source clocks, without ROS or authorization."""
import contextlib
import io
import os
from pathlib import Path
import subprocess
import sys
import threading
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
from commissioning import StartPrompt
from commissioning_source import SourceTimeline, SourceError


class StartPromptTests(unittest.TestCase):
    def setUp(self):
        reader, self.writer = os.pipe()
        self.reader = os.fdopen(reader, 'rb')
        self.addCleanup(self.reader.close)
        self.addCleanup(lambda: os.close(self.writer) if self.writer is not None else None)
        with contextlib.redirect_stdout(io.StringIO()):
            self.prompt = StartPrompt('START: ', self.reader)
        self.addCleanup(self.prompt.close)

    def test_no_input_and_partial_input_do_not_block_or_spawn_thread(self):
        before = threading.active_count()
        self.assertFalse(self.prompt.poll())
        os.write(self.writer, b'STA')
        self.assertFalse(self.prompt.poll())
        self.assertFalse(self.prompt.closed)
        self.assertEqual(threading.active_count(), before)

    def test_exact_start_requires_newline_and_is_single_use(self):
        os.write(self.writer, b'START')
        self.assertFalse(self.prompt.poll())
        os.write(self.writer, b'\nSTART\n')
        self.assertTrue(self.prompt.poll())
        self.assertFalse(self.prompt.poll())

    def test_invalid_answer_never_starts_or_retries(self):
        os.write(self.writer, b'start\nSTART\n')
        self.assertFalse(self.prompt.poll())
        self.assertTrue(self.prompt.closed)
        self.assertFalse(self.prompt.poll())

    def test_cancellation_discards_partial_or_complete_queued_start(self):
        os.write(self.writer, b'START\n')
        self.prompt.close()
        self.assertFalse(self.prompt.poll())
        self.assertEqual(self.prompt.buffer, b'')
        self.assertFalse(self.reader.closed)

    def test_eof_does_not_accept_unterminated_start(self):
        os.write(self.writer, b'START')
        os.close(self.writer)
        self.writer = None
        self.assertFalse(self.prompt.poll())
        self.assertTrue(self.prompt.closed)

    def test_oversized_line_is_bounded_and_rejected(self):
        os.write(self.writer, b'x' * 129 + b'\nSTART\n')
        self.assertFalse(self.prompt.poll())
        self.assertTrue(self.prompt.closed)

    def test_interpreter_exits_normally_with_stdin_still_open(self):
        code = """
import sys
sys.path.insert(0, sys.argv[1])
from commissioning import StartPrompt
p = StartPrompt('START: ')
assert not p.poll()
p.close()
"""
        proc = subprocess.Popen([sys.executable, '-I', '-c', code, str(ROOT / 'tools/auto_tuning')],
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            # Keep the pipe writer open while waiting: no EOF assists shutdown.
            self.assertEqual(proc.wait(timeout=5), 0)
            self.assertNotIn(b'Fatal Python error', proc.stderr.read())
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            proc.stdin.close()
            proc.stdout.close()
            proc.stderr.close()


class SourceRequalificationTests(unittest.TestCase):
    def test_zero_only_start_is_discarded_until_fresh_arm_without_skipping_ramp(self):
        timeline = SourceTimeline('straight', 0)
        timeline.observe_clock(26., .1)
        self.assertEqual(timeline.tick(.1, True), (0., 0.))
        timeline.observe_clock(26.05, .15)
        self.assertEqual(timeline.tick(.15, False), (0., 0.))
        self.assertIsNone(timeline.run_start_sim)
        self.assertFalse(timeline.motion_requested)
        for i in range(1, 12):
            timeline.observe_clock(26.05 + i * .1, .15 + i * .1)
            self.assertEqual(timeline.tick(.15 + i * .1, False), (0., 0.))
        self.assertEqual(timeline.tick(1.26, True), (0., 0.))
        self.assertAlmostEqual(timeline.run_start_sim, 27.15)
        timeline.observe_clock(27.35, 1.46)
        self.assertAlmostEqual(timeline.tick(1.46, True)[0], .02)

    def test_prior_nonzero_request_prohibits_resume_even_after_zero_stop(self):
        timeline = SourceTimeline('straight', 0)
        timeline.observe_clock(26., .1)
        timeline.tick(.1, True)
        timeline.observe_clock(26.2, .3)
        timeline.tick(.3, True)
        self.assertTrue(timeline.motion_requested)
        with self.assertRaisesRegex(SourceError, 'no automatic restart'):
            timeline.tick(.31, False)

    def test_zero_only_requalification_does_not_reset_wall_deadline(self):
        timeline = SourceTimeline('straight', 0)
        timeline.observe_clock(26., 44.7)
        timeline.tick(44.7, True)
        timeline.observe_clock(26.05, 44.75)
        timeline.tick(44.75, False)
        with self.assertRaisesRegex(SourceError, 'wall-duration'):
            timeline.tick(45., False)

    def test_requalification_does_not_accept_regressed_or_frozen_clock(self):
        timeline = SourceTimeline('straight', 0)
        timeline.observe_clock(26., .1)
        timeline.tick(.1, True)
        timeline.tick(.2, False)
        with self.assertRaises(SourceError):
            timeline.observe_clock(25.9, .21)
        with self.assertRaisesRegex(SourceError, 'stale or stalled'):
            timeline.tick(.61, False)


if __name__ == '__main__':
    unittest.main()
