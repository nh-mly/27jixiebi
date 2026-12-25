"""Reproduce the observed J5 0x205 contamination without any hardware."""
import contextlib
import io
import time
import unittest
from unittest.mock import patch

import app
from hardware import motor_reader
from tests.drive import Motor
from tests.test_pc_debug import Clock
from tests.test_teaching import TeachController


class FeedbackIdTests(unittest.TestCase):
    def simulate(self, case):
        clock = Clock()
        ctrl = TeachController(clock)
        original = Motor.get_state_snapshot
        seen = []

        def snapshot(motor):
            s = original(motor)
            if motor.mid != 5 or not ((ctrl.enabled and ctrl.comp_started) or case == "reader"):
                return s
            if not seen or case == "continuous":
                seen.append(s.feedback_sequence)
                s.state.arbitration_id = 0x205
                s.state.pos, s.state.vel, s.state.torq = 11.81678, -30, -9.575
            elif case == "cached":
                s.feedback_sequence = seen[0]
            elif case == "fault":
                s.state.status_code = s.state.fault_code = 8
            elif case == "stale":
                s.feedback_age_s = 0.5
            return s

        out = io.StringIO()
        with patch.object(Motor, "get_state_snapshot", snapshot), \
             patch.object(time, "monotonic", clock.monotonic), \
             patch.object(time, "perf_counter", clock.monotonic), \
             patch.object(time, "sleep", clock.sleep), \
             contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            if case == "reader":
                code = motor_reader.main(["--motor","5","--query","--duration",".3"],
                                         controller_factory=ctrl.open)
            else:
                code = app.main(["--enable","--mode","lock","--duration",".4",
                                 "--ramp",".1","--hz","100","all"], controller_factory=ctrl.open)
        self.assertTrue(seen, out.getvalue())
        self.assertFalse(ctrl.enabled)
        return code, out.getvalue(), ctrl

    def test_transient_wrong_id_replaced_with_new_feedback(self):
        code, out, ctrl = self.simulate("once")
        self.assertEqual(code, 0, out)
        self.assertEqual(ctrl.ever_enabled, set(range(6)))
        self.assertIn("J5=1", out)
        self.assertNotIn("677.05", out)

    def test_never_use_wrong_cached_stale_or_faulted_replacement(self):
        for case, reason in (("continuous","retry timeout"), ("cached","retry timeout"),
                             ("stale","stale/invalid"), ("fault","fault/invalid")):
            with self.subTest(case=case):
                code, out, _ = self.simulate(case)
                self.assertEqual(code, 2, out)
                self.assertIn(reason, out)

    def test_reader_counts_even_a_single_wrong_id(self):
        code, out, _ = self.simulate("reader")
        self.assertEqual(code, 3, out)
        self.assertIn("actual_feedback=0x205 INVALID", out)
        self.assertIn("wrong_id=1 ID MISMATCH", out)
        self.assertNotIn("677.05", out)
