"""Address discovery contract: no model-scaled values or control API."""
import contextlib
import io
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "can"))
import discover_motors as discovery


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, delay):
        self.now += delay


class Motor:
    def __init__(self, ctrl, mid, fid):
        self.ctrl, self.pair = ctrl, (mid, fid)
        self.queried = False

    def get_state_snapshot(self):
        if self.pair not in self.ctrl.replies or not (self.queried or self.ctrl.cached):
            return None
        # No physical fields: accessing pos/vel/torq fails the test.
        return SimpleNamespace(feedback_sequence=0 if self.ctrl.cached else self.ctrl.tick,
                               feedback_age_s=2.0 if self.ctrl.stale else 0.001,
                               state=SimpleNamespace(status_code=8, fault_code=8))

    def request_feedback(self):
        self.ctrl.events.append(("query", *self.pair))
        self.queried = True
        if self.ctrl.fail:
            raise RuntimeError("request failed")

    def close(self):
        self.ctrl.events.append(("motor_close", *self.pair))


class Controller:
    def __init__(self, replies, **options):
        self.replies, self.events, self.tick = replies, [], 0
        self.cached = options.get("cached", False)
        self.stale = options.get("stale", False)
        self.fail = options.get("fail", False)

    def add_damiao_motor(self, mid, fid, model):
        self.events.append(("add", mid, fid, model))
        return Motor(self, mid, fid)

    def poll_feedback_once(self):
        self.events.append(("poll",))
        self.tick += 1

    def close_bus(self):
        self.events.append(("close_bus",))

    def close(self):
        self.events.append(("controller_close",))


class DiscoveryTests(unittest.TestCase):
    def run_discovery(self, args=(), replies=(), **options):
        controllers = []
        def factory(device, channel):
            ctrl = Controller(set(replies), **options)
            controllers.append(ctrl)
            return ctrl
        clock, out, err = Clock(), io.StringIO(), io.StringIO()
        with patch.object(discovery.time, "monotonic", clock.monotonic), \
             patch.object(discovery.time, "sleep", clock.sleep), \
             contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            result = discovery.main(["--end-id", "2", "--timeout", "0.02", *args],
                                    controller_factory=factory)
        return result, controllers, out.getvalue(), err.getvalue()

    def assert_closed(self, controllers):
        for ctrl in controllers:
            events = [e[0] for e in ctrl.events]
            self.assertLess(events.index("close_bus"), events.index("controller_close"))
            for i, name in enumerate(events):
                if name == "motor_close":
                    self.assertLess(events.index("close_bus"), i)

    def test_discovers_default_zero_and_original_offset_without_model_values(self):
        result, controllers, out, _ = self.run_discovery(replies=[(1, 0), (2, 0x12)])
        self.assertEqual(result, 0)
        self.assertIn("[HIT] command=0x01 feedback=0x00 (candidate) status=8 fault=8", out)
        self.assertIn("[HIT] command=0x02 feedback=0x12", out)
        self.assertNotIn("pos=", out)
        self.assertNotIn("torq=", out)
        self.assertNotIn("J0", out)
        self.assertEqual(len(controllers), 4)
        self.assert_closed(controllers)

    def test_all_silent_is_failure_and_does_not_exclude_other_ids(self):
        result, controllers, out, _ = self.run_discovery()
        self.assertEqual(result, 3)
        self.assertIn("does not exclude other IDs", out)
        self.assert_closed(controllers)

    def test_zero_command_id_is_probed_by_default(self):
        result, controllers, out, _ = self.run_discovery(replies=[(0, 0)])
        self.assertEqual(result, 0)
        self.assertIn("[HIT] command=0x00 feedback=0x00", out)
        self.assertTrue(any(("query", 0, 0) in ctrl.events for ctrl in controllers))

    def test_old_cache_or_stale_snapshot_is_not_a_reply(self):
        for options in ({"cached": True}, {"stale": True}):
            with self.subTest(options=options):
                result, controllers, out, _ = self.run_discovery(replies=[(1, 0)], **options)
                self.assertEqual(result, 3)
                self.assertNotIn("[HIT]", out)
                self.assert_closed(controllers)

    def test_known_feedback_id_and_range_are_honored(self):
        result, controllers, _, _ = self.run_discovery(
            ["--start-id", "2", "--feedback-modes", "0x123"], replies=[(2, 0x123)])
        self.assertEqual(result, 0)
        self.assertEqual([e for e in controllers[0].events if e[0] == "add"],
                         [("add", 2, 0x123, "4310")])

    def test_request_error_closes_without_control_calls(self):
        result, controllers, _, err = self.run_discovery(fail=True)
        self.assertEqual(result, 2)
        self.assertIn("request failed", err)
        self.assert_closed(controllers)

    def test_invalid_arguments_never_open_adapter(self):
        for args in (["--start-id", "-1"], ["--end-id", "128"],
                     ["--feedback-modes", "0x800"], ["--feedback-modes", "bad"],
                     ["--channel", "1"], ["--retries", "0"]):
            with self.subTest(args=args):
                result, controllers, _, _ = self.run_discovery(args)
                self.assertEqual(result, 2)
                self.assertFalse(controllers)

    def test_feedback_modes_deduplicated(self):
        self.assertEqual(discovery.feedback_modes("0,0x00,1,same,offset,offset"),
                         [0, 1, "same", "offset"])

    def test_serial_discovery_preserves_read_only_probe(self):
        result, controllers, out, _ = self.run_discovery(
            ["--transport", "dm-serial", "--serial-port", "COM13"], replies=[(0, 0)])
        self.assertEqual(result, 0)
        self.assertIn("serial_port=COM13", out)
        self.assertIn("[HIT] command=0x00 feedback=0x00", out)
        self.assert_closed(controllers)


if __name__ == "__main__":
    unittest.main()
