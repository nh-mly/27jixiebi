"""LAN teleoperation tests using loopback sockets and synthetic motor feedback."""

import contextlib
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from test_gravity_comp import Controller, isolated_trial_config
from test_read_angle import Clock
import gravity_comp as comp
from slave_map import load as load_joint_map
from teleop_follow import AxisLimits, FollowTargets

from rm_comm.protocol.arm import ArmCommand, encode_command
from rm_comm.teleop import load_master_calibration
from rm_comm.transport.teleop_udp import DatagramLink, TARGET, TargetReceiver, TargetSender

ROOT = Path(__file__).resolve().parents[1]
KEY = bytes(range(32))
J4 = 1 << 4
ZERO = (0.0,) * 7


def wrist(angle):
    return (*ZERO[:4], angle, 0.0, 0.0)


class TeleopTests(unittest.TestCase):
    def sockets(self):
        receiver_link = self.enter_link(("127.0.0.1", 0), ("127.0.0.1", 0))
        sender_link = self.enter_link(("127.0.0.1", 0), receiver_link.socket.getsockname())
        receiver_link.peer = sender_link.socket.getsockname()
        return receiver_link, sender_link

    def enter_link(self, local, peer):
        link = DatagramLink(local, peer, KEY)
        self.addCleanup(link.close)
        return link

    def test_small_arm_calibration_and_missing_map(self):
        calibration = load_master_calibration(ROOT / "config/teleop_master_calibration.json")
        angles = [sign * (reading - zero) for sign, reading, zero in
                  zip(calibration["position_sign"], [0.30, -1.50, -1.65, -0.20, .11, 0],
                      calibration["encoder_zero_rad"])]
        mapping = load_joint_map(ROOT / "config/joints.yaml", strict=True)
        self.assertAlmostEqual(mapping.apply(angles)[4], -.1)
        with self.assertRaisesRegex(ValueError, "requires a joint map"):
            load_joint_map(ROOT / "config/nonexistent.json", strict=True)

    def test_udp_authentication_mask_order_and_release(self):
        rx_link, tx_link = self.sockets()
        clock = Clock()
        rx, tx = TargetReceiver(rx_link, .25, J4, clock=clock.monotonic), TargetSender(tx_link)
        self.assertIsNone(rx.poll())
        tx.send(1, ZERO)
        self.assertIsNone(rx.poll())
        body = TARGET + tx.nonce + encode_command(ArmCommand(3, tx.session, J4, True, wrist(.02)))
        tx_link.socket.sendto(body + bytes(32), tx_link.peer)
        self.assertIsNone(rx.poll())
        tx.send(J4, wrist(.04))
        self.assertAlmostEqual(rx.begin().target_rad[4], .04)
        tx.sequence = 1
        tx.send(J4, wrist(.09))
        self.assertAlmostEqual(rx.poll().target_rad[4], .04)
        tx.send(0, ZERO)
        tx.send(J4, wrist(.03))
        with self.assertRaisesRegex(RuntimeError, "released"):
            rx.poll()
        with self.assertRaisesRegex(RuntimeError, "timed out"):
            rx.poll()

    def test_follow_requires_a_new_press_after_receiver_start(self):
        rx_link, tx_link = self.sockets()
        rx = TargetReceiver(rx_link, .25, J4, require_release=True)
        tx = TargetSender(tx_link)
        rx.poll()
        tx.send(J4, ZERO)
        self.assertIsNone(rx.poll())
        tx.send(0, ZERO)
        tx.send(J4, ZERO)
        self.assertEqual(rx.begin().joint_mask, J4)

    def test_old_datagrams_cannot_start_or_extend_follow(self):
        rx_link, tx_link = self.sockets()
        clock = Clock()
        rx, tx = TargetReceiver(rx_link, .25, J4, clock=clock.monotonic), TargetSender(tx_link)
        rx.poll()
        tx.send(J4, ZERO)
        clock.sleep(.26)
        self.assertIsNone(rx.poll())
        tx.send(J4, ZERO)
        rx.begin()
        clock.sleep(.23)
        tx.send(J4, ZERO)
        self.assertIsNotNone(rx.poll())
        clock.sleep(.03)
        with self.assertRaisesRegex(RuntimeError, "timed out"):
            rx.poll()

    def test_reference_is_rate_and_acceleration_limited_on_reversal(self):
        rx_link, tx_link = self.sockets()
        clock = Clock()
        rx, tx = TargetReceiver(rx_link, .25, J4, clock=clock.monotonic), TargetSender(tx_link)
        follow = FollowTargets(rx, {4: AxisLimits(-.5, .5, .12, .4, .3, .1)})
        rx.poll()
        tx.send(J4, wrist(.04))
        rx.begin()
        with patch("teleop_follow.time.monotonic", clock.monotonic):
            follow.seed([0.0] * 6)
            previous_velocity = 0.0
            for frame in range(210):
                clock.sleep(.02)
                tx.send(J4, wrist(.2 if frame < 30 else -.2))
                target = follow.step(.02)
                velocity = follow.velocity[4]
                self.assertLessEqual(abs(velocity), .12 + 1e-9)
                self.assertLessEqual(abs(velocity - previous_velocity), .4 * .02 + 1e-9)
                self.assertTrue(-.5 <= target[4] <= .5)
                previous_velocity = velocity
            self.assertAlmostEqual(follow.reference[4], -.2, places=4)
            tx.send(J4, wrist(.6))
            with self.assertRaisesRegex(RuntimeError, "remote target is outside"):
                follow.step(.02)

    def run_follow(self, *, enable, end_input=None, initial_target=.02, run_speed=None):
        rx_link, tx_link = self.sockets()
        local, peer = rx_link.socket.getsockname(), tx_link.socket.getsockname()
        rx_link.close()
        tx = TargetSender(tx_link)
        clock = Clock()
        ctrl = Controller(clock, run_speed=run_speed)
        out, err = io.StringIO(), io.StringIO()

        def advance(seconds):
            clock.sleep(seconds)
            if end_input and ctrl.comp_started:
                if end_input == "release":
                    tx.send(0, ZERO)
                return
            tx.send(J4 if tx.nonce is not None else 0, wrist(initial_target))

        with tempfile.TemporaryDirectory() as directory:
            limits = Path(directory) / "follow.json"
            limits.write_text(json.dumps({"J4": vars(AxisLimits(-.3, .3, .12, .4, .3, .1))}),
                              encoding="utf-8")
            policy, tuning = isolated_trial_config(directory)
            args = ["--mode", "follow", "--bind-ip", local[0], "--port", str(local[1]),
                    "--peer-ip", peer[0], "--peer-port", str(peer[1]), "--follow-config", str(limits),
                    "--policy", str(policy), "--tuning", str(tuning), "--hold-kp", "1", "--hold-kd", ".1",
                    "--duration", ".6", "--ramp", ".1", "j4"]
            if enable:
                args.insert(0, "--enable")
            with (
                patch.dict(os.environ, ARM_TELEOP_KEY=KEY.hex()),
                patch.object(comp.time, "monotonic", clock.monotonic),
                patch.object(comp.time, "sleep", advance),
                contextlib.redirect_stdout(out),
                contextlib.redirect_stderr(err),
            ):
                result = comp.main(args, controller_factory=ctrl.open)
        events = [event for event in ctrl.events if event[0] in ("enable", "disable", "mit")]
        return result, events, out.getvalue(), err.getvalue()

    def test_live_preview_reads_can_without_enabling(self):
        code, events, output, error = self.run_follow(enable=False)
        self.assertEqual(code, 0, error)
        self.assertEqual(events, [])
        self.assertIn("requested=+0.0200", output)
        self.assertIn("measured=+0.0000", output)

    def test_follow_refuses_to_enable_if_start_poses_are_far_apart(self):
        code, events, _, error = self.run_follow(enable=True, initial_target=.2)
        self.assertEqual(code, 2)
        self.assertEqual(events, [])
        self.assertIn("align both arms", error)

    def test_follow_release_and_timeout_disable_only_selected_joint(self):
        for end_input, reason in (("release", "released"), ("silent", "timed out")):
            with self.subTest(end_input=end_input):
                code, events, _, error = self.run_follow(enable=True, end_input=end_input)
                self.assertEqual(code, 2)
                self.assertIn(reason, error)
                self.assertEqual(events[0], ("mit", 4, 0, 0, 0, 0, 0))
                self.assertEqual(events[1], ("enable", 4))
                self.assertEqual(events[-1], ("disable", 4))
                self.assertTrue(any(event[0] == "mit" and event[-1] != 0 for event in events))
                self.assertTrue(all(event[1] == 4 for event in events))

    def test_follow_overspeed_brakes_and_disables(self):
        code, events, output, error = self.run_follow(enable=True, run_speed=.32)
        self.assertEqual(code, 2)
        self.assertIn("overspeed", error)
        self.assertIn("BRAKE LATCHED", output)
        self.assertTrue(any(event[0] == "mit" and event[-2] > 0 and event[-1] == 0 for event in events))
        self.assertEqual(events[-1], ("disable", 4))


if __name__ == "__main__":
    unittest.main()
