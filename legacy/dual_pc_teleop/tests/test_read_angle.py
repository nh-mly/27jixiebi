"""Offline readout contract tests. Fake backend has no control/write API."""
from __future__ import annotations

import contextlib
import csv
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "can"))
import read_angle as reader
from motor_config import DEFAULT_CONFIG, MODEL_LIMITS, load_config


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Motor:
    def __init__(self, ctrl, mid, feedback_id, model):
        self.ctrl, self.mid, self.model = ctrl, mid, model
        ctrl.events.append(("add", mid, feedback_id, model))

    def get_register_f32(self, rid, timeout_ms):
        self.ctrl.events.append(("read", self.mid, rid))
        if self.mid in self.ctrl.bad_registers:
            raise RuntimeError("register timeout")
        if self.mid in self.ctrl.mismatch:
            return 999.0
        return MODEL_LIMITS[self.model][rid - 21]

    def request_feedback(self):
        self.ctrl.events.append(("query", self.mid))

    def get_state_snapshot(self):
        self.ctrl.events.append(("snapshot", self.mid))
        if self.mid in self.ctrl.missing:
            return None
        tick = self.ctrl.tick
        age = 2.0 if self.mid in self.ctrl.stale else 0.001
        if self.ctrl.recover and tick < 4:
            age = 2.0
        if self.mid in self.ctrl.drop_after and tick > 2:
            tick, age = 2, 2.0
        state = SimpleNamespace(pos=0.25, vel=0.0, torq=0.1, t_mos=25.0, t_rotor=26.0,
                                status_code=8 if self.mid in self.ctrl.fault else 0,
                                fault_code=8 if self.mid in self.ctrl.fault else 0)
        return SimpleNamespace(state=state, feedback_sequence=tick, feedback_age_s=age)

    def close(self):
        self.ctrl.events.append(("motor_close", self.mid))


class Controller:
    def __init__(self, **options):
        self.events, self.tick = [], 0
        for key in ("missing", "bad_registers", "mismatch", "stale", "fault", "drop_after"):
            setattr(self, key, set(options.get(key, ())))
        self.recover = options.get("recover", False)
        self.poll_error = options.get("poll_error")
        self.close_error = options.get("close_error", False)

    def open(self, device, channel):
        self.events.append(("open", device, channel))
        return self

    def add_damiao_motor(self, mid, feedback_id, model):
        return Motor(self, mid, feedback_id, model)

    def poll_feedback_once(self):
        self.events.append(("poll",))
        self.tick += 1
        if self.poll_error and self.tick == 3:
            raise self.poll_error

    def close_bus(self):
        self.events.append(("close_bus",))
        if self.close_error:
            raise RuntimeError("close failed")

    def close(self):
        self.events.append(("controller_close",))


class ReadoutTests(unittest.TestCase):
    def run_reader(self, argv=(), ctrl=None):
        ctrl = ctrl or Controller()
        clock, out, err = Clock(), io.StringIO(), io.StringIO()
        with patch.object(reader.time, "monotonic", clock.monotonic), \
             patch.object(reader.time, "sleep", clock.sleep), \
             contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            result = reader.main(["--duration", "0.05", *argv], controller_factory=ctrl.open)
        return result, ctrl, out.getvalue(), err.getvalue()

    def assert_clean_close(self, ctrl):
        names = [e[0] for e in ctrl.events]
        self.assertLess(names.index("close_bus"), names.index("controller_close"))
        for i, name in enumerate(names):
            if name == "motor_close":
                self.assertLess(names.index("close_bus"), i)

    def test_seven_models_and_verified_queries(self):
        result, ctrl, out, _ = self.run_reader(["--all", "--query"])
        self.assertEqual(result, 0)
        adds = [e[1:] for e in ctrl.events if e[0] == "add"]
        self.assertEqual(adds, [(0, 16, "8009"), (1, 17, "10010L"), (2, 18, "10010"),
                               (3, 19, "4340P"), (4, 20, "4340P"), (5, 21, "4310"),
                               (6, 22, "4310")])
        self.assertEqual(sum(e[0] == "read" for e in ctrl.events), 21)
        for mid in range(7):
            queries = [i for i, e in enumerate(ctrl.events) if e == ("query", mid)]
            self.assertTrue(queries)
            self.assertLess(ctrl.events.index(("read", mid, 23)), queries[0])
        self.assertIn("J1 model=10010 id=0x01 feedback=0x11 mit_profile=10010L PMAX/VMAX/TMAX=(12.5, 25.0, 200.0)", out)
        self.assertIn("J6 model=4310", out)
        self.assert_clean_close(ctrl)

    def test_passive_no_read_or_query(self):
        result, ctrl, out, _ = self.run_reader(["--all"])
        self.assertEqual(result, 0)
        self.assertFalse(any(e[0] in ("query", "read") for e in ctrl.events))
        self.assertIn("config-unverified", out)
        self.assert_clean_close(ctrl)

    def test_adapter_list_no_motors(self):
        result, ctrl, _, _ = self.run_reader(["--list"])
        self.assertEqual(result, 0)
        self.assertEqual(ctrl.events, [("open", "usb2canfd", "0"),
                                       ("close_bus",), ("controller_close",)])

    def test_offline_config_does_not_open_backend(self):
        with patch.object(reader, "import_backend", side_effect=AssertionError("native import")):
            result, ctrl, out, _ = self.run_reader(["--all", "--print-config"])
        self.assertEqual(result, 0)
        self.assertFalse(ctrl.events)
        self.assertIn("J6 model=4310", out)

    def test_old_python_rejected_before_vendor_import_or_adapter(self):
        with patch.object(reader.sys, "version_info", (3, 9, 13)), \
             patch.object(reader.os, "add_dll_directory", create=True) as add_dir:
            with self.assertRaisesRegex(RuntimeError, r"requires Python >=3.10.*executable="):
                reader.import_backend()
            add_dir.assert_not_called()
        with patch.object(reader.sys, "version_info", (3, 9, 13)):
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                result = reader.main(["--list"])
            self.assertEqual(result, 2)
            self.assertIn("requires Python >=3.10", err.getvalue())
            self.assertNotIn("Traceback", err.getvalue())

    def test_32bit_python_rejected_before_vendor_import(self):
        with patch.object(reader.struct, "calcsize", return_value=4):
            with self.assertRaisesRegex(RuntimeError, r"64-bit.*32-bit"):
                reader.import_backend()

    def test_serial_factory_routes_to_com_without_usb_device(self):
        calls = []
        backend = SimpleNamespace(from_dm_serial=lambda port, baud: calls.append((port, baud)))
        args = reader.parse_args(["--transport", "dm-serial", "--serial-port", "COM13",
                                  "--serial-baud", "115200"])
        with patch.object(reader, "import_backend", return_value=backend) as loader:
            reader.backend_factory(args)("usb2canfd", "0")
        loader.assert_called_once_with("dm-serial")
        self.assertEqual(calls, [("COM13", 115200)])

    def test_serial_import_does_not_load_dm_device(self):
        with patch.object(reader.os, "add_dll_directory", create=True) as add_dir:
            reader.import_backend("dm-serial")
        add_dir.assert_not_called()

    def test_invalid_transport_arguments_before_adapter(self):
        for argv in (["--transport", "dm-serial"], ["--serial-port", "COM13"],
                     ["--serial-baud", "0"]):
            result, ctrl, _, _ = self.run_reader(argv)
            self.assertEqual(result, 1)
            self.assertFalse(ctrl.events)

    def test_serial_query_retains_read_only_contract(self):
        result, ctrl, out, _ = self.run_reader(
            ["--all", "--query", "--transport", "dm-serial", "--serial-port", "COM13"])
        self.assertEqual(result, 0)
        self.assertIn("serial_port=COM13", out)
        self.assert_clean_close(ctrl)

    def test_fixed_axis_never_registered(self):
        result, ctrl, _, _ = self.run_reader(["--all", "--query", "--fixed", "5=0,6=0"])
        self.assertEqual(result, 0)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "add"], [0, 1, 2, 3, 4])

    def test_joint6_and_model_override(self):
        result, ctrl, _, _ = self.run_reader(["--motor", "6", "--model", "4310p", "--query"])
        self.assertEqual(result, 0)
        self.assertIn(("add", 6, 22, "4310P"), ctrl.events)

    def test_explicit_zero_id_selects_joint0(self):
        result, ctrl, out, _ = self.run_reader(["--id", "0x00", "--query"])
        self.assertEqual(result, 0)
        self.assertEqual([e for e in ctrl.events if e[0] == "add"], [("add", 0, 16, "8009")])
        self.assertIn("J0 model=8009 id=0x00 feedback=0x10", out)

    def test_scan_max_zero_includes_zero_id(self):
        result, ctrl, _, _ = self.run_reader(["--scan", "--scan-max", "0"])
        self.assertEqual(result, 0)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "add"], [0])

    def test_custom_ids_not_used_as_joint_indices(self):
        data = {"motors": [{"joint": "J6", "model": "4310", "can_id": "0x42",
                            "feedback_id": "0x321"}]}
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "motors.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            result, ctrl, out, _ = self.run_reader(["--config", str(path), "--id", "0x42", "--query"])
        self.assertEqual(result, 0)
        self.assertIn(("add", 66, 801, "4310"), ctrl.events)
        self.assertIn("J6 model=4310 id=0x42 feedback=0x321", out)

    def test_validation_rejects_before_hardware(self):
        for argv in (["--gravity"], ["--motor", "7"], ["--id", "0x55"],
                     ["--all", "--model", "4310"], ["--all", "--fixed", "6=nan"],
                     ["--scan", "--id", "1"], ["--channel", "1"],
                     ["--verify-timeout-ms", "0"], ["--scan-max", "8"]):
            with self.subTest(argv=argv):
                result, ctrl, _, _ = self.run_reader(argv)
                self.assertEqual(result, 1)
                self.assertFalse(ctrl.events)

    def test_bad_config_rejected_before_hardware(self):
        base = json.loads(DEFAULT_CONFIG.read_text())
        cases = [[], {}, {"motors": []}, {"motors": [None]}]
        for change in ({"joint": "J7"}, {"joint": []}, {"model": "unknown"}, {"mit_profile": "unknown"}, {"can_id": True},
                       {"can_id": "0x100"},
                       {"can_id": "0x800"}, {"can_id": "-1"}, {"feedback_id": "0x00"}):
            cases.append({"motors": [{**base["motors"][0], **change}]})
        cases.append({"motors": [base["motors"][0]] * 2})
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "motors.json"
            for data in cases:
                with self.subTest(data=data):
                    path.write_text(json.dumps(data), encoding="utf-8")
                    result, ctrl, _, _ = self.run_reader(["--config", str(path)])
                    self.assertEqual(result, 1)
                    self.assertFalse(ctrl.events)

    def test_mismatch_and_register_timeout_block_only_failed_axes(self):
        for options in ({"mismatch": [0]}, {"bad_registers": [0]}):
            result, ctrl, _, err = self.run_reader(["--all", "--query"], Controller(**options))
            self.assertEqual(result, 3)
            self.assertIn("BLOCKED J0", err)
            self.assertNotIn(("query", 0), ctrl.events)
            self.assertIn(("query", 6), ctrl.events)
            self.assert_clean_close(ctrl)

    def test_all_blocked(self):
        result, ctrl, _, err = self.run_reader(["--query"], Controller(mismatch=[0]))
        self.assertEqual(result, 3)
        self.assertIn("no motors passed", err)
        self.assert_clean_close(ctrl)

    def test_partial_missing_is_failure(self):
        result, _, out, err = self.run_reader(["--all", "--stale-after", "0.01"], Controller(missing=[6]))
        self.assertEqual(result, 3)
        self.assertIn("TIMEOUT J6", err)
        self.assertIn("updates=0 valid=0 TIMEOUT", out)

    def test_stale_cached_feedback_not_healthy(self):
        result, _, out, err = self.run_reader([], Controller(drop_after=[0]))
        self.assertEqual(result, 3)
        self.assertIn("TIMEOUT J0", err)
        self.assertIn("TIMEOUT", out)

    def test_timeout_recovers(self):
        result, _, out, err = self.run_reader([], Controller(recover=True))
        self.assertEqual(result, 0)
        self.assertIn("TIMEOUT J0", err)
        self.assertIn("RECOVERED J0", out)

    def test_fault_data_not_reported_as_valid_position(self):
        result, _, out, _ = self.run_reader([], Controller(fault=[0]))
        self.assertEqual(result, 3)
        self.assertIn("INVALID", out)
        self.assertNotIn("pos=", out)

    def test_csv_records_each_sample_not_display_rate(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "angles.csv"
            result, _, out, _ = self.run_reader(["--motor", "6", "--rate", "1", "--csv", str(path)])
            with path.open(newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(result, 0)
            self.assertGreater(len(rows), out.count("pos="))
            self.assertEqual(rows[0]["joint"], "J6")
            self.assertEqual(rows[0]["model"], "4310")
            self.assertEqual(rows[0]["scale_source"], "config-unverified")
            self.assertEqual(rows[0]["valid"], "1")

    def test_csv_fault_positions_blank(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "fault.csv"
            self.run_reader(["--csv", str(path)], Controller(fault=[0]))
            with path.open(newline="") as handle:
                row = next(csv.DictReader(handle))
            self.assertEqual(row["valid"], "0")
            self.assertEqual(row["pos_rad"], "")

    def test_old_csv_rejected_before_adapter_open(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "old.csv"
            path.write_text("old,header\n", encoding="utf-8")
            result, ctrl, _, _ = self.run_reader(["--csv", str(path)])
            self.assertEqual(result, 2)
            self.assertFalse(ctrl.events)

    def test_scan_only_known_ids_and_low_query_rate(self):
        result, ctrl, _, _ = self.run_reader(["--scan", "--scan-max", "3"])
        self.assertEqual(result, 0)
        self.assertEqual([e[1] for e in ctrl.events if e[0] == "add"], [0, 1, 2, 3])
        self.assertEqual(sum(e[0] == "query" for e in ctrl.events), 4)

    def test_failure_and_interrupt_close_bus_before_handles(self):
        for error, expected in ((RuntimeError("poll failed"), 2), (KeyboardInterrupt(), 130)):
            result, ctrl, _, _ = self.run_reader(["--query"], Controller(poll_error=error))
            self.assertEqual(result, expected)
            self.assert_clean_close(ctrl)

    def test_close_failure_does_not_release_on_live_bus(self):
        result, ctrl, _, err = self.run_reader([], Controller(close_error=True))
        self.assertEqual(result, 2)
        self.assertIn("close_bus failed", err)
        self.assertFalse(any(e[0] in ("motor_close", "controller_close") for e in ctrl.events))

    def test_no_context_manager_shutdown_or_control_api(self):
        # Any new control call or context manager use fails: fake exposes neither.
        result, ctrl, _, _ = self.run_reader(["--all", "--query"])
        self.assertEqual(result, 0)
        self.assertTrue({e[0] for e in ctrl.events} <= {
            "open", "add", "read", "query", "poll", "snapshot", "close_bus",
            "motor_close", "controller_close"})


if __name__ == "__main__":
    unittest.main()
