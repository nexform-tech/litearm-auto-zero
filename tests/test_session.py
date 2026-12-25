"""ZeroingSession tests against the fake litearm SDK."""

from __future__ import annotations

import sys
import threading
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import fake_litearm  # noqa: E402

_fake_mod, _fake_errors = fake_litearm.make_fake_module()
sys.modules["litearm"] = _fake_mod
sys.modules["litearm.errors"] = _fake_errors

import litearm_auto_zero as mod  # noqa: E402
import litearm_auto_zero.motion as motion  # noqa: E402
import litearm_auto_zero.session as session_mod  # noqa: E402


class SessionTests(unittest.TestCase):
    def setUp(self):
        fake_litearm.FakeArm.instances.clear()
        self._stall = motion.STALL_TIME
        motion.STALL_TIME = 0.05

    def tearDown(self):
        motion.STALL_TIME = self._stall

    def _arm(self, *, enabled=False, firmware=None, fw_version=None):
        arm = fake_litearm.FakeArm()
        arm.connect()
        if firmware is not None:
            arm.firmware = firmware
        if fw_version is not None:
            arm.fw_version = fw_version
        if enabled:
            arm.enable()
            arm._state.enabled = True
        return arm

    def _options(self, **kw):
        return mod.ZeroingOptions(
            v_seek=20.0, settle_s=0.0, hz=100.0, **kw)

    def test_auto_zero_reuses_injected_arm_and_restores_limits(self):
        arm = self._arm()
        events = []
        session = mod.ZeroingSession(
            arm=arm, options=self._options(), on_event=events.append)
        session.open()
        self.assertFalse(arm.enabled)
        results = session.auto_zero(axes=[7])
        self.assertEqual([r.status for r in results], ["written"])
        self.assertEqual(arm.motor_zero_calls, [[6]])
        self.assertAlmostEqual(arm._state.joints[6].q, 0.0, places=6)
        self.assertTrue(arm.enabled)
        self.assertTrue(session.snapshot()["controlling"])
        done = [e for e in events if e.kind == "axis_done"]
        self.assertEqual(done[-1].code, "ok")
        self.assertIn("write", [e.phase for e in events])

        session.disable()
        self.assertFalse(arm.enabled)
        session.close()
        self.assertFalse(arm.closed)
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)
        self.assertEqual(arm.save_params_calls, 0)

    def test_enabled_arm_requires_explicit_permission(self):
        arm = self._arm(enabled=True)
        session = mod.ZeroingSession(arm=arm, options=self._options())
        with self.assertRaises(mod.ArmEnabledError):
            session.open()
        self.assertFalse(arm.closed)
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)

        session = mod.ZeroingSession(arm=arm, options=self._options())
        session.open(disable_if_enabled=True)
        self.assertFalse(arm.enabled)
        session.close()

    def test_cancel_unwinds_and_close_disables(self):
        arm = self._arm()
        stop = threading.Event()
        seen = []

        def on_event(event):
            seen.append(event)
            if event.phase == "seek":
                stop.set()

        session = mod.ZeroingSession(
            arm=arm, options=self._options(), stop_event=stop,
            on_event=on_event)
        session.open()
        with self.assertRaises(mod.ZeroingCancelled):
            session.auto_zero(axes=[7])
        self.assertEqual(arm.motor_zero_calls, [])
        session.close()
        self.assertFalse(arm.enabled)
        self.assertFalse(arm.closed)
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)

    def test_manual_begin_write_and_close(self):
        arm = self._arm()
        session = mod.ZeroingSession(arm=arm, options=self._options())
        session.open()
        session.manual_begin(4)
        result = session.manual_write()
        self.assertEqual(result.status, "written")
        self.assertEqual(arm.motor_zero_calls, [[3]])
        self.assertTrue(arm.enabled)
        session.disable()
        session.close()
        self.assertFalse(arm.closed)
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)

    def test_parse_axes_rejects_empty_sequence_but_keeps_cli_default(self):
        self.assertEqual(mod.parse_axes(axes=""), list(mod.DEFAULT_AXES))
        self.assertEqual(mod.parse_axes(), list(mod.DEFAULT_AXES))
        for bad in ([], (), ","):
            with self.assertRaises(ValueError):
                mod.parse_axes(axes=bad)

    def test_empty_axes_rejected_before_enabling(self):
        arm = self._arm()
        session = mod.ZeroingSession(arm=arm, options=self._options())
        session.open()
        with self.assertRaises(ValueError):
            session.auto_zero(axes=[])
        self.assertFalse(arm.enabled)
        self.assertEqual(arm.motor_zero_calls, [])
        session.close()

    def test_failed_axis_does_not_reuse_previous_code(self):
        arm = self._arm()
        session = mod.ZeroingSession(arm=arm, options=self._options())

        def fake_run(bus, axis, opts):
            if axis == 7:
                bus.last_axis_event = mod.ZeroingEvent(
                    kind="axis_done", axis=7, code="ok", q=0.0)
                return 0
            raise RuntimeError("boom")

        session.open()
        with mock.patch.object(session_mod, "run_axis", fake_run):
            results = session.auto_zero(axes=[7, 6])
        self.assertEqual([r.status for r in results], ["written", "failed"])
        self.assertEqual(results[1].code, "error")
        self.assertEqual(results[1].detail, "boom")
        session.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
