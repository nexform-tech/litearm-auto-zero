"""底层固件适配（litearm_auto_zero）离线回归测试。"""
from __future__ import annotations

import math
import sys
import time
import types
import unittest
from pathlib import Path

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


def wait_until(pred, timeout=2.0, step=0.005):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if pred():
            return True
        time.sleep(step)
    return bool(pred())


class FirmwareTransportTests(unittest.TestCase):
    def setUp(self):
        fake_litearm.FakeArm.instances.clear()
        self._orig = {
            "STALL_TIME": motion.STALL_TIME,
            "SEEK_LEAD": motion.SEEK_LEAD,
            "MOVE_EPS": motion.MOVE_EPS,
        }

    def tearDown(self):
        motion.STALL_TIME = self._orig["STALL_TIME"]
        motion.SEEK_LEAD = self._orig["SEEK_LEAD"]
        motion.MOVE_EPS = self._orig["MOVE_EPS"]

    def _open(self):
        link = mod.FirmwareLink("fake")
        link.open()
        return link

    def _make_bus(self, link, hz=100.0):
        ids = [1, 2, 3, 4, 5, 6, 7]
        bus = mod.ArmBus(link, ids, dict(mod.DEFAULT_MODELS), hz)
        bus.poll(0)
        return bus

    # 1. 连接/放宽/关闭恢复，且绝不调 save_params
    def test_open_widens_and_close_restores(self):
        link = self._open()
        arm = link.arm
        self.assertEqual(link.version, "Litearm1.14.3-7J")
        for idx in range(7):
            self.assertLessEqual(arm.params.q_min[idx], -12.0)
            self.assertGreaterEqual(arm.params.q_max[idx], 12.0)
        self.assertGreaterEqual(len(arm.params.set_calls), 7)
        self.assertEqual(arm.save_params_calls, 0)
        link.close()
        self.assertTrue(arm.closed)
        self.assertEqual(arm.save_params_calls, 0)
        # 关闭时恢复原限位
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)
        self.assertAlmostEqual(arm.params.q_min[0], -2.827, places=3)

    # 2. 旧固件 0x23 不放宽 → open 必须失败并关闭链路
    def test_open_fails_when_widen_not_supported(self):
        orig_init = fake_litearm.FakeArm.__init__

        def patched_init(self, *a, **kw):
            orig_init(self, *a, **kw)
            self.params.allow_widen = False

        fake_litearm.FakeArm.__init__ = patched_init
        try:
            link = mod.FirmwareLink("fake")
            with self.assertRaises(RuntimeError):
                link.open()
            self.assertTrue(link.closed)
            self.assertIsNone(link.arm)
            arm = fake_litearm.FakeArm.instances[-1]
            self.assertTrue(arm.closed)
            self.assertEqual(arm.save_params_calls, 0)
        finally:
            fake_litearm.FakeArm.__init__ = orig_init

    # 3. read_states 结构与字段映射
    def test_read_states_maps_state(self):
        link = self._open()
        arm = link.arm
        arm._state.joints[0].q = 0.25
        arm._state.joints[0].t_mos = 41.2
        arm._state.joints[0].t_coil = 39.6
        arm._state.joints[0].err = 1
        arm._state.joint_fault = 1 << 2
        arm._state.joints[2].err = 1
        st = mod.read_states(link, [1, 2, 3, 4, 5, 6, 7],
                             dict(mod.DEFAULT_MODELS), timeout=0.5, retries=2)
        self.assertEqual(set(st), {1, 2, 3, 4, 5, 6, 7})
        self.assertAlmostEqual(st[1]["q"], 0.25, places=6)
        self.assertEqual(st[1]["err"], 1)
        self.assertEqual(st[1]["t_mos"], 41)
        self.assertEqual(st[1]["t_coil"], 40)
        # read_states 保持旧语义：原始电机 err；固件 joint_fault 在运行期 ArmBus 里映射
        self.assertEqual(st[3]["err"], 1)
        bus = self._make_bus(link)
        bus.poll(0)
        self.assertEqual(bus.err[3], mod.ERR_FW_FAULT)
        link.close()

    # 4. send_mit 缓冲 → 后台线程发 MIT_ALL；目标轴用给定参数，其余用 HOLD_GAIN
    def test_send_mit_all_and_hold_except(self):
        link = self._open()
        bus = self._make_bus(link, hz=100.0)
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            self.assertTrue(bus.controlling)
            arm = link.arm
            arm.mit_cmds.clear()
            bus.send_hold(target_esc=7, q_target=0.5, kp=60.0, kd=2.5, tau=0.3)
            self.assertTrue(wait_until(lambda: len(arm.mit_cmds) >= 1))
            q, _dq, kp, kd, tau = arm.mit_cmds[-1]
            self.assertAlmostEqual(q[6], 0.5)
            self.assertAlmostEqual(kp[6], 60.0)
            self.assertAlmostEqual(kd[6], 2.5)
            self.assertAlmostEqual(tau[6], 0.3)
            self.assertAlmostEqual(kp[0], mod.HOLD_GAIN[1][0])
            self.assertAlmostEqual(kd[3], mod.HOLD_GAIN[4][1])
            self.assertAlmostEqual(q[0], bus.hold_targets[1])
        finally:
            link.close()

    # 5. 单轴逻辑失能=零力矩，其余保持；恢复后回到 HOLD_GAIN
    def test_disable_axis_soft_off_then_enable(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            arm = link.arm
            arm.mit_cmds.clear()
            bus.disable_axis(3)
            bus.poll(0)
            self.assertEqual(bus.err[3], 0)
            self.assertEqual(bus.err[1], 1)
            self.assertTrue(wait_until(
                lambda: len(arm.mit_cmds) >= 1
                and arm.mit_cmds[-1][2][2] == 0.0
                and arm.mit_cmds[-1][3][2] == 0.0
                and arm.mit_cmds[-1][4][2] == 0.0))
            q, _dq, kp, kd, tau = arm.mit_cmds[-1]
            self.assertAlmostEqual(kp[0], mod.HOLD_GAIN[1][0])
            # 恢复该轴保持
            bus.hold_targets[3] = bus.q[3]
            self.assertTrue(bus.enable_axis(3))
            bus.poll(0)
            self.assertEqual(bus.err[3], 1)
            self.assertTrue(wait_until(
                lambda: arm.mit_cmds[-1][2][2] == mod.HOLD_GAIN[3][0]))
        finally:
            link.close()

    # 6. 写零：必须整臂失能后调 0x0C；重新使能后交回控制
    def test_set_zero_disables_all_then_reenables(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            arm = link.arm
            bus.disable_axis(4)
            alive, ack = mod.set_zero_and_save(bus, 4, timeout=1.5)
            self.assertTrue(alive)
            self.assertTrue(ack)
            self.assertEqual(arm.motor_zero_calls, [[3]])
            self.assertFalse(arm.enabled)
            self.assertAlmostEqual(arm._state.joints[3].q, 0.0)
            bus.hold_targets[4] = 0.0
            self.assertTrue(bus.enable_axis(4))
            self.assertTrue(arm.enabled)
            self.assertEqual(bus.err[4], 1)
            # 其余轴保持目标仍是原锁定值
            self.assertAlmostEqual(bus.hold_targets[1], 0.0)
        finally:
            link.close()

    # 7. 注入已有 arm：打开/关闭不拥有连接，关闭后 arm 仍可用
    def test_injected_arm_is_not_closed(self):
        arm = fake_litearm.FakeArm()
        arm.connect()
        link = mod.FirmwareLink(arm=arm)
        link.open()
        self.assertEqual(link.version, "Litearm1.14.3-7J")
        self.assertFalse(arm.closed)
        link.close()
        self.assertFalse(arm.closed)
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)
        self.assertEqual(arm.save_params_calls, 0)

    # 7b. 注入 arm 的固件版本过低：放宽限位前失败，且不关闭 arm
    def test_injected_arm_rejects_old_firmware(self):
        arm = fake_litearm.FakeArm()
        arm.firmware = "Litearm1.14.1-7J"
        arm.fw_version = (1, 14, 1)
        arm.connect()
        link = mod.FirmwareLink(arm=arm)
        with self.assertRaises(mod.FirmwareTooOldError):
            link.open()
        self.assertFalse(arm.closed)
        self.assertEqual(arm.params.set_calls, [])

    # 8. 端到端 run_axis（J7）：seek→q_zero→0x0C→re-enable→q≈0
    def test_run_axis_end_to_end(self):
        motion.STALL_TIME = 0.05
        motion.SEEK_LEAD = 0.12
        motion.MOVE_EPS = 0.002
        link = self._open()
        bus = self._make_bus(link, hz=100.0)
        args = mod.ZeroingOptions(
            v_seek=20.0, settle_s=0.0, seek_only=False,
            seek_kp=None, tau_seek=None, backoff_deg=5.0)
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            arm = link.arm
            rc = mod.run_axis(bus, 7, args)
            self.assertEqual(rc, 0)
            self.assertEqual(arm.motor_zero_calls, [[6]])
            self.assertAlmostEqual(arm._state.joints[6].q, 0.0, places=6)
            self.assertTrue(arm.enabled)
            self.assertLessEqual(abs(bus.q[7]), mod.VERIFY_TOL)
            # 其余轴保持目标没有被改写
            self.assertAlmostEqual(bus.hold_targets[1], 0.0)
        finally:
            link.close()

    # 9. 故障映射：固件 joint_fault → err=0x7，能被 check_fresh 捕获
    def test_firmware_fault_maps_into_err(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            link.arm._state.joint_fault = 1 << 5
            bus.poll(0)
            self.assertEqual(bus.err[6], mod.ERR_FW_FAULT)
            with self.assertRaises(RuntimeError):
                bus.check_fresh()
        finally:
            link.close()

    # 10. 手动模式：单轴零力矩 + GUI 外汇总后重新使能
    def test_enable_axis_after_full_disable(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            bus.disable_axis(2)
            bus.disable_all()
            self.assertFalse(bus.controlling)
            bus.hold_targets[2] = bus.q[2]
            self.assertTrue(bus.enable_axis(2))
            self.assertTrue(bus.controlling)
        finally:
            link.close()

    # 11. clear_faults/auto_clear：固件 joint_fault 可被 0x13 清掉
    def test_auto_clear_clears_firmware_joint_fault(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            arm = link.arm
            arm._state.joint_fault = 1 << 2
            bus.poll(0)
            self.assertEqual(bus.err[3], mod.ERR_FW_FAULT)
            states = mod.read_states(link, bus.ids, bus.models, retries=1)
            bad = mod.auto_clear_before_safety(bus, states, bus.ids)
            self.assertEqual(bad, [])
            self.assertEqual(arm.clear_calls, 1)
            self.assertEqual(arm._state.joint_fault, 0)
            self.assertEqual(bus.err[3], 0)
        finally:
            link.close()

    # 12. EMERGENCY 状态清错必须走 reset（0x13 不清 EMERGENCY 锁存）
    def test_clear_faults_resets_emergency(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            arm = link.arm
            arm._state.mode_name = "EMERGENCY"
            bus.poll(0)
            mod.clear_faults(bus, [1], retries=1)
            self.assertGreaterEqual(arm.reset_calls, 1)
            self.assertEqual(arm.clear_calls, 0)
        finally:
            link.close()

    # 13. handle_enabled_axes：已使能时 --yes 自动失能整臂
    def test_handle_enabled_axes_disables(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            arm = link.arm
            arm.enable()
            arm._state.enabled = True
            bus.poll(0)
            ok, changed = mod.handle_enabled_axes(bus, yes=True)
            self.assertTrue(ok)
            self.assertTrue(changed)
            self.assertFalse(arm.enabled)
            self.assertEqual(bus.err[1], 0)
        finally:
            link.close()

    # 14. 0x0C 被固件拒绝：返回 (False, False) 且控制态收干净
    def test_motor_zero_rejected_cleans_state(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            arm = link.arm
            def reject(axes=None, timeout=5.0):
                raise fake_litearm.FakeRejected(0x0C, 0x05, "0xAA timeout")
            arm.motor_zero = reject
            bus.disable_axis(4)
            alive, ack = mod.set_zero_and_save(bus, 4, timeout=0.5)
            self.assertFalse(alive)
            self.assertFalse(ack)
            self.assertFalse(bus.controlling)
            self.assertFalse(arm.enabled)
        finally:
            link.close()

    # 15. 多轴自动标零：J7 后 J6，第二次写零前其他轴 hold_targets 不被破坏
    def test_run_axis_two_axes(self):
        motion.STALL_TIME = 0.04
        link = self._open()
        bus = self._make_bus(link, hz=100.0)
        args = mod.ZeroingOptions(
            v_seek=25.0, settle_s=0.0, seek_only=False,
            seek_kp=None, tau_seek=None, backoff_deg=5.0)
        try:
            bus.poll(0)
            bus.latch_hold()
            old_hold = dict(bus.hold_targets)
            self.assertTrue(bus.ensure_enabled())
            self.assertEqual(mod.run_axis(bus, 7, args), 0)
            self.assertEqual(mod.run_axis(bus, 6, args), 0)
            arm = link.arm
            self.assertEqual(arm.motor_zero_calls, [[6], [5]])
            self.assertAlmostEqual(arm._state.joints[6].q, 0.0)
            self.assertAlmostEqual(arm._state.joints[5].q, 0.0)
            for i in (1, 2, 3, 4, 5):
                self.assertAlmostEqual(bus.hold_targets[i], old_hold[i])
        finally:
            link.close()

    # 16. 已使能状态下 link.close 也应恢复软限位
    def test_close_restores_while_enabled(self):
        link = self._open()
        bus = self._make_bus(link)
        bus.poll(0)
        bus.latch_hold()
        self.assertTrue(bus.ensure_enabled())
        link.close()
        arm = fake_litearm.FakeArm.instances[-1]
        self.assertTrue(arm.closed)
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)
        self.assertEqual(arm.save_params_calls, 0)


    # 17. 手动调零全流程（仅依赖底层接口，其余轴保持）
    def test_manual_zero_axis_flow(self):
        link = self._open()
        bus = self._make_bus(link)
        class _UI:
            def wait_enter_holding(self, bus_, exclude, prompt):
                bus_.poll(0)
                return True
        bus.ui = _UI()
        args = mod.ZeroingOptions()
        try:
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            rc = mod.manual_zero_axis(bus, 4, args)
            self.assertEqual(rc, 0)
            arm = link.arm
            self.assertEqual(arm.motor_zero_calls, [[3]])
            self.assertFalse(arm.enabled)
            self.assertFalse(bus.controlling)
            self.assertAlmostEqual(arm._state.joints[3].q, 0.0)
        finally:
            link.close()

    # 17b. 手动等待结果区分取消与 EOF（GUI 取消不报 stdin 关闭）
    def test_manual_zero_cancel_is_not_reported_as_eof(self):
        for answer, expected in (("cancel", "已取消"), ("eof", "stdin 已关闭")):
            link = self._open()
            logs = []
            bus = mod.ArmBus(link, [1, 2, 3, 4, 5, 6, 7],
                             dict(mod.DEFAULT_MODELS), 50.0,
                             log=lambda text, level="INFO": logs.append(text))
            class _UI:
                def wait_enter_holding(self, bus_, exclude, prompt):
                    return answer
            bus.ui = _UI()
            try:
                bus.poll(0)
                bus.latch_hold()
                self.assertTrue(bus.ensure_enabled())
                rc = mod.manual_zero_axis(bus, 4, mod.ZeroingOptions())
                self.assertEqual(rc, 2)
                self.assertTrue(any(expected in t for t in logs), logs)
            finally:
                link.close()

    # 18. 关闭时某轴仍在原限位外：恢复失败只告警，不阻止 arm.close
    def test_close_restore_failure_is_nonfatal(self):
        link = self._open()
        arm = link.arm
        arm._state.joints[3].q = 1.0
        link.close()
        self.assertTrue(arm.closed)
        self.assertEqual(arm.save_params_calls, 0)

    # 19. 已使能且健康：ensure_enabled 直接接管，不重复 enable
    def test_ensure_enabled_takeover_does_not_reenable(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            arm = link.arm
            arm.enable()
            arm._state.enabled = True
            bus.poll(0)
            bus.latch_hold()
            n0 = arm.enable_calls
            self.assertTrue(bus.ensure_enabled())
            self.assertEqual(arm.enable_calls, n0)
            self.assertTrue(bus.controlling)
        finally:
            link.close()

    # 20. 已使能但带固件关节故障：先失能、清故障、再重新使能
    def test_ensure_enabled_recovers_latched_fault(self):
        link = self._open()
        bus = self._make_bus(link)
        try:
            arm = link.arm
            arm.enable()
            arm._state.enabled = True
            arm._state.joint_fault = 1 << 0
            bus.poll(0)
            bus.latch_hold()
            self.assertTrue(bus.ensure_enabled())
            self.assertTrue(arm.enabled)
            self.assertEqual(arm._state.joint_fault, 0)
            self.assertGreaterEqual(arm.disable_calls, 1)
            self.assertGreaterEqual(arm.enable_calls, 2)
            self.assertTrue(all(bus.err[i] == 1 for i in bus.ids))
        finally:
            link.close()

    # 21. 恢复写入失败：保留原值与待恢复记录，逐轴回读确认，下一轮放宽不丢原值
    def test_restore_failure_keeps_original_limits_and_pending_record(self):
        logs = []
        arm = fake_litearm.FakeArm()
        arm.connect()
        orig = (arm.params.q_min[1], arm.params.q_max[1])
        link = mod.FirmwareLink(
            arm=arm, log=lambda text, level="INFO": logs.append((text, level)))
        link.open()
        self.assertLess(arm.params.q_min[1], orig[0] - 1.0)  # J2 widened
        real_set = arm.params.set_joint_limits
        fail = {"on": True}

        def flaky_set(idx, q_min, q_max):
            # 只让 J2 的“恢复”写入失败：放宽调用 q_min = -1e6，恢复调用是原值
            if fail["on"] and idx == 1 and q_min > -100.0:
                raise IOError("serial write failed")
            return real_set(idx, q_min, q_max)

        arm.params.set_joint_limits = flaky_set
        self.assertEqual(link.restore_limits(), [2])
        self.assertEqual(link.pending_restore(), [2])
        self.assertEqual(link._orig_limits[1], orig)
        self.assertLess(arm.params.q_min[1], orig[0] - 1.0)  # still widened
        self.assertTrue(any("J2" in t and "恢复未确认" in t for t, _ in logs), logs)

        # 恢复写入成功但回读仍是放宽值 → 不算恢复成功
        fail["on"] = False
        real_get = arm.params.get_joint_param
        sticky = {"on": True}

        def stale_get(idx, timeout=1.0):
            msg = real_get(idx, timeout)
            if idx == 1 and sticky["on"]:
                msg.value.q_min = orig[0] - 9.0
                msg.value.q_max = orig[1] + 9.0
            return msg

        arm.params.get_joint_param = stale_get
        self.assertEqual(link.restore_limits(), [2])
        self.assertEqual(link.pending_restore(), [2])
        arm.params.get_joint_param = real_get
        sticky["on"] = False

        # 下一轮放宽不能把放宽值当原限位
        link._widen_limits()
        self.assertEqual(link._orig_limits[1], orig)

        # 重试恢复成功后清除记录并还原到最初原值
        self.assertEqual(link.restore_limits(), [])
        self.assertEqual(link.pending_restore(), [])
        self.assertAlmostEqual(arm.params.q_min[1], orig[0], places=4)
        self.assertAlmostEqual(arm.params.q_max[1], orig[1], places=4)
        self.assertAlmostEqual(arm.params.q_max[3], 0.0175, places=4)

        # 关闭时恢复仍失败：记录与原值不清空
        link._widen_limits()
        arm.params.set_joint_limits = flaky_set
        fail["on"] = True
        link.close()
        self.assertFalse(arm.closed)
        self.assertEqual(link.pending_restore(), [2])
        self.assertEqual(link._orig_limits[1], orig)

    # 22. 放宽写入成功但回读失败：该轴先纳入回滚范围，异常退出逐轴恢复并验证
    def test_widen_readback_failure_restores_axis(self):
        orig_init = fake_litearm.FakeArm.__init__
        seen = {}

        def patched_init(arm, *a, **kw):
            orig_init(arm, *a, **kw)
            real_get = arm.params.get_joint_param
            raised = {"done": False}

            def raising_get(idx, timeout=1.0):
                widened = any(
                    c[0] == 1 and c[1] < -100.0 for c in arm.params.set_calls)
                if idx == 1 and widened and not raised["done"]:
                    raised["done"] = True
                    raise IOError("serial read failed")
                return real_get(idx, timeout)

            arm.params.get_joint_param = raising_get
            seen["arm"] = arm

        fake_litearm.FakeArm.__init__ = patched_init
        try:
            link = mod.FirmwareLink("fake")
            with self.assertRaises(IOError):
                link.open()
            arm = seen["arm"]
            self.assertTrue(arm.closed)
            self.assertIsNone(link.arm)
            self.assertEqual(link.pending_restore(), [])
            self.assertAlmostEqual(arm.params.q_min[0], -2.827, places=3)
            self.assertAlmostEqual(arm.params.q_min[1], -1.745, places=3)
            self.assertAlmostEqual(arm.params.q_max[1], 1.745, places=3)
            self.assertEqual(arm.save_params_calls, 0)
        finally:
            fake_litearm.FakeArm.__init__ = orig_init

    # 23. 旧连接恢复未确认时再 open()：不连接新设备，也不把旧原值写给新设备
    def test_reopen_after_unconfirmed_restore_refuses_new_device(self):
        link = mod.FirmwareLink("fake")
        link.open()
        arm = link.arm
        real_set = arm.params.set_joint_limits

        def flaky_set(idx, q_min, q_max):
            if idx == 1 and q_min > -100.0:
                raise IOError("serial write failed")
            return real_set(idx, q_min, q_max)

        arm.params.set_joint_limits = flaky_set
        link.close()
        self.assertTrue(arm.closed)
        self.assertEqual(link.pending_restore(), [2])
        calls = len(arm.params.set_calls)
        self.assertEqual(link.restore_limits(), [2])
        self.assertEqual(len(arm.params.set_calls), calls)
        n = len(fake_litearm.FakeArm.instances)
        with self.assertRaises(mod.ZeroingError) as info:
            link.open()
        self.assertEqual(info.exception.code, "limits_restore_unconfirmed")
        self.assertEqual(len(fake_litearm.FakeArm.instances), n)
        self.assertEqual(link.pending_restore(), [2])

    # 24. 错轴/非有限值回读：原值无效在放宽前退出，恢复回读无效保留待恢复记录
    def test_invalid_limits_readback_is_rejected(self):
        arm = fake_litearm.FakeArm()
        arm.connect()
        real_get = arm.params.get_joint_param

        def shifted_get(idx, timeout=1.0):
            return real_get(0, timeout) if idx == 1 else real_get(idx, timeout)

        arm.params.get_joint_param = shifted_get
        link = mod.FirmwareLink(arm=arm)
        with self.assertRaises(RuntimeError):
            link.open()
        self.assertEqual(arm.params.set_calls, [])
        self.assertEqual(link.pending_restore(), [])

        arm2 = fake_litearm.FakeArm()
        arm2.connect()
        real_get2 = arm2.params.get_joint_param

        def nan_get(idx, timeout=1.0):
            msg = real_get2(idx, timeout)
            if idx == 1:
                msg.value.q_min = float("nan")
            return msg

        arm2.params.get_joint_param = nan_get
        link2 = mod.FirmwareLink(arm=arm2)
        with self.assertRaises(RuntimeError):
            link2.open()
        self.assertEqual(arm2.params.set_calls, [])

        arm3 = fake_litearm.FakeArm()
        arm3.connect()
        link3 = mod.FirmwareLink(arm=arm3)
        link3.open()
        real_get3 = arm3.params.get_joint_param

        def nan_restore_get(idx, timeout=1.0):
            msg = real_get3(idx, timeout)
            if idx == 1:
                msg.value.q_min = float("nan")
            return msg

        arm3.params.get_joint_param = nan_restore_get
        self.assertEqual(link3.restore_limits(), [2])
        self.assertEqual(link3.pending_restore(), [2])
        self.assertAlmostEqual(link3._orig_limits[1][0], -1.745, places=3)
        self.assertAlmostEqual(link3._orig_limits[1][1], 1.745, places=3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
