"""任务状态机与速度安全层的单元测试。

这些测试不需要 ROS 环境，直接 `python -m unittest discover -s test` 即可运行。
节点层的行为（动作调用、话题收发）不在这里覆盖。
"""

import os
import sys
import unittest
from math import hypot

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from inspection_core.guard import Limits, VelocityGuard  # noqa: E402
from inspection_core.mission import (  # noqa: E402
    CommandKind,
    MissionConfig,
    MissionController,
    State,
    Waypoint,
    parse_flat_waypoints,
)


def _mission(**overrides):
    config = MissionConfig(**overrides)
    waypoints = [Waypoint(1.0, 0.0, 0.0), Waypoint(2.0, 0.0, 0.0)]
    return MissionController(waypoints, dock=None, config=config)


class MissionStartStopTests(unittest.TestCase):
    def test_start_only_from_idle_or_done(self):
        m = _mission()
        self.assertEqual(m.state, State.IDLE)
        self.assertTrue(m.start(0.0))
        self.assertEqual(m.state, State.INSPECT)
        self.assertFalse(m.start(0.0))

    def test_stop_does_not_clear_fault(self):
        m = _mission()
        m.start(0.0)
        m.fault("测试故障")
        self.assertEqual(m.state, State.FAULT)
        m.stop()
        self.assertEqual(m.state, State.IDLE)

    def test_fault_requires_reset(self):
        m = _mission()
        m.start(0.0)
        m.fault("驱动器失联")
        self.assertFalse(m.start(0.0))
        self.assertTrue(m.reset())
        self.assertEqual(m.state, State.IDLE)
        self.assertEqual(m.fault_reason, "")
        self.assertFalse(m.reset())

    def test_stop_clears_pending_defects(self):
        m = _mission()
        m.start(0.0)
        m.report(5.0, 5.0, 0.9, "rust", 0.0)
        self.assertEqual(len(m.pending), 1)
        m.stop()
        self.assertEqual(len(m.pending), 0)


class MissionInspectTests(unittest.TestCase):
    def test_visits_waypoints_in_order(self):
        m = _mission()
        m.start(0.0)
        commands = m.pump(0.0)
        self.assertEqual(commands[0].kind, CommandKind.NAVIGATE)
        self.assertAlmostEqual(commands[0].x, 1.0)

        m.on_goal_succeeded(1.0)
        commands = m.pump(1.0)
        self.assertAlmostEqual(commands[0].x, 2.0)

        m.on_goal_succeeded(2.0)
        commands = m.pump(2.0)
        self.assertEqual(m.state, State.DONE)
        self.assertEqual(commands[0].kind, CommandKind.HOLD)

    def test_retries_then_faults(self):
        m = _mission(goal_retries=2)
        m.start(0.0)
        m.pump(0.0)

        m.on_goal_failed(1.0)
        self.assertEqual(m.state, State.INSPECT)
        m.pump(1.0)

        m.on_goal_failed(2.0)
        self.assertEqual(m.state, State.INSPECT)
        m.pump(2.0)

        m.on_goal_failed(3.0)
        self.assertEqual(m.state, State.FAULT)

    def test_return_to_dock_when_configured(self):
        m = MissionController(
            [Waypoint(1.0, 0.0)], dock=Waypoint(0.0, 0.0), config=MissionConfig()
        )
        m.start(0.0)
        m.pump(0.0)
        m.on_goal_succeeded(1.0)
        commands = m.pump(1.0)
        self.assertEqual(m.state, State.RETURN)
        self.assertEqual(commands[0].label, "dock")
        m.on_goal_succeeded(2.0)
        self.assertEqual(m.state, State.DONE)


class MissionDefectTests(unittest.TestCase):
    def test_low_confidence_rejected(self):
        m = _mission(min_confidence=0.6)
        m.start(0.0)
        self.assertFalse(m.report(1.0, 1.0, 0.4, "rust", 0.0))
        self.assertEqual(len(m.pending), 0)

    def test_non_finite_position_rejected(self):
        m = _mission()
        m.start(0.0)
        self.assertFalse(m.report(float("nan"), 1.0, 0.9, "rust", 0.0))

    def test_dedup_within_radius(self):
        m = _mission(dedup_radius=0.5)
        m.start(0.0)
        self.assertTrue(m.report(1.0, 1.0, 0.9, "rust", 0.0))
        self.assertFalse(m.report(1.2, 1.0, 0.9, "rust", 0.1))
        self.assertTrue(m.report(2.0, 1.0, 0.9, "rust", 0.2))
        self.assertEqual(len(m.pending), 2)
        self.assertEqual(m.total_defects, 2)

    def test_queue_capacity_is_bounded(self):
        m = _mission(max_defects=2, dedup_radius=0.1)
        m.start(0.0)
        self.assertTrue(m.report(0.0, 0.0, 0.9, "rust", 0.0))
        self.assertTrue(m.report(1.0, 0.0, 0.9, "rust", 0.0))
        self.assertFalse(m.report(2.0, 0.0, 0.9, "rust", 0.0))

    def test_defect_interrupts_navigation(self):
        m = _mission()
        m.start(0.0)
        m.pump(0.0)
        self.assertTrue(m.nav_active)

        m.report(5.0, 5.0, 0.9, "rust", 0.5)
        commands = m.pump(0.5)

        kinds = [c.kind for c in commands]
        self.assertIn(CommandKind.CANCEL, kinds)
        self.assertEqual(m.state, State.REVISIT)
        navigate = [c for c in commands if c.kind is CommandKind.NAVIGATE][0]
        self.assertAlmostEqual(navigate.x, 5.0)

    def test_revisit_dwell_then_resume_same_waypoint(self):
        m = _mission(revisit_dwell=2.0)
        m.start(0.0)
        m.pump(0.0)
        m.report(5.0, 5.0, 0.9, "rust", 0.1)
        m.pump(0.1)
        self.assertEqual(m.state, State.REVISIT)

        # 到达缺陷点后进入停留
        m.on_goal_succeeded(10.0)
        self.assertEqual(m.pump(10.0), [])
        self.assertEqual(m.state, State.REVISIT)

        # 停留结束，回到巡检且航点序号不变（被打断的 0 号点还没走完）
        commands = m.pump(12.5)
        self.assertEqual(m.state, State.INSPECT)
        self.assertEqual(m.index, 0)
        self.assertAlmostEqual(commands[0].x, 1.0)
        self.assertEqual(len(m.revisited), 1)

    def test_revisit_timeout_abandons_and_resumes(self):
        m = _mission(revisit_timeout=5.0)
        m.start(0.0)
        m.pump(0.0)
        m.report(5.0, 5.0, 0.9, "rust", 0.0)
        m.pump(0.0)
        self.assertEqual(m.state, State.REVISIT)

        commands = m.pump(100.0)
        self.assertEqual(m.state, State.INSPECT)
        self.assertEqual(len(m.revisited), 0)
        self.assertEqual(len(m.pending), 0)
        self.assertEqual(commands[0].kind, CommandKind.NAVIGATE)

    def test_revisit_nav_failure_abandons_defect(self):
        m = _mission()
        m.start(0.0)
        m.pump(0.0)
        m.report(5.0, 5.0, 0.9, "rust", 0.0)
        m.pump(0.0)
        m.on_goal_failed(1.0)
        self.assertEqual(m.state, State.INSPECT)
        self.assertIsNone(m.active)
        self.assertEqual(len(m.pending), 0)

    def test_auto_revisit_disabled_keeps_queue(self):
        m = _mission(auto_revisit=False)
        m.start(0.0)
        m.pump(0.0)
        m.report(5.0, 5.0, 0.9, "rust", 0.0)
        commands = m.pump(0.0)
        self.assertEqual(m.state, State.INSPECT)
        self.assertEqual(len(m.pending), 1)
        self.assertEqual(commands, [])

    def test_defect_ignored_when_idle(self):
        m = _mission()
        self.assertFalse(m.report(1.0, 1.0, 0.9, "rust", 0.0))


class WaypointParsingTests(unittest.TestCase):
    def test_flat_parsing(self):
        points = parse_flat_waypoints([1.0, 2.0, 0.5, 3.0, 4.0, -0.5])
        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(points[1].yaw, -0.5)

    def test_bad_length_rejected(self):
        with self.assertRaises(ValueError):
            parse_flat_waypoints([1.0, 2.0])

    def test_empty_rejected(self):
        with self.assertRaises(ValueError):
            parse_flat_waypoints([])


class GuardLimitTests(unittest.TestCase):
    def test_linear_clamped(self):
        g = VelocityGuard(Limits(max_linear=0.3, max_angular=1.0))
        g.command(1.0, 0.0, 0.0)
        self.assertAlmostEqual(g.target[0], 0.3)

    def test_joint_scaling_preserves_ratio(self):
        g = VelocityGuard(Limits(max_linear=0.3, max_angular=0.5))
        g.command(0.6, 1.0, 0.0)
        # 角速度超限 2 倍，线速度同比例缩放，比例保持不变
        self.assertAlmostEqual(g.target[0], 0.3)
        self.assertAlmostEqual(g.target[1], 0.5)
        self.assertAlmostEqual(g.target[0] / g.target[1], 0.6 / 1.0)

    def test_limits_validate_input(self):
        with self.assertRaises(ValueError):
            Limits(max_linear=-1.0)
        with self.assertRaises(ValueError):
            Limits(timeout=float("nan"))


class GuardRampTests(unittest.TestCase):
    def test_accelerates_within_limit(self):
        g = VelocityGuard(Limits(max_linear_accel=0.5, max_dt=0.1))
        g.command(0.3, 0.0, 0.0)
        v, _ = g.update(0.0)
        self.assertAlmostEqual(v, 0.0)

        previous = 0.0
        for step in range(1, 60):
            now = step * 0.02
            g.command(0.3, 0.0, now)
            v, _ = g.update(now)
            self.assertLessEqual(abs(v - previous), 0.5 * 0.02 + 1e-9)
            previous = v
        self.assertLessEqual(abs(v - 0.3), 1e-6)

    def test_timeout_ramps_down_instead_of_snapping(self):
        g = VelocityGuard(Limits(max_linear=0.3, max_linear_accel=0.5, timeout=0.25))
        g.command(0.3, 0.0, 0.0)
        # 先加速到目标
        now = 0.0
        for _ in range(60):
            now += 0.02
            g.command(0.3, 0.0, now)
            v, _ = g.update(now)
        self.assertAlmostEqual(v, 0.3, places=3)

        # 停止发指令，越过超时后逐周期减速至零
        now += 0.3
        v_after_timeout, _ = g.update(now)
        self.assertGreater(v_after_timeout, 0.0)
        self.assertLess(v_after_timeout, 0.3)

        for _ in range(200):
            now += 0.02
            v, _ = g.update(now)
        self.assertEqual(v, 0.0)

    def test_dt_is_clamped(self):
        g = VelocityGuard(Limits(max_linear=1.0, max_linear_accel=0.5, max_dt=0.1))
        g.command(1.0, 0.0, 0.0)
        g.update(0.0)
        # 系统挂起一秒后恢复，单步增量仍受 max_dt 约束
        v, _ = g.update(1.0)
        self.assertLessEqual(v, 0.5 * 0.1 + 1e-9)

    def test_clock_jump_backwards_does_not_move(self):
        g = VelocityGuard(Limits(max_linear=0.3, max_linear_accel=10.0))
        g.command(0.3, 0.0, 10.0)
        g.update(10.0)
        v, _ = g.update(5.0)
        self.assertEqual(v, 0.0)

    def test_non_finite_command_faults(self):
        g = VelocityGuard()
        with self.assertRaises(ValueError):
            g.command(float("inf"), 0.0, 0.0)
        self.assertTrue(g.faulted)
        v, w = g.update(0.0)
        self.assertEqual((v, w), (0.0, 0.0))

    def test_reset_requires_new_command(self):
        g = VelocityGuard()
        g.command(0.3, 0.0, 0.0)
        for step in range(1, 40):
            g.update(step * 0.02)
        g.reset()
        v, _ = g.update(1.0)
        self.assertEqual(v, 0.0)
        self.assertFalse(g.faulted)

    def test_output_never_exceeds_limits(self):
        g = VelocityGuard(Limits(max_linear=0.3, max_angular=0.5))
        now = 0.0
        for _ in range(200):
            now += 0.02
            g.command(0.9, 1.5, now)
            v, w = g.update(now)
            self.assertLessEqual(hypot(v, 0.0), 0.3 + 1e-6)
            self.assertLessEqual(abs(w), 0.5 + 1e-6)


if __name__ == "__main__":
    unittest.main(verbosity=2)
