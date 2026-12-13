"""速度安全层。

夹在导航栈与底盘之间，对每一条速度指令做三件事：限幅、加速度约束、超时看门狗。
不依赖 ROS，可直接单元测试。

行为约定
--------
- 限幅：按 max(|v|/vmax, |w|/wmax) 同比例缩放线速度与角速度，保持 (v, w) 比例，
  使规划出的弧线可以复现。
- 加速度：平移与偏航分别受 max_linear_accel / max_angular_accel 约束，输出每个
  控制周期最多变化 accel * dt。
- 超时：超过 timeout 没有新指令时把目标设为 0，由加速度斜坡减到停，减速度不超过
  max_linear_accel。
- 积分步长：dt 上限为 max_dt，系统挂起后恢复不会产生速度跳变。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class Limits:
    """安全层参数。全部为正的有限数。"""

    max_linear: float = 0.30      # m/s
    max_angular: float = 0.50     # rad/s
    max_linear_accel: float = 0.50  # m/s^2
    max_angular_accel: float = 1.00  # rad/s^2
    timeout: float = 0.25         # s，超过此时长没有新指令即开始减速
    max_dt: float = 0.10          # s，单步积分上限
    snap_epsilon: float = 0.005   # 小于该值的残余速度直接吸附到 0

    def __post_init__(self) -> None:
        for name in (
            "max_linear",
            "max_angular",
            "max_linear_accel",
            "max_angular_accel",
            "timeout",
            "max_dt",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} 必须是正的有限数，收到 {value}")
        if not math.isfinite(self.snap_epsilon) or self.snap_epsilon < 0.0:
            raise ValueError("snap_epsilon 必须是非负有限数")


class VelocityGuard:
    """把任意速度指令收敛成底盘可安全执行的速度。"""

    def __init__(self, limits: Limits = Limits()) -> None:
        self.limits = limits
        self.target: Tuple[float, float] = (0.0, 0.0)
        self.output: Tuple[float, float] = (0.0, 0.0)
        self.last_command_time: Optional[float] = None
        self.last_update_time: Optional[float] = None
        self.faulted: bool = False
        self.fault_reason: str = ""

    # ------------------------------------------------------------------
    def reset(self) -> None:
        """清空目标与输出。调用后必须重新收到指令才会再动。"""
        self.target = (0.0, 0.0)
        self.output = (0.0, 0.0)
        self.last_command_time = None
        self.last_update_time = None
        self.faulted = False
        self.fault_reason = ""

    def command(self, linear: float, angular: float, now: float) -> None:
        """接收一条新指令。非有限值会置故障并抛 ValueError。"""
        if not (math.isfinite(linear) and math.isfinite(angular) and math.isfinite(now)):
            self.faulted = True
            self.fault_reason = "速度指令含非有限值"
            self.target = (0.0, 0.0)
            self.last_command_time = None
            raise ValueError("速度指令含非有限值")

        self.target = self._limit(linear, angular)
        self.last_command_time = now
        self.faulted = False
        self.fault_reason = ""

    def _limit(self, linear: float, angular: float) -> Tuple[float, float]:
        limits = self.limits
        # 取两者中更"超限"的那一项作为统一缩放因子，保持 (v, w) 比例不变
        scale = max(
            abs(linear) / limits.max_linear,
            abs(angular) / limits.max_angular,
            1.0,
        )
        return (linear / scale, angular / scale)

    def update(self, now: float) -> Tuple[float, float]:
        """按加速度上限推进一步，返回本次应下发的 (linear, angular)。"""
        if not math.isfinite(now):
            self.faulted = True
            self.fault_reason = "时钟值非有限"
            self.output = (0.0, 0.0)
            return self.output

        if self.last_update_time is None:
            dt = 0.0
        else:
            dt = now - self.last_update_time
        self.last_update_time = now

        if dt < 0.0:
            # 时钟回跳，本周期不推进，避免出现负步长
            dt = 0.0
        dt = min(dt, self.limits.max_dt)

        if self.is_stale(now) or self.faulted:
            goal = (0.0, 0.0)
        else:
            goal = self.target

        max_dv = self.limits.max_linear_accel * dt
        max_dw = self.limits.max_angular_accel * dt

        out_v = _approach(self.output[0], goal[0], max_dv)
        out_w = _approach(self.output[1], goal[1], max_dw)

        if goal == (0.0, 0.0):
            if abs(out_v) < self.limits.snap_epsilon:
                out_v = 0.0
            if abs(out_w) < self.limits.snap_epsilon:
                out_w = 0.0

        self.output = (out_v, out_w)
        return self.output

    def is_stale(self, now: float) -> bool:
        """距上一条指令是否已超过超时阈值。"""
        if self.last_command_time is None:
            return True
        return (now - self.last_command_time) > self.limits.timeout

    @property
    def is_stopped(self) -> bool:
        return self.output == (0.0, 0.0)


def _approach(current: float, goal: float, max_delta: float) -> float:
    """向 goal 靠近，单步变化量不超过 max_delta。"""
    delta = goal - current
    if delta > max_delta:
        return current + max_delta
    if delta < -max_delta:
        return current - max_delta
    return goal
