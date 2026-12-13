"""巡检任务状态机。

不依赖 rclpy，所有输入输出都是普通 Python 类型，可脱离 ROS 单独运行单元测试。
节点层（mission_node.py）负责把 ROS 消息翻译成这里的调用，再把返回的 Command
翻译成导航动作。

设计约定
--------
1. 状态迁移集中在一处。pump() 是唯一推进状态的方法，返回"接下来该做什么"的
   命令列表，节点层不需要判断该发哪个目标点。
2. 缺陷按位置去重后进入队列，同一位置在 dedup_radius 内只记一次。
3. 复查有超时，到点放弃该缺陷并回到巡检。
4. 复查结束后从被中断的航点继续。
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, List, Optional, Sequence


class State(str, Enum):
    """任务所处阶段。值同时用于话题上报，改动会破坏外部订阅方。"""

    IDLE = "IDLE"
    INSPECT = "INSPECT"
    REVISIT = "REVISIT"
    RETURN = "RETURN"
    FAULT = "FAULT"
    DONE = "DONE"


class CommandKind(str, Enum):
    """pump() 返回的动作类型。"""

    NAVIGATE = "navigate"
    CANCEL = "cancel"
    HOLD = "hold"


@dataclass(frozen=True)
class Command:
    """一条待执行的指令。NAVIGATE 用 x/y/yaw，其余类型忽略这些字段。"""

    kind: CommandKind
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    label: str = ""


@dataclass(frozen=True)
class Waypoint:
    """巡检航点，地图坐标系。"""

    x: float
    y: float
    yaw: float = 0.0


@dataclass
class Defect:
    """一条待复查的缺陷记录。"""

    x: float
    y: float
    confidence: float
    label: str
    stamp: float
    attempts: int = 0


@dataclass(frozen=True)
class MissionConfig:
    """任务参数。全部带默认值，便于测试时只覆盖关心的字段。"""

    # 两点距离小于该值视为同一缺陷（米）
    dedup_radius: float = 0.6
    # 低于该置信度的上报直接丢弃
    min_confidence: float = 0.5
    # 队列容量上限，防止视觉故障时无限增长
    max_defects: int = 32
    # 到达缺陷点后原地停留的观察时间（秒）
    revisit_dwell: float = 4.0
    # 单次复查的总超时（秒），超时即放弃
    revisit_timeout: float = 90.0
    # 单个航点导航失败后的重试次数，超过则进入 FAULT
    goal_retries: int = 2
    # 是否自动复查；关闭后只记录不返回
    auto_revisit: bool = True
    # 收到缺陷时是否立即中断当前导航去复查
    interrupt_on_defect: bool = True

    def __post_init__(self) -> None:
        numeric = {
            "dedup_radius": self.dedup_radius,
            "min_confidence": self.min_confidence,
            "revisit_dwell": self.revisit_dwell,
            "revisit_timeout": self.revisit_timeout,
        }
        for name, value in numeric.items():
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} 必须是非负有限数，收到 {value}")
        if self.max_defects <= 0:
            raise ValueError("max_defects 必须为正整数")
        if self.goal_retries < 0:
            raise ValueError("goal_retries 不能为负")
        if not 0.0 <= self.min_confidence <= 1.0:
            raise ValueError("min_confidence 必须落在 0.0 ~ 1.0")


@dataclass
class Snapshot:
    """供状态话题发布的只读快照。"""

    state: State
    waypoint_index: int
    waypoint_total: int
    pending_defects: int
    revisited_defects: int
    total_defects: int
    fault_reason: str


class MissionController:
    """巡检任务状态机。所有时间参数均为同一时钟下的秒值。"""

    def __init__(
        self,
        waypoints: Sequence[Waypoint],
        dock: Optional[Waypoint] = None,
        config: MissionConfig = MissionConfig(),
    ) -> None:
        if not waypoints:
            raise ValueError("至少需要一个巡检航点")
        for index, wp in enumerate(waypoints):
            if not (math.isfinite(wp.x) and math.isfinite(wp.y) and math.isfinite(wp.yaw)):
                raise ValueError(f"航点 {index} 含非有限值")

        self.waypoints: List[Waypoint] = list(waypoints)
        self.dock = dock
        self.config = config

        self.state: State = State.IDLE
        self.index: int = 0
        self.pending: Deque[Defect] = deque()
        self.active: Optional[Defect] = None
        self.revisited: List[Defect] = []
        self.fault_reason: str = ""
        self.total_defects: int = 0

        self._nav_active: bool = False
        self._dwell_until: float = 0.0
        self._dwelling: bool = False
        self._revisit_deadline: float = 0.0
        self._retries: int = 0

    # ------------------------------------------------------------------
    # 外部命令
    # ------------------------------------------------------------------
    def start(self, now: float) -> bool:
        """从 IDLE 或 DONE 进入巡检。其他状态返回 False，不改变当前状态。"""
        if self.state not in (State.IDLE, State.DONE):
            return False
        self.state = State.INSPECT
        self.index = 0
        self.pending.clear()
        self.active = None
        self.revisited.clear()
        self.fault_reason = ""
        self.total_defects = 0
        self._nav_active = False
        self._dwelling = False
        self._retries = 0
        return True

    def stop(self) -> bool:
        """任何状态都可以停机，回到 IDLE。

        停机等于放弃本轮未完成的复查：待复查队列与当前复查目标清空。
        已完成复查的记录与累计计数保留，供停机后生成报告使用，
        下一次 start() 才会重置。
        """
        self.state = State.IDLE
        self._nav_active = False
        self._dwelling = False
        self.active = None
        self.pending.clear()
        return True

    def fault(self, reason: str = "") -> None:
        """进入故障态。故障只能通过 reset() 退出，stop() 不解除故障。"""
        self.state = State.FAULT
        self.fault_reason = reason
        self._nav_active = False
        self._dwelling = False

    def reset(self) -> bool:
        """从 FAULT 复位到 IDLE。非故障态返回 False。"""
        if self.state is not State.FAULT:
            return False
        self.state = State.IDLE
        self.fault_reason = ""
        self.pending.clear()
        self.active = None
        self._nav_active = False
        self._dwelling = False
        self._retries = 0
        return True

    # ------------------------------------------------------------------
    # 缺陷上报
    # ------------------------------------------------------------------
    def report(self, x: float, y: float, confidence: float, label: str, now: float) -> bool:
        """登记一条缺陷。入队返回 True，被过滤返回 False。"""
        if not math.isfinite(confidence) or confidence < self.config.min_confidence:
            return False
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(now)):
            return False
        if self.state in (State.FAULT, State.IDLE):
            return False

        candidates = list(self.pending)
        if self.active is not None:
            candidates.append(self.active)
        candidates.extend(self.revisited)

        for known in candidates:
            if math.hypot(known.x - x, known.y - y) <= self.config.dedup_radius:
                return False

        if len(self.pending) >= self.config.max_defects:
            return False

        self.pending.append(Defect(x=x, y=y, confidence=confidence, label=label, stamp=now))
        self.total_defects += 1
        return True

    # ------------------------------------------------------------------
    # 导航结果回调
    # ------------------------------------------------------------------
    def on_goal_succeeded(self, now: float) -> None:
        self._nav_active = False
        self._retries = 0

        if self.state is State.INSPECT:
            self.index += 1
            # 到达航点后若队列非空，先处理完再继续
            if self.config.auto_revisit and self.pending:
                self._enter_revisit(now)
        elif self.state is State.REVISIT:
            if self.active is not None and not self._dwelling:
                self._dwell_until = now + self.config.revisit_dwell
                self._dwelling = True
        elif self.state is State.RETURN:
            self.state = State.DONE

    def on_goal_failed(self, now: float, reason: str = "") -> None:
        """导航失败或被取消。巡检点重试有限次，复查点直接放弃。"""
        self._nav_active = False
        self._dwelling = False

        if self.state is State.INSPECT:
            self._retries += 1
            if self._retries > self.config.goal_retries:
                self.fault(f"航点 {self.index} 连续 {self._retries} 次导航失败{reason}")
        elif self.state is State.REVISIT:
            self._abandon_active()
            self.state = State.INSPECT
        elif self.state is State.RETURN:
            # 回充失败不阻塞任务完成
            self.state = State.DONE

    # ------------------------------------------------------------------
    # 主推进
    # ------------------------------------------------------------------
    def pump(self, now: float) -> List[Command]:
        """推进状态并返回待执行命令。无动作时返回空列表。"""
        if self.state in (State.IDLE, State.FAULT, State.DONE):
            return [Command(CommandKind.HOLD)]

        if self.state is State.INSPECT:
            return self._pump_inspect(now)
        if self.state is State.REVISIT:
            return self._pump_revisit(now)
        if self.state is State.RETURN:
            return self._pump_return(now)
        return []

    def _pump_inspect(self, now: float) -> List[Command]:
        # 有缺陷待复查时优先处理
        if self.config.auto_revisit and self.pending:
            if self.config.interrupt_on_defect:
                interrupted = self._nav_active
                self._nav_active = False
                self._enter_revisit(now)
                commands = self.pump(now)
                return ([Command(CommandKind.CANCEL)] if interrupted else []) + commands
            if not self._nav_active:
                self._enter_revisit(now)
                return self.pump(now)

        if self._nav_active:
            return []

        if self.index >= len(self.waypoints):
            if self.dock is not None:
                self.state = State.RETURN
                return self.pump(now)
            self.state = State.DONE
            return [Command(CommandKind.HOLD)]

        wp = self.waypoints[self.index]
        self._nav_active = True
        return [Command(CommandKind.NAVIGATE, wp.x, wp.y, wp.yaw, label=f"inspect-{self.index}")]

    def _pump_revisit(self, now: float) -> List[Command]:
        if self.active is None:
            self._enter_revisit(now)
            if self.active is None:
                self.state = State.INSPECT
                return self.pump(now)

        if now > self._revisit_deadline:
            self._abandon_active()
            self.state = State.INSPECT
            return self.pump(now)

        if self._dwelling:
            if now < self._dwell_until:
                return []
            self._finish_active()
            self.state = State.INSPECT
            return self.pump(now)

        if self._nav_active:
            return []

        defect = self.active
        self._nav_active = True
        return [Command(CommandKind.NAVIGATE, defect.x, defect.y, 0.0, label="revisit")]

    def _pump_return(self, now: float) -> List[Command]:
        if self.dock is None:
            self.state = State.DONE
            return [Command(CommandKind.HOLD)]
        if self._nav_active:
            return []
        self._nav_active = True
        return [Command(CommandKind.NAVIGATE, self.dock.x, self.dock.y, self.dock.yaw, label="dock")]

    # ------------------------------------------------------------------
    # 内部辅助
    # ------------------------------------------------------------------
    def _enter_revisit(self, now: float) -> None:
        if self.active is not None:
            return
        if not self.pending:
            return
        self.active = self.pending.popleft()
        self.state = State.REVISIT
        self._dwelling = False
        self._dwell_until = 0.0
        self._revisit_deadline = now + self.config.revisit_timeout
        self._nav_active = False

    def _finish_active(self) -> None:
        if self.active is not None:
            self.active.attempts += 1
            self.revisited.append(self.active)
        self.active = None
        self._dwelling = False

    def _abandon_active(self) -> None:
        if self.active is not None:
            self.active.attempts += 1
        self.active = None
        self._dwelling = False
        self._nav_active = False

    # ------------------------------------------------------------------
    def snapshot(self) -> Snapshot:
        return Snapshot(
            state=self.state,
            waypoint_index=min(self.index, len(self.waypoints)),
            waypoint_total=len(self.waypoints),
            pending_defects=len(self.pending),
            revisited_defects=len(self.revisited),
            total_defects=self.total_defects,
            fault_reason=self.fault_reason,
        )

    @property
    def nav_active(self) -> bool:
        return self._nav_active


def parse_flat_waypoints(flat: Sequence[float]) -> List[Waypoint]:
    """把 [x1,y1,yaw1, x2,y2,yaw2, ...] 展开成航点列表。"""
    if not flat:
        raise ValueError("航点数组为空")
    if len(flat) % 3 != 0:
        raise ValueError(f"航点数组长度 {len(flat)} 不是 3 的整数倍")
    return [Waypoint(flat[i], flat[i + 1], flat[i + 2]) for i in range(0, len(flat), 3)]
