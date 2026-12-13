"""巡检任务节点。

把 MissionController 状态机接到 ROS 2 上：消费视觉缺陷事件，驱动 Nav2 的
NavigateToPose 动作，发布任务状态。状态机本身在 mission.py 里，本文件只做翻译。

导航链路
--------
    mission_node --navigate_to_pose--> Nav2 controller_server --/cmd_vel-->
    guard_node --/cmd_vel_safe--> 底盘

任务节点不直接发速度指令，只在 HOLD 状态主动下发零速兜底。
"""

from __future__ import annotations

import json
import math
import threading
from typing import List, Optional

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from inspection_msgs.msg import Defect as DefectMsg
from inspection_msgs.msg import MissionStatus
from inspection_msgs.srv import StartMission

from inspection_core.mission import (
    Command,
    CommandKind,
    MissionConfig,
    MissionController,
    State,
    Waypoint,
    parse_flat_waypoints,
)


class MissionNode(Node):
    """巡检任务协调节点。"""

    def __init__(self) -> None:
        super().__init__("mission_node")

        self._declare_parameters()
        self._lock = threading.RLock()

        self._fsm = MissionController(
            waypoints=parse_flat_waypoints(self._param("waypoints")),
            dock=self._dock(),
            config=self._config(),
        )

        self._group = ReentrantCallbackGroup()
        self._goal_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose", callback_group=self._group
        )
        self._goal_seq = 0
        self._current_goal_id = 0
        self._goal_handle = None
        self._nav_ready = False
        self._last_hold_publish = 0.0

        self._vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self._status_pub = self.create_publisher(MissionStatus, "inspection/status", 10)
        self._state_pub = self.create_publisher(String, "inspection/state", 10)

        self.create_subscription(
            DefectMsg, "defects", self._on_defect, 10, callback_group=self._group
        )
        self.create_service(
            StartMission, "inspection/start", self._on_start, callback_group=self._group
        )
        self.create_service(
            StartMission, "inspection/stop", self._on_stop, callback_group=self._group
        )
        self.create_service(
            StartMission, "inspection/reset", self._on_reset, callback_group=self._group
        )

        rate = float(self.get_parameter("status_rate").value)
        self.create_timer(1.0 / rate, self._on_timer, callback_group=self._group)

        self.get_logger().info(
            f"任务节点就绪：{len(self._fsm.waypoints)} 个航点，"
            f"自动复查={'开' if self._fsm.config.auto_revisit else '关'}"
        )

    # ------------------------------------------------------------------
    # 参数
    # ------------------------------------------------------------------
    def _declare_parameters(self) -> None:
        self.declare_parameter("waypoints", [0.0, 0.0, 0.0])
        self.declare_parameter("dock", [])
        self.declare_parameter("dedup_radius", 0.6)
        self.declare_parameter("min_confidence", 0.5)
        self.declare_parameter("max_defects", 32)
        self.declare_parameter("revisit_dwell", 4.0)
        self.declare_parameter("revisit_timeout", 90.0)
        self.declare_parameter("goal_retries", 2)
        self.declare_parameter("auto_revisit", True)
        self.declare_parameter("interrupt_on_defect", True)
        self.declare_parameter("status_rate", 5.0)
        self.declare_parameter("map_frame", "map")

    def _param(self, name: str):
        return self.get_parameter(name).value

    def _dock(self) -> Optional[Waypoint]:
        raw = list(self._param("dock") or [])
        if not raw:
            return None
        if len(raw) != 3:
            raise ValueError(f"dock 需要 3 个分量 [x, y, yaw]，收到 {len(raw)} 个")
        return Waypoint(float(raw[0]), float(raw[1]), float(raw[2]))

    def _config(self) -> MissionConfig:
        return MissionConfig(
            dedup_radius=float(self._param("dedup_radius")),
            min_confidence=float(self._param("min_confidence")),
            max_defects=int(self._param("max_defects")),
            revisit_dwell=float(self._param("revisit_dwell")),
            revisit_timeout=float(self._param("revisit_timeout")),
            goal_retries=int(self._param("goal_retries")),
            auto_revisit=bool(self._param("auto_revisit")),
            interrupt_on_defect=bool(self._param("interrupt_on_defect")),
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ------------------------------------------------------------------
    # 服务
    # ------------------------------------------------------------------
    def _on_start(self, request, response):
        with self._lock:
            if not request.start:
                response.success = False
                response.message = "start 字段为 false，未启动"
                return response
            ok = self._fsm.start(self._now())
            response.success = ok
            response.message = self._fsm.state.value if ok else f"当前状态 {self._fsm.state.value} 不可启动"
            if ok:
                self.get_logger().info("巡检任务启动")
                self._pump()
            else:
                self.get_logger().warn(response.message)
        return response

    def _on_stop(self, request, response):
        with self._lock:
            self._cancel_current_goal()
            self._fsm.stop()
            self._publish_stop()
            response.success = True
            response.message = State.IDLE.value
            self.get_logger().info("巡检任务停止")
        return response

    def _on_reset(self, request, response):
        with self._lock:
            ok = self._fsm.reset()
            response.success = ok
            response.message = self._fsm.state.value
            if ok:
                self.get_logger().info("故障已复位")
            else:
                self.get_logger().warn("当前不在故障态，无需复位")
        return response

    # ------------------------------------------------------------------
    # 缺陷输入
    # ------------------------------------------------------------------
    def _on_defect(self, msg: DefectMsg) -> None:
        x = float(msg.position[0])
        y = float(msg.position[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            self.get_logger().warn(
                f"缺陷 {msg.class_name} 缺少地图坐标，已丢弃", throttle_duration_sec=2.0
            )
            return

        with self._lock:
            queued = self._fsm.report(
                x, y, float(msg.confidence), msg.class_name, self._now()
            )
            if queued:
                self.get_logger().info(
                    f"登记缺陷 {msg.class_name} @ ({x:.2f}, {y:.2f}) "
                    f"置信度 {msg.confidence:.2f}"
                )
            self._pump()

    # ------------------------------------------------------------------
    # 定时器
    # ------------------------------------------------------------------
    def _on_timer(self) -> None:
        if not self._nav_ready:
            self._nav_ready = self._goal_client.wait_for_server(timeout_sec=0.0)
            if self._nav_ready:
                self.get_logger().info("navigate_to_pose 动作服务已就绪")

        with self._lock:
            if self._nav_ready:
                self._pump()
            self._publish_status()
            self._publish_hold_if_idle()

    # ------------------------------------------------------------------
    # 状态机驱动
    # ------------------------------------------------------------------
    def _pump(self) -> None:
        commands = self._fsm.pump(self._now())
        for command in commands:
            self._apply(command)

    def _apply(self, command: Command) -> None:
        if command.kind is CommandKind.NAVIGATE:
            self._send_goal(command)
        elif command.kind is CommandKind.CANCEL:
            self._cancel_current_goal()
        elif command.kind is CommandKind.HOLD:
            self._publish_stop()

    def _send_goal(self, command: Command) -> None:
        if not self._nav_ready:
            return
        self._goal_seq += 1
        goal_id = self._goal_seq
        self._current_goal_id = goal_id

        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(command.x, command.y, command.yaw)

        self.get_logger().info(
            f"导航到 {command.label} ({command.x:.2f}, {command.y:.2f})"
        )
        future = self._goal_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, goal_id))

    def _make_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = str(self._param("map_frame"))
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        half = yaw * 0.5
        pose.pose.orientation.z = math.sin(half)
        pose.pose.orientation.w = math.cos(half)
        return pose

    def _on_goal_response(self, future, goal_id: int) -> None:
        with self._lock:
            if goal_id != self._current_goal_id:
                return
            try:
                handle = future.result()
            except Exception as exc:  # noqa: BLE001 - 动作层异常统一降级为失败
                self.get_logger().error(f"发送导航目标失败：{exc}")
                self._fsm.on_goal_failed(self._now(), "：动作调用异常")
                self._pump()
                return

            if not handle.accepted:
                self.get_logger().warn("导航目标被拒绝")
                self._fsm.on_goal_failed(self._now(), "：目标被拒绝")
                self._pump()
                return

            self._goal_handle = handle
            handle.get_result_async().add_done_callback(
                lambda f: self._on_goal_result(f, goal_id)
            )

    def _on_goal_result(self, future, goal_id: int) -> None:
        with self._lock:
            if goal_id != self._current_goal_id:
                return
            try:
                status = future.result().status
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"读取导航结果失败：{exc}")
                self._fsm.on_goal_failed(self._now(), "：结果读取异常")
                self._pump()
                return

            now = self._now()
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._fsm.on_goal_succeeded(now)
            elif status == GoalStatus.STATUS_CANCELED:
                self._fsm.on_goal_failed(now, "：被取消")
            else:
                self._fsm.on_goal_failed(now, f"：状态码 {status}")
            self._goal_handle = None
            self._pump()

    def _cancel_current_goal(self) -> None:
        # 递增序号让在途结果回调失效，避免取消动作被记成导航失败
        self._current_goal_id += 1
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        if self._nav_ready:
            self._goal_client.cancel_all_goals()

    # ------------------------------------------------------------------
    # 发布
    # ------------------------------------------------------------------
    def _publish_stop(self) -> None:
        now = self._now()
        if now - self._last_hold_publish < 0.05:
            return
        self._last_hold_publish = now
        self._vel_pub.publish(Twist())

    def _publish_hold_if_idle(self) -> None:
        if self._fsm.state in (State.IDLE, State.FAULT, State.DONE):
            self._publish_stop()

    def _publish_status(self) -> None:
        snap = self._fsm.snapshot()

        status = MissionStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = "map"
        status.state = snap.state.value
        status.waypoint_index = snap.waypoint_index
        status.waypoint_total = snap.waypoint_total
        status.pending_defects = snap.pending_defects
        status.revisited_defects = snap.revisited_defects
        status.total_defects = snap.total_defects
        status.fault_reason = snap.fault_reason
        self._status_pub.publish(status)

        payload = String()
        payload.data = json.dumps(
            {
                "state": snap.state.value,
                "waypoint": snap.waypoint_index,
                "waypoint_total": snap.waypoint_total,
                "pending": snap.pending_defects,
                "revisited": snap.revisited_defects,
                "total": snap.total_defects,
                "fault": snap.fault_reason,
            },
            ensure_ascii=False,
        )
        self._state_pub.publish(payload)


def main(argv: Optional[List[str]] = None) -> None:
    rclpy.init(args=argv)
    node = MissionNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
