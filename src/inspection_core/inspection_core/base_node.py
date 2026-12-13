"""真实底盘驱动桥。

仿真跑车时不需要本节点：Gazebo 的差速插件直接消费 /cmd_vel_safe 并发布 /odom。
只有接真实小车时才启动它，把 /cmd_vel_safe 翻译成串口帧，把编码器回报积分成里程计。

串口协议（ASCII 行协议，115200 8N1，以 \\n 结尾）
--------------------------------------------------
上位机 -> 下位机

    V <linear_mm_s> <angular_mrad_s>\\n
        线速度毫米每秒（有符号），角速度毫弧度每秒（有符号，逆时针为正）。
        例：V 250 -300

下位机 -> 上位机

    E <left_ticks> <right_ticks>\\n
        本周期内左右轮的增量编码器计数（有符号）。
        例：E 42 41
    B <percent>\\n
        可选，电池电量百分比，仅用于日志。

看门狗
------
超过 watchdog_timeout 没有收到新的 V 帧，本节点主动补发零速帧。下位机需独立实现
一份超时停车，保证上位机异常退出时车能停住。
"""

from __future__ import annotations

import math
import threading
from typing import List, Optional

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

try:  # 仿真环境没有 pyserial，允许缺席
    import serial  # type: ignore
except ImportError:  # pragma: no cover - 取决于运行环境
    serial = None


class BaseNode(Node):
    """差速底盘串口桥。"""

    def __init__(self) -> None:
        super().__init__("base_node")

        self.declare_parameter("port", "")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("wheel_separation", 0.36)
        self.declare_parameter("wheel_radius", 0.075)
        self.declare_parameter("ticks_per_rev", 1024.0)
        self.declare_parameter("invert_left", False)
        self.declare_parameter("invert_right", False)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("publish_rate", 30.0)
        self.declare_parameter("watchdog_timeout", 0.5)

        self._port_name = str(self.get_parameter("port").value)
        self._separation = float(self.get_parameter("wheel_separation").value)
        self._radius = float(self.get_parameter("wheel_radius").value)
        self._ticks = float(self.get_parameter("ticks_per_rev").value)
        self._invert_left = bool(self.get_parameter("invert_left").value)
        self._invert_right = bool(self.get_parameter("invert_right").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._watchdog = float(self.get_parameter("watchdog_timeout").value)

        if self._separation <= 0.0 or self._radius <= 0.0 or self._ticks <= 0.0:
            raise ValueError("轮距、轮径、每圈计数必须为正数")

        self._lock = threading.Lock()
        self._serial = None
        self._running = False
        self._last_command = Twist()
        self._last_command_time = 0.0

        # 里程计状态
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0

        self._odom_pub = self.create_publisher(Odometry, "odom", 20)
        self._tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, "cmd_vel_safe", self._on_command, 10)

        rate = float(self.get_parameter("publish_rate").value)
        self.create_timer(1.0 / rate, self._on_timer)

        if not self._port_name:
            self.get_logger().warn(
                "未配置 port 参数，底盘桥处于空转状态。"
                "仿真请用 sim:=true，真实小车请设置 port:=/dev/ttyUSB0"
            )
        elif serial is None:
            self.get_logger().error("缺少 pyserial，请执行 pip install pyserial")
        else:
            self._open_port()

    # ------------------------------------------------------------------
    def _open_port(self) -> None:
        try:
            self._serial = serial.Serial(
                self._port_name,
                int(self.get_parameter("baud").value),
                timeout=0.05,
            )
            self._running = True
            threading.Thread(target=self._read_loop, daemon=True).start()
            self.get_logger().info(f"串口已打开：{self._port_name}")
        except Exception as exc:  # noqa: BLE001 - 串口异常统一上报
            self._serial = None
            self.get_logger().error(f"打开串口失败：{exc}")

    def _read_loop(self) -> None:
        buffer = ""
        while self._running and self._serial is not None:
            try:
                chunk = self._serial.read(64)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"串口读取失败：{exc}")
                self._running = False
                return
            if not chunk:
                continue
            buffer += chunk.decode("ascii", errors="ignore")
            while "\n" in buffer:
                line, buffer = buffer.split("\n", 1)
                self._handle_line(line.strip())

    def _handle_line(self, line: str) -> None:
        if not line:
            return
        parts = line.split()
        tag = parts[0].upper()
        try:
            if tag == "E" and len(parts) == 3:
                left = float(parts[1])
                right = float(parts[2])
                with self._lock:
                    self._integrate(left, right)
            elif tag == "B" and len(parts) == 2:
                self.get_logger().info(
                    f"底盘电量 {float(parts[1]):.0f}%", throttle_duration_sec=30.0
                )
        except ValueError:
            self.get_logger().warn(f"无法解析底盘回帧：{line}", throttle_duration_sec=5.0)

    # ------------------------------------------------------------------
    def _on_command(self, msg: Twist) -> None:
        with self._lock:
            self._last_command = msg
            self._last_command_time = self.get_clock().now().nanoseconds / 1e9

    def _on_timer(self) -> None:
        now = self.get_clock().now().nanoseconds / 1e9
        with self._lock:
            stale = (now - self._last_command_time) > self._watchdog
            linear = 0.0 if stale else float(self._last_command.linear.x)
            angular = 0.0 if stale else float(self._last_command.angular.z)
            self._publish_odom()

        if self._serial is None:
            return
        frame = f"V {int(round(linear * 1000.0))} {int(round(angular * 1000.0))}\n"
        try:
            self._serial.write(frame.encode("ascii"))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"串口写入失败：{exc}", throttle_duration_sec=2.0)

    # ------------------------------------------------------------------
    def _integrate(self, left_ticks: float, right_ticks: float) -> None:
        """用增量计数做差速里程计积分。调用方需持有 self._lock。"""
        if self._invert_left:
            left_ticks = -left_ticks
        if self._invert_right:
            right_ticks = -right_ticks

        meters_per_tick = 2.0 * math.pi * self._radius / self._ticks
        dl = left_ticks * meters_per_tick
        dr = right_ticks * meters_per_tick

        ds = 0.5 * (dl + dr)
        dtheta = (dr - dl) / self._separation

        # 中点积分，比直接用新航向更接近真实轨迹
        mid_yaw = self._yaw + 0.5 * dtheta
        self._x += ds * math.cos(mid_yaw)
        self._y += ds * math.sin(mid_yaw)
        self._yaw = _normalize_angle(self._yaw + dtheta)

    def _publish_odom(self) -> None:
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation.z = math.sin(self._yaw * 0.5)
        odom.pose.pose.orientation.w = math.cos(self._yaw * 0.5)
        odom.twist.twist.linear.x = float(self._last_command.linear.x)
        odom.twist.twist.angular.z = float(self._last_command.angular.z)
        self._odom_pub.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self._odom_frame
        transform.child_frame_id = self._base_frame
        transform.transform.translation.x = self._x
        transform.transform.translation.y = self._y
        transform.transform.rotation.z = math.sin(self._yaw * 0.5)
        transform.transform.rotation.w = math.cos(self._yaw * 0.5)
        self._tf_broadcaster.sendTransform(transform)

    def destroy_node(self) -> bool:
        self._running = False
        if self._serial is not None:
            try:
                self._serial.write(b"V 0 0\n")
                self._serial.close()
            except Exception:  # noqa: BLE001 - 关闭阶段不再抛错
                pass
            self._serial = None
        return super().destroy_node()


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def main(argv: Optional[List[str]] = None) -> None:
    rclpy.init(args=argv)
    node = BaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
