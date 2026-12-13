"""速度安全层节点。

订阅导航栈输出的 /cmd_vel，经 guard.VelocityGuard 限幅、加速度约束、超时降速后，
以固定频率发布到 /cmd_vel_safe，由底盘驱动节点或 Gazebo 差速插件消费。

固定频率发布：真实底盘的串口看门狗需要持续收到指令，否则会自己停车。
"""

from __future__ import annotations

import json
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from inspection_core.guard import Limits, VelocityGuard


class GuardNode(Node):
    """把任意速度指令收敛成底盘可安全执行的速度。"""

    def __init__(self) -> None:
        super().__init__("guard_node")

        self.declare_parameter("max_linear", 0.30)
        self.declare_parameter("max_angular", 0.50)
        self.declare_parameter("max_linear_accel", 0.50)
        self.declare_parameter("max_angular_accel", 1.00)
        self.declare_parameter("timeout", 0.25)
        self.declare_parameter("max_dt", 0.10)
        self.declare_parameter("snap_epsilon", 0.005)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("input_topic", "cmd_vel")
        self.declare_parameter("output_topic", "cmd_vel_safe")

        limits = Limits(
            max_linear=float(self.get_parameter("max_linear").value),
            max_angular=float(self.get_parameter("max_angular").value),
            max_linear_accel=float(self.get_parameter("max_linear_accel").value),
            max_angular_accel=float(self.get_parameter("max_angular_accel").value),
            timeout=float(self.get_parameter("timeout").value),
            max_dt=float(self.get_parameter("max_dt").value),
            snap_epsilon=float(self.get_parameter("snap_epsilon").value),
        )
        self._guard = VelocityGuard(limits)

        self._pub = self.create_publisher(
            Twist, str(self.get_parameter("output_topic").value), 10
        )
        self._status_pub = self.create_publisher(String, "guard/status", 10)
        self.create_subscription(
            Twist,
            str(self.get_parameter("input_topic").value),
            self._on_command,
            10,
        )
        self.create_service(Trigger, "guard/reset", self._on_reset)

        rate = float(self.get_parameter("control_rate").value)
        self.create_timer(1.0 / rate, self._on_timer)

        self.get_logger().info(
            f"速度安全层启动：v<= {limits.max_linear:.2f} m/s, "
            f"w<= {limits.max_angular:.2f} rad/s, "
            f"超时 {limits.timeout:.2f} s 后斜坡停车"
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_command(self, msg: Twist) -> None:
        try:
            self._guard.command(msg.linear.x, msg.angular.z, self._now())
        except ValueError as exc:
            self.get_logger().error(f"指令被拒绝并进入故障态：{exc}")

    def _on_reset(self, request, response):
        self._guard.reset()
        response.success = True
        response.message = "安全层已复位，等待新指令"
        self.get_logger().info(response.message)
        return response

    def _on_timer(self) -> None:
        linear, angular = self._guard.update(self._now())

        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._pub.publish(msg)

        status = String()
        status.data = json.dumps(
            {
                "v": round(linear, 4),
                "w": round(angular, 4),
                "stale": self._guard.is_stale(self._now()),
                "fault": self._guard.faulted,
            }
        )
        self._status_pub.publish(status)


def main(argv: Optional[List[str]] = None) -> None:
    rclpy.init(args=argv)
    node = GuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
