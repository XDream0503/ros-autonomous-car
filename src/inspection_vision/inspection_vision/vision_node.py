"""缺陷检测节点。

订阅相机图像，用 detector 里的算法找疑似缺陷，把结果投影到地图坐标系后发布到
/defects，供 mission_node 决定是否复查。

单目地面投影是一个近似：假设缺陷落在车前 ground_distance 处的地面上，用包围盒
中心的横向偏移换算横向距离。够用来把车开回去复看，不足以做精确测绘。需要精确
坐标时换成深度相机或把 ground_distance 改成由测距传感器给出。
"""

from __future__ import annotations

import math
import threading
from typing import List, Optional, Tuple

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from inspection_msgs.msg import Defect as DefectMsg

from inspection_vision.detector import Detection, make_detector


class VisionNode(Node):
    """相机缺陷检测。"""

    def __init__(self) -> None:
        super().__init__("vision_node")

        self.declare_parameter("detector_type", "hsv_blob")
        self.declare_parameter("label", "rust")
        self.declare_parameter("hsv_lower", [0, 80, 40])
        self.declare_parameter("hsv_upper", [25, 255, 255])
        self.declare_parameter("min_area_ratio", 0.0008)
        self.declare_parameter("max_area_ratio", 0.25)
        self.declare_parameter("canny_low", 60)
        self.declare_parameter("canny_high", 160)
        self.declare_parameter("min_aspect", 2.5)
        self.declare_parameter("image_topic", "camera/image_raw")
        self.declare_parameter("ground_distance", 0.8)
        self.declare_parameter("horizontal_fov", 1.22)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("publish_cooldown", 0.5)
        self.declare_parameter("publish_debug", True)
        self.declare_parameter("enabled", True)

        self._detector = make_detector(
            str(self.get_parameter("detector_type").value),
            label=str(self.get_parameter("label").value),
            hsv_lower=[int(v) for v in self.get_parameter("hsv_lower").value],
            hsv_upper=[int(v) for v in self.get_parameter("hsv_upper").value],
            min_area_ratio=float(self.get_parameter("min_area_ratio").value),
            max_area_ratio=float(self.get_parameter("max_area_ratio").value),
            canny_low=int(self.get_parameter("canny_low").value),
            canny_high=int(self.get_parameter("canny_high").value),
            min_aspect=float(self.get_parameter("min_aspect").value),
        )

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._last_publish = 0.0
        self._last_pose: Optional[Tuple[float, float, float]] = None
        self._frame_count = 0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._defect_pub = self.create_publisher(DefectMsg, "defects", 10)
        self._debug_pub = self.create_publisher(Image, "vision/debug_image", 2)
        self._status_pub = self.create_publisher(String, "vision/status", 10)

        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self._on_image,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"视觉节点就绪：检测器 {self.get_parameter('detector_type').value}，"
            f"地面投影距离 {self.get_parameter('ground_distance').value} m"
        )

    # ------------------------------------------------------------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_image(self, msg: Image) -> None:
        if not bool(self.get_parameter("enabled").value):
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # noqa: BLE001 - 编码不支持时降级
            self.get_logger().error(
                f"图像转换失败：{exc}", throttle_duration_sec=5.0
            )
            return

        detections = self._detector.detect(frame)
        self._frame_count += 1

        if bool(self.get_parameter("publish_debug").value):
            self._publish_debug(frame, detections, msg.header)

        if not detections:
            return

        now = self._now()
        cooldown = float(self.get_parameter("publish_cooldown").value)
        if now - self._last_publish < cooldown:
            return
        self._last_publish = now

        pose = self._robot_pose()
        for detection in detections:
            self._publish_defect(detection, pose, msg.header)

    # ------------------------------------------------------------------
    def _robot_pose(self) -> Optional[Tuple[float, float, float]]:
        """查 map <- base_footprint 的平面位姿。查不到时沿用上一次结果。"""
        try:
            transform = self._tf_buffer.lookup_transform(
                str(self.get_parameter("map_frame").value),
                str(self.get_parameter("base_frame").value),
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException:
            return self._last_pose

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = _yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
        with self._lock:
            self._last_pose = (translation.x, translation.y, yaw)
        return self._last_pose

    def _publish_defect(self, detection: Detection, pose, header) -> None:
        msg = DefectMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter("map_frame").value)
        msg.class_name = detection.label
        msg.confidence = float(detection.confidence)
        msg.bbox = [float(v) for v in detection.bbox]
        msg.revisit = False

        position = self._project_to_map(detection, pose)
        if position is None:
            msg.position = [math.nan, math.nan, math.nan]
        else:
            msg.position = [float(position[0]), float(position[1]), 0.0]

        self._defect_pub.publish(msg)

        status = String()
        if position is None:
            status.data = f"{detection.label} conf={detection.confidence:.2f} 无定位"
        else:
            status.data = (
                f"{detection.label} conf={detection.confidence:.2f} "
                f"@ ({position[0]:.2f}, {position[1]:.2f})"
            )
        self._status_pub.publish(status)

    def _project_to_map(self, detection: Detection, pose) -> Optional[Tuple[float, float]]:
        if pose is None:
            return None
        robot_x, robot_y, robot_yaw = pose

        forward = float(self.get_parameter("ground_distance").value)
        fov = float(self.get_parameter("horizontal_fov").value)
        cx = detection.bbox[0]

        # 包围盒中心偏离画面中心的比例，换算成地面横向距离
        lateral = (cx - 0.5) * 2.0 * math.tan(fov * 0.5) * forward

        cos_yaw = math.cos(robot_yaw)
        sin_yaw = math.sin(robot_yaw)
        x = robot_x + forward * cos_yaw - lateral * sin_yaw
        y = robot_y + forward * sin_yaw + lateral * cos_yaw
        return (x, y)

    def _publish_debug(self, frame, detections: List[Detection], header) -> None:
        canvas = frame.copy()
        height, width = canvas.shape[:2]
        for detection in detections:
            cx, cy, bw, bh = detection.bbox
            x0 = int((cx - bw * 0.5) * width)
            y0 = int((cy - bh * 0.5) * height)
            x1 = int((cx + bw * 0.5) * width)
            y1 = int((cy + bh * 0.5) * height)
            cv2.rectangle(canvas, (x0, y0), (x1, y1), (0, 0, 255), 2)
            cv2.putText(
                canvas,
                f"{detection.label} {detection.confidence:.2f}",
                (x0, max(12, y0 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 0, 255),
                1,
                cv2.LINE_AA,
            )

        try:
            debug_msg = self._bridge.cv2_to_imgmsg(canvas, encoding="bgr8")
        except Exception:  # noqa: BLE001
            return
        debug_msg.header = header
        self._debug_pub.publish(debug_msg)


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def main(argv: Optional[List[str]] = None) -> None:
    rclpy.init(args=argv)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
