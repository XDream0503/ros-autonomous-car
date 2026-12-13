"""缺陷检测算法。

只依赖 OpenCV 与 NumPy，不加载任何模型权重，装完 ROS 就能跑。提供两种检测器：

- hsv_blob：按颜色阈值找块状异常（锈斑、油污、涂装脱落）
- edge_crack：按梯度找细长条状异常（裂纹、划痕）

需要更高精度时把 onnx 模型接进来即可，接口只需返回 Detection 列表。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class Detection:
    """一次检测结果。bbox 为归一化的 中心x、中心y、宽、高。"""

    label: str
    confidence: float
    bbox: Tuple[float, float, float, float]
    center_px: Tuple[float, float]
    area_ratio: float


class HsvBlobDetector:
    """颜色阈值 + 形态学 + 轮廓筛选。"""

    def __init__(
        self,
        label: str = "rust",
        hsv_lower: Sequence[int] = (0, 80, 40),
        hsv_upper: Sequence[int] = (25, 255, 255),
        min_area_ratio: float = 0.0008,
        max_area_ratio: float = 0.25,
        min_solidity: float = 0.45,
        kernel_size: int = 5,
    ) -> None:
        self.label = label
        self.lower = np.array(hsv_lower, dtype=np.uint8)
        self.upper = np.array(hsv_upper, dtype=np.uint8)
        self.min_area_ratio = float(min_area_ratio)
        self.max_area_ratio = float(max_area_ratio)
        self.min_solidity = float(min_solidity)
        self.kernel = np.ones((kernel_size, kernel_size), np.uint8)

    def detect(self, bgr: np.ndarray) -> List[Detection]:
        height, width = bgr.shape[:2]
        if height == 0 or width == 0:
            return []
        frame_area = float(height * width)

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return self._filter(contours, frame_area, width, height)

    def _filter(self, contours, frame_area, width, height) -> List[Detection]:
        results: List[Detection] = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            ratio = area / frame_area
            if ratio < self.min_area_ratio or ratio > self.max_area_ratio:
                continue

            hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
            solidity = area / hull_area if hull_area > 0.0 else 0.0
            if solidity < self.min_solidity:
                continue

            x, y, w, h = cv2.boundingRect(contour)
            cx = (x + w * 0.5) / width
            cy = (y + h * 0.5) / height
            confidence = _confidence_from_area(ratio, self.max_area_ratio)
            results.append(
                Detection(
                    label=self.label,
                    confidence=confidence,
                    bbox=(cx, cy, w / width, h / height),
                    center_px=(x + w * 0.5, y + h * 0.5),
                    area_ratio=ratio,
                )
            )
        return _keep_best(results)


class EdgeCrackDetector:
    """Canny + 形态学闭运算，按长宽比筛选细长目标。"""

    def __init__(
        self,
        label: str = "crack",
        canny_low: int = 60,
        canny_high: int = 160,
        min_area_ratio: float = 0.0004,
        max_area_ratio: float = 0.15,
        min_aspect: float = 2.5,
        close_kernel: int = 7,
    ) -> None:
        self.label = label
        self.canny_low = int(canny_low)
        self.canny_high = int(canny_high)
        self.min_area_ratio = float(min_area_ratio)
        self.max_area_ratio = float(max_area_ratio)
        self.min_aspect = float(min_aspect)
        self.kernel = np.ones((close_kernel, close_kernel), np.uint8)

    def detect(self, bgr: np.ndarray) -> List[Detection]:
        height, width = bgr.shape[:2]
        if height == 0 or width == 0:
            return []
        frame_area = float(height * width)

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(gray, self.canny_low, self.canny_high)
        merged = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, self.kernel)

        contours, _ = cv2.findContours(merged, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        results: List[Detection] = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            ratio = area / frame_area
            if ratio < self.min_area_ratio or ratio > self.max_area_ratio:
                continue

            x, y, w, h = cv2.boundingRect(contour)
            long_side = max(w, h)
            short_side = max(1, min(w, h))
            if long_side / float(short_side) < self.min_aspect:
                continue

            cx = (x + w * 0.5) / width
            cy = (y + h * 0.5) / height
            confidence = _confidence_from_area(ratio, self.max_area_ratio)
            results.append(
                Detection(
                    label=self.label,
                    confidence=confidence,
                    bbox=(cx, cy, w / width, h / height),
                    center_px=(x + w * 0.5, y + h * 0.5),
                    area_ratio=ratio,
                )
            )
        return _keep_best(results)


def _confidence_from_area(area_ratio: float, max_area_ratio: float) -> float:
    """面积越大越可信，但起点给到 0.5，保证通过面积筛选的目标不会被下游丢弃。"""
    if max_area_ratio <= 0.0:
        return 0.5
    scaled = min(1.0, area_ratio / max_area_ratio)
    return round(0.5 + 0.5 * math.sqrt(scaled), 4)


def _keep_best(results: List[Detection], limit: int = 5) -> List[Detection]:
    """同一帧内按置信度取前几个，避免刷屏式上报。"""
    results.sort(key=lambda item: item.confidence, reverse=True)
    return results[:limit]


def make_detector(kind: str, **kwargs) -> object:
    """按名字构造检测器。未知类型直接抛错，避免静默降级。"""
    normalized = kind.strip().lower()
    if normalized in ("hsv_blob", "blob", "rust"):
        allowed = {
            "label",
            "hsv_lower",
            "hsv_upper",
            "min_area_ratio",
            "max_area_ratio",
            "min_solidity",
            "kernel_size",
        }
        return HsvBlobDetector(**{k: v for k, v in kwargs.items() if k in allowed})
    if normalized in ("edge_crack", "crack"):
        allowed = {
            "label",
            "canny_low",
            "canny_high",
            "min_area_ratio",
            "max_area_ratio",
            "min_aspect",
            "close_kernel",
        }
        return EdgeCrackDetector(**{k: v for k, v in kwargs.items() if k in allowed})
    raise ValueError(f"未知检测器类型：{kind}，可选 hsv_blob / edge_crack")
