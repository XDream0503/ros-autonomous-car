"""巡检车任务与安全层。

纯逻辑模块（mission、guard）不依赖 ROS，可脱离 rclpy 单独测试；
节点模块（mission_node、guard_node、base_node）只在安装后作为可执行入口使用。
"""

__version__ = "1.0.0"
