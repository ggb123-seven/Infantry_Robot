"""上位机链路 ROS2 包

节点入口为 console script `mcu_bridge`，此处不导入 node，避免无 ROS2 环境下
仅使用 protocol.py 做联调时被 rclpy 依赖阻断
"""
