"""上位机链路的 ROS2 节点

订阅底盘与云台指令并周期下发控制命令帧，同时解析下位机上报的状态帧
加锁保护串口对象：接收在独立线程，发送由定时器触发
"""

import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, TwistStamped, Vector3
from sensor_msgs.msg import Imu
from std_msgs.msg import UInt8

import serial

from mcu_bridge import protocol


class McuBridge(Node):
    """串口桥：ROS2 侧使用标准消息，串口侧使用 DJI 风格二进制帧"""

    def __init__(self):
        super().__init__("mcu_bridge")

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("command_rate_hz", 50.0)
        self.declare_parameter("state_timeout_s", 1.0)

        port = self.get_parameter("port").value
        baudrate = self.get_parameter("baudrate").value
        command_rate = self.get_parameter("command_rate_hz").value
        self.state_timeout_s = self.get_parameter("state_timeout_s").value

        self._lock = threading.Lock()
        self._buffer = bytearray()
        self._seq = 0
        self._state = None
        self._last_state_time = None
        self._telemetry_warned = False

        # 下发命令的当前设定值，由订阅回调更新
        self._vx_mmps = 0
        self._vy_mmps = 0
        self._wz_mradps = 0
        self._yaw_cdeg = 0
        self._pitch_cdeg = 0
        self._chassis_mode = 0
        self._fire_mode = 0
        self._gimbal_enable = False

        self._serial = serial.Serial(port, baudrate, timeout=0.01)
        self.get_logger().info("串口已打开：%s @ %d" % (port, baudrate))

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub_status = self.create_publisher(DiagnosticArray, "mcu/status", 10)
        self._pub_imu = self.create_publisher(Imu, "mcu/imu", qos)
        self._pub_velocity = self.create_publisher(TwistStamped, "mcu/chassis_velocity", qos)

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Vector3, "gimbal_cmd", self._on_gimbal_cmd, 10)
        self.create_subscription(UInt8, "gimbal_enable", self._on_gimbal_enable, 10)

        self._rx_thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._rx_thread.start()

        self.create_timer(1.0 / command_rate, self._send_command)
        self.create_timer(1.0, self._publish_status)

    # 下行：订阅回调只更新设定值，实际发送由定时器统一完成
    def _on_cmd_vel(self, msg):
        self._vx_mmps = int(msg.linear.x * 1000.0)
        self._vy_mmps = int(msg.linear.y * 1000.0)
        self._wz_mradps = int(msg.angular.z * 1000.0)

    def _on_gimbal_cmd(self, msg):
        """x 为 yaw 增量、y 为 pitch 绝对角，单位 deg；z 为发射模式 0 停 1 单发 2 连发"""
        self._yaw_cdeg = int(msg.x * 100.0)
        self._pitch_cdeg = int(msg.y * 100.0)
        self._fire_mode = int(msg.z)

    def _on_gimbal_enable(self, msg):
        self._gimbal_enable = msg.data != 0

    def _send_command(self):
        flags = 1 if self._gimbal_enable else 0
        frame = protocol.pack_command(self._seq, self._vx_mmps, self._vy_mmps, self._wz_mradps,
                                      self._yaw_cdeg, self._pitch_cdeg, self._chassis_mode,
                                      self._fire_mode, flags)
        self._seq = (self._seq + 1) & 0xFF
        try:
            with self._lock:
                self._serial.write(frame)
        except serial.SerialException as error:
            self.get_logger().error("发送失败：%s" % error)

    # 上行：独立线程读串口，按帧长切分后交给解析器
    def _receive_loop(self):
        while rclpy.ok():
            try:
                with self._lock:
                    chunk = self._serial.read(256)
            except serial.SerialException:
                self.get_logger().error("串口读取失败，退出接收线程")
                return

            if chunk:
                self._buffer.extend(chunk)

            while True:
                result = protocol.parse(self._buffer)
                if result is None:
                    break

                cmd_id, _seq, payload, consumed = result
                del self._buffer[:consumed]

                # 校验失败时 consumed 为 1，逐字节重同步
                if cmd_id == protocol.CMD_ID_STATE and len(payload) == protocol.STRUCT_STATE.size:
                    self._on_state(payload)

    def _on_state(self, payload):
        self._state = protocol.unpack_state(payload)
        self._last_state_time = self.get_clock().now()

    def _publish_status(self):
        now = self.get_clock().now()
        status = DiagnosticStatus()
        status.name = "mcu_bridge"
        status.hardware_id = "STM32F407_USB_VCP"

        if self._state is None:
            status.level = DiagnosticStatus.ERROR
            status.message = "尚未收到状态帧，检查串口与固件"
        else:
            age = (now - self._last_state_time).nanoseconds / 1e9
            if age > self.state_timeout_s:
                status.level = DiagnosticStatus.ERROR
                status.message = "状态帧超时 %.2f s" % age
            elif not self._state["init_done"]:
                status.level = DiagnosticStatus.WARN
                status.message = "下位机初始化未完成"
            elif self._state["telemetry_stale"]:
                status.level = DiagnosticStatus.WARN
                status.message = "链路正常，姿态与底盘遥测尚未接入"
            else:
                status.level = DiagnosticStatus.OK
                status.message = "链路正常"

            status.values = [
                KeyValue(key="tick_ms", value=str(self._state["tick_ms"])),
                KeyValue(key="rx_frames", value=str(self._state["rx_frames"])),
                KeyValue(key="rx_errors", value=str(self._state["rx_errors"])),
                KeyValue(key="tx_frames", value=str(self._state["tx_frames"])),
                KeyValue(key="host_online", value=str(self._state["host_online"])),
                KeyValue(key="telemetry_stale", value=str(self._state["telemetry_stale"])),
            ]

            # 遥测接入前不发布 IMU 与速度，避免下游把零值当成真实姿态
            if not self._state["telemetry_stale"]:
                self._publish_telemetry(now.to_msg())

        array = DiagnosticArray()
        array.header.stamp = now.to_msg()
        array.status = [status]
        self._pub_status.publish(array)

    def _publish_telemetry(self, stamp):
        quat = self._state["quat"]

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "imu_link"
        imu.orientation.w = quat[0]
        imu.orientation.x = quat[1]
        imu.orientation.y = quat[2]
        imu.orientation.z = quat[3]
        imu.orientation_covariance[0] = 0.01
        self._pub_imu.publish(imu)

        velocity = TwistStamped()
        velocity.header.stamp = stamp
        velocity.header.frame_id = "base_link"
        velocity.twist.linear.x = self._vx_mmps / 1000.0
        velocity.twist.linear.y = self._vy_mmps / 1000.0
        velocity.twist.angular.z = self._wz_mradps / 1000.0
        self._pub_velocity.publish(velocity)

    def destroy_node(self):
        try:
            with self._lock:
                self._serial.close()
        except serial.SerialException:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = McuBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
