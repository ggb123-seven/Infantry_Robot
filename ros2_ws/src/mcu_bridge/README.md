# mcu_bridge

上位机（ROS2）与 STM32F407 固件之间的串口桥，走 USB 虚拟串口 `/dev/ttyACM0`（Windows 为 `COMx`）。

帧格式与 DJI 裁判系统串口协议一致，详见 `mcu_bridge/protocol.py` 文件头与
`User/component/frame_protocol.c`，两端必须同步修改。

## 话题

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `cmd_vel` | `geometry_msgs/Twist` | 底盘速度，m/s 与 rad/s |
| 订阅 | `gimbal_cmd` | `geometry_msgs/Vector3` | x 为 yaw 增量、y 为 pitch 角，单位 deg；z 为发射模式 0 停 1 单发 2 连发 |
| 订阅 | `gimbal_enable` | `std_msgs/UInt8` | 非零表示允许云台响应上位机命令 |
| 发布 | `mcu/status` | `diagnostic_msgs/DiagnosticArray` | 链路计数、初始化结果、在线状态 |
| 发布 | `mcu/imu` | `sensor_msgs/Imu` | 姿态四元数，仅在遥测接入后发布 |
| 发布 | `mcu/chassis_velocity` | `geometry_msgs/TwistStamped` | 底盘速度，仅在遥测接入后发布 |

固件当前只上报链路自检字段，状态位 `telemetry_stale` 为真时 `mcu/imu` 与
`mcu/chassis_velocity` 不会发布，避免下游把零值当成真实姿态。

## 编译与运行

```bash
cd ros2_ws
colcon build --packages-select mcu_bridge
source install/setup.bash
ros2 run mcu_bridge mcu_bridge --ros-args -p port:=/dev/ttyACM0
```

Windows 下把 `port` 换成实际串口，例如 `-p port:=COM25`。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `port` | `/dev/ttyACM0` | 串口设备 |
| `baudrate` | `115200` | 虚拟串口实际不参与波特率协商，保持默认即可 |
| `command_rate_hz` | `50.0` | 控制命令下发频率 |
| `state_timeout_s` | `1.0` | 状态帧超时判据，超过即报 ERROR |
