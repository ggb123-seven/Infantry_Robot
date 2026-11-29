# 项目规则

## 用户确认约定

- 新增拨弹或其他控制链安全限制、超时撤驱、启动联锁和故障锁存前，必须先向用户说明影响并取得明确同意；既有项目规则要求保留的外部输入校验除外
- 每次修改代码完成前，必须检查相关任务的静态栈开销、任务栈配置和可获得的运行时栈余量，确认不存在栈溢出风险；没有运行时高水位或实测证据时，必须明确标注为未完成实测

## 任务栈约定

- 云台任务 `motor_gimbal` 使用 3072 字节静态栈，来源于历史现场中原 1024 字节栈不足的证据；修改云台控制、姿态解算、滤波或调用链后必须重新核对栈开销
- 栈检查至少覆盖编译器 `.su` 静态栈报告、任务属性中的 `stack_size` 和已有的运行时高水位或调试采样证据；静态构建通过不等于栈安全验收

## 2026-11-29 上位机通信链路（DJI 风格二进制帧 + ROS2 节点）

- 选型：帧结构照抄 DJI 裁判系统串口协议（RMU 2026 V1.2.0 公开描述），`SOF 0xA5 + 长度 2 + 序号 1 + 帧头 CRC8 1 + 命令号 2 + 载荷 N + CRC16 2`，空载荷 9 字节；长度字段只表示载荷字节数
- 未沿用参考工程 `F:\RM\未命名文件夹` 的 `Protocol_*` 裸结构体：它靠固定长度加 UART 空闲中断定界，USB CDC 没有空闲中断；且无帧头无序号无命令号，无法重同步也无法扩展
- 新增 `User/component/crc8.{c,h}`（poly 0x31、init 0xFF，与既有 `crc16` 配套）、`User/component/frame_protocol.{c,h}`（打包 + 字节流解析状态机，校验失败只丢 1 字节重建同步）、`User/device/host_link.{c,h}`（命令快照、状态帧组包、200 ms 失联撤销）、`User/task/host_link.{c,h}`（100 Hz 状态帧上报，静态栈 1024 B）
- 命令号取私有区间：`0x7F01` 下行命令 14 B 载荷、`0x7F02` 上行状态 42 B 载荷，整帧 23 B 与 51 B，均小于 USB 全速端点 64 B。初稿曾用 `0x0A01`/`0x0A02`，核对官方《RoboMaster 2027 通信协议 V1.0.0（20261029）》后发现 `0x0A01~0x0A06` 已被 DJI 空口帧占用（0x0A01 24 B 坐标、0x0A02 12 B 血量、0x0A03 10 B 发弹量、0x0A04 12 B 金币与状态、0x0A05 47 B 增益与装甲加固、0x0A06 6 B ASCII），已改
- 2027 协议核对结论：帧结构、`SOF 0xA5`、5 字节帧头 + 2 字节命令 + 数据 + 2 字节 CRC16 与 2026 一致，链路层无需改动；命令长度表大改（0x0003 24 B、0x020C 2 B、0x020E 8 B、0x0121 13 B、0x0305 48 B、0x0311 60 B），兵种槽位改为 1 号重装、3/4 号步兵、7 号哨兵，2/6 号转为保留槽。将来做裁判系统接收可复用 `frame_protocol`，但长度与字段必须按 2027 表 1-1～1-46 重新建表，不能沿用 2026 长度白名单
- 官方 2027 协议 PDF 未直接读到长度字段的逐字定义（只有二手对照资料），本实现按“长度只表示其后载荷字节数”实现；若后续实测为“整帧长度减 5”，只需改 `frame_protocol.c` 两处
- USB 接收端点仍只由 `Task_cli` 持有：`BSP_USB_ReadPacket` 按长度取整包，首字节为 `0xA5` 或解析器持有半帧时交给 `HostLink_Feed`，否则走文本状态机；原“激活前只认回车”的两段循环合并为单循环加 `activated` 标志，行为不变
- `User/bsp/usb.{c,h}`：新增 `BSP_USB_ReadPacket` 与 `BSP_USB_Write`，`usb_rx_len` 由 `CDC_Receive_FS` 记录本包实际字节数，`BSP_USB_ReadChar` 删除；`CDC_Receive_FS` 不再补 `\0`
- 新增 `link` 控制台命令：在线状态、`rx_frames`/`rx_errors`/`tx_frames`、`last_rx_age_ms`、命令是否有效与最近一帧命令全字段；快照读写同在 `Task_cli` 上下文，避免跨任务撕裂读
- 自检抓到真实缺陷：C 侧 `total_len` 漏算命令号 2 字节，CRC16 会覆写载荷末尾两字节；`FRAME_PROTOCOL_MAX_LEN` 同步由 55 修为 57。找到它的是 `tools/mcu_link/link_test.py --selftest` 对整帧长度的断言，静态复核没有发现
- 验证：Debug 构建 0 警告，RAM 59312 B（45.25%）、FLASH 155908 B（14.87%）；`link_test.py --selftest` 通过（命令帧 23 B、状态帧载荷 42 B、坏帧丢弃与 1 字节重同步、前置垃圾字节后可找回帧头）；`arch-check --all` 仅剩既有 `User/module/gimbal.c` 1152 行
- 烧录与实机联调（2026-11-29 下午，探针 `Horco CMSIS-DAP v2` 序列号 `332107146640`）：`program.js --execute` 输出 `Programming Finished`、`Verified OK`，ELF SHA `0edc41ab` 一致；`link_test.py --port COM25 --duration 3` 返回“链路双向正常”，解析错误 0 次，`rx_frames` 持续增长，`host_online=True`、`init_done=True`，下行命令确认可达
- 待排查：状态帧实测 123.4 Hz，不是设计的 100 Hz。`--diag` 显示固件时间基准/墙钟 = 0.995（节拍正常）、固件自报 `tx_frames` 增量折算同为 123.4 Hz（设备真的发快了）、序号步进恒为 1 但 70/369 对相邻帧时间戳完全相同（存在同毫秒连发突发）。怀疑 `BSP_USB_Write` 端点忙时 3×10 ms 重试使循环超期，随后 `osDelayUntil()` 目标节拍已过期而连续补发；待给写失败/重试加计数确认后，改为“忙则丢本帧并顺延节拍”
- 未完成：ROS2 侧未在真实 ROS2 环境编译（本机无 ROS2）
- 未接入：状态帧的姿态、云台角、轮速恒为 0 并置 `telemetry_stale` 位；下行命令只进快照不接管控制。接入需先定遥测数据归属（模块实例跨任务读取有撕裂风险）与 DR16 优先级仲裁、超时安全输出，均需用户确认后再动 `User/module`
- 设计与字段表见 `docs/analysis/host_link_20261129.md`，ROS2 话题与参数见 `ros2_ws/src/mcu_bridge/README.md`

## 2026-11-29 虚拟串口控制台端到端打通与 USB 初始化缺失修复

- 现场故障：烧录后主机无 `VID_0483` 设备，`hUsbDeviceFS.pData=0`、`hpcd_USB_OTG_FS.Instance=0`、`dev_state=0`，USB 外设全程未初始化
- 根因：`.ioc` 中 `LED_RED` 任务为 `As weak`，CubeMX 把 `MX_USB_DEVICE_Init()` 生成在 `Src/freertos.c` 的 `__weak red_led_task()` 体内；`applications/red_led_task.c` 用强符号覆盖了它却没带这句初始化，于是 `--gc-sections` 把 `.text.MX_USB_DEVICE_Init` 整体回收（map 中位于 Discarded input sections），全工程零调用点
- 参考工程对照：`F:\RM\未命名文件夹` 的 `.ioc` 是 `FREERTOS.Tasks01=defaultTask,0,128,StartDefaultTask,Default`，函数体直接生成在 `Core/Src/freertos.c`、没有强符号覆盖，`MX_USB_DEVICE_Init()` 在 `Core/Src/freertos.c:166` 正常执行，初始化完即 `osThreadTerminate(osThreadGetId())` 自杀
- 修复（用户选定，不动 `.ioc`）：`applications/red_led_task.c` 增加 `#include "usb_device.h"`，函数体首行调用 `MX_USB_DEVICE_Init()`；`As weak` 下 CubeMX 不生成该文件，改动稳定。该文件原为 GB18030 编码，本次一并转为 UTF-8
- 烧录验证：Debug 构建 RAM 57880 B（44.16%）、FLASH 152272 B（14.52%）；`program.js --execute` 输出 `Programming Finished` 与 `Verified OK`，片上 SHA `78e780b9…` 与 ELF 一致；`nm` 确认 `MX_USB_DEVICE_Init`/`USBD_Init`/`USBD_Start`/`HAL_PCD_Init` 已进入 `.text`
- 运行时验证（插主机后）：`dev_state=3`（CONFIGURED）、`pClassData` 非 0、`dev_address`/`dev_config` 已分配，`hpcd_USB_OTG_FS.State=1`（READY）、`Init.dev_endpoints=4`；Windows 枚举为 `ICWkey Serial Port (COM25)`，`USB\VID_0483&PID_5740`
- 端到端实测（COM25，115200 8N1）：发 `\r` 收到 banner 与 `rm>`；`help` 列出 `help`/`stats`/`config`；`stats` 打印 8 个任务的状态、优先级、剩余栈（ins 1372、can 352、motor_chassis 304、motor_gimbal 2072、motor_shoot 572、motor_trigger 464、dr16 688、cli 1468）与 `Heap total(B):15360 free(B):3816`；`config` 打印底盘 3 项与云台 5 项默认配置；未知命令回 `Command not recognised.`；`abc`+3 个退格+`d` 正确回显 `abcd`
- 控制台既有行为确认：无 Tab 补全（FreeRTOS+CLI 本就不提供），输入达 64 B 上限后静默丢字符，粘贴多字符按一个 USB 包一个字符处理会截断
- 遗留（非阻塞）：上电问候 `Please press ENTER to activate this console.` 必然丢失，因为 `Task_cli`（Normal）先于 `red_led_task`（Low）运行、此时 USB 未初始化；接终端后按一次回车即可见到 banner。若要上电即见问候，需把 `MX_USB_DEVICE_Init()` 前移到 `Task_Init` 或 `main()` 的 USER CODE 2

## 2026-11-28 虚拟串口控制台按参考工程落地

- 参考工程修正为 `F:\RM\未命名文件夹`；其 USB 虚拟串口是调试控制台（`bsp/usb.c` + `component/FreeRTOS_CLI` + `task/cli.c`），上位机/AI 链路走 UART + DMA（`device/ai.c`），不是 USB，故本轮只搬控制台，ROS2 二进制帧推迟到有上位机时再加
- 新增 `User/bsp/usb.{c,h}`：`BSP_USB_ReadyReceive/ReadChar/Printf`、128 B 接收与 1024 B 发送缓冲、静态 `BSP_USB_Transmit` 端点忙 3 次重试；`User/bsp/bsp.h` 增加 `SIGNAL_BSP_USB_BUF_RECV`
- 新增 `User/component/FreeRTOS_CLI.{c,h}`：FreeRTOS+CLI V1.0.4 原样引入，仅把 `#include "FreeRTOS_CLI.h"` 改为 `component/` 前缀
- 新增 `User/task/cli.{c,h}`：`Task_cli` 逐字符读写循环、`rm>` 提示符、退格与回车处理，注册 `stats`（任务状态/优先级/剩余栈/堆）与 `config`（底盘与云台默认配置，浮点按定点整数输出）两个命令；`help` 由组件内置
- 删除上一轮自造的二进制链路 `User/bsp/bsp_vcp.*`、`User/device/ros_bridge.*`、`User/device/host_link.*`、`User/device/host_protocol.h`、`User/task/comm_task.*`（均为本会话创建、未提交）；保留 `User/component/crc16.*` 供后续二进制链路复用，当前无调用、由链接器回收
- `User/task/user_task.{c,h}` 与 `User/task/init.c`：`attr_comm` 改 `attr_cli`（静态栈 2048 字节）、`TASK_INIT_COMM_THREAD_FAILED` 改 `TASK_INIT_CLI_THREAD_FAILED`、`task_runtime.thread.cli`，失败回收路径同步
- `Src/usbd_cdc_if.c`、`Inc/usbd_cdc_if.h` 仅改 USER CODE 区：`CDC_Init_FS` 只设置接收缓冲为 `usb_rx_buf`，`CDC_Receive_FS` 补 `\0` 后置 `SIGNAL_BSP_USB_BUF_RECV`，`CDC_Transmit_FS` 拷入 `cdc_tx_pending` 并保持 PRIMASK 临界区，新增 `CDC_ReadyReceive()`
- 与参考工程的三处差异：`CDC_Transmit_FS`/`CDC_ReadyReceive` 增加配置态与长度上限检查（USB 复位、断开发生在中断里，控制台任务可能在枚举期间提交）、`BSP_Delay` 换 `BSP_TIME_Delay`、命令集裁掉 `cali-gyro`/`set-mech-zero`/`set-gimbal-limit`/`endian`（依赖参考工程配置存档与云台标定接口）
- 控制台栈 2048 字节高于参考工程的 1024 字节：调用链最深 `Task_cli → BSP_USB_Printf → CDC_Transmit_FS → USBD → HAL_PCD → USB_EPStartXfer`，`.su` 实测各段 40/24/48/32/48 B，另加 `snprintf` 与 FreeRTOS_CLI 解析路径，留一倍余量
- 验证：`cmake --build --preset Debug` 通过，RAM 56584 B（43.17%）、FLASH 144652 B（13.80%）；新增静态占用为 `usb_rx_buf` 128 B、`usb_tx_buf` 1024 B、`cdc_tx_pending` 1024 B、`cOutputBuffer` 512 B、`cli_task_stack` 2048 B；`nm` 确认 CubeMX 生成的 `UserRxBufferFS`/`UserTxBufferFS`（各 2048 B）已被 `--gc-sections` 回收；排版扫描 0 违规；`arch-check --all` 仅剩既有的 `User/module/gimbal.c` 1152 行 ARCH-5
- 未烧录、未接 USB 主机实测：枚举、终端交互、栈高水位与命令输出均待上板验证；控制台按“一个 USB 包一个字符”设计，粘贴多字符会被截断，这是参考工程既有行为

## 2026-11-17 云台业务层 gimbal.c 两轮精简

- 纯重构 `User/module/gimbal.c`：HEAD 969 行 → 第一轮 912 行 → 另一会话加入 pitch 重力前馈 983 行 → 本轮 910 行；接口、结构体字段、config.c 参数、任务层与底层未改
- 本轮压缩 11 个私有辅助函数的 Doxygen 块、前馈选择 switch 改等价 if、IMU 首帧就绪改三目、本地 relax 命令单行初始化；未新增判空/isfinite/范围检查/保护性 return
- 主机差分回归（基线 983 行对精简版 910 行，驱动启用 pitch 重力前馈，种子 1～3 各 2 万周期 + 边界序列共 61361 行输出）逐字节一致，均 19,110,802 字节、SHA256 前缀 441fab8714d79763
- ARM `-Wall -Wextra -Werror -fsyntax-only` 零警告；Debug 链接通过 RAM 50704 B、FLASH 132848 B；排版 0 违规；HW/SPEC PASS，ARCH 经 Bypass 单跑 0 violations
- 已知差异：非法 `imu_state` 枚举值不再归一为 FAULT（不可达）；`frame_time_us` 哨兵理论碰撞；均未烧录、未实物验收
- `gimbal.h` 的 `pitch_gravity_*` 字段与实现来自另一会话的未提交改动，本轮未修改其语义；证据见 docs/validation/gimbal_simplify_20261117.md

## 2026-11-17 pitch 重力前馈接入与标定方案

- 用户要求按现有关环效果拟合重力前馈、不单独辨识负载质量：采用 `A·cos(θ - θ₀) + i₀`，θ 取 IMU 大地系俯仰角，质量与重力加速度、质心力臂、力矩常数、减速比合并为唯一幅值 A
- `gimbal.h` 新增 `pitch_gravity_enabled`、`pitch_gravity_current_a`、`pitch_gravity_angle_deg`、`pitch_gravity_bias_a`；全零即关闭，接入阶段 `config.c` 未改、改动前后行为逐位一致
- `gimbal.c` 新增入口集中校验与 `Gimbal_CalcPitchGravity`，前馈叠在速度环输出后、`max_current_a` 限幅前，与 yaw 摩擦补偿并列；输出仍由 `DumpOutput` 唯一闸门放行
- 标定用线性最小二乘解 `(a, b, c)` 再换算 `A/θ₀/i₀`：±20° 行程内 `(cos, sin, 1)` 条件数 9833，参数不可辨识但预测可辨识（σ=0.01 A 时预测误差约 4%），不得做非线性迭代
- 现有关环中 pitch 角度环 `i=0` 且 `i_limit=0` 积分永不累积，重力实际由速度环积分承担，上限 `1.4×0.5=0.7 A`；历史 `pitch_hold_torque_20261111` 的一阶模型不可辨识源于积分饱和右截断，那批数据不能复用
- 证据：ARM `-Wall -Wextra -Werror` 零警告，User 层 35 个翻译单元重编 0 失败，链接 ELF 1,950,096 B、RAM 50704 B、FLASH 132848 B；排版 0 违规；ARCH/HW/SPEC 通过；最坏控制链静态栈约 960 B 对 3072 B
- 上板标定完成：正反向平均后重力负载 **-0.469±0.011 A**（-6°…+19°），在 ±20° 行程内基本恒定；同一批点拟合 cos 的 RMS 相对常数模型只改善 3.5%，A 与 i₀ 的分配对区间内预测影响不超过 0.028 A，**cos 形状不可辨识**
- 静摩擦主导误差：单点保持电流不确定度 ±0.15 A 量级，且纯 P 角度环下速度环积分由逼近历史决定，同一角度可并存多个静摩擦平衡点；正反向平均是唯一可用的抵消手段
- 恒速方案只有 ANGLE 模式 INCREMENT 慢速斜坡（1°/s，正反向各 30 s）可行；SPEED 模式恒速因 P 增益仅 `k·p`=0.45 A/(rad/s) 没有刚度而跑飞，把 `speed_pid.i` 提到 2.0 也无效；改 `gimbal_command.mode` 会触发 `Gimbal_EnterRunning` 清积分，预置积分必须在切换之后单独写
- 最终固化 `A=0.47 A、θ₀=180°、i₀=0`（等价 `i_ff=-0.47·cosθ`，满足 `A+|i₀|≤max_current_a`），已追加进 `config.c` 的 `gimbal_config` 并烧录；复位后从 Flash 载入实测 `enabled=1`、`A=0.47`、`config_valid=1`、两轴 RELAX
- 前馈的实际收益是恢复积分余量而非修正角度曲线：同向逼近下速度环积分占用从 `i_limit` 的 80-89% 降到 0-34%，可用余量从约 0.16 A 恢复到约 0.92 A
- 固化后 ELF 1,969,116 B、RAM 50704 B / 38.68%、FLASH 132848 B / 12.67%（与改动前一致，只改常量内容未改布局）；运行时栈高水位仍未实测
- 空转判据：`output_current_a` 应严格等于 `-0.47·cos(angle_deg)`；实测 24.53° 时 -0.4276 A、29.25° 时 -0.410 A，与公式逐位吻合即说明 PID 贡献为零
- 证据见 docs/validation/pitch_gravity_feedforward_20261117.md 第 10-12 节，原始数据 pitch_gravity_sweep/ramp/constspeed_20261117.csv

## 2026-11-17 pitch 重力前馈的开环用法与失能语义

- 澄清一个易误判点：**遥控失能或失联后云台不是开环，而是零电流**。`Cmd_ParseGimbal` 在 `!rc_valid`、`!rc->header.online` 或超过 `DR16_RECEIVER_OFFLINE_TIMEOUT_US` 时把命令整体初始化为 `GIMBAL_MODE_RELAX` 并返回 false，`run_requested` 随之为 false，`Gimbal_StopAxis` 把 `output_current_a` 清 0，`Gimbal_DumpOutput` 只对 `GIMBAL_AXIS_RUNNING` 放行
- 因此 RELAX 下 `Gimbal_RunAxis` 根本不被调用，写在它内部的重力前馈连计算都不会发生；失能零输出是刻意安全设计，不是缺陷，不要为让前馈在失能时出力而放宽 `Gimbal_StopAxis` 的输出闸门
- 真正的开环重力补偿做法：`gimbal_command.mode = GIMBAL_MODE_SPEED`（`rate_rad_s = 0`）让轴保持 RUNNING，再把 `gimbal.config.pitch.speed_pid` 的 `k/p/i` 全部写 0。`PID_Calc` 在 `k=0` 时 `k_err = 0`、`i_out = pid->i × 0 = 0`，输出恒 0，于是 `output_current_a` 只剩 `-0.47·cosθ`
- 配置校验允许零增益：`Gimbal_IsGainValid` 只要求 `isfinite && gain >= 0 && gain <= GIMBAL_MAX_GAIN`，`out_limit` 仍须大于 0，所以清零 `k/p/i` 不会让 `config_valid` 转假
- 开环实测（2026-11-17）：24.53° 时 `I = -0.4276 A`、29.25° 时 `I = -0.410 A`，10 s 内角度漂移小于 0.01°，说明前馈单独就能托住云台
- 任意角度都是平衡点的原因：前馈在整个行程内近似常数，0° 时 -0.470、±10° 时 -0.463、±20° 时 -0.442，与实测重力负载 -0.469 的残差最大只有 0.027 A，远小于静摩擦带 0.09～0.15 A，摩擦把它粘在原地
- 开环的固有代价：没有任何阻尼，快速推一下松手会滑行一段才被摩擦停住；顶住机械限位时前馈仍持续输出约 0.44 A 且没有退让，长时间顶死会让电机和驱动发热
- 开环增益只在 RAM 修改，断电重启自动恢复 Flash 里的 `0.45/1/0.5`，不会改坏固件；退出时把 `gimbal_debug_enabled` 置 0 交还遥控
- 该节结论来自只读代码加 RAM 写入实测，未改变任何源码或 `config.c`

## 2026-11-19 云台 yaw 角度环摩擦前馈门控与 500 Hz 片上辨识

- 探针链路抖动是辨识精度的天花板：6 变量约 55 Hz、间隔中位数 16 ms 但 p95 29 ms、16% 超过 25 ms，角度环闭环拟合最好只到 87.8%（原始）/94.2%（8 Hz 平滑）
- 新增 `User/task/gimbal_debug_log.{c,h}`：`Task_motor_gimbal` Control 后按 500 Hz 记录 `{角度指令, IMU 世界角, 世界系角速度, 输出电流}`，4096 样本约 8.19 s，写满自动停；`read.js --snapshot-csv` 分 16 片导出
- 500 Hz 实测（原参数）：8 次 ±4/±3° 阶跃超调中位 25.9%（18.9–27.3%）、上升 66 ms；12 次系综平均超调 20.4%；IMU 角与编码器机械角差值恒定（std 0.033°），排除底座反冲
- 闭环辨识（500 Hz）：3 阶拟合 94.57%、直流增益 0.984、极点 `-7.842±31.42i`/`-22.8`；平台残差 0.113° 来自 4.5 Hz 摩擦极限环、过渡残差 0.199° 来自黏滑，属机构非线性
- 辅助结论：IMU 解算角相对角速度积分仅滞后 5.0 ms（不是滞后源）；速度内环极点由旧 33.684 rad/s 提升到约 40 rad/s（40 Hz 低通无陷波取代 20 Hz+陷波）
- 超调根因：`Gimbal_CalcYawFriction` 用目标速度而非实测速度，阶跃时目标冲到 1.4 rad/s，前馈给出约 0.26 A 同向推力并持续整个接近段；关前馈后超调 25.9%→12.6%，用户记忆中的「约 8%」对应「前馈关 + 略高阻尼」的 7.6%
- 修复：`gimbal.c` 新增 `Gimbal_FrictionFade`，目标角速度 ≤0.2 rad/s 全量、≥0.6 rad/s 全关，方向仍取目标速度；按速度差淡出的写法实测只到 15.7%，不采用
- 门控后实测：Kp20/Kd1.0 超调 10.3%、静差 0.19°、上升 113 ms；增益扫描综合最优 **Kp24/Kd1.2（p=1.2、d=0.06）** 上升 99 ms、收敛 336 ms、超调 11.1%、静差 0.21°；Kp32 以上上升 67 ms 但超调回到 15–19%，不采用
- RAM：记录缓冲 4096×16 B=64 kB 使 RAM 由 50840 B（38.79%）升到 116384 B（88.79%）；新增编译开关 `MOTOR_GIMBAL_ENABLE_DEBUG_LOG` 默认 0，正式固件回到 50840 B（38.79%），辨识时置 1 重新构建
- 证据：辨识固件 SHA `2fc07f45…`、正式固件 SHA `d63b72734505e5a9044c38a9c8c481957d17087f64e1eed982544f4aef6f3012`，均 Programming Finished / Verified OK / firmwareConsistency match；静态栈 `Gimbal_DebugLog_Push` 48 B、任务链约 0.9 kB 对 3072 B
- 用户确认固化：`config.c` 的 `gimbal_config.yaw.angle_pid` 改为 `p=1.2`/`d=0.06`（Kp24/Kd1.2），pitch 未改；固化固件已烧录（SHA `b8bfbcfc38563074f1177e02d844ec5dff5e82dd9576b673a318dead6ac1ab5b`），复位后回读 p=1.2、d=0.06、`firmwareConsistency: match`。未验证：运行时栈高水位、门控阈值扫描、打靶/连续跟踪/大信号饱和反向工况
- 详见 docs/validation/yaw_angle_ff_gate_20261119.md

## 2026-11-11 拨弹五齿完成撤驱与未完成恢复重计

- 后续实物复现仍不停转，上一轮合成到位回归不能代表机构已修复。实际 20.042 s、250 点均为下位，无完成或齿间阶段，到位计时采样全为 0，反馈资格反复失效恢复并重计五发
- 现场输出轴速度反馈 -576.86～+410.06 rpm，候选电流 ±10 A，纯角度环开启、速度环关闭；先完成单齿闭环稳定性整定再验收五齿，不能仅改计数分支继续宣称解决
- 固件一致性 match，结束用户回上位后读到 RELAX、零转速；本次只读未改参数或环路。现场证据见 docs/validation/feeder_nonstop_live_20261111.md/.csv/.json

- 用户确认五齿实际到位为一组完成依据，选择未完成的组反馈恢复后自动从当前位置重新计五齿，不要求先回中
- 最后一齿满足既有到位判据即完成并撤驱；持续下位、位置扰动及反馈失效恢复均保留完成状态，不再追加，回中取消当前组并撤驱
- 恢复原有 10 ms 反馈帧龄边界，保留低 32 位时间戳回绕；未增加单齿执行超时、结构体字段或故障锁存，默认单角度环与 config.c 参数未改
- 真实控制链主机回归 52512 条断言、13 个完成组，ARM 三文件严格语法、Debug 构建及 ARCH/HW/SPEC 通过；RAM 50416 B、FLASH 130512 B
- 拨弹静态栈 1024 B，Task_motor_trigger 为 192 B、Feeder_Control 为 216 B、PID_Calc 为 72 B；尚无新固件运行时高水位，未烧录或实物验收
- 反馈反复异常且每次都未完成时可以累计超过五齿，此为用户确认的重新整组行为；默认单角度环开火中的过冲仍待实测
- 证据见 docs/validation/feeder_group_recovery_20261111.md

## 2026-11-11 云台任务栈扩容记录

- `User/task/user_task.c` 中 `motor_gimbal` 已改为 3072 字节静态栈和静态任务控制块，替代原 1024 字节动态栈配置
- 当前 Debug `.su` 静态报告中 `Task_motor_gimbal` 为 368 字节，`Gimbal_Control` 为 288 字节
- `Gimbal_RunAxis` 为 112 字节，`PID_Calc` 为 72 字节；以上数据用于静态风险核对
- 历史现场证据显示原 1024 字节栈不足并破坏相邻 FreeRTOS 控制块
- 新配置已完成构建和 ELF 符号核对，但尚未用新固件完成板上运行时高水位复测

## 2026-11-10 拨弹取消单齿超时

- 用户要求移除单齿执行满 1 秒后锁存 FEEDER_FAULT 的逻辑，防止尚未到达角度目标便被撤驱
- 单齿未到位时继续保持 FEEDER_RUNNING 并计算角度环；满足既有角度、低速和连续确认时间后推进齿间阶段，`step_elapsed_s` 仍用于组内进给频率
- 主机真实模块验证固定反馈保持 3.2 秒仍持续运行，随后反馈到达目标可正常完成单发，持续开火不重复；Debug 构建、ARM 严格检查与 ARCH/HW/SPEC 通过
- 未改变遥控安全档、反馈离线、人工释放取消和其他故障撤驱；未烧录或写目标 RAM，堵转机构将持续保持角度环，实际电机温升和安全性尚待上板评估
- 详见 `docs/validation/feeder_loop_enable_20261110.md` 的取消超时补充记录

## 2026-11-10 拨弹环路在线使能

- 用户确认新增角度环与速度环使能接口，复位默认角度环开、速度环关；单发和五连发位置 PID 直接输出 A，关闭速度 PID，开启速度环后恢复串级
- `feeder_angle_loop_enabled`、`feeder_speed_loop_enabled` 是独立 `volatile bool` 在线入口；未新增结构体字段。模式改变取消当前定量发射并清理控制历史，完成后须释放请求才能重新触发
- 单角度环有效输出限幅为位置 PID `out_limit` 与 `max_current_a` 的较小值，仅应用于模块持久周期快照；连续进给要求速度环使能，安全撤驱仍由状态机和 `Feeder_DumpOutput` 保证
- 主机真实模块回归 2989 条断言通过，涵盖角度安培直出、四种开关组合、串级恢复、单发/五发、限流、反馈失联和安全输出；Debug 构建 RAM 50416 B、FLASH 130304 B，ARM 严格检查与 ARCH/HW/SPEC 通过
- `config.c` SHA256 保持 `48A26D9EE250A2F3012D0D1CC21E927F7955264FAB6013C6653CC3EA5CD4DA7D`；验证记录见 `docs/validation/feeder_loop_enable_20261110.md`
- 未烧录或写目标 RAM；位置 PID 原用于 rad/s，独立角度模式改为 A，需上板前按电流单位校准，机构出力和到位行为尚未实测

## 分步验证与本地 Git 提交

- 后续每完成一个独立实现步骤，必须先完成代码复核以及与风险相匹配的编译、静态检查和测试，记录命令、结果与验证边界
- 验证通过后立即创建该步骤的本地 Git 提交，再继续下一步；用户已授权此流程，无需逐次询问是否提交
- 验证失败时先修复并重新验证，不得把未通过的步骤提交为已完成；需要上板实测而尚未执行的项目必须明确记录，不得以编译通过代替
- 提交只暂存该步骤相关文件或差异块，不得夹带其他未完成工作；提交主题和正文使用简体中文，不自动推送远端

## 底盘重新开发前必读

- 重新开始底盘开发、修改底盘控制或接入遥控器前，必须先完整阅读下方“底盘当前进度”，再核对相关源码和最新验证记录。
- 开发前应向用户简述当前停留阶段、本轮目标及尚未验证的事项，避免重复实现已有功能或把软件验证当成整车验收。
- 后续底盘工作完成并取得验证证据后，必须同步更新本节进度、剩余问题和下一步；历史结论与当前源码不一致时以核对结果为准。
- 本节记录进度和后续建议，不扩大根目录 `AGENTS.md` 规定的源码修改授权范围。

## 底盘当前进度

### 2026-11-11 底盘跟随改为独立角度 PID

- 用户选择方案 A 并授权实施，跟随配置统一放入 chassis.config.follow_pid，角度与相对角速度观测公开，PID 历史与持久配置快照位于 chassis.c 私有上下文，仅支持工程单一底盘实例
- 采用现有 KPID 的 SET_D 模式，输入弧度、输出归一化 wz，初值 k=1、p=0.5、i=d=0、i_limit=0、out_limit=0.3、d_cutoff_freq=-1、range=2π；直接转速微分不经过组件微分低通，参数属于首轮整定值
- 反馈入口更新机械观测，Control 负责 FOLLOW/SPIN 平移转换与跟随计算，不回写命令；在线参数在入口快照、校验与同步，退出跟随清历史，DumpOutput 保持唯一输出闸门
- 源码改动为 chassis.c/.h、config.c 跟随追加项、motor_chassis.c/.h；已有四轮、拨弹及云台配置值保留，未改 BSP、设备、通用 PID、CAN 或 CubeMX
- 模块 17,719 条断言、任务 17 场景 1,020 周期及 6,768 条断言通过，ARM 严格检查、Debug、格式与 ARCH/HW/SPEC 通过；RAM 50,616 B、FLASH 131,612 B
- 底盘任务配置栈 1024 B，Task_motor_chassis 静态帧 144 B、Chassis_Control 静态帧 208 B；无本次固件运行时高水位，未烧录、未写目标 RAM、未实车验收
- 剩余问题与下一步：先架空核对方向、限幅及栈高水位，再落地对比 ±10°、±30° 和连续转动，按角差、wz、四轮速度及电流录波决定 I/D；软件验证不能代表跟随手感改善
- 证据见 docs/validation/chassis_follow_pid_20261111.md，方案见 docs/workflows/2026-11-11_chassis_follow_pid_plan.md

### 2026-11-10 摩擦轮安全撤驱与一秒启停

- 本节更新摩擦轮行为，替代下方“遥控映射同步与五连发”中的安全档持续零速闭环描述
- 用户确认右拨杆上位安全立即关闭速度环并输出零电流；中位备弹和下位开火继续请求 8000 rpm
- 用户授权修改 shoot.c、shoot.h 并确认在 Shoot_t 末尾增加 ramp_target_rpm[2]、ramp_rate_rpm_s[2]，两轮目标变更从各自当前平滑目标用一秒线性过渡
- 半程停止、停止中重启、单轮改目标独立计程；重复命令及 PID 在线改参不重新开始斜坡，差分前馈使用平滑目标
- 安全、缺命令、单轮反馈失联与故障不等待缓停止；仍使能的零速命令才经一秒降到零，结束后保留零速闭环
- Debug 构建、三份 C 文件 ARM 严格检查、ARCH/HW/SPEC 和主机 41968 条断言通过；config.c 字节未改
- 证据见 docs/validation/shoot_safe_and_ramp_20261110.md；未烧录或写目标 RAM，实际启停曲线与安全档震动消除待上板验证

### 2026-11-10 遥控映射同步与五连发

- 用户确认当前工程按参考映射调整：右拨杆上位安全、中位备弹、下位开火；单发、五连发与持续连发接口保留，默认五连发。左拨杆不参与射击，右摇杆只控制云台
- 五连发逐齿实际到位后推进，共五齿；完成后持续下位不重复，回中立即取消剩余，重新备弹后才能触发。初次下位、模式切换、失联恢复保持下位及输出发布失败均不会续打
- 左拨杆上位四轮零速闭环刹车、中位跟随、下位以云台为平移坐标并顺时针自旋；底盘架空调试只接管自旋档
- 摩擦轮安全档持续 0 rpm 闭环，中位备弹和下位开火保持 8000 rpm；失联或缺少新命令撤驱。移除冲突的定时撤驱逻辑
- 云台正常遥控下两轴角度环和速度环默认使能，遥控来源开关及独立手动调试入口保留
- 复用结构体、不改 `config.c`；增加五连发枚举、底盘自旋枚举和遥控模式入口 `feeder_remote_fire_mode`，取值 0 连发、1 单发、2 五连发，默认 2
- Debug 构建、六份 C 文件 ARM 严格语法、ARCH/HW/SPEC、格式检查通过；主机回归 34 组、41085 条断言通过，`config.c` 与基线字节一致
- 证据见 [remote_mapping_burst_20261110.md](docs/validation/remote_mapping_burst_20261110.md)。未烧录或做实物验证，发数、拨弹、方向与制动效果待上板确认

### 2026-11-10 射击拨杆解耦与云台遥控闭环开关

- 用户确认修改 module/cmd.* 和 User/task 对应编排，不新增结构体、不改 config.c；右拨杆上位单发、下位连发、中位待机，与左拨杆解耦，启动和单连发切换仍须右摇杆回中
- 单发沿用右摇杆向上端部请求、到位逐齿和长推重复，连发沿用双向速度比例；上下射击档均请求摩擦轮 8000 rpm，中位沿用当前工作树的制动时长，本次未修改 motor_shoot.c
- 遥控正常通信时不再依赖拨杆使能云台，默认两轴角度速度串级；新增 volatile bool 标量 gimbal_remote_speed_loop_enabled、gimbal_remote_angle_loop_enabled，默认均 true，仅正常遥控来源生效，关闭速度环撤驱，关闭角度环保留速度环
- 单轴隔离仍用 gimbal.config.yaw.enabled、pitch.enabled，保留 RAM config 与周期快照；手动 gimbal_debug_enabled 独立来源保持原行为
- Debug 构建、三份 C 文件 ARM 严格检查、ARCH/HW/SPEC、格式和主机回归通过；正弦编译开关两种配置各 29 组、193 条断言，验证记录见 docs/validation/remote_shoot_gimbal_20261110.md
- 本次未烧录或写目标 RAM，实物拨杆切换、射击、云台在线起控及停机效果待上板；已有 config.c、gimbal.*、motor_shoot.c、硬件 spec 和数据文件差异未纳入本次改动

### 2026-11-10 四轮前馈多速度验证与调试入口

- 本节是当前最新状态，下方同日正向 30 rpm 整定记录保留为历史阶段
- 源码仅修改 User/task/motor_chassis.c、motor_chassis.h，新增 volatile 标量 chassis_debug_speed_enabled 和 chassis_debug_speed_rpm，复位均为零，无新增结构体；仅遥控解析为自旋档时接管纯旋转，停止、跟随和失联仍由原命令与模块链处理
- Debug 构建、ARM 严格检查、31 组主机回归、格式和 ARCH/HW/SPEC 通过；实现提交 256754f。EmberProbe program/verify/reset 成功，固件 SHA-256 为 6649a5a25caf3901f78247042908612d4d35042e375f90fdae8a41e36b939e59
- 架空实测双向 10/20/30/40/60/100/150 rpm 及零速，共 1760 个样本，固件全部 match。前馈系数、P=0.20、I=D=0、10 A 限流保持原值，没有修改 config.c 或 RAM config
- 双向 20/30 rpm 已测点最大平均误差分别为 0.556/0.321 rpm；左后轮在双向 40/60/100/150 rpm 的最大平均超速分别约 1.29/2.70/6.32/11.07 rpm，固定系数不适合全速度范围通用
- 右前轮双向 10 rpm 原始速度标准差约 4.3 rpm；零速标准差 5.66 rpm、范围约 -8.64～+8.28 rpm、电流指令峰值 1.64 A。零目标前馈为零，需独立排查低速闭环，不能仅按平均速度判断平稳
- 结束后已通过 EmberProbe 写入并独立读回 enabled=0、speed_rpm=0，系数未改；遥控仍在下位，四轮恢复正常遥控 +30 rpm 目标，调试关闭不等同于停机
- 详细误差表、CSV、JSON 和图见 docs/validation/chassis_feedforward_multispeed_20261110.md；后续先处理右前轮低速波动，再比较摩擦项和速度项或分段前馈。大于 150 rpm、低于 10 rpm 的非零点、落地负载及实物遥控停机时延未验收

### 2026-11-10 四轮速度前馈架空整定

- 用户要求直接调试前馈，按已说明的模块修改方案接入四轮独立速度前馈，源码仅修改 User/module/chassis.c、chassis.h，所有既有结构体与 config.c 保持原样
- 在线入口 chassis_speed_feedforward_gain_a_per_rpm[0~3] 依次为左前、左后、右后、右前，单位 A/rpm，启动初值为 0.0137、0.0231、0.0097、0.0092，零表示关闭对应前馈
- 前馈采用换向保护及斜坡后的目标，和 PID 电流合成后统一滤波与最终限流；Control 入口逐周期读取并集中校验系数快照，非法值通过 config_valid 和既有状态机进入四轮安全输出
- 同一新固件零前馈基线平均为 27.99、26.68、28.53、28.51 rpm；保存系数并烧录复位后平均为 30.00、30.08、29.85、29.88 rpm，目标均为 30 rpm，P=0.20、I=D=0、限流 10 A
- 真实模块主机回归 28 组、26233 条断言通过，包含零前馈与原实现 2000 周期差分、正反向、斜坡、最终限流、非法改参、周期快照、单轮离线与恢复；ARM 严格检查、Debug 构建及 ARCH/HW/SPEC 通过
- EmberProbe 通过已有工作区 full 授权完成 program/verify/reset 及非停机 RAM 调参，最终 ELF SHA-256 为 56ab4b9d1796c2adc864a01dd5b7701d411fd08865eb7ab0336adcb1c7c06107，采样与固件 match
- 证据见 docs/validation/chassis_feedforward_20261110.md、配套 CSV、JSON 和曲线；自动审批拒绝清理临时主机测试，User/task/.chassis_ff_host 暂时保留且不纳入提交，用户已有其他测试目录保持原状
- 当前仅完成四轮架空正向 30 rpm 实测，原始轮速仍有波动；下一步验证反向、多转速、启停和落地负载，未验证部分不得套用本次平均误差结论

### 2026-11-09 底盘每轮电流边界改为 10 A

- 用户要求将底盘 M3508 电流限幅设为参考工程 20 A 的一半，chassis_config.max_current_a 和 wheel_speed_pid.out_limit 均由 4 A 改为 10 A，集中说明同步更新
- RAM 可调 config、Control 入口快照、PID 持久参数引用及 DumpOutput 闸门保持原实现；未调整速度、斜坡或 PID 增益
- config.c ARM 严格检查、Debug 构建、格式及 ARCH/HW/SPEC 门禁通过；未新增或删除防御性检查，无临时测试文件
- 本次未烧录、未写目标 RAM，10 A 为新固件默认值，真实电流与整车响应待上板验证；详见 docs/validation/chassis_current_limit_20261109.md

### 2026-11-09 摩擦轮回中后定时 3 秒撤驱

- 用户确认取消下方正负 1 rpm、连续 20 ms 的停稳判据，改为下位回中位开始计时，0 rpm 闭环制动满 3 秒后关闭速度环
- 首次零速使能命令以完整单调微秒时间记起点，重复零目标、转速波动、反馈缺失和空命令邮箱不重置；满 3 秒当周期提交失能，模块清除 PID 历史，DumpOutput 输出零电流
- 持续中位保持撤驱，下位非零目标取消制动并重新运行，下次回中重新计时；上位或遥控失效继续立即撤驱，空命令邮箱本周期仍按原规则失能
- 源码只修改 User/task 的定时编排及相关注释，无新增结构体，未修改 config.c、模块、PID、BSP、设备或 CubeMX
- 真实摩擦轮任务、模块、PID、滤波及配置主机回归 12 组、110869 条断言通过；两份任务 ARM 严格检查、Debug 构建、格式及 ARCH/HW/SPEC 门禁通过
- 证据见 docs/validation/shoot_timed_brake_20261109.md；本次未烧录、未写目标 RAM，新行为尚待上板确认，3 秒内仍使用原参数进行零速闭环

### 2026-11-04 摩擦轮停稳后关闭速度环

- 本节替代下方持续零速保持策略：下位回中位先以 0 rpm 目标闭环制动，两轮转子速度绝对值均不超过 1 rpm 且各自连续新反馈覆盖 20 ms 后，下周期提交失能并清除 PID 历史，最终电流指令归零
- 已撤驱时持续中位、外力带转和偶发空命令不重新使能；下位非零目标重新加速，上位和遥控失效仍立即撤驱
- 停稳确认由 motor_shoot.c 内私有枚举编排，复用模块校验结果和反馈源时间，缺帧、超速或异常重新确认；无新增结构体，config.c、模块、PID、设备层和 CubeMX 未改
- 20 组真实任务及模块主机回归通过，包括非零积分残留归零、双轮不同源时间、单点过零、缺帧与重复帧、故障、停稳后外力扰动和重新加速；两份 C 文件 ARM 严格检查、Debug 构建及门禁通过
- 证据见 docs/validation/shoot_stop_disable_20261104.md；1 rpm、20 ms 为首版判据，尚未烧录或实物验证，软件零电流指令不代表真实电流瞬时为零

### 2026-11-04 摩擦轮下位回中位零速制动

- 右拨杆下位继续双轮 8000 rpm；从下位回中位保持 enabled=true、目标为 0 rpm，中位持续零速闭环，拨弹仍待机撤驱
- 中位回下位重新加速；上位或遥控失效清除运行记忆，上电即在中位及失效后直接回中位均不使能
- User/task/motor_trigger.c 私有三态命令转换复用 Cmd_ParseFeeder 已校验档位，不新增结构体；user_task.h 同步邮箱说明，config.c、PID、模块与底层源码未修改
- 实际命令、任务、Shoot 和 PID 主机回归 13 组通过；8000→0 时合成高速反馈得到每轮 -3 A 限幅输出，停稳后保持 SHOOT_RUNNING，正反向扰动均产生反向电流
- Debug 构建、ARM 严格语法检查、格式与 ARCH/HW/SPEC 门禁通过，证据见 docs/validation/shoot_zero_speed_hold_20261104.md
- 尚未烧录或运行真实电机；停稳耗时、零速抖动与反转需要上板测量，软件限流结果不代表实测电流

### 2026-11-04 拨弹按实际到位逐发推进

- 本节为当前拨弹行为，下方早期速度调试、手动角度调试和逐齿节拍记录保留为历史，不再代表当前模式 1
- 用户确认方案 A 及修改 User/module/cmd.*、feeder.* 与 User/task/motor_trigger.*：Cmd_Feeder_t 保存拨杆顺序，Feeder_Command_t 新增 fire_mode、single_fire，Feeder_Internal_t 新增单发阶段和两项计时；Feeder_t、Feeder_Config_t 与 config.c 保持原样
- 右拨杆先下位，之后观测左拨杆从非上位切到上位选择单发；左拨杆预先在上位不直接进入单发，启动和模式切换要求右摇杆回中
- 单发向上端部使用现有 ch_r_y 的负方向，归一化比例不大于 -0.95 才请求；每发按 direction 推进 360/tooth_count 度，当前八齿对应 45 度，执行期间目标固定
- 到位为 M2006 减速后输出轴环绕角度误差绝对值不超过 0.5 度、绝对转速不超过 1 rpm，连续保持 20 ms；下一发还须满足 1/feed_hz 秒的启动间隔，未完成不积压目标
- 长推逐发重复，松杆后完成当前一齿；左拨杆离开上位选择连发并等待回中，右拨杆退出下位或遥控失联立即撤驱；单发超过 1 s 未完成锁存 FEEDER_FAULT，只有待机档解除
- 角度不连续、反馈超时或命令发布失败会取消旧单发阶段，恢复后捕获当前位置并要求回中；在线 PID 改参保留本发目标及超时计时，不能反复改参绕过超时
- 摩擦轮保持由右拨杆运行档独立使能；feeder_fire_mode 和 feeder_angle_target_deg 改为实际模式与逐发目标观测，不再接受手动模式和目标写入；feeder.config 及 Control 周期快照继续支持在线调参
- 25 类真实命令/拨弹/PID/滤波主机回归、三份 C 文件 ARM 严格语法检查、Debug 构建通过；证据见 docs/validation/feeder_single_step_20261104.md/.json
- 本轮未烧录或运行真实电机，1 rpm、20 ms、1 s 首版阈值仍待实物复核；拨弹一步完成不证明真实弹丸已出膛

### 2026-11-01 拨弹恢复逐齿位置外环

- 用户确认：2006 拨弹在已整定的速度环外重新接回位置环，结构体参照云台单轴与底盘单轮风格重排
- 当前链路为逐齿位置外环（输出轴弧度）-> 速度内环（输出轴 rpm）-> 电流 A，位置参数与速度参数仍取自 `config.c`
- 目标角按 `feed_hz × |摇杆倍率|` 每秒推进一齿，方向由 `config.direction` 决定，首齿立即执行
- 倍率为零（摇杆回中死区）按待机撤驱，避免位置环把转子锁死在齿位顶住弹链；单发/连发档位映射尚未定稿
- 位置环重新依赖角度连续性：`angle_valid` 为假或超过 10 ms 无新帧进入 OFFLINE，恢复后按当前齿位重新捕获
- 取消 `feeder.speed_pid` 嵌套，`speed_pid` 回归 `KPID_t`，观察字段平铺为 `measured_*`、`target_*`；EmberProbe 旧路径需更新
- `Feeder_Command_t.speed_ratio` 字段名保留以兼容命令层，语义改为归一化进给倍率；`config.c`、BSP、设备层、CubeMX 未改
- 编译全部 108 个目标成功，ARM `-Wall -Wextra -Werror -fsyntax-only` 两份修改文件通过；本机 Ninja 链接步骤因响应文件缺失与 cmd 包装挂起，改用同一条 gcc 命令链接成功，RAM 47168 B、FLASH 126328 B
- 证据见 docs/validation/feeder_position_loop_20261101.md；未烧录、未写目标 RAM，方向、节拍、位置环增益与堵转风险待上板

### 2026-11-01 拨弹速度改由右摇杆控制

- 用户要求右拨杆下位时用右摇杆上下控制拨弹速度，中点为零、推到底 +300 rpm、推到头 -300 rpm；整程映射复用 660 满量程与 5% 中心死区
- 新增命令层 `Cmd_ParseFeeder` 与命令结构 `Feeder_Command_t`（mode 加归一化 speed_ratio）；feeder 不再读取遥控快照，也不再依赖 device/dr16.h
- 目标为 speed_ratio 乘 feeder.config.max_speed_rpm，300 rpm 上限仍只在 config.c 定义一处；右拨杆上位和中位为待机档，是 FEEDER_FAULT 的唯一人工解除途径
- 删除 feeder.speed_pid.requested_speed_rpm 调试可写字段，EmberProbe 旧绑定需同步移除；新增 feeder_command 观测入口，每周期被命令层覆盖，调试器写入不作为控制入口
- 顺带删除 User/module/shoot.c 与 config.c 迁移遗留的重复前馈系数定义，修复链接期 multiple definition；该重复定义属上一轮配置迁移遗漏
- Debug 构建成功（RAM 47176 B / 128 KB、FLASH 124984 B / 1 MB），check.py 的 ARCH、HW、SPEC 全 PASS，4 份 C 文件 ARM 严格检查通过，42 项主机断言 0 失败，见 docs/validation/feeder_joystick_speed_20261101.md
- 未烧录、未写目标 RAM；摇杆正反方向、中心死区手感和 300 rpm 实际转速仍待上板验证，不得以编译和主机测试代替实车验收

### 2026-11-01 用户同步 M2006 拨弹速度环参数

- 用户提供的最新 M2006 拨弹速度环参数为 P=0.5、I=0.12、D=0，后续讨论与调参以此组用户记录为准
- 对应在线入口为 feeder.config.speed_pid.p/i/d，仅适用于拨弹 M2006，不同步到底盘 M3508 或摩擦轮
- 本次仅同步记录，未修改 config.c 或初始化逻辑、未写目标 RAM、未烧录，也未回读确认板上数值
- 当前源码仍在 Feeder_Init 中复制 chassis_config.wheel_speed_pid，初始化值 P=0.16、I=0、D=0；用户新参数与固件默认值尚未统一
- 其他参数、限流与限速不由本次消息推断；同步范围和验证证据见 docs/validation/feeder_speed_pid_user_values_20261101.md

### 2026-11-01 纯速度拨弹解除角度连续性耦合

- 现场只读确认当前固件与 ELF 一致，拨弹驱动在线但 angle_lost_count=1、angle_valid=0；模块进入 FEEDER_OFFLINE，0x1FF 的 ID7 电流槽为零
- 原速度模式仍要求角度连续性有效，导致角度丢失后拒绝后续速度帧；现仅在 feeder.c 内接收完整速度帧，保留 10 ms 帧龄和回绕检查，原始角度诊断不清除
- 角度连续性失效时 measured_angle_deg 显示 NaN，速度继续闭环；恢复位置外环前必须重新启用角度连续性要求并重新捕获可信位置
- 本次没有放宽 4 A 电流与 300 rpm 目标边界，没有改 config.c、设备层或通用 PID；现场速度 PID 为 P=0.16、I=D=0，不能据此宣称速度已经整定
- Debug 构建、两份 C 文件 ARM 严格检查通过；旧版 6007 项、新版 6129 项主机断言通过，正常 1000 周期逐位一致，详见 docs/validation/feeder_feedback_speed_only_20261101.md
- 现场读取仅用于确认旧固件故障链，本次修复尚未烧录、未写目标 RAM，真实速度误差与高速闭环待新固件上板验证

### 2026-11-01 拨弹暂时旁路位置环

- 当前仅运行 M2006 输出轴 rpm 速度环，逐齿目标停止推进，位置参数和原有控制状态保留以便后续恢复
- 按用户确认将三个 rpm 字段集中在 feeder.speed_pid 内，requested_speed_rpm 是可写请求，上电为 0，Control 入口每周期只读取一次
- feeder.speed_pid.target_speed_rpm 为限幅后内环目标，feeder.speed_pid.measured_speed_rpm 为实际输出轴 rpm，无效反馈显示 NaN
- 原通用控制器移到 feeder.speed_pid.controller，PID 参数仍引用持久 cycle_config.speed_pid；通用 KPID_t 与 config.c 未改
- 本次嵌套调整通过 Debug 构建、两份 C 文件 ARM 严格检查；迁移前后各 8031 项主机断言及 1000 周期输出逐位一致，见 docs/validation/feeder_speed_pid_nested_20261101.md
- 右拨杆下位使能，其余档位撤驱；正负 rpm 直接指定方向，当前不使用 config.direction 生成目标
- 调参仍使用 feeder.config.speed_pid，限速 300 rpm、限流 4 A，目标差分前馈与 config/cycle_config 快照不变
- Debug 构建、两份修改 C 文件 ARM 严格检查和 30044 项主机断言通过；未烧录、未写目标 RAM、未上板整定
- 验证及新增检查自查见 docs/validation/feeder_speed_debug_20261101.md；未改 config.c、设备层、CubeMX 或摩擦轮

### 2026-11-01 拨弹串级与摩擦轮速度参数同步

- 用户确认扩展既有 Feeder_Config_t、Feeder_t，内部位置 rad，观察字段使用度数，速度内环使用输出轴 rpm
- 拨弹现为逐齿位置外环 rad -> rad/s -> rpm 速度内环 -> 电流 A，10 齿/20 Hz、方向 -1、右拨杆下位与首齿立即不变
- 位置参数复制云台 yaw 角度环并改为 2π 环绕及 300 rpm 换算限幅，速度 PID 复制底盘 k=1、p=0.16、i=d=0、20 Hz，电流上限 4 A
- config 可调副本与 cycle_config 持久快照保留，两环引用快照，失联与改参重捕获；旧归一化电流乘 10 A 链路取消
- 拨弹新增可调目标差分电流前馈，默认零；摩擦轮保留已存在的双轮 rpm 速度环和前馈系数
- 摩擦轮初始化 RAM PID 使用底盘增益，保留 shoot_config 原 8000 rpm、3 A 边界，PID out_limit 相应为 3 A；config.c 原样
- 摩擦轮 CAN2 M3508 设置号 5/6 使用反馈 0x205/0x206 与控制 0x1FF，云台 GM6020 设置号 5/6 使用 0x209/0x20A 与 0x2FE，源码无帧冲突
- shoot、shoot_command、前馈及拨弹度数与 rpm 观察字段已注册 EmberProbe 侧栏，没有启动采样或写目标 RAM
- 摩擦轮当前没有周期命令发布者，缺新命令即失能；本轮未新增遥控映射或调试使能入口
- Debug、三个修改 C 文件 ARM 严格检查及 ARCH/HW/SPEC 通过；拨弹 20089、摩擦轮 9021 项主机断言通过，共 29110 项
- 证据见 docs/validation/feeder_shoot_speed_20261101.md/.json；未烧录，增益仅为参考初值，方向、闭环响应、前馈系数、栈高水位和失联时延待上板

### 2026-10-31 拨弹迁移为独立逐齿位置环

- 用户已授权修改 User/module 并确认复用 _smc 的 Feeder_t、Feeder_Config_t 原字段，config.c 保持不变
- 拨弹独立任务使用 feeder 全局实例，复制参考位置参数 k=12、p=1、i=0、d=0.0450000018，10 齿、20 Hz、方向 -1
- 右拨杆下位持续进给，首齿立即执行，此后每 50 ms 一齿，位置环输出归一化电流再乘 10 A
- trigger_command 沿用既有 RTOS 句柄但元素改为 DR16_State_t，DR16 任务直接分发，拨弹任务独占缓存
- 撤销上一阶段底盘任务的速度命令发布，拨弹不再依赖底盘任务在线，CAN 输出链仍统一合并 0x1FF
- feeder.config 为在线可调副本，Control 入口复制到持久 cycle_config，PID 引用该快照，未增加已确认结构字段
- Debug 构建、六个相关 C 文件 ARM 严格检查、ARCH/HW/SPEC 通过，10522 项主机断言通过
- 已将 feeder、trigger_remote 加入 EmberProbe 侧栏；旧 trigger、trigger_command 全局实例不再存在，新固件生效后使用新入口
- 当前 USB 探针枚举为空，烧录预检缺少可验证物理身份；未烧录、未写 RAM，真实运动、10 A 参考上限、堆栈余量和失联时延待上板验证
- 详细证据见 docs/validation/feeder_migration_20261031.md；接回探针后重新生成具体烧录计划并确认

### 2026-10-31 复用周期遥控快照发布拨弹命令

- 右拨杆下位由底盘任务以 500 Hz 向 trigger_command 邮箱发布输出轴 -120 rpm 请求，其余档位失能
- 遥控有效性复用 Cmd_ParseChassis 的在线和 100 ms 源时间校验，左拨杆档位不影响拨弹使能
- 沿用现有 Trigger_t、Trigger_Command_t、单槽邮箱和缺命令失能规则，无新增结构体或 RTOS 对象
- Debug 构建、三个相关 C 文件 ARM 严格检查、ARCH/HW/SPEC 通过，正式任务与模块的 184 项主机断言通过
- 实测旧固件反馈在线但无命令发布者，速度环 P/I/D 均为零；补齐命令链后默认仍为零电流
- 已核对 Infantry_Robot_smc 和未命名文件夹：均采用逐齿位置环，不能将其位置 PID 直接写入当前 rpm 速度环
- 详细证据见 docs/validation/trigger_remote_20261031.md；未烧录、未写 RAM 增益，真实运动和失联时延待上板验证
- 后续若迁移位置环，先确认 User/module 修改范围及结构体方案；module/config.c 保持不变

### 2026-10-30 底盘向云台显式发布小陀螺状态

- chassis_gimbal 邮箱由 bool 扩展为 Gimbal_ChassisState_t，明确区分四轮离线、在线未自旋和在线小陀螺，无新增结构体
- 小陀螺标志由底盘任务在控制与电流发布后生成：至少一轮有效在线、底盘处于已采纳的 INDEPENDENT 模式且命令 move.wz 非零
- 当前非零自旋命令来自 Cmd_ParseChassis 的左拨杆下位映射；遥控过期、命令未采纳或电流发布失败时不发布小陀螺状态
- 云台缓存完整枚举状态，空邮箱保留上次值，读取错误按离线处理；两种在线状态均清零离线确认，只有离线确认后启用原悬空带转检测
- 保持删除独立高速撤驱，编码器与 IMU 反馈校验、pitch 独立闭环及 RELAX 解除 TRIPPED 的规则不变；config.c 与 RAM 配置快照机制未改
- Debug 构建、四个修改 C 文件 ARM 严格语法检查、ARCH/HW/SPEC 通过；正式底盘与云台任务配合模拟 RTOS 邮箱、生产模块运行的 35 项主机回归通过
- 验证记录见 docs/validation/yaw_chassis_spin_state_20261030.json；临时回归源码和程序已清理，未烧录，未上板确认小陀螺模式切换及悬空检测

### 2026-10-30 yaw 保护改为底盘在线判据并删除独立高速撤驱

- 删除 gimbal_governor、chassis_motion.h、四轮转速观测与旋转意图解析，云台与底盘之间只传递 bool 在线状态
- 按用户确认删除独立高速撤驱：底盘电机在线时的异常高速按小陀螺处理，不再因 yaw 相对转速超过 15 rad/s 持续 0.05 s 撤驱
- 悬空带转：四个底盘电机全部离线持续 1 s 后，编码器与惯性转速差超过 1 rad/s 且上部低于 0.3 rad/s 持续 0.15 s 撤驱
- 撤驱进入 GIMBAL_AXIS_TRIPPED，只作用于 yaw，pitch 继续闭环，不计入锁存故障；右拨杆回中解除，再上拨时捕获当前姿态
- Gimbal_t 保留 chassis_offline_s、yaw_drag_s，删除 yaw_spin_s 及其阈值和计时逻辑；config.c 未修改，chassis_yaw_rad_s_per_rpm 暂无引用
- 本轮 Debug 构建 11/11、gimbal.c ARM 严格语法检查、ARCH/HW/SPEC 通过；生产模块主机回归 21 项通过，覆盖在线正反高速不撤驱、离线确认和悬空撤驱、短时异常复位、pitch 保持、拨杆解除及传感器失效零输出
- 本轮验证记录见 docs/validation/yaw_online_no_spin_20261030.json；临时回归源码及可执行文件已清理，未烧录，需上板验证小陀螺不误撤及单独云台悬空带转阈值

### 2026-10-30 校验边界与 EmberProbe 配置快照

- 四个电机模块 Control 入口复制 RAM config 并集中校验，DumpOutput 仅按运行状态放行；PID 指针继续引用实例内 applied 参数
- 云台新增 control_config 与 config_valid，反馈使用最近一次有效配置，EmberProbe 仍只修改原有 config；方向和零点修改在下次 Control 采纳
- 已删除任务循环固定邮箱判空、下游重复参数校验与输出重复限幅；固定频率改为编译期断言，实际周期和消息读写失败检查保留
- 修复微秒换算约 71.6 分钟回绕并扩展 32 位内核 tick 回绕，补齐启动线程创建结果检查
- config.c、SMC、CAN2 设备 ID 与路由、.ioc 全部未修改；不新增发射或拨弹 device 包装文件
- Debug、ARM 严格语法检查、ARCH/HW/SPEC 通过；四模块 5000 周期、命令 30000 组、INS 10000 次与基线精确一致，配置写入隔离、任务邮箱失败、时间回绕测试通过
- 新增与删除检查、命令及证据边界见 docs/workflows/2026-10-30_validation_boundary_fix.md；未烧录、未运行真实电机或量测任务栈，下一步重新载入 ELF 核实调参与断链停机

### 2026-10-28 四轮观测与云台异常旋转联合识别

- 已接入四轮解码源时间、底盘转速观测、独立云台观测邮箱和旋转意图；FOLLOW 仅预留入口
- 联合残差由独立四轮反馈补偿正常旋转，可疑时限流，持续异常撤驱；观测无效时 yaw 零输出，pitch 独立运行
- 用户已确认观测结构体和设备层源时间发布范围，并补充《底盘几何与运动学参数清单》PDF
- 按有效轮径 153 mm、轮心纵横偏距各 168.10 mm 得到力臂 237.7293 mm，生产系数已设为 0.03369824953 rad/s 每 rpm，启用四轮联合识别软件路径
- 几何接入后 Debug、config.c ARM 严格检查及门禁通过；实际模块通过 72 组正常旋转、12 组持续异常撤驱及 72 组单轮失联，证据见 docs/validation/chassis_geometry_20261028.json
- Debug、9 个修改 C 文件的 ARM 严格检查、ARCH/HW/SPEC、格式及 Keil 清单检查通过
- 相对 `59d19d7` 的旧保护 60000 周期逐字段精确一致；10000 组底盘混控、72 组正常旋转及七组真实云台任务模拟通过，14 个对象创建失败点清理通过
- 详见 docs/workflows/2026-10-28_chassis_motion_governor_impl.md 及验证 JSON；未烧录、未测栈高水位、尚无实物识别率
- 下一步上板核实四轮极性与 INS 同向性、负载下有效轮径，再执行小陀螺启停、架空、打滑和断链录波验收；PDF 只提供几何，不证明编码器正方向

### 2026-10-28 命令层与云台精简步骤 1

- 新增通用输入整形组件，底盘与云台任务共用归一化、死区和速度平滑，删除四个私有实现，改用两个公共函数
- 保留原有参数、拨杆映射、缓存读取顺序、故障和发布失败处理；CMake、Keil 同步登记，INS 未修改
- Debug 构建、实际 ARM 编译器严格语法检查、ARCH/HW/SPEC、格式及 Keil XML/源路径检查通过
- 主机 GCC 对比 f6801cf：全部 int16_t 通道计数、210000 次速度平滑精确相等；18 组共 28800 个控制周期的电流、目标和状态完全一致，覆盖 governor 全部 6 个状态
- 验证命令、方法和边界见 docs/workflows/2026-10-28_cmd_gimbal_refactor.md；临时测试已清理，尚未烧录或测量 CPU 耗时
- 用户已确认结构体、含 rejected_version 的配置版本方案，正弦保留原文件并用编译开关隔离
- 步骤 2 已完成：底盘与云台遥控解析迁入 module/cmd，邮箱仍由任务读取；目标累加暂留任务供本步骤独立验证
- 步骤 2 的 Debug、ARM 严格检查及门禁通过；58842 组底盘命令及 28800 个云台控制周期相对 f6801cf 精确相等
- 步骤 3 已完成：云台接收只读来源/角速度命令，轴内持有目标，正弦可编译关闭
- 32000 周期主机对比状态完全相同，数值差异仅为单位换算容差和方案允许的失联/正弦平滑交接；命令不回写、绝对来源及非法来源保护通过
- 按用户最新要求，将反馈实现与私有头文件合回 gimbal.c，删除两个文件和工程登记；19 个函数体保持原样，内部函数恢复 static，文件为 800 行
- 合并前后 32000 个周期精确一致，Debug、ARM 严格检查、ARCH/HW/SPEC、格式和 Keil 工程检查通过；临时测试已清理，未上板
- 步骤 4～6 尚未实施；后续优先减少重复校验，保留用于 EmberProbe 在线调参的实例 config 副本，不继续拆分云台文件或按控制阶段增加函数

### 2026-10-28 底盘与云台默认配置接口精简

- 删除底盘故障快照清零包装，在汇总入口直接聚合初始化并设置 evaluated
- 底盘与云台初始化直接传入只读默认配置 chassis_config、gimbal_config 的地址，模块继续复制至实例，默认参数不变
- Debug 构建、ARM 编译器 -Wall -Wextra -Werror -fsyntax-only、ARCH/HW/SPEC、格式及旧符号引用检查通过；ELF 确认两份配置位于只读区，三个包装函数已移除
- 验证命令沿用下节构建与门禁命令；未修改 INS，未烧录、未实测控制耗时，整车验收与下一步仍按下方记录执行

### 2026-10-26 遥控帧龄竞态修复

- 底盘任务改为先读取 DR16 快照，再采当前时间检查帧龄，保留 100 ms 超时、时间回退检查和自动恢复行为
- Debug 构建、实际 ARM 编译器 -Wall -Wextra -Werror -fsyntax-only、ARCH/HW/SPEC 及源码格式检查均通过
- 临时主机 GCC 回归提取实际读取和解析函数，使用替身类型与邮箱：旧顺序复现抢占误停机，新顺序保持运行；100000/100001 us 边界、缓存超时、自动恢复、离线、时间回退和中位停机均通过
- 验证命令：python .auto-embedded/scripts/check.py；python .auto-embedded/tools/build-cmake/scripts/cmake_builder.py --source . --preset Debug
- 本轮临时测试源码和程序已清理；未烧录或运行真实底盘
- 下一步：载入 build/Debug/Infantry_Robot.elf，验证持续遥控无短暂断力，以及真实失联停机和恢复行为

记录日期：2026-10-24；依据底盘重构方案及当前源码。软件步骤 1～5 已完成，Debug 全量构建、主机回归和 ARCH/HW/SPEC 检查通过，尚未烧录或进行上板验收

### 当前停留阶段

底盘已改为“实例结构体 + 四段接口 + 单轮状态机”，任务负责 DR16 输入、邮箱和周期，模块只执行控制计算。DR16 仍是底盘运动命令的唯一来源

当前处于“重构软件验证完成，等待四轮方向实测及遥控整车联调”，不得以构建或主机测试替代整车验收

### 当前代码链路

```text
Task_Init -> Task_can_Init（保留 CAN 设备初始化）-> 创建邮箱和任务
Task_motor_chassis -> Chassis_Init(&chassis, &chassis_config, 500 Hz)
DR16 -> Task_dr16 -> dr16_state 邮箱 -> Cmd_ParseChassis -> chassis_command
Task_can -> can_feedback 邮箱 -> Chassis_UpdateFeedback
  -> Chassis_Control -> Mixer_Apply -> 每轮状态机 -> 斜坡/速度 PID/滤波/限幅
  -> Chassis_DumpOutput -> can_command 邮箱 -> Task_can -> CAN 电流输出
FaultDetect_UpdateMotorChassis -> fault_detect_snapshot
```

- 底盘与 CAN 任务均为 500 Hz；底盘控制使用实际节拍差，周期不在 (0, 0.1] s 内时四轮零输出
- 底盘在自身任务内初始化；固定频率不能整除内核节拍时编译失败，模块初始化失败时任务持续发布零电流及诊断
- Task_Init 仍集中创建并检查全部队列和任务对象，本轮仅移出底盘控制器初始化
- 模块不读队列、不读时间，直接接收 CANDevices_Snapshot_t，导出 CANDevices_Command_t 的 current_a，sequence 由任务填写
- 公共配置位于 User/module/config.c，实例在初始化时复制；初始化后不得整体复制 Chassis_t，四轮 PID 参数指针引用实例内公共副本

### 参数与调试入口

| 项目 | 当前约定 |
| --- | --- |
| 默认布局与轮序 | MIXER_OMNICROSS，ID1 左前、ID2 左后、ID3 右后、ID4 右前 |
| 电机通信 | CAN1，C620 ID1～4，反馈 0x201～0x204，0x200 统一发送四路电流 |
| 速度上限与斜坡 | 输出轴 300 rpm、200 rpm/s，换向放行阈值 10 rpm |
| 公共速度 PID | 四轮统一 k=1、p=0.16、i=0、d=0、i_limit=20、out_limit=4、d_cutoff_freq=20、range=0 |
| 电流与滤波 | 转子侧 4 A，反馈低通 45 Hz，电流滤波直通 |
| 在线调参 | chassis.config.wheel_speed_pid，修改后一周期四轮同时采纳并清除旧积分 |
| 四轮观测 | chassis.wheel[i].measured_speed_rpm / filtered_speed_rpm / requested_speed_rpm / target_speed_rpm / output_current_a / state |
| 诊断 | chassis.initialized、chassis.config_valid、fault_detect_snapshot |
| 命令观测 | chassis_command，每周期被 DR16 覆盖，调试器写入不作为控制入口 |
| 拨弹调试入口 | feeder.config.max_speed_rpm 既是输出轴上限也是比例 1 对应转速，feeder.config.speed_pid 可在线调；feeder_command 每周期被 Cmd_ParseFeeder 覆盖，调试器写入不作为控制入口 |

- 删除旧调参和快照类型及其任务初始化接口，源码已无残留引用
- 机械布局、反馈和电流低通截止频率仅在初始化时生效；其他配置按周期校验采纳
- 四轮默认 p 从原 ID1～3 的 0.20、ID4 的 0.16 统一为 0.16，此变化已在方案中确认，上板须重新对比响应
- PID 参数改变会清除上一周期积分；本周期仍按新参数计算，允许产生新的积分增量

### 遥控映射与状态行为

- vx 前向、vy 左向、wz 俯视逆时针为正，均为归一化量；轮速尺度 100 rpm，通道限幅 660、中心死区 5%
- 左拨杆上位：INDEPENDENT，vx=-左摇杆前后、vy=左摇杆左右、wz=0；摇杆回中以零目标主动制动
- 左拨杆下位：同样平移并叠加 wz=+0.30；回中后继续自旋
- 中位、非法拨杆、无有效缓存、离线、时间回退或合法帧超过 100 ms：RELAX，四轮复位且零电流
- 拨弹：右拨杆下位运行，右摇杆上下按 660 满量程与 5% 死区双向映射到 ±max_speed_rpm；上位和中位为待机档并解除故障锁存；遥控失效或非法档位撤驱
- 轮状态 0 RELAX、1 RUNNING、2 OFFLINE；任一路反馈缺失、更新失败、离线或非有限时仅隔离该轮，其他轮继续运行
- 反馈恢复后自动从实测转速预置滤波、PID 微分和目标斜坡，再进入运行，不要求拨杆回中；这是本轮确认保留的行为
- 配置非法、命令非法、解算失败、周期异常时四轮待机；非法轮状态本周期待机，计算异常本轮待机，下周期可重新预置
- 电流邮箱发布失败时本地复位；CAN 任务未取得新命令时按默认零电流输出

### 已有验证与证据边界

- 通用 RampTo 的上升、下降、到达目标、零步长、非法步长共 7 项主机断言通过
- 控制回归覆盖方案中的 11 类用例，另覆盖非法状态、反馈缺失、非有限输入、异常恢复及输出序号保留
- 主机模拟 RTOS 覆盖完整任务循环、DR16 映射、100000/100001 us 超时边界、队列失败、节拍回绕、非法频率和调度延迟
- Debug 全量构建 88/88，零警告；RAM 42544 B、FLASH 110804 B；严格 GCC 语法检查和 ARCH/HW/SPEC 全部通过
- Keil 已补齐底盘链所需源码、RingBuffer 源码和包含路径，XML 与路径检查通过；本机无可用 UV4，未执行 Keil 编译
- 详细命令、结果及限制见 docs/workflows/2026-10-24_chassis_refactor.md；临时主机测试程序已清理
- 历史单 M3508 上板调参见 docs/workflows/2026-07/17_reflection_feature_motor_speed_tuning.md，历史参数不是当前默认值
- 上述均为软件证据，本轮未烧录、未运行真实电机、未量测失联停机时延或 FreeRTOS 栈高水位

### 剩余问题与下一步

1. 按底盘重构方案第 9 节架空验收，中位确认零电流，上位回中确认闭环无抖动
2. 核对四轮实物安装、设备 reverse=false 的方向约定，以及纯前后、横移、旋转和组合运动的轮速符号
3. 重新载入 build/Debug/Infantry_Robot.elf，按新字段更新调试器观测，对比四轮实际与目标曲线，评估统一 p=0.16 的响应
4. 验证拔掉单路 CAN 线时仅该轮 OFFLINE，插回后自动预置恢复，以及遥控失联超时停机、恢复和自旋方向
5. 完成架空验证后再低速落地；整车故障联锁、人工重新使能、云台跟随、裁判系统功率管理属于后续设计，本轮未新增

## 主控平台

- 本项目以 RoboMaster C 板（STM32F407IGH6）为主控。
- 外设选型、引脚分配、DMA、定时器、中断、通信接口及下载调试配置，必须以 C 板原理图和硬件资源为准，不得按照通用 STM32F407 开发板进行假设。

## 代码框架结构

### 总体架构

- 项目采用 `STM32CubeMX 生成底座 + STM32 HAL + FreeRTOS/CMSIS-RTOS2 + User 分层业务代码` 的结构。
- 代码依赖方向统一为：`task -> module -> component/device -> bsp -> HAL`。允许上层组合下层能力，禁止下层反向依赖上层任务或具体业务。
- `Src`、`Inc` 负责 CubeMX 生成的启动、外设初始化和中断入口，不承载机器人业务逻辑。
- `User/bsp` 负责板级外设封装，将 HAL 句柄、引脚、DMA 和中断回调转换为稳定的板级接口，不解析具体设备协议。
- `User/device` 负责具体设备驱动和通信协议，例如电机、遥控器、IMU、裁判系统和超级电容，不实现底盘、云台等整机控制策略。
- `User/component` 负责与具体机器人型号无关的通用算法和组件，例如 PID、滤波、姿态解算、限幅、运动学混控、CRC 和 CLI。
- `User/module` 作为目标业务模块层，负责底盘、云台、射击、功率管理和配置等机器人功能。当前已创建，现有底盘控制 `chassis` 和故障检测 `fault_detect` 模块；后续新增或修改必须遵守项目源码修改授权范围。
- `User/task` 负责任务创建、周期调度、消息路由和模块编排，不重复实现 BSP、设备协议或通用控制算法。

### 启动与运行时组织

- `main()` 只完成 HAL、时钟、外设、RTOS 内核初始化并启动调度器，不在其中加入业务循环。
- `MX_FREERTOS_Init()` 只创建 CubeMX 管理的 RTOS 对象和业务初始化任务 `Task_Init`，不得逐步演变为业务总入口。
- `Task_Init()` 是业务系统装配入口，集中创建业务任务和消息队列；创建期间可锁定调度器，全部对象创建完成后解锁并终止自身。
- `Task_Runtime_t task_runtime` 集中保存任务句柄、消息队列、系统状态、运行配置和调试统计，避免在各任务文件中散落重复的全局句柄。
- 每个周期任务必须集中定义运行频率、初始化延时、优先级和栈大小，并优先使用 `osDelayUntil()` 保持稳定周期。

### 任务通信与数据流

- 任务之间优先使用消息队列或线程标志通信；中断只采集数据、更新必要状态或通知任务，不在中断中执行控制算法和复杂协议处理。
- 控制链按“输入采集 -> 命令解析 -> 功能模块控制 -> 总线统一输出”组织，设备原始协议必须先转换为系统统一数据结构，再交给控制任务。
- CAN、UART 等总线收发应由对应通信任务统一汇聚和分发，底盘、云台、射击等控制任务不直接操作 HAL 外设。
- `osMessageQueueReset()` 后再 `osMessageQueuePut()` 只适用于“始终只关心最新状态”的邮箱语义；按顺序处理、不可丢失的事件禁止使用该模式。
- 消息队列、任务句柄和回调对象必须先创建并检查返回值，再允许对应任务运行；`Task_Runtime_t` 中声明的每个运行时对象都必须有明确的创建位置。

### 并发与持久化约束

- `osKernelLock()` 只阻止任务调度，不会屏蔽硬件中断；不得用它代替中断临界区，也不得在注释中描述为“防止中断”。
- 被中断和任务共同访问的状态必须根据访问方式使用 `volatile`、原子操作、临界区或消息通知，并明确数据所有权。
- 临界区只保护必须保持一致的最小代码段，禁止在其中执行阻塞等待、Flash 擦写、日志输出或耗时控制计算。
- Flash 配置优先保存名称、标识和可校准数值；运行时函数指针、对象指针和 RTOS 句柄不得作为可跨固件版本复用的持久化数据。

### 新功能归属

- 新增板级接口放入 `User/bsp`，新增设备或协议放入 `User/device`，新增通用算法放入 `User/component`。
- 新增底盘、云台、射击等完整业务能力放入 `User/module`；`User/task` 只负责调用模块、交换消息和控制执行周期。
- 新增功能前先确定所属层和输入输出数据结构，再建立任务与消息流；禁止先把实现堆入 `main.c`、`freertos.c` 或单个任务文件后再拆分。

### 分支与状态机

- `User` 目录新增或修改的业务流程只要涉及跨控制周期状态、三个及以上互斥模式、分阶段初始化、超时重试、故障降级或恢复，就必须优先使用显式状态机，禁止继续扩展成长串 `if`、`else if` 或相互耦合的布尔标志。
- 状态机使用枚举保存唯一当前状态，使用集中转换函数或 `switch` 处理状态和事件；状态转换条件、入口动作、周期动作、退出动作及超时条件必须可追踪。
- 任务层只驱动状态机周期执行和交换消息，模块层承载业务状态机，设备层只维护设备协议状态；不得由多个层分别维护同一业务状态。
- 初始化失败、通信失联、命令超时、传感器异常和非法状态必须转换到明确的故障或安全状态，并进入可验证的安全输出。安全输出由 `DumpOutput` 一处保证，不在每个函数入口重复兜底；安全值为零电流、停止执行或该模块定义的其他安全值。
- 信任边界上的检查允许使用 `if`，校验位置见“校验位置与防御性编程”；简单二选一判断可使用 `if/else`，不为形式统一强制包装成状态机。
- 评审 `User` 代码时，发现连续三个及以上业务分支、两层及以上嵌套业务判断或由多个布尔量组合运行模式，必须标记为状态机重构候选；实际修改仍遵守目录授权和逐项验证要求。

## 校验位置与防御性编程

### 原则

- 每个条件只在一处检查：在数据进入系统的边界检查一次，之后的代码直接信任检查结果，不在下游各层重复判断
- 新增任何判空、`isfinite`、范围检查、兜底赋值或保护性 `return` 前，必须能说出它在本项目里的实际触发场景；说不出就不加
- 内部契约用注释写成“调用方保证”，不写“允许为 NULL”；违反契约属于编程错误，不做静默兜底

### 参数配置与在线调参

- `module/config.c` 中的参数是最终确认值，禁止修改其数值、字段、结构和组织方式，也不得以精简校验、重构或调试为理由改动
- 模块 Init 时把 `config.c` 的配置复制到实例的 config 副本（RAM），用户通过 EmberProbe 在运行中实时写入该副本进行非侵入式调参
- 禁止删除 config 副本、改为直接引用 `config.c` 中的 const 配置，或以其他方式让 EmberProbe 写入后的副本失效
- EmberProbe 写入与控制周期不同步，因此每个控制周期在 Control 入口先把 config 副本复制为本周期快照，再对快照校验；本周期内 Control、子函数和 DumpOutput 只读取快照，不再读取 config 副本
- 快照校验失败时，本周期按 config_valid 为假进入安全输出，不使用快照中的任何参数
- PID 等通过指针长期引用参数的对象，必须指向实例内持久存在的快照或已应用参数，禁止指向栈上的局部变量
- 快照放在栈上还是作为实例字段，在实现时确定；新增实例字段按结构体设计协商规则先征得用户同意

### 必须保留的检查（信任边界）

- 外部输入：DR16 帧、CAN 反馈、IMU 数据的超时、在线状态和协议字段合法性
- 在线调参：每个控制周期只在 Control 入口对快照集中校验一次，参数变更检测和 PID 参数同步也只在这里做；校验结果存入 config_valid，本周期其他函数直接使用这个结果
- 时间：实测控制周期 period_s 的范围；32 位低位时间戳的回绕处理
- 浮点计算：PID、滤波、混控结果的 `isfinite`，每条计算链只在出口检查一次
- 最终输出：每个模块的 DumpOutput 是唯一的输出闸门，只根据运行状态决定输出值还是零，不重新校验配置和中间量
- 初始化：Task_Init 里 RTOS 对象的创建结果、模块 Init 时的配置校验

### 禁止的写法

- 不对任务独占的全局实例（如 `&shoot`、`&chassis`）判空；模块公共函数的实例参数默认非空
- 不对 Task_Init 已检查过的队列和线程句柄在任务循环中再次判空
- 在线调参的校验只在 Control 入口出现一次；子函数、状态处理函数和 DumpOutput 不再重复校验参数字段，也不对已校验的参数值重复做 `isfinite` 或大于零的判断
- 下层已经检查或限幅的值，上层不再重复 `isfinite` 或 `AbsClip`；`PID_Calc` 的结果不需要在调用方再判 `isfinite`，除非后面还有其他计算
- 不对整数协议字段换算出的物理量做 `isfinite`
- 不重复执行已经生效的操作：重复 `memset`、重复设置同一个状态、Init 已设定失败状态后调用方再设一次
- 编译期能确定的条件（tick 频率整除、数组长度、电机数量）用 `_Static_assert`，不写运行时兜底分支
- 不用“字段是否非零”推测对象是否初始化过；需要这个信息时使用显式的 initialized 或状态枚举

### 自查

每次改动完成后，列出本次新增的所有判空、`isfinite`、范围检查和保护性 `return`，逐条注明：

1. 属于哪一类信任边界
2. 上游有没有已经检查过同一条件

不属于边界或上游已检查的一律删除，并在交付说明里列出删除的项

## 代码注释

- 我新增或修改的代码注释末尾不使用句号（`。` 或 `.`）
- 结构体、联合体、枚举、错误码、宏和全局变量的逐项说明写在行尾，使用 `/* 短标签 */`，同一组尽量对齐成一列；只在语义分组处另起一行写分组说明，例如 `/* 反馈信息 */`
- 行尾说明只写“是什么 + 单位”，单位统一写成 `单位：xx`；不写取值范围、契约句或“须为有限正值”
- 参数表、`#define XXX_PARAM_LIST` 或成组宏可以先用一条分组说明交代共同前提，逐项含义仍然写在各自行尾
- 函数说明使用 Doxygen 风格块注释：`@brief` 一句话、`@param 名字 含义`（不使用 `[in]`/`[out]` 标记）、`@return 类型 含义`（无返回值写 `@return 无返回值`）；只有信任边界函数允许补一句最短契约
- 函数体内的注释使用 `/* 短语 */`，写在相关代码之前或语句行尾；`//` 只用于连续多行说明、推导过程和注释掉的代码
- 一个函数或任务包含多个处理阶段时，必须在初始化、数据获取、校验、计算、发布和故障处理等实际存在的阶段前写简体中文目的注释；注释说明阶段目的，不逐行翻译代码。
- `while` 循环内调用的每个函数都必须在调用前使用简体中文注释说明本次调用的目的；相邻调用属于同一阶段时可以共用一条能够覆盖共同目的的阶段注释。
- 禁止给简单赋值、显而易见的条件判断或函数名已经完整表达用途的语句添加逐行翻译式注释。
- 每个源文件顶部写 2-4 行块注释，说明模块职责与关键数据流或控制链
- 文件内按 `/* Includes --- */`、`/* Private define --- */`、`/* Private function --- */`、`/* Exported functions --- */` 分区，文件中不存在的分区不写
- 协议位域、CAN ID、滤波器、DMA、时钟等魔数必须在代码前用中文说明其含义、单位、范围和来源；这类说明不受行尾短标签限制
- 普通函数的返回值不需要使用时直接调用函数，不在函数调用前添加不必要的 `(void)`；未使用的函数参数可以使用 `(void)参数名` 消除编译警告。

## 代码排版

- 项目默认单行宽度为 120 列。简单变量声明、赋值、函数调用、`return` 和短条件判断在不超过 120 列时必须写在一行内。
- 禁止在赋值运算符 `=` 后对可单行表达的语句换行，也禁止拆分能在单行容纳的函数名和参数列表。
- 只有整条语句超过 120 列，或表达式包含多个需要分组展示的独立逻辑条件时才允许换行。
- 花括号换行规则优先于单行规则。
- 不得用格式化工具制造无意义换行；格式化后必须人工复核，并将 120 列内可以清晰表达的声明、赋值、调用、`return` 和短条件恢复为单行。

## 花括号格式

- 所有成对花括号均独占一行，左花括号与对应的右花括号上下同列对齐。
- 函数、条件分支、循环、`switch`、结构体、联合体、枚举和多行初始化均使用上述花括号格式。
- 禁止使用 `} else {` 和 `} else if (...) {`，统一使用 Allman 风格换行。

```c
if (condition)
{
  DoSomething();
}
```

## 编码后强制检查

- 构建或新增结构体前，必须先向用户咨询是否已有结构体名称和字段设计；收到用户想法后，与助手建议分别评估可读性、职责边界、扩展性和兼容性，再将候选方案交由用户选择，未经用户确认不得定稿
- 每完成一个源码文件或一个独立实现改动点，必须立即重新读取根目录 `AGENTS.md` 和 `agent.md` 并检查本次改动，不得拖到整个任务结束后处理。
- 自动扫描同行左花括号、`} else {`/`} else if`、缺失的控制块花括号、超过 120 列、行尾空白和可单行却被机械拆分的语句。
- 人工核对处理阶段中文目的注释、逐行翻译式无效注释、Doxygen 参数与返回值、结构体字段是否逐项行尾标注、分层依赖和默认输出安全性；同时检查是否存在下游重复校验，按“校验位置与防御性编程”的自查要求删除。
- 检查未通过时必须先修正并重新执行检查；每个实施项还必须运行对应编译、静态检查和测试，保留验证证据后才能标记完成。
- 每个任务完成并记录验证证据后，必须清理为该任务临时创建的测试源码、测试可执行文件及其他临时测试程序；不得删除仓库正式测试资产或长期回归用例。
