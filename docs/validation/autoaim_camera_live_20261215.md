# 相机实时装甲板检测接入

记录日期为 2026-12-15。新增 `autoaim_camera_live`，把现有海康取图结果接入 RKNN 检测器。

## 数据流

- `HikCamera` 在独立取像线程持续采集并发布最新 BGR8 帧
- `autoaim_camera_live` 每次只取最新帧，送入 `RknnYolo::Detect`，在图像上绘制角点、类别和置信度
- 控制台逐帧输出检出目标，每秒输出相机帧率、处理帧数、NPU 推理耗时和整帧处理耗时
- 可在退出时保存最后一帧标注图；运行时长设为 0 表示持续运行，按 Ctrl+C 退出
- 新目标仅在 MVS 相机和 RKNN 推理依赖都找到时构建

## 上位机窗口

- 检测程序在可用的图形会话中自动创建 `Autoaim Camera Detection` 窗口，实时显示相机画面、装甲板轮廓、类别、置信度和检测数量
- 未设置 `DISPLAY` 或 `WAYLAND_DISPLAY` 时继续后台检测并打印提示
- 窗口中按 `q` 或 `Esc` 退出，后台模式按 `Ctrl+C` 退出
- 通过 SSH 在上位机显示时，需要上位机运行 X Server，并使用 X11 转发登录板端

```sh
ssh -X pi@www
/home/pi/vision/build/autoaim_camera_live /home/pi/.cache/rknn-models/0526_fp16.rknn
```

## 视频文件逐帧检测

- 增加 `--video <文件>` 输入，视频帧按顺序逐帧送入同一个 RKNN 检测器，画面标注和窗口交互与相机模式一致，视频读完后自动退出
- 同济参考视频可用以下命令检测并保存最后一帧标注图

```sh
/home/pi/vision/build/autoaim_camera_live /home/pi/.cache/rknn-models/0526_fp16.rknn 0 /tmp/tongji_demo_result.jpg --video /tmp/tongji_demo.avi
```

- 将 `demo.avi` 放到 `/tmp/tongji_demo.avi` 后，完整视频处理 687 帧，累计输出检测结果 761 个
- 其中类别统计为蓝色哨兵 313 条、蓝色 4 号 241 条、蓝色 1 号 85 条、蓝色 3 号 49 条、蓝色 4 号灰色 57 条、蓝色 1 号灰色 16 条
- 哨兵图案可被模型识别为 `sentry`，该视频里仍存在未分类为蓝色的预测；统计按逐帧检测结果累计，同一实体会重复计数，不代表 761 个独立目标
- NPU 推理约 30–36 ms，整帧处理约 54–90 ms，实测处理约 12.8 帧/秒；视频逐帧检测不会跳过文件中的中间帧
- 全段检测图像见 `docs/validation/tongji_demo_detected_preview.jpg`

运行示例：

```sh
/home/pi/vision/build/autoaim_camera_live /home/pi/.cache/rknn-models/0526_fp16.rknn 0 /tmp/autoaim_last.jpg
```

## 板端验证

- NanoPi M6，AArch64，OpenCV 4.2.0，MVS SDK，RKNN Runtime 2.3.0
- `cmake --build /home/pi/vision/build --target autoaim_camera_live -j4` 编译并链接通过
- 使用 `/home/pi/.cache/rknn-models/0526_fp16.rknn` 和海康相机运行 5 秒，程序退出码为 0
- 相机稳定采集约 149 FPS；5 秒总计发布 670 帧，检测处理 56 帧，约 11.2 FPS
- NPU 推理约 30.8–34.1 ms，整帧处理约 70.7–79.2 ms；检测端只取最新帧，因此处理速度低于相机帧率时会跳过中间帧，不积累旧图
- 退出快照成功保存为 1440×1080 JPEG，检查后已清理板端临时文件
- 窗口功能完成后在板端重新运行 CMake 配置与 `autoaim_camera_live` 构建，编译链接通过
- 使用 `xvfb-run` 在板端创建虚拟 X 显示运行 3 秒，窗口创建、逐帧刷新、相机取图、推理及定时退出均通过，退出码为 0；临时快照已清理
- 虚拟显示验证没有观察上位机的实际桌面效果，X11 转发与真实显示器呈现仍需在上位机图形会话中确认
- 本次相机画面未检出装甲板；因此验证了实时取图、推理调用、统计和标注图保存链路，没有验证真实目标的检测效果
- 早期无图形会话运行时 MVS 打印 `XOpenDisplay Fail`，但相机取图和程序退出正常

## 边界

- 画面方向、镜像、曝光和白平衡仍按 M0/M1 计划单独验收
- 当前实现实时窗口显示和退出时最后一帧标注图，没有连续视频录像功能
- 本程序只做检测，不包含 PnP、跟踪、下位机控制或自动发射
