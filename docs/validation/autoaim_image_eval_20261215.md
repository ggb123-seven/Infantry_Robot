# RK3588S 离线装甲板检测验证

记录日期为 2026-12-15。首阶段在 NanoPi M6 上通过 RKNN NPU 加载 `0526_fp16.rknn`，对离线图片执行装甲板检测并保存诊断图。结果只覆盖检测接口和同一小样本序列。

## 实现内容

- `vision/auto_aim/armor.hpp` 和 `armor.cpp` 提供同济 `auto_aim::Armor` 结果类型及模型类别映射，随文件保留其 MIT 许可
- `vision/auto_aim/rknn_yolo.hpp` 和 `rknn_yolo.cpp` 加载 RKNN 模型，检查输入输出张量尺寸，按 640×640 左上对齐补黑和 BGR 转 RGB 预处理，并解码角点、类别、置信度、NMS 和同济类型过滤
- `vision/apps/autoaim_image_eval.cpp` 支持对单张图片或目录中的图片批量检测，逐图打印检测结果与耗时，并写入带角点、类别和置信度的诊断图
- `vision/CMakeLists.txt` 在 OpenCV、RKNN Runtime 和 Eigen 依赖齐备时构建 `autoaim_image_eval`，依赖不齐时继续允许原有链路目标构建

本阶段没有接入相机实时取帧、PnP、跟踪、云台控制或发射命令。

## 板端依赖

- 设备为 NanoPi M6，架构为 AArch64
- OpenCV 版本为 4.2.0，RKNN Runtime 版本为 2.3.0
- `libeigen3-dev` 使用 `apt-get download` 下载后解压到 `/home/pi/.local/eigen3`，没有安装到系统目录，也没有写入 Windows C 盘
- 模型路径为 `/home/pi/.cache/rknn-models/0526_fp16.rknn`，SHA-256 为 `5a2e72a8163ec460e5350b9ec1b07f189f802f94ae5c1fc41106a68b646bdf50`

## 构建与回归

在 `/home/pi/vision` 配置并构建

```sh
cmake -S /home/pi/vision -B /home/pi/vision/build \
  -DEIGEN3_ROOT=/home/pi/.local/eigen3/usr -DCMAKE_BUILD_TYPE=Release
cmake --build /home/pi/vision/build -j4
```

Release 全量构建通过，包含 `autoaim_image_eval`、相机程序和原有链路目标。`ctest --output-on-failure` 通过 `protocol` 与 `loopback` 两项测试。

## 离线图片结果

使用 `qdu_gimbal_0507` 同一序列中已有的 10 张原始 JPG 和自动生成标签。评估按框 IoU ≥ 0.5 做一对一匹配。

| 指标 | 结果 |
|---|---:|
| 标签目标数 | 18 |
| 检出命中 | 18 |
| 误检 | 4 |
| 漏检 | 0 |
| 命中目标颜色正确 | 18/18 |
| 命中目标编号正确 | 18/18 |

每张图片的预测数与同批 RKNN 原始输出评估记录一致。NPU 单次推理耗时平均 44.15 ms，范围为 29.90–57.98 ms。`processing_ms` 包含图像预处理、推理输出读取和后处理，平均 79.92 ms，范围为 57.84–95.72 ms；不含图片文件读取和诊断图编码。

诊断图验证时写入板端 `/tmp/autoaim_eval_output`。临时输入图片放在 `/tmp/autoaim_eval_input`。

## 限制

10 张图来自同一采集序列，标签由模型自动生成，不能代表独立精度验收。该数据集相机与本机相机配置不同，也不能用于本机 PnP 验收。`0526` 与同济 OpenVINO IR 权重的逐权重对应关系仍未确认。
