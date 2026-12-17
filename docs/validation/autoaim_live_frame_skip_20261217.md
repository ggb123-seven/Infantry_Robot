# 实时相机检测只取最新帧的耗时与跳帧记录

记录日期为 2026-12-17，板端为 NanoPi M6（RK3588S，aarch64，RKNN Runtime 2.3.0，OpenCV 4.2.0）。
本记录只做检测链路诊断，没有修改仓库源码，没有向下位机发送任何命令。

## 已有记录（2026-12-16 相机模式实时检测）

- 12-16 09:56 至 10:07 UTC，`autoaim_camera_live` 以相机模式运行约 11 分钟，PID 38091，日志当时写在 `/tmp/tongji_camera_rknn_20261216.log`
- 板子在 12-17 10:21 UTC 左右重启，`/tmp` 下的旧日志已不存在；以下数字来自前一调试会话留下的记录
- 100,739 个采集帧中，9,018 帧送进 RKNN（约 8.95%），91,710 帧被 `latest_frame_overwritten` 跳过，结束时另有 11 帧未送检
- 累计检出 150 次（逐帧计数，不代表独立目标数）；650 条每秒统计
- 稳定段采集约 150 FPS、推理约 13–14 FPS，`infer` 约 30–37 ms，`process`（整个 `Detect`）约 64–89 ms

## 12-17 复现

- 旧日志随重启丢失后，在板上用同一二进制（`/home/pi/vision/build/autoaim_camera_live`，12-16 09:38 UTC 构建）重跑 8 秒相机模式
- 新日志保留在板端 `/home/pi/vision/logs/live_trace_20261217_104911.log`（66,265 字节）
- 统计：`frame=1000`，`processed=88`（8.8%），`latest_frame_overwritten=912`，`shutdown_before_inference=12`，检出 0 次
- 每秒统计的 `source_fps` 为 149.1–150.4，`inference_fps` 为 12.3–13.6，`infer` 为 29.9–32.9 ms，`process` 为 68.2–87.4 ms
- 相邻两次送检帧的源帧号间隔：均值 11.48、中位 12、最小 9、最大 18（约 60–120 ms 才处理一帧）
- 相机取图本身正常：此前 5 秒纯取图测试稳定 150 FPS，帧号断档 0，超时与转换失败 0

## `Detect` 耗时拆分

在板上用 `/tmp/bench`（临时基准，不写仓库；输入是一帧 1440×1080 的板端相机快照）测量：

| 环节 | 耗时 |
|---|---:|
| 预处理：全零画布 + 缩放到 640×480 + BGR→RGB | 5.15 ms 平均 |
| `rknn_inputs_set`（uint8 NHWC，非直通） | 12.02 ms 平均 |
| `rknn_run` 单独计时 | 28.8–57.5 ms（8 次有波动） |
| `rknn_outputs_get` + `release`（want_float=1） | 3.50 ms 平均 |
| 输出张量额外复制到 `std::vector<float>` | 约 2.7 ms（6.18 对比 3.50） |
| 逐行解码扫描（isfinite + Sigmoid，无候选框） | 4.25 ms 平均 |
| 整个 `Detect` 调用 | 55–133 ms（8 次，波动大） |

- 模型输入属性：`[1,640,640,3]`，NHWC，FLOAT16，2,457,600 字节
- 模型输出属性：`[1,25200,22]`，FLOAT16，1,108,800 字节
- `rknn_run` 之外，输入提交、输出转换/复制、解码与预处理合计约 25–30 ms，占单帧周期的三分之一以上
- 多实例并发（同一张图）：2 个实例 24 帧 1098 ms，约 21.9 FPS；3 个实例 36 帧 1022 ms，约 35.2 FPS，说明 3 个 NPU 核并行可以把吞吐抬起来，但此轮未做稳定性重复

## 结论与下一步

- 实时相机链路在 RKNN 之前每轮只取最新一帧，处理一帧约 70 ms；相机每 6.7 ms 产出一帧，所以约 91% 的帧被覆盖跳过
- 只在一两帧里清楚可见的快速目标可能整段都没送进 RKNN；这是当前定位到的第一根因
- 旧日志没有保存被跳过帧的原始画面，还不能排除拍屏画质（运动模糊、屏幕刷新纹）等因素，需要保存原始帧后逐帧对照
- 可能的解决方向（尚未改动源码）：
  1. 降低单帧开销：预分配画布与输入缓冲、直接读 FLOAT16 输出省掉 `want_float` 转换与复制、先按置信度过滤再检查其余字段
  2. 3 个 RKNN 上下文并行推理，目标让吞吐接近或超过 30 FPS
  3. 把「只取最新帧」改为有界队列顺序取帧，并显式记录每帧的送检/丢弃原因
  4. 需要现场配合时再保存一段原始相机帧，逐帧回放离线检测确认跳帧与漏检的对应关系

## 2026-12-17 实机修改与验证

### 检测器单帧优化（`vision/auto_aim/rknn_yolo.*`）

- 输入改为 FLOAT16 NHWC 直通：复用 640×640 画布，缩放、转 RGB 后用 `convertTo(CV_16F, 1.0/255.0)` 写入预分配缓冲，再以 `pass_through=1` 提交
- 此前的 `/tmp` 基准：同一张图输入提交从 11.05 ms 降到 0.29 ms，输出相对 uint8 路径 `max_abs_diff=0`
- 输出改读原生 FLOAT16（`want_float=0`），解码时只对过阈值候选展开全部字段，去掉 float 输出转换与整块复制；构造时校验模型输入为 NHWC FLOAT16、输出为 FLOAT16
- 板端 10 张 eval10 图像回归：检测数量、角点、置信度与改动前逐字节一致；`processing_ms` 从改动前的 58.2–100.3 ms 降到 42.2–77.9 ms（同批图，含 NPU 波动）

### 相机模式三路并行（`vision/apps/autoaim_camera_live.cpp`）

- 三个 RKNN 上下文各由一个工作线程持有；调度线程只做 `GetLatestFrame` → 入队，队列容量 12 帧，满时丢弃最旧帧并打印 `reason=queue_full`，未取到的帧打印 `reason=dispatch_missed`
- 新增 `--fps N` 选项设置相机帧率（0–150，默认 150）；原有位置参数和 `--video` 用法保持兼容
- 150 FPS / 8 秒：送检 359 / 1110 帧，`inference_fps` 44–48（改前 12.3–13.6），`queue_full` 704，`dispatch_missed` 46，`shutdown_before_inference` 1；吞吐约为改前 3.4 倍，但仍跟不上 150 FPS 采集
- 30 FPS / 8 秒：源帧 224，送检 223，收尾 1 帧未送检，`queue_full` 0，`dispatch_missed` 0，`source_fps` 与 `inference_fps` 同为 30；与 30 FPS 视频逐帧喂入等价，每一帧都过检测
- 30 FPS xvfb 窗口模式 6 秒：送检 167 / 169，`queue_full` 0，`dispatch_missed` 1；窗口显示正常
- `--video` 回归：30 帧短视频全部送检，`processed=30 detections=28`，逐帧行为与改动前一致
- 运行示例（30 FPS 相机，等效逐帧）：

```sh
/home/pi/vision/build/autoaim_camera_live /home/pi/.cache/rknn-models/0526_fp16.rknn 0 - --fps 30
```

- 说明：150 FPS 下送检约 46 FPS，仍未覆盖所有帧；要把「同一条 30 FPS 视频流」的每一帧都送检，需要把相机限帧设为 30（`--fps 30`）或继续提高推理吞吐

## 2026-12-17 第二轮尝试：绑核、后台减负与 worker 数量

### 尝试 1：显式绑 NPU 核（已回退）

- 三个 RKNN 上下文分别调用 `rknn_set_core_mask(ctx, RKNN_NPU_CORE_0/1/2)`，8 秒 150 FPS：送检 356 / 1114，推理 45–48 FPS
- 与用 `RKNN_NPU_CORE_AUTO` 的 44–48 FPS、359 / 1110 相比没有提升，已回退该改动

### 尝试 2：后台检测不再生成标注帧

- `show_window` 为假且不需要快照时，跳过 `image.clone()` 和 `DrawDetections`
- 150 FPS / 8 秒：送检 371 / 1113，推理 46.9–50.8 FPS（改前 359、44–48 FPS），约 +3%

### 尝试 3：worker 数量扫描（150 FPS，8 秒）

| worker 数 | 送检帧 | inference_fps |
|---:|---:|---:|
| 3 | 359–371 | 44–48 |
| 4 | 440 | 59 |
| 5 | 480 | 63.7–64 |
| 6 | 490 | 62–65 |
| 8 | 528 | 66–70 |
| 10 | 521 | 66–72 |
| 12 | 534 | 67–74.5 |
| 16 | 538 | 71–72 |

- 到 8 个 worker 左右吞吐基本饱和；继续加 worker 不再明显提高送检率，单帧 `process` 从 50–70 ms 涨到 100–278 ms（排队时延变大）
- worker 多于一核一个上下文时，单个 NPU 核上排队但能把 CPU 预处理/等待间隙填满，150 FPS 下送检上限从约 46 提到约 70 FPS

### 与相机帧率匹配（worker=6，8 秒）

| 相机 --fps | 源帧 | 送检 | queue_full | dispatch_missed | 结果 |
|---:|---:|---:|---:|---:|---|
| 60 | 449 | 446 | 0 | 2 | 推理 59–60 FPS，基本全帧 |
| 100 | 742（worker=8） | 512 | 191 | 38 | 约 69% 送检 |
| 150 | 1103 | 490 | 586 | 26 | 约 44% 送检 |

- 当前把 `kCameraWorkers` 默认改为 6；配合 `--fps 60`，8 秒只有 2 帧 `dispatch_missed`、没有队列丢帧
- 推荐复测命令：`autoaim_camera_live <模型> 0 - --fps 60`
- 150 FPS 下仍不能全帧：送检上限约 70 FPS，需要继续降低单帧计算量（RGA 预处理、降输入分辨率、轻量模型等）才可能接近 150 FPS

## 2026-12-17 第三轮：416×416 模型

### 模型转换

- 直接对 `0526.onnx` 用 `load_onnx(input_size_list=[[1,3,416,416]])` 后 `build` 会因 Reshape 维度写死失败（输入从 640 变 416 后仍请求 80×80/40×40/20×20）
- 按 416 的网格 52/26/13 修改 3 个 Reshape 形状初值，并按原 stride（8/16/32）重新生成 3 个 Add 的 grid 常量（`(1,1,80,80,22)` → `(1,1,52,52,22)` 等），输入维度改 416 后 ONNX checker 通过
- 板端 `/home/pi/.venvs/rknn-toolkit2-2.3.0` 转换成功：
  - `/home/pi/.cache/rknn-models/0526_416.onnx`，3,933,042 B，SHA-256 `f4f630ec02bc430c0ca30b2e6cb291087c2d96da104b3c2fd6d64141eb07b3c6`
  - `/home/pi/.cache/rknn-models/0526_416_fp16.rknn`，5,161,974 B，SHA-256 `0587cdf86332515220dd7d0846e1f358d29031aa1ff9ebf73beae29bed8ebdba`
- 转换脚本与日志保存在任务目录 `tmp_model416_20261217/`（`make_res_onnx.py`、`convert_0526_onnx.py`、`convert_416.log`）
- `RknnYolo` 改为从模型属性读取 `input_side_` 和 `candidate_count_`，不再写死 640 与 25200；640 模型回归检测输出不变

### 精度冒烟（同一序列 10 张、模型自动标签，不是独立测试集）

| 模型 | TP | FP | FN | 颜色正确 | 编号正确 |
|---|---:|---:|---:|---:|---:|
| 640 | 18 | 4 | 0 | 18/18 | 18/18 |
| 416 | 18 | 2 | 0 | 18/18 | 18/18 |

- 416 少掉的两个框分别是 019100 中心 (354.5,289.1) 和 022280 出界框（中心 x=2.5，角点含负坐标），都是 640 原有误检
- 样本只有 10 张、同序列、自动标签，不能据此宣称精度提高；还需要独立样本复核

### 吞吐（416 模型，150 FPS，8 秒）

| worker 数 | inference_fps | 送检 / 源帧 | queue_full | dispatch_missed |
|---:|---:|---:|---:|---:|
| 3 | 92.9 | 713 / 1103 | 326 | 63 |
| 4 | 113.9 | 864 / 1112 | 200 | 46 |
| 5 | 127.0 | 948 / 1107 | 109 | 49 |
| 6 | 126–134 | 1000 / 1102 | 52 | 49 |
| 8 | 138.9 | 1047 / 1106 | 0 | 58 |
| 10 | 约 136 | 1057 / 1099 | 0 | 39 |

- 主循环的轮询等待从 1 ms 改成 200 µs 后（worker=8）：送检 1063 / 1104，`dispatch_missed` 40（原 58），末秒 142 FPS
- 最终把 `kCameraWorkers` 设为 10 并保留 200 µs 轮询，150 FPS / 8 秒：**送检 1072 / 1102（97.3%）**，`queue_full` 4，`dispatch_missed` 25，每秒 `inference_fps` 143.8–149.0
- 同配置 60 FPS / 8 秒：送检 449 / 450，`queue_full` 0，`dispatch_missed` 0，`source_fps` 60.0
- xvfb 窗口模式 60 FPS：送检 309 / 335（92%），`queue_full` 0，`dispatch_missed` 25；窗口刷新仍拖慢取帧调度
- 复测命令：

```sh
/home/pi/vision/build/autoaim_camera_live /home/pi/.cache/rknn-models/0526_416_fp16.rknn 0 - --fps 150
```
