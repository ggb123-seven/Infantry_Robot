# 在 x86 电脑上把 ONNX 模型转成 RKNN（给协助同学的操作说明）

> 模型信息已于 2026-12-12 用 onnx 库解析核对，第 3、5 节写的是实际结果。
>
> **2026-12-12 更正**：读取 `best2-sim.onnx` 的元数据后确认，它是能量机关（打符）扇叶检测模型（`description: Ultralytics YOLOv8n-pose model trained on my_buff.yaml`，`task: pose`，`kpt_shape: [5, 2]`，`names: {0: 'b'}`），不是装甲板检测模型。本文早先把它写成“装甲板检测”是错的，已在第 3、11、12 节更正。当前自瞄只打装甲板，`best2` 暂不部署；本文的转换流程与具体模型无关，以后拿到装甲板检测模型可照此转换。

## 1. 这件事要做什么

上位机是 RK3588S，用 NPU 跑视觉模型。NPU 只认 `.rknn` 格式，而转换工具 rknn-toolkit2 只能在 x86_64 Linux 上运行，所以请你在 NUC12 i7 上做三件事：

1. 装好 rknn-toolkit2 **2.3.0**（必须是这个版本，板子上的运行库是 2.3.0，版本对不上的话模型可能加载失败）
2. 查看两个模型的输入输出信息，和第 5 节的预期结果对照
3. 把两个 ONNX 都转成 `.rknn`（fp16，不量化），并在 PC 模拟器上和 onnxruntime 对比输出，确认转换没有让结果变差

全程不需要连板子，也不需要显卡。预计 1～2 小时，大部分时间花在装环境上。

## 2. 机器和系统要求

| 项目 | 要求 |
|---|---|
| CPU | x86_64，NUC12 i7 满足 |
| 系统 | **推荐 Ubuntu 22.04 原生安装**；Windows 上的 WSL2（Ubuntu 22.04）也可以 |
| Python | 3.10（Ubuntu 22.04 自带的版本） |
| 内存 | 8 GB 以上 |
| 磁盘 | 预留 5 GB |
| 网络 | 要能访问 GitHub 和 pip 源 |

**不要用 Windows 原生 Python**，rknn-toolkit2 不支持。

## 3. 我会给你的东西

两个模型都来自同济开源仓库 `TongjiSuperPower/sp_vision_25` 的 `assets/` 目录：

| 文件 | 大小（字节） | 用途 |
|---|---|---|
| `best2-sim.onnx` | 12547691 | 能量机关扇叶检测，YOLOv8n-pose 格式（2026-12-12 更正，原误写为装甲板检测）；当前自瞄不用 |
| `tiny_resnet.onnx` | 1105322 | 装甲板数字分类（推测，9 个类别的含义未核实），输入灰度小图 |

收到后先用 `ls -l` 核对大小，不一致说明文件不完整，请重新拷贝。

另外还有一个 `test_images/` 文件夹，里面是 10～20 张我们相机拍的图，jpg 或 png 都可以。两个模型共用这批图：脚本会自动把图缩放到模型需要的尺寸，分类器那边会转成灰度再缩到 32×32。这些图只用来对比数值，不要求里面一定有装甲板。

建议目录这样放：

```
~/rknn_work/
├── best2-sim.onnx
├── tiny_resnet.onnx
├── test_images/
├── inspect_onnx.py   （第 5 节复制）
├── rknn_compat.py    （第 6 节复制，onnx 新版兼容垫片）
└── convert.py        （第 6 节复制）
```

## 4. 安装环境

### 4.1 系统依赖

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip git libgl1 libglib2.0-0
```

### 4.2 建虚拟环境（不污染系统 Python）

```bash
python3 -m venv ~/rknn-venv
source ~/rknn-venv/bin/activate
pip install -U pip
```

以后每次开新终端都要先执行 `source ~/rknn-venv/bin/activate`。

### 4.3 装 rknn-toolkit2 2.3.0

下面两种方法任选一种。**方法 A 失败再用方法 B。**

**方法 A：从官方仓库装**

```bash
cd ~
git clone --depth 1 --branch v2.3.0 https://github.com/airockchip/rknn-toolkit2.git
ls rknn-toolkit2/rknn-toolkit2/packages/x86_64/
```

目录里应该有一个 `requirements_cp310-2.3.0.txt` 和一个文件名带 `2.3.0` 与 `cp310` 的 `.whl`。下面的文件名请以 `ls` 实际看到的为准：

```bash
cd ~/rknn-toolkit2/rknn-toolkit2/packages/x86_64/
pip install -r requirements_cp310-2.3.0.txt
pip install rknn_toolkit2-2.3.0-cp310-cp310-*.whl
```

如果 `--branch v2.3.0` 报找不到分支或标签，就去掉 `--branch v2.3.0` 克隆主线，再到 GitHub 页面的 Releases 或历史提交里找 2.3.0 的 whl 包。

**方法 B：从 pip 源装**

```bash
pip install rknn-toolkit2==2.3.0
```

### 4.4 补装对比要用的包，验证安装

```bash
pip install onnx onnxruntime opencv-python-headless numpy
python -c "from rknn.api import RKNN; print('rknn 导入成功')"
pip show rknn-toolkit2 | head -2
```

`pip show` 显示的版本必须是 **2.3.0**，不是的话请卸载重装。

## 5. 第一步：查看模型信息

把下面内容存成 `inspect_onnx.py`：

```python
#!/usr/bin/env python3
# 打印 ONNX 模型的算子集版本、输入输出形状和开头的若干节点，用来核对转换参数
import sys

import onnx


def dims(value_info):
    # 取张量各维大小，动态维显示为名字或问号
    out = []
    for d in value_info.type.tensor_type.shape.dim:
        if d.HasField('dim_value'):
            out.append(d.dim_value)
        else:
            out.append(d.dim_param or '?')
    return out


def dtype(value_info):
    return onnx.TensorProto.DataType.Name(value_info.type.tensor_type.elem_type)


model = onnx.load(sys.argv[1])
print('ir_version:', model.ir_version)
print('opset:', [(o.domain or 'ai.onnx', o.version) for o in model.opset_import])

# 权重也可能出现在 graph.input 里，需要排除
initializers = {i.name for i in model.graph.initializer}
for i in model.graph.input:
    if i.name not in initializers:
        print('输入:', i.name, dtype(i), dims(i))
for o in model.graph.output:
    print('输出:', o.name, dtype(o), dims(o))

print('节点总数:', len(model.graph.node))
print('算子种类:', sorted({n.op_type for n in model.graph.node}))
print('前 5 个节点:')
for n in model.graph.node[:5]:
    print('  ', n.op_type, list(n.input), '->', list(n.output))
```

运行并保存输出：

```bash
cd ~/rknn_work
mkdir -p out
python inspect_onnx.py best2-sim.onnx | tee out/inspect_best2.txt
python inspect_onnx.py tiny_resnet.onnx | tee out/inspect_tiny_resnet.txt
```

**预期结果**（我们已经解析过一遍）：

| 项目 | `best2-sim.onnx` | `tiny_resnet.onnx` |
|---|---|---|
| opset | `ai.onnx` 17 | `ai.onnx` 17 |
| 输入 | `images FLOAT [1, 3, 640, 640]` | `input FLOAT ['batch_size', 1, 32, 32]` |
| 输出 | `output0 FLOAT [1, 15, 8400]` | `output FLOAT ['batch_size', 9]` |
| 节点总数 | 264 | 55 |
| 第一个节点 | `Conv` | `Conv` |

两点说明：

- 两个模型的第一个节点都是 `Conv`，模型里面**没有**除以 255 的操作，所以第 6 节一律用默认的 `--std 255`，不用试 `--std 1`。
- `tiny_resnet.onnx` 的批量维 `batch_size` 是动态的，脚本会自动固定成 1，这是正常的。

**和上表对不上的话先停下来**，把 `out/inspect_*.txt` 发回，不要继续转换。

## 6. 第二步：转换并对比精度

### 6.1 兼容垫片 `rknn_compat.py`

rknn-toolkit2 2.3.0 内部调用了 `onnx.mapping.TENSOR_TYPE_TO_NP_TYPE`，而 onnx 1.13 起删掉了 `onnx.mapping`，直接导入 rknn 会报 `AttributeError`。把 onnx 降到 1.12 又会把 protobuf 拖回 3.x，与 rknn-toolkit2 要求的 `protobuf>=4.21.6` 冲突。所以保持 onnx 和 protobuf 都是新版，在导入 rknn 之前用下面的垫片把映射补回去（2026-12-12 协助同学实测可用，环境：onnx 1.22.0、onnxruntime 1.23.2、numpy 1.26.4、Python 3.10.12）。

把下面内容存成 `rknn_compat.py`，和 `convert.py` 放在同一目录：

```python
"""rknn-toolkit2 兼容垫片。

rknn-toolkit2 2.3.0 的编译模块里调用了 `onnx.mapping.TENSOR_TYPE_TO_NP_TYPE`，
该属性在 onnx>=1.13 已被移除（文件在 onnx 1.12 之后删掉了）。
而降级 onnx 到 1.12 会把 protobuf 拖到 3.x，与 rknn-toolkit2 要求的
protobuf>=4.21.6 冲突。

因此这里在导入 rknn 之前，用 onnx.helper 现算一份等价映射补回去，
保持 onnx 与 protobuf 都是新版。

用法：在任何 `from rknn...` 之前 `import rknn_compat`。
"""

import numpy as np
import onnx

if not hasattr(onnx, 'mapping'):
    class _OnnxMapping(object):
        """复刻 onnx.mapping 中 rknn 会用到的那两个字典。"""

    tensor_type_to_np_type = {}
    # TensorProto.DataType 的取值 1..21，逐个尝试转换，失败的跳过
    for _dtype in range(1, 32):
        try:
            tensor_type_to_np_type[_dtype] = onnx.helper.tensor_dtype_to_np_dtype(
                _dtype)
        except Exception:
            continue

    _OnnxMapping.TENSOR_TYPE_TO_NP_TYPE = tensor_type_to_np_type
    _OnnxMapping.NP_TYPE_TO_TENSOR_TYPE = {
        np_dtype: dtype for dtype, np_dtype in tensor_type_to_np_type.items()
    }
    _OnnxMapping.STORAGE_TENSOR_TYPE_TO_FIELD = {
        'FLOAT': 'float_data', 'INT32': 'int32_data', 'INT64': 'int64_data',
        'UINT8': 'int32_data', 'DOUBLE': 'double_data', 'UINT64': 'uint64_data',
        'STRING': 'string_data',
    }
    onnx.mapping = _OnnxMapping()
```

### 6.2 转换脚本 `convert.py`

把下面内容存成 `convert.py`：

```python
#!/usr/bin/env python3
# 把 ONNX 转成 RK3588 使用的 RKNN 模型，并在 PC 模拟器上与 onnxruntime 对比输出
import argparse
import glob
import os
import sys

import cv2
import numpy as np
import onnxruntime as ort

# rknn-toolkit2 2.3.0 仍在使用新版 onnx 已删除的 onnx.mapping，必须在导入 rknn 之前补回
import rknn_compat  # noqa: F401
from rknn.api import RKNN


def parse_args():
    p = argparse.ArgumentParser(description='ONNX 转 RKNN 并对比精度')
    p.add_argument('--onnx', required=True, help='输入的 ONNX 文件')
    p.add_argument('--out', required=True, help='输出的 .rknn 文件')
    p.add_argument('--std', type=float, default=255.0, help='归一化除数，两个模型都用默认值 255')
    p.add_argument('--quant', action='store_true', help='做 int8 量化，需要同时给 --dataset')
    p.add_argument('--dataset', default='', help='量化校准图列表文件，一行一个图片路径')
    p.add_argument('--images', default='', help='对比用的测试图目录，留空则跳过对比')
    p.add_argument('--score-row', type=int, default=-1,
                   help='检测模型输出中分数所在的行，best2-sim 填 4，分类器不填')
    p.add_argument('--analysis', action='store_true', help='额外做逐层精度分析')
    return p.parse_args()


def check(ret, step):
    # rknn 接口返回 0 表示成功
    if ret != 0:
        print(f'[失败] {step} 返回 {ret}')
        sys.exit(1)
    print(f'[完成] {step}')


def onnx_input_info(path):
    # 读取 ONNX 输入名、形状和数据类型；只允许批量维是动态的，动态时固定为 1
    sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    inputs = sess.get_inputs()
    if len(inputs) != 1:
        sys.exit(f'模型有 {len(inputs)} 个输入，本脚本只处理单输入，请把 inspect 结果发回')
    inp = inputs[0]
    raw = list(inp.shape)
    if len(raw) != 4:
        sys.exit(f'输入形状 {raw} 不是四维 NCHW，请把 inspect 结果发回')
    shape = [raw[0] if isinstance(raw[0], int) else 1] + raw[1:]
    if not all(isinstance(d, int) for d in shape[1:]):
        sys.exit(f'输入形状 {raw} 除批量维外还有动态维，请把 inspect 结果发回')
    if shape[0] != 1 or shape[1] not in (1, 3):
        sys.exit(f'输入形状 {raw} 不是批量 1、单通道或三通道，请把 inspect 结果发回')
    np_type = np.float16 if 'float16' in inp.type else np.float32
    return sess, inp.name, shape, shape != raw, np_type


def load_input(path, c, h, w):
    # 与板子上的预处理一致：等比缩放后贴到左上角，其余补黑；三通道转 RGB，单通道转灰度
    bgr = cv2.imread(path)
    if bgr is None:
        raise RuntimeError(f'读不了图片 {path}')
    img = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB if c == 3 else cv2.COLOR_BGR2GRAY)
    scale = min(w / img.shape[1], h / img.shape[0])
    nw = max(1, int(img.shape[1] * scale))
    nh = max(1, int(img.shape[0] * scale))
    canvas = np.zeros((h, w, c), np.uint8)
    canvas[:nh, :nw] = cv2.resize(img, (nw, nh)).reshape(nh, nw, c)
    return canvas  # HWC，uint8


def cosine(a, b):
    a = a.ravel().astype(np.float64)
    b = b.ravel().astype(np.float64)
    return float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12))


def main():
    args = parse_args()
    if args.quant and not args.dataset:
        sys.exit('量化需要 --dataset')

    sess, in_name, shape, dynamic, np_type = onnx_input_info(args.onnx)
    _, c, h, w = shape
    print(f'输入 {in_name} 形状 {shape}' + ('（批量维原为动态，已固定为 1）' if dynamic else ''))

    rknn = RKNN(verbose=False)
    # 板子上送入 uint8 原图（三通道为 RGB），除以 std 由 NPU 完成；RK3588S 的平台名就是 rk3588
    rknn.config(mean_values=[[0] * c],
                std_values=[[args.std] * c],
                target_platform='rk3588')

    if dynamic:
        ret = rknn.load_onnx(model=args.onnx, inputs=[in_name], input_size_list=[shape])
    else:
        ret = rknn.load_onnx(model=args.onnx)
    check(ret, 'load_onnx')

    ret = rknn.build(do_quantization=args.quant,
                     dataset=args.dataset if args.quant else None)
    check(ret, 'build（量化）' if args.quant else 'build（fp16）')

    ret = rknn.export_rknn(args.out)
    check(ret, f'export_rknn -> {args.out}')

    images = []
    if args.images:
        for ext in ('*.jpg', '*.jpeg', '*.png', '*.bmp'):
            images += glob.glob(os.path.join(args.images, ext))
        images = sorted(images)[:20]
        print(f'找到 {len(images)} 张测试图')

    stem = os.path.splitext(os.path.abspath(args.out))[0]
    if args.analysis and images:
        # 先把第一张图按模型输入格式存成 npy，单通道模型也能直接分析；分析失败不影响后面的对比
        npy = stem + '_analysis_input.npy'
        # accuracy_analysis 要求 NCHW，而 load_input 返回 NHWC，这里转置后再存
        np.save(npy, load_input(images[0], c, h, w)[None].transpose(0, 3, 1, 2))
        try:
            rknn.accuracy_analysis(inputs=[npy], output_dir=stem + '_snapshot', target=None)
            print(f'[完成] 逐层精度分析，结果在 {stem}_snapshot/')
        except Exception as e:
            print(f'[跳过] 逐层精度分析出错：{e}')

    if images:
        # 不指定 target 时使用 PC 模拟器
        check(rknn.init_runtime(), 'init_runtime（模拟器）')
        worst = None
        top1_diff = 0
        for path in images:
            img = load_input(path, c, h, w)
            x = (img.astype(np.float32) / args.std).transpose(2, 0, 1)[None].astype(np_type)
            ref = sess.run(None, {in_name: x})
            got = rknn.inference(inputs=[img[None]], data_format='nhwc')
            line = [os.path.basename(path)]
            for k, (a, b) in enumerate(zip(ref, got)):
                b = np.asarray(b).reshape(a.shape)
                cs = cosine(a, b)
                d = float(np.max(np.abs(a.astype(np.float64) - b.astype(np.float64))))
                line.append(f'输出{k} 形状{list(a.shape)} 余弦{cs:.6f} 最大误差{d:.4g}')
                worst = cs if worst is None else min(worst, cs)
                if a.ndim == 2:
                    # 分类器：比较第一名类别是否一致
                    ia, ib = int(a[0].argmax()), int(b[0].argmax())
                    line.append(f'类别 {ia}/{ib}' + ('' if ia == ib else ' 不一致'))
                    top1_diff += int(ia != ib)
                if args.score_row >= 0 and a.ndim == 3:
                    # 检测模型：比较最高分数和分数超过 0.5 的候选数，前为 onnx，后为 rknn
                    sa, sb = a[0, args.score_row], b[0, args.score_row]
                    line.append(f'最高分数 {sa.max():.3f}/{sb.max():.3f} '
                                f'过0.5候选 {int((sa > 0.5).sum())}/{int((sb > 0.5).sum())}')
            print(' | '.join(line))
        print(f'所有测试图中最低余弦相似度：{worst:.6f}')
        if top1_diff:
            print(f'分类结果不一致的图片数：{top1_diff}')

    rknn.release()


if __name__ == '__main__':
    main()
```

运行（fp16，不量化），两个模型各跑一次：

```bash
cd ~/rknn_work
source ~/rknn-venv/bin/activate

python convert.py --onnx best2-sim.onnx --out out/best2_fp16.rknn \
    --images test_images --score-row 4 --analysis 2>&1 | tee out/convert_best2.log

python convert.py --onnx tiny_resnet.onnx --out out/tiny_resnet_fp16.rknn \
    --images test_images --analysis 2>&1 | tee out/convert_tiny_resnet.log
```

## 7. 怎么看结果

| 现象 | 说明 |
|---|---|
| 出现 `[完成] export_rknn`，并生成了 `.rknn` 文件 | 转换成功 |
| 最低余弦相似度 ≥ 0.999 | fp16 转换正常（这是经验参考值，不是硬指标） |
| 余弦在 0.99～0.999 之间 | 能用但有偏差，请在说明里写出来 |
| 余弦 < 0.99 | 有问题，请把日志和 `*_snapshot/` 目录一起发回 |
| 检测模型：最高分数两边相差超过 0.02，或过 0.5 候选数差得多 | 请在说明里写出来 |
| 分类器：出现“分类结果不一致的图片数” | 请在说明里写出来；测试图不是装甲板时分数接近，偶尔不一致可以接受 |
| `load_onnx` 或 `build` 失败，报算子或 opset 不支持 | 把完整日志发回，不要自己改模型 |

`best2-sim` 的输出里坐标在 0～640 之间，分数在 0～1 之间，所以“最大误差”主要来自坐标，零点几个像素是正常的。

## 8. 需要交回的东西

把 `out/` 目录打包：

```bash
cd ~/rknn_work
pip show rknn-toolkit2 > out/toolkit_version.txt
lsb_release -a >> out/toolkit_version.txt 2>&1
python --version >> out/toolkit_version.txt 2>&1
tar czf rknn_out.tar.gz out/
```

`rknn_out.tar.gz` 里应该有：

- `inspect_best2.txt`、`inspect_tiny_resnet.txt`：模型信息
- `convert_best2.log`、`convert_tiny_resnet.log`：转换和对比日志
- `best2_fp16.rknn`、`tiny_resnet_fp16.rknn`：转换结果
- `toolkit_version.txt`：工具版本和系统信息
- `*_snapshot/`：逐层分析结果（如果生成了）

另外附一句话说明：用的是原生 Ubuntu 还是 WSL2，以及第 5 节的结果和预期表格是否一致。

## 9. 常见问题

- **`ImportError: libGL.so.1`**：执行 `sudo apt install -y libgl1 libglib2.0-0`，或者把 `opencv-python` 换成 `opencv-python-headless`。
- **pip 下载很慢**：加清华源，例如 `pip install -i https://pypi.tuna.tsinghua.edu.cn/simple 包名`。
- **装 requirements 时版本冲突**：确认是在干净的虚拟环境里装的，必要时删掉 `~/rknn-venv` 重新建。
- **WSL2 内存不够被杀**：在 Windows 用户目录的 `.wslconfig` 里调大 `memory`，然后执行 `wsl --shutdown` 重启 WSL。
- **模拟器推理特别慢**：这是正常的，模拟器在 CPU 上跑，只用来验证精度，不代表板子上的速度。
- **逐层精度分析出错**：脚本会跳过它继续对比，在说明里提一句即可。
- **导入 rknn 时报 `AttributeError: module 'onnx' has no attribute 'mapping'`**：新版 onnx 删掉了 `onnx.mapping`，按第 6.1 节放好 `rknn_compat.py`，并确认 `convert.py` 里的 `import rknn_compat` 写在 `from rknn.api import RKNN` 之前。不要靠降级 onnx 解决，会和 protobuf 版本冲突。
- **逐层精度分析报输入形状不对**：`accuracy_analysis` 要求 NCHW 的 npy，`load_input` 返回的是 NHWC，存之前要先 `transpose(0, 3, 1, 2)`。第 6.2 节的脚本已经改好。

## 10. 这次不用做的事（留给以后）

- **int8 量化**：要用我们自己相机拍的图做校准集，等校准图准备好再做。YOLO 类检测模型（例如 `best2-sim`）的最后一层把坐标（0～640）和分数（0～1）拼在同一个张量里，直接整体量化会把分数压坏，到时候要先在拼接之前把输出拆开，具体怎么拆由我们决定。以后的装甲板检测模型如果也是这种输出，同样适用。

## 11. 附：板子上怎么用（给视觉组自己看）

这一节不用协助同学操作，记录的是转换后板子端代码要遵守的约定。

**能量机关模型 `best2_fp16.rknn`（当前不部署，留作以后打符时参考）**

- 输入：`1×640×640×3`，uint8，NHWC，**RGB**。相机出来的 BGR 图要先转 RGB；除以 255 已经在转换时交给 NPU。
- 预处理：等比缩放，`scale = min(640/宽, 640/高)`，贴到画布左上角，其余补黑。1440×1080 的图缩放后是 640×480，下方 160 行是黑边。
- 注意：Ultralytics 训练和推理默认是等比缩放后居中、四周补 114 灰，和上面的左上补黑不一致。这不影响 ONNX 与 RKNN 的对比，但会影响实际检测效果，真要打符前需确认训练时用的预处理。
- 输出：`1×15×8400`，float。8400 = 80×80 + 40×40 + 20×20，对应 8、16、32 三个步长的格点。
  - 第 0～3 行：框的中心 x、中心 y、宽、高，单位是 640 输入图上的像素，已经解码
  - 第 4 行：目标分数，模型里已经过了 sigmoid，不要再算一次
  - 第 5～14 行：5 个关键点，依次为 x0、y0、x1、y1……x4、y4，同样是输入图像素坐标
  - 坐标除以 `scale` 就是原图坐标；因为贴在左上角，不需要减偏移
- 只有 1 个类别，NMS 要在板子上自己做。同济当前的 `yolov5.cpp`、`yolov8.cpp` 后处理都对不上这个格式（yolov8 那份是 416 输入、2 类、4 个角点），需要我们自己写。

**分类器 `tiny_resnet_fp16.rknn`**

- 输入：`1×32×32×1`，uint8，灰度。按同济 `classifier.cpp` 的做法，把装甲板图案转灰度，等比缩放后贴到 32×32 左上角，其余补黑。
- 输出：`1×9`，是没有过 softmax 的原始分数。要置信度的话在板子上做 softmax，取最大值对应的类别。

## 12. 待确认的问题（视觉组内部）

1. **`best2-sim.onnx` 的 5 个关键点（已降级，暂不处理）**：2026-12-12 已确认它是能量机关扇叶模型，5 个关键点是扇叶上的点。具体对应关系等以后打符时再确认，现在不处理。
2. **装甲板检测用什么（当前最优先）**：`F:\RM` 下除了这两个模型以外，没有其他 `.onnx`、`.pt`、`.pth`、`.rknn`、`.engine`，也就是说本地没有装甲板检测模型。同济配置里写的是 `yolo_name: yolov5`，但仓库里只有 OpenVINO 的 `yolov5.xml/.bin`，rknn-toolkit2 读不了。两条路：传统视觉（找灯条再两两配对）加 `tiny_resnet` 数字分类；或者找同济要原始的 `.pt` 或 ONNX，再按本文的流程转换。规划见 `docs/analysis/vision_autoaim_plan_20261212.md`。
3. **`tiny_resnet` 的 9 个类别和输入预处理**：9 个类别各是什么，数字区域怎么截（透视变换到多大、要不要二值化），需要对照同济 `classifier.cpp` 核实。目前只用 1 张非装甲板图验证过转换（类别 4 对 4）。

## 13. 2026-12-12 转换结果记录

协助同学在 NUC（主机名 `nuc`，Ubuntu 22.04.5，没写明是原生系统还是 WSL2）上完成转换，交回的文件解压在仓库外的 `F:\RM\tongji_assets\rknn_out_check\`，压缩包是 `docs/rknn_out_slim.tar.gz`（未入库）。工具版本：rknn-toolkit2 2.3.0，onnx 1.22.0，onnxruntime 1.23.2，numpy 1.26.4，Python 3.10.12。

| 项目 | `best2_fp16.rknn` | `tiny_resnet_fp16.rknn` |
|---|---|---|
| 大小（字节） | 8555574 | 756588 |
| 目标平台 | `rk3588`（脚本配置与文件内记录一致） | `rk3588` |
| 最终输出余弦 | 1.000000 | 0.999999 |
| 最大误差 | 0.836 像素（坐标量级 0～640，正常） | 0.0126 |
| 逐层最低余弦 | 0.99986（分数那一路的 Sigmoid） | 1.00000 |
| 结果对比 | 最高分数 0.000/0.000，过 0.5 候选 0/0 | 类别 4/4 |
| 测试图 | 1 张 `standard_fanblade.jpg` | 同左 |

结论与未完成项：

1. 两个模型的转换精度正常，日志里的警告不影响结果（tiny_resnet 的“不需要裁剪就别设 inputs”、映射文件提示、`Pipe to stdout was broken`）。
2. **best2 的检测分数没有比到，且不再继续验证。** 2026-12-12 在本机用 onnxruntime 1.23.2 试过两种图：Blender 装甲板渲染的手机翻拍图（整图和裁剪），和 gazebo `rmul_2025.jpg` 贴图。换了 RGB 或 BGR、左上补黑或居中补 114 灰，最高分数都在 1e-4 以下，过 0.25 的候选为 0。原因是 best2 是能量机关模型，不认装甲板，不是转换问题。当前自瞄只打装甲板，best2 的分数验证改记为“打符时再验证”。届时还要查明：`standard_fanblade.jpg` 作为扇叶图为什么也是 0 分，训练时用的是哪种预处理。
3. `tiny_resnet` 只用 1 张非装甲板图验证过，需要有清晰数字的装甲板截图补测。
4. 板子上的 `librknnrt.so` 版本还没核对，应为 2.3.0 或更新。
