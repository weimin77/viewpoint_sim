# D405 单帧食物分割

在仓库根目录运行，依赖 NumPy、OpenCV（opencv-python 或 opencv-python-headless）。无需联网、模型权重或连接相机。

```bash
.venv/bin/python segment/food_mask.py
.venv/bin/python -m unittest segment.test_food_mask
```

## 直接输入图像数组

```python
from segment.food_mask import segment_food

result = segment_food(depth, rgb)
mask = result.refined_mask
food = rgb.copy()
food[mask == 0] = 0
```

默认标定下，depth 为 (360, 640) 的原始 uint16 深度图，rgb 为 (360, 640, 3) 的 uint8 RGB 图。使用 OpenCV 或相机 BGR8 流时调用 `segment_food(depth, bgr, color_order="BGR")`。返回的 `depth_mask`、`rgb_mask`、`refined_mask` 及对应的 `*_labels` 均为 NumPy 数组，接口不保存文件。连续采集时可用 `from segment.food_mask import load_config` 和 `cfg = load_config()` 在循环外加载一次，再传入 `config=cfg`。

## 采集与运行

每帧只需保存同步的原始深度图和原始彩色图。脚本默认使用自身目录下的 `config.json`，不读取采集目录里的相机元数据。直接运行时使用 `segment/D405` 样本。每个目录放一对图像即可，支持以下命名。

| 深度图 | 彩色图 |
|---|---|
| depth.png | rgb.png |
| depth_z16.png | rgb.png |
| depth_001.png | rgb_001.png（下划线后可换成任意相同时间戳） |

```bash
.venv/bin/python segment/food_mask.py data/frame01 --output outputs/frame01
# 多组图像或自定义文件名时，直接给出两个路径
.venv/bin/python segment/food_mask.py --depth data/d01.png --rgb data/c01.jpg --output outputs/frame01
```

## 固定配置

- `streams.depth` 和 `streams.color` 保存分辨率和内参。深度流已校正，仅彩色流需要畸变参数。当前均为 640×360。深度图用原始 uint16 PNG，原始值乘以 `depth_scale_m` 得到米。不要使用伪彩深度图、已对齐至 RGB 的深度图或另行去畸变的彩色图。
- `depth_to_color` 保存深度到彩色相机的固定外参。旋转矩阵按本采集程序的 SDK 列序保存，平移单位为米。相机随机械臂移动时无需更新这组外参。
- `segmentation` 仅保存有效深度范围（mm）、最小离面高度（mm）和最小连通域投影面积 `min_area_mm2`（默认 1600 mm²，即 16 cm²）。深度图开运算后，对每个连通域累加各像素的 `Z² / (fx × fy)`，其中 Z 以毫米计。该估计补偿拍摄距离变化，仍受视角、遮挡和边缘缺失影响，不能作为食材真实表面积。
- 默认标定来自样本 D405。更换设备、分辨率、裁剪方式或深度单位后，请核对并更新配置。仅凭两张图无法验证设备序列号和深度单位。可通过 `--config 其他路径.json` 指定另一份完整配置，或用 `--height-mm` 和 `--min-area-mm2` 临时覆盖对应阈值。

默认输出到 `outputs/d405_masks/`，重复运行覆盖同名结果。处理其他帧时可指定新目录，例如

```bash
.venv/bin/python segment/food_mask.py segment/D405 --height-mm 19 --min-area-mm2 1600 --output outputs/frame1
```

| 前缀 | 含义 |
|---|---|
| depth | 深度坐标系。用中央区域的三维点拟合支撑平面，按离面高度分割，开运算后过滤小连通域 |
| rgb | 按标定投影到原始 RGB，重叠时保留近点，仅在无投影采样处补小缝 |
| refined | 在 RGB 上从各实例内部初始化 GrabCut，利用色差和亮度细化，可扩展至深度缺失区域 |

每组都有 `*_mask.png`（8 位，背景 0，前景 255）和 `*_labels.png`（16 位，背景 0，各实例编号从 1 开始，用 cv2.IMREAD_UNCHANGED 读取）。RGB 两组另有 `*_overlay.png` 叠加预览和 `*_cutout.png` 透明抠图。编号只在同一帧内关联，不表示类别。提取单个实例用 `labels == id`。需要原始深度点时用 depth_labels，不要直接用 RGB 坐标索引深度图。

适合支撑面可见、食物分开放置的近距离俯拍，工作深度 100–800 mm。默认参数针对这张 640×360 样本。较薄食物可降低 --height-mm，较小目标可降低 --min-area-mm2（mm²），也会增加误检。相接物体可能合并，其他凸起物也会被视作候选。包装、反光和背景相近的颜色可能导致边界误差。
