# D405 单帧数据采集报告

- 采集时间：2026-12-08 16:14:49（树莓派本地时间）
- 采集帧标签（tag）：`20261208-161449`
- 数据目录（树莓派）：`/home/pi/d405_capture/data/20261208-161449/`
- 打包文件（树莓派）：`/home/pi/d405_capture/d405_one_frame_20261208-161449.tar.gz`（1.9 MB）
- 本地副本：`outputs/d405_alg/d405_one_frame_20261208-161449.tar.gz`（1.9 MB）

## 1. 相机与环境

| 项 | 值 |
|---|---|
| 相机 | Intel RealSense D405（product line D400） |
| 序列号 | 260322274982 |
| 固件 | 5.15.1.55 |
| SDK | pyrealsense2 2.54.2 |
| 主机 | raspberrypi，Debian GNU/Linux 10 (buster) |
| 内核 | 5.10.35-rt39-v8-catbot-mini+（aarch64） |

## 2. 采集参数

| 项 | 值 |
|---|---|
| 分辨率 / 帧率 | 640 × 360 @ 30 fps（四路流同时开启） |
| 流 | depth z16、color bgr8、infrared 1 y8、infrared 2 y8 |
| 预热 | 40 帧 |
| 输出 | 1 个同步帧组（同一 frameset） |
| 深度单位 | `depth_scale = 1e-4 m/unit`（原始值 × 1e-4 = 米） |
| 采集脚本 | `/home/pi/d405_capture/capture_frame.py` |
| 质检脚本 | `/home/pi/d405_capture/qa_frame.py`（结果 `logs/qa_final.json`，`ok: true`） |

时间戳（同一帧组，单位 ms）：
`depth = ir_left = ir_right = 1796717693892.406`，`color = 1796717693892.709`（相差 0.3 ms），帧号均为 41。

## 3. 产物清单（与需求 10 个文件一一对应）

| 需求文件 | 实际文件 | 说明 |
|---|---|---|
| `depth_*.png` | `depth_20261208-161449.png` | 16bit 原始深度（PNG bit_depth=16、灰度，值 = 原生深度单位） |
| `depth_*.txt` | `depth_20261208-161449.txt` | 深度内参、畸变、depth→color 外参 |
| `depthRender_*.png` | `depthRender_20261208-161449.png` | 伪彩色深度预览（按有效深度自动拉伸） |
| `ir_left_*.png` | `ir_left_20261208-161449.png` | 左目红外 8bit |
| `ir_left_*.txt` | `ir_left_20261208-161449.txt` | 左目内参、畸变、IR→color 外参 |
| `ir_right_*.png` | `ir_right_20261208-161449.png` | 右目红外 8bit |
| `ir_right_*.txt` | `ir_right_20261208-161449.txt` | 右目内参、畸变、IR→color 外参 |
| `rgb_*.png` | `rgb_20261208-161449.png` | 彩色图 640×360×3 |
| `rgb_*.txt` | `rgb_20261208-161449.txt` | 彩色内参、畸变 |
| `pc_*.ply` | `pc_20261208-161449.ply` | 彩色点云（binary_little_endian，xyz float32 + rgb uint8） |

附加：`capture.json`（同一目录）记录设备、四路内参、外参、时间戳、帧号、深度统计、点数等，便于程序读取。

## 4. 内参 / 畸变 / 外参摘要

| 流 | fx, fy | cx, cy | 畸变模型 | 系数 |
|---|---|---|---|---|
| depth | 323.299, 323.299 | 322.510, 185.301 | Brown-Conrady | 0, 0, 0, 0, 0 |
| ir_left | 323.299, 323.299 | 322.510, 185.301 | Brown-Conrady | 0, 0, 0, 0, 0 |
| ir_right | 323.299, 323.299 | 322.510, 185.301 | Brown-Conrady | 0, 0, 0, 0, 0 |
| color | 327.521, 327.208 | 321.961, 183.806 | inverse Brown-Conrady | -0.054897, 0.058418, 0.000556, 0.000527, -0.019603 |

- depth→color：旋转≈单位阵，平移≈(0, 0, 0) m（该机型 SDK 标定中深度与彩色共光心）。
- ir_left→color、ir_right→color：完整 R/T 已写入对应 txt（`[extrinsics_to_color]`）。

## 5. 数据质量

| 项 | 结果 |
|---|---|
| 深度有效率 | 70.0%（0 值 69,060 像素为无效；`0xFFFF` 973 像素也应按无效处理） |
| 深度范围 | min 0.296 m，p1 0.326 m，中位数 **0.375 m**，p99 1.678 m，max 6.421 m（帧边缘远处背景） |
| 左/右 IR 均值 | 54.21 / 55.90（8bit） |
| 彩色 | 640×360×3，正常 |
| 点云 | **165,030** 点（过滤 0.05 m < z < 3.0 m；彩色相机坐标系） |
| 点云 bbox | x [-2.347, 2.780]，y [-0.329, 1.402]，z [0.296, 2.956] m（含帧边缘远背景点） |
| 质检 | `qa_frame.py` 全部通过（文件齐备、16bit、PLY 大小与头一致、内参完整） |

## 6. 使用注意

1. `depth_*.png` 是**原生深度单位**，换算：`depth_m = raw * 1e-4`；无效值 = 0，另有少量 `65535` 也应剔除。
2. `pc_*.ply` 在**彩色相机坐标系**，已按彩色内参反投影并用彩色图着色；远处边缘点（>3 m）已过滤。
3. 彩色畸变模型为 `inverse_brown_conrady`，做去畸变时请按该模型的约定使用系数。
4. 四路图像来自同一 frameset，可直接按同名 tag 对齐；更精确的逐流时间戳见 `capture.json` 的 `frame_timestamps`。

## 7. 复现方式

```bash
# 单帧（自动生成时间戳 tag）
cd /home/pi/d405_capture && python3 capture_frame.py

# 指定 tag
python3 capture_frame.py --tag my_tag

# 质检
python3 qa_frame.py data/<tag>

# 打包
tar czf d405_<tag>.tar.gz -C data <tag>
```

> 采集脚本只短暂打开相机，不触碰机械臂控制程序、其工作目录或其服务；采集期间机械臂保持使能且未运动。
