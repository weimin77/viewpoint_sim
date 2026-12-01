# myCobot Pro 630 实机走点

本目录调用 `viewpoint_planning.get_motion_points()`，按候选顺序通过大象机器人 `pymycobot.ElephantRobot` 和 RoboFlow TCP 执行。机械臂停稳后可调用 RealSense 采集 RGB-D，也可以通过 `on_capture` 接入已有的采图接口。

## 实机桌面工作站

从 `mujoco_viewpoint_sim` 根目录安装并打开英文桌面界面。工作站用现有仿真模型显示实机的关节反馈，需要可用的 Tk 图形显示和 MuJoCo 渲染环境。

```bash
uv pip install --python .venv/bin/python -e . -e ./real_viewpoint_planning -e './real_robot_control[desktop]'
.venv/bin/python -m pro630_control.desktop
```

界面文字默认使用 13 pt。用 `Ctrl +` / `Ctrl -` 放大或缩小文字，用 `Ctrl 0` 恢复默认字号。

1. **Settings** 集中设置机械臂和相机。填写 RoboFlow 的 IP、现场速度、示教器确认的欧拉角顺序（区分大小写），然后点 **Connect**。**Read camera** 可读取 RealSense 的序列号和校正后的 RGB 内参；只有一台相机时序列号可以留空。**Import T_FC** 导入 RGB 光学坐标到法兰的 4×4 手眼矩阵，导入前选平移单位。支持 JSON、TXT、CSV，导入时以毫米写入规划配置。**Camera options** 可手动填写 RGB 宽高、内参及允许的光轴深度范围。**Robot options** 可加载已有机器人 JSON、导入工位/TCP 矩阵和修改到位容差等。**Read TCP** 读取当前位姿，**Move to TCP** 执行给定的 `X Y Z RX RY RZ`（毫米、度）。
2. **Scene** 先选点云文件的 `mm` 或 `m`，再点 **Import PCD / PLY**。导入后显示以毫米表示的场景尺寸，可用实物尺寸核对。点云使用其他坐标系时，可先导入 `T_B_cloud`（从文件坐标系到工位 B 的 4×4 变换，平移列用毫米）。文件支持 PCD ASCII、binary、binary_compressed，以及 PLY ASCII 和二进制顶点。也可以连机械臂后用 **Capture workcell** 获取现场点云。
3. 在 **Scene** 点 **Food box** 或 **Tray box** 开启对应区域的编辑。首次使用时在顶视图拖框，已有的框可以用方形控制点调整边界、用圆点平移，**Redraw box** 可重新绘制当前选区。点 **Pick tray Z** 后，可以在侧视图点盘面或输入其 Z 值。调整食材高度时，先点 **Food box**，再切到 **3D view** 拖动 **Top Z** 或 **Bottom Z**，或双击标签输入高度。离开 **Scene** 会退出编辑，**Plan & Capture** 里可以旋转、平移和缩放点云。三维视图左键旋转、右键平移、滚轮缩放，**Fit view** 或 **Home** 重新适配窗口。
4. **Plan & Capture** 只需填写每层离盘面的高度和照片数，XY 采样范围默认使用烤盘边界。低频的倾角、尝试次数和采样范围放在 **Sampling options**。点击 **Generate poses** 离线生成并预览。连接机械臂、确认运动路径并选择新输出目录后，点击 **Run capture** 执行。
5. 点击窗口右上角的 **Save settings**，下次启动会恢复设备设置、相机内参和深度范围、点云单位、各层高度和数量等。机械臂设置保存在选定的机器人 JSON，内参及深度范围保存在规划 JSON，其余桌面偏好保存在 `real_robot_control/workstation.local.json`。

每次运行保存 `plan.json`（内参、ROI、各层要求、相机和法兰目标，以及控制器 TCP 点位），以及每个候选的 RGB、深度与实际到位记录。采集请求选定的 RGB 分辨率，并在运动前验证候选的食材投影落在可用像素内。需要畸变校正或内参重映射时，额外保存 `rgb_rectified.png` 和 `depth_rectified_z16.png`；原始 RGB-D 同时保留。

首次实机验证可设一层一个点。预览提供几何结果，实际可达性和运动路径需在现场控制器核对。点云由指定位置的一组 RGB-D 生成，遮挡区域会留空。

[RealSense 点云与坐标投影文档](https://dev.realsenseai.com/docs/projection-in-realsense-sdk-2-0/)

### 采集并保存离线点云

在 **Scene** 点击 **Preview point cloud**，打开独立的 RealSense 彩色点云预览窗口。可以旋转、平移和缩放。取景合适后，在弹窗内点击 **Save point cloud** 并选择路径，保存点击时显示的完整点云为毫米制 `.ply`。关闭弹窗即停止采集。只接一台 RealSense 时，**Settings** 的序列号可以留空。

- **只接相机**时，文件使用 RGB 光学坐标系，X 向右、Y 向下、Z 向前。如果要把这份文件导入工作站编辑 ROI，请先用 **Set cloud transform** 加载从 RGB 光学系到工位 B 的 `T_B_cloud`。相机装在法兰上且已知拍摄时的法兰位姿时，可用 `T_BF @ T_FC` 计算该矩阵，导入时平移列用毫米。
- **连接机械臂并完成手眼标定**后，保持机械臂停稳，保存的文件已使用工位 B 坐标。再次导入时，选择 `mm` 并用 **Clear transform** 清除先前的导入变换，随后在点云中框选 ROI。

也可继续用 **Capture workcell** 把工位 B 点云直接载入 Scene，再用 **Save point cloud** 保存当前场景。

## 安装与查看候选

从项目根目录执行。可编辑安装会读取正在使用的源码目录中的规划配置。

```bash
uv pip install --python .venv/bin/python -e ./real_viewpoint_planning -e ./real_robot_control
.venv/bin/python -m pro630_control
```

默认打印候选点位 JSONL，包含候选 ID、高度层和六维法兰目标。预览可用重复的 `--point` 按指定顺序选点。传入 `--robot-config` 后，预览会打印换算到控制器 Base 和 TCP 的目标，便于与示教器核对。

## 现场配置与运行

复制 `robot_config.example.json` 为现场配置，将标定好的工位和相机参数填进规划包的 `viewpoint_planning/config.json`。在机器人配置里填写以下参数：

| 参数 | 用途 |
|---|---|
| `host`、`speed` | RoboFlow 的 IP 地址和控制器确认可用的笛卡尔速度值。TCP 端口固定为 5001。 |
| `axes` | 控制器欧拉角约定。小写是固定轴，大写是随动轴，按现场控制器验证结果填写。SDK 目标格式为 `[x,y,z,rx,ry,rz]`，使用毫米和度。 |
| `T_base_B` | 项目工位 B 到控制器 Base 的变换。 |
| `T_F_tcp` | 控制器 TCP 到法兰的变换。 |

示例中的两个变换默认填单位矩阵，适用于工位 B 与控制器 Base 重合、控制器 TCP 与法兰重合的情况。现场有偏移时替换成实测的 4×4 矩阵，平移列填毫米。超时、轮询间隔、稳定等待时间和到位容差也能在配置中调整。

先在 RoboFlow 确认 TCP 服务、机器人状态和实际起点。首轮用单个已核对轨迹的候选验证进出，再增加点位。给控制器的是笛卡尔目标，控制器决定实际插值路径，因此现场需独立验证首段、点间转移和结束后退出路径。

```bash
# 仅查看具体发给控制器的位姿
.venv/bin/python -m pro630_control --robot-config real_robot_control/robot_config.json --point h00_c0001

# 在现场验证该段运动后执行这个候选
.venv/bin/python -m pro630_control --robot-config real_robot_control/robot_config.json --execute --point h00_c0001
```

`--execute` 时必须选择候选，重复 `--point` 可按给定顺序执行，`--all` 按规划器顺序执行全部候选。执行过程通过 SDK 检查运动指令应答和空闲状态，等位置与旋转误差持续满足容差后，再读取最终位姿。确认停稳后直接触发到位回调，ROI 和光轴筛选在候选生成时完成。控制器拒绝、通信异常或超时会中止本轮，并尝试调用 `task_stop()`。软件停止依赖 RoboFlow 通信，现场急停仍由设备提供。SDK 单次 I/O 也有自身超时，软件走点超时可能延后到正在等待的 I/O 返回。

## RealSense 到位采集

相机通过 USB 接到运行程序的电脑。从项目根目录安装相机依赖，再执行一个已验证轨迹的点。每次采集指定一个新的输出目录。

```bash
uv pip install --python .venv/bin/python -e ./real_viewpoint_planning -e './real_robot_control[camera]'
.venv/bin/python -m pro630_control \
  --robot-config real_robot_control/robot_config.json \
  --execute --point h00_c0001 \
  --camera-serial YOUR_REALSENSE_SERIAL --capture-output outputs/real_run_01
```

相机在连接机械臂前启动，整轮持续出流。每次停稳后跳过待取的帧组，再取 RGB 和 Depth 帧号均已更新的一组，写入完成后才执行下一点。相机取帧、对齐或保存失败时结束本轮，已保存的点位可保留。省略两个相机选项即可只走点并输出到位记录。

每个候选 ID 有一个目录，例如 `outputs/real_run_01/h00_c0001/`，其中有：

| 文件 | 内容 |
|---|---|
| `rgb.png` | 原始 RGB 分辨率的彩色图像。 |
| `depth_z16.png` | 原始 16 位深度，保留传感器的像素值。 |
| `depth_aligned_z16.png` | 对齐到 RGB 像素坐标的 16 位深度。 |
| `metadata.json` | 候选 ID、高度层、实际到位位姿和误差，以及相机内参、深度比例、帧号、时间戳和深度到 RGB 的变换。 |

深度像素乘以 `camera.depth_scale_m` 得到以米为单位的深度，零表示无有效深度。相机使用 SDK 协商的流配置，分辨率和内参以采集元数据为准。候选筛选使用针孔模型，现场应按实机用于 ROI 投影的 RGB 图像配置分辨率和内参。如果该流有畸变，使用校正后的图像和对应内参核对 ROI。数据记录的是机械臂停稳后读回的位姿和相机帧时间戳，二者使用软件顺序关联。

## 自定义采图回调

```python
from pro630_control import run_motion

def capture(arrival):
    print(arrival.id, arrival.T_BC_actual)
    # 采图方在此采集新帧，并用 arrival.id 关联到位位姿。

run_motion("real_robot_control/robot_config.json",
           point_ids=["h00_c0001"], on_capture=capture)
```

`on_capture` 同步执行，回调返回后才会走下一个点。回调收到 `MotionArrival`，其中实际法兰位姿 `T_BF_actual` 和实际相机位姿 `T_BC_actual` 的平移都用米。Python 调用方也可以通过 `with realsense_capture(serial, output_dir) as capture` 创建内置回调，从 `pro630_control.camera` 导入即可。

[Pro 630 官方 Python SDK 指南](https://docs.elephantrobotics.com/docs/pro630-en/6-SDKDevelopment/python/PyhtonAPI.html) · [RoboFlow 的笛卡尔命令与应答](https://docs.elephantrobotics.com/docs/pro630-en/6-SDKDevelopment/python/Socket_API_EN.html)
