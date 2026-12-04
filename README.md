# MuJoCo + myCobot Pro 630 视点规划与数据采集

本项目为烤盘和食材的 RGB-D 采集生成拍摄位姿，提供 MuJoCo 仿真和 Pro 630 实机工作站。两者共用候选采样、相机朝向计算、ROI 投影和视点筛选逻辑。

| 场景 | 功能 | 启动入口 |
|---|---|---|
| 仿真 | 检查逆运动学和碰撞、采集 RGB-D 与分割标签、回放关节路径 | `python -m viewpoint_sim gui` |
| 实机 | 导入或采集点云、设置 ROI、预览候选位姿、控制 Pro 630 走点并用 RealSense 采图 | `python -m pro630_control.desktop` |

## 1. 安装和运行仿真

以下命令均从仓库根目录执行。先安装 `uv`，再运行安装脚本。脚本会准备 Python 3.12 的 `.venv`，使用 `requirements-lock.txt` 安装依赖，并检查默认场景。

**Ubuntu / WSL**

```bash
bash scripts/setup.sh
.venv/bin/python -m viewpoint_sim gui
```

**Windows PowerShell**

```powershell
powershell -ExecutionPolicy Bypass -File scripts/setup.ps1
.venv/Scripts/python.exe -m viewpoint_sim gui
```

仿真桌面需要 Tkinter 和可用的图形显示。窗口里点 **Run capture** 开始采集，**Camera Preview** 会显示最近保存的 RGB 图像。配置路径留空会使用 `configs/default.json`，输出路径留空会创建 `outputs/desktop_*`。采集完成后点 **Replay** 回放本次结果。

### 浏览器仿真

在仓库根目录启动服务，然后打开 `http://127.0.0.1:8765/`：

```powershell
.\.venv\Scripts\python.exe -m viewpoint_sim web
```

页面使用同一 MuJoCo 场景，支持拖动视角、模拟采集、停止和回放本次采集，并显示法兰位置与关节角。采集结果写入服务端的 `outputs/web_*`。可用 `--config` 指定仿真配置、`--speed` 调整回放速度、`--port` 修改端口。

如需显示实机只读反馈，增加 `--robot-host <RoboFlow地址>`。右侧默认每秒读取一次使能、运动状态、六轴角度和 TCP，并在独立 MuJoCo 模型中显示。适配器**复用一条持久 TCP 连接**，失败才重连，并按 1→2→4…秒退避到 30 秒上限——如果每次采样都新建连接，会让 RoboFlow 的 socket 解析器在几分钟内崩溃（SIGSEGV，`SocketParser::OnRecvData`）。同一台机器人只应运行一个轮询服务。断线、超时或未使能时标记离线，保留最后画面但不代表当前姿态。两个视图均可独立旋转、平移和缩放。当前直接按轴序映射角度，尚未验证关节零位、方向、TCP 或工位变换，不能视为已完成的数字孪生或用于实机安全判断。仿真通过也不能证明实机路径安全；网页不发送实机运动指令。

增量开发接口：`GET /api/v1/simulation` 返回仿真状态；`GET /api/v1/telemetry` 返回 `status`、`message`、`joints_deg`、`tcp_pose`、`enabled`、`moving`、`received_unix_s`、`age_s`、`mapping` 和 `source`；`tcp_pose` 是控制器基座系 TCP 的 `[x, y, z, rx, ry, rz]`，单位分别为 mm 和 deg，旋转约定为 Rz·Ry·Rx。关节和 TCP 顺序读取，并非同步快照，不能用于运动安全判断。`GET /api/v1/live.jpg` 返回最近反馈渲染图。`viewpoint_sim.telemetry.LiveTwin` 使用提供 `read()` 的遥测源，便于替换或扩展，服务器禁用实机遥测时仍可独立运行仿真。离线状态和数据时间必须一起判断。

若需让可信局域网内其他设备访问，用 `--host 0.0.0.0` 监听所有网卡，启动日志会列出本机当前全部可用地址，客户端访问 `http://<该地址>:8765/`。服务**没有身份认证或 TLS**，不要暴露到公网或不可信网络；访问者可启动和停止仿真任务、读取遥测。部署到 VPS 前须另加认证、TLS 和访问隔离；VPS 环境也需要 MuJoCo 支持的离屏渲染环境。

公司 Wi-Fi 是动态 IP：**本机地址变了**用新地址访问即可；**树莓派地址变了**时，`--robot-host` 可以给一组候选（逗号分隔），适配器按顺序尝试并记住成功的一个，例如 `--robot-host 10.12.94.245,raspberrypi.local`。`raspberrypi.local` 依赖 mDNS：树莓派侧 avahi 已在运行，Linux/macOS 通常可直接解析，本机 Windows 目前解析不了，所以最稳妥的仍是让 IT 给树莓派做 DHCP 保留，或现场用 `mstsc` / `ssh` 查到当前地址后再填。**同一台机器人只运行一个轮询服务**。 [遥测源码](viewpoint_sim/telemetry.py)

### 命令行采集和回放

下面的短任务使用 [扰动与裁剪配置](configs/jitter_and_crop.json)，目标是在盘面上方约 330 mm 的一层采两张。输出目录应当是新建的或为空。Linux/WSL 上没有桌面窗口时可用 EGL 离屏渲染。

```bash
MUJOCO_GL=egl .venv/bin/python -m viewpoint_sim run \
  --config configs/jitter_and_crop.json --headless --output outputs/sim_quick_01
```

省略 `--config` 即使用默认场景。打开本次结果的 `outputs/sim_quick_01/report.html` 可以查看图像、位姿和统计。回放时传入实际采集目录：

```bash
.venv/bin/python -m viewpoint_sim replay --result outputs/sim_quick_01
.venv/bin/python -m viewpoint_sim replay --result outputs/sim_quick_01 --physics
```

普通回放按保存的路径更新关节角。`--physics` 使用 MuJoCo 位置伺服。`--speed 1` 按原速播放，命令行默认 `4` 倍速。可用 `--headless` 在终端检查回放，用 `--no-controls` 隐藏回放控制窗口。生成 GIF 时按下面的命令单独使用 `--gif`，它走离屏运动学回放。

```bash
MUJOCO_GL=egl .venv/bin/python -m viewpoint_sim replay \
  --result outputs/sim_quick_01 --gif outputs/sim_quick_01/motion_preview.gif
```

### 场景和模型

- [默认场景](configs/default.json) 使用顶部开放的烤箱工位。三层采样高度相对盘面为 300、360、420 mm，每层目标 4 个视点。这个高度是仿真工位 B 系里相机光心到盘面的距离，不是到标定板的距离；640×360 真实内参下，261 mm 时食材 ROI 整盒入画的概率只有 18%，300 mm 起为 100%。原始分辨率为 640×360，默认使用位置伺服，裁剪关闭。
- 仿真 JSON 中的长度按米填写，角度按字段后缀使用弧度或度。可用 `"extends": "default"` 编写覆盖配置。对象逐字段合并，数组整体替换。每次采集会保存展开后的配置。
- 使用 `view` 可以查看模型和操作关节。也可以按当前配置导出带相对网格路径的 MJCF。

```bash
.venv/bin/python -m viewpoint_sim view
.venv/bin/python -m viewpoint_sim export-model --output models/default_scene.xml
```

### 相机标定绑定

[默认配置](configs/default.json) 直接使用 **2026-12-04 实测的法兰→相机矩阵** `camera.T_FC`（米，内参 640×360）。这次标定不再依赖控制器姿态：用 12 个静止位姿、URDF 正运动学算出的法兰位姿和棋盘角点做 `cv2.calibrateHandEye`，棋盘在基座系的一致性 **0.218 mm / 0.049°**，重投影 0.23 px，奇偶分割互检 1.4 mm / 0.44°。

```text
T_FC 平移 (37.13, 5.35, 5.99) mm；相机光轴 = link6 的 +X（工具轴）
```

关节映射同样写进配置：`robot.joint_mapping` 用 `q_urdf = signs * q_controller + offsets_deg`，本次识别为 `[1,1,1,1,1,-1]`（J6 反向）与 `[0,90,0,90,0,0]` 度。J2/J4 的 90° 零位由 12 个位姿的位置残差 0.02 mm 确定；J6 符号只影响姿态、不影响末端位置，由相机图像比对确定。`verified: true` 后，网页右侧的标记会从 `UNVERIFIED` 变为 `VERIFIED`。

查看当前标定链，不连接实机：

```powershell
.\.venv\Scripts\python.exe -m viewpoint_sim frames
```

`frames` 打印 `T_FC`、刚体校验、模型光心位置和 `robot.base` 的声明状态。控制器姿态输出与 URDF 法兰姿态在宽工作空间内不一致（相对旋转角可差数十度），这条通道目前只用于记录，不参与几何；相机安装以实测 `T_FC` 为准。实机规划配置 [config.json](real_viewpoint_planning/viewpoint_planning/config.json) 仍是归档 640×360 口径，待换成同一实测矩阵。

## 2. 实机工作站

在同一环境里安装实机相关的三个本地包，从仓库根目录启动：

```bash
uv pip install --python .venv/bin/python -e . -e ./real_viewpoint_planning -e './real_robot_control[desktop]'
.venv/bin/python -m pro630_control.desktop
```

1. **Settings** 填写 RoboFlow 主机地址、速度和现场确认的欧拉角顺序。点 **Read camera** 读取相机序列号和 RGB 内参，再用 **Import T_FC** 导入手眼标定。矩阵方向为 RGB 相机光学坐标到法兰坐标，导入时按实际标定单位选 `m` 或 `mm`。**Save settings** 保存设备与常用采样设置。
2. 在 **Scene** 点 **Preview point cloud** 打开 RealSense 点云预览。取景合适后，在弹窗内点 **Save point cloud** 保存当前帧。再用 **Import PCD / PLY** 导入文件。点云应在工位 B 下，或先加载变换 `T_B_cloud`，其平移列用毫米。 [离线点云采集说明](real_robot_control/README.md#采集并保存离线点云)
3. 在 **Scene** 点 **Food box** 或 **Tray box** 编辑对应 ROI。点 **Pick tray Z** 设置食材接触的盘面高度。进入 **Plan & Capture** 后，点云作为只读预览。
4. **Plan & Capture** 填写每层离盘面的高度和照片数，点 **Generate poses** 可离线预览。首次实机采集建议先设一层一个点，在控制器上核对实际运动路径后再点 **Run capture**。

实机预览筛选视场、深度范围和视点差异。实际可达性、点间路径和现场间隙需要在控制器上核对。机械臂配置、采集命令和接线调试见 [实机操作说明](real_robot_control/README.md)。

### 通过 Python 获取运动点位

从仓库根目录安装规划包。已经安装实机工作站时可直接调用。

```bash
uv pip install --python .venv/bin/python -e ./real_viewpoint_planning
```

#### 调用前配置

把包内 JSON 的示例值换成现场数据。保持 `"units": "mm"`，ROI 坐标、采样范围、层高、深度范围及 4×4 变换的平移列都用毫米，相机内参用像素。工位 B 的 +Z 朝上。 [规划配置](real_viewpoint_planning/viewpoint_planning/config.json)

| 参数 | 填写方法 |
|---|---|
| `camera.T_FC` | 手眼标定得到的 4×4 齐次矩阵，将 **RGB 相机光学系**中的点变换到**法兰系**。如果标定给的是 `T_CF`，先求逆。 |
| `camera.rgb` | 填与规划使用的去畸变 RGB 图像对应的 `width`、`height`、`fx`、`fy`、`cx`、`cy`。 |
| `camera.depth_range` | 填 `[最近光轴深度, 最远光轴深度]`，用于筛选 Food ROI。深度已对齐到规划所用的 RGB 像素网格时，设 `camera.aligned_to_rgb: true`；使用独立深度视场时，填写 `camera.depth` 和 `camera.T_CD`，并移除该开关。 |
| `roi.food_min_B`、`roi.food_max_B` | 填包住食材的三维轴对齐盒子的最小、最大 `[x, y, z]`，都以工位 B 为参考系。 |
| `roi.tray_corners_B`、`roi.tray_z_B` | 在同一 B 系下沿烤盘边界依次填四个 `[x, y, z]`。`tray_z_B` 是食材接触的盘面高度。四角 Z 的跨度不超过 1 mm 时，省略该项会取四角 Z 的平均值，跨度超过 1 mm 时须明确填写。 |
| `sampling.x_B`、`sampling.y_B` | 填相机光心在 B 系下的 XY 采样范围，每个区间按 `[最小值, 最大值]` 填写。 |
| `sampling.heights_above_tray`、`sampling.target_per_height` | 填各层光心离盘面的高度，以及每层期望的点数。例如层高 `[300, 350, 400]`、点数 `3`，表示从盘面向上三层，每层最多返回 3 个点。 |
| `motion_output.axes`、`motion_output.length_unit`、`motion_output.angle_unit` | 按接口约定填写欧拉轴序、位置单位和角度单位。随包示例使用 `xyz`、`mm`、`deg`。小写轴序表示固定轴，大写表示随动轴。 |

最大倾角、图像留边、光轴最小夹角和单层最多尝试次数可以先用默认值。需要调整时，在 `sampling` 中覆盖对应参数。 [筛选默认值与完整配置](real_viewpoint_planning/README.md#实机配置)

工作站的 **Generate poses** 使用当前界面的 ROI 与采样设置。用无参 `get_motion_points()` 生成同一工位的点位时，将现场 ROI 和采样设置填写到包内 JSON。

#### 调用示例与返回值

调用无参接口 `get_motion_points()`，即可离线获取所有高度层通过几何筛选和光轴去重的候选点位。

```python
from viewpoint_planning import get_motion_points

points = get_motion_points()
for point in points:
    print(point.id, point.height_index, point.pose)

# 第一层的六维点位
first_layer_poses = [point.pose for point in points if point.height_index == 0]
```

接口返回 `list[MotionPoint]`，按配置中的层顺序和层内采样顺序排列。`point.id` 是候选编号，例如 `h00_c0001`。`point.height_index` 从 `0` 开始。`point.pose` 是 `[x, y, z, rx, ry, rz]`，代表**工位 B 系下的法兰目标**。每层最多返回 `target_per_height` 个点，通过筛选的候选不足时返回已有点位。

函数自动读取包内配置。配置和随机种子相同时会生成同一批点。

#### 接入控制器

如果控制器接收 Base 系下的 TCP 目标，取 `point.candidate.T_BF_target` 的 4×4 矩阵，按 `T_base_B @ T_BF_target @ T_F_tcp` 换算，再用控制器的欧拉轴序转成六维点位。`T_base_B` 表示工位 B 到控制器 Base，`T_F_tcp` 表示工具 TCP 到法兰。对应坐标系重合时可以用单位矩阵。矩阵运算前统一平移单位，规划器的 4×4 矩阵使用米。

使用本仓库的 RoboFlow 执行模块时，在现场机器人 JSON 中另填 `host`、`speed`、`axes` 和上述两个变换。到位容差、轮询和超时参数也在此 JSON 中设置。执行前由控制端核对实际可达性和点间路径。 [规划接口详情](real_viewpoint_planning/README.md#一次获取运动点位)、[控制器配置](real_robot_control/README.md#现场配置与运行)

如果已安装实机控制包，也可在命令行将候选点位打印为 JSONL。

```bash
.venv/bin/python -m pro630_control
```

## 3. 配置和输出

| 文件或目录 | 用途 |
|---|---|
| [`configs/`](configs/) | MuJoCo 的场景、相机、采样和运动设置。 |
| [共享规划配置](real_viewpoint_planning/viewpoint_planning/config.json) | 实机规划默认值，包括相机标定、示例 ROI、采样和运动输出。长度用毫米。 |
| [机器人配置示例](real_robot_control/robot_config.example.json) | RoboFlow 连接、欧拉角、工位到控制器 Base、TCP 到法兰偏置和到位阈值。实际配置可在工作站保存。 |
| `outputs/` | 每次运行的本地采集结果。采集时自动创建。 |

- **仿真**保存 `report.html`、`config.json`、`views.json`、`summary.json`、`candidates.jsonl` 和 `height_comparison.json`。每个视点保存原始 RGB、毫米深度 PNG、米制深度 NPY、实例标签、食材掩码和位姿元数据。启用 `tray_roi` 并通过裁剪检查时，还会保存同步裁剪的图像。未达到目标数量的运行会在 `summary.json` 标记 `complete=false`，命令行退出码为 `2`。
- **实机工作站**保存 `plan.json`，以及每个候选的原始 RGB、原始 16 位深度、对齐深度和 `metadata.json`。需要重映射时还会保存校正后的图像。深度像素乘以元数据里的 `camera.depth_scale_m` 得到米制深度。

## 4. 代码结构

| 路径 | 职责 |
|---|---|
| [`real_viewpoint_planning/viewpoint_planning/`](real_viewpoint_planning/viewpoint_planning/) | 两条采集流程共用的候选采样、Look-at、ROI 和视场筛选、光轴去重。对接接口见 [规划包说明](real_viewpoint_planning/README.md)。 |
| [`viewpoint_sim/`](viewpoint_sim/) | MuJoCo 建模、运动学、碰撞、采图和回放。`cli.py` 是命令入口，`calibration.py` 负责手眼与法兰/TCP 帧的绑定和校验，`replay.py` 执行回放，`desktop.py` 是仿真桌面，`widgets.py` 是两套界面共用的控件。 |
| [`real_robot_control/pro630_control/`](real_robot_control/pro630_control/) | RoboFlow 控制、RealSense 取帧、点云读写和工位坐标转换。 |
| [`real_robot_control/pro630_control/workstation/`](real_robot_control/pro630_control/workstation/) | 实机桌面流程、布局、设置、点云交互和采集执行。 |
| [`assets/`](assets/)、[`scripts/`](scripts/) | 模型与资源，安装、硬件探测和结果验证脚本。 |

## 5. 验证和许可

```bash
.venv/bin/python -m viewpoint_sim check
MUJOCO_GL=egl .venv/bin/python -m unittest discover -s tests -v
.venv/bin/python -m unittest discover -s real_viewpoint_planning/tests -v
.venv/bin/python -m unittest discover -s real_robot_control/tests -v
.venv/bin/python scripts/verify_results.py outputs/sim_quick_01
```

实机测试的依赖按第 2 节安装。`verify_results.py` 读取已生成的仿真数据，检查关节路径、位姿、图像对齐和裁剪结果。仿真的理想深度、示例动力学参数和离散碰撞检查用于验证流程，实机的标定、运动和拍摄质量由现场验收。

项目与机械臂资源的许可分别见 [项目 LICENSE](LICENSE) 和 [Pro 630 模型 LICENSE](assets/mycobot_pro_630/LICENSE)。官方 URDF 和网格来源、固定提交及校验记录见 [模型来源](assets/mycobot_pro_630/provenance.json)。
