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

- [默认场景](configs/default.json) 使用顶部开放的烤箱工位。三层采样高度相对盘面为 261、360、420 mm，每层目标 4 个视点。原始分辨率为 640×360，默认使用位置伺服，裁剪关闭。
- 仿真 JSON 中的长度按米填写，角度按字段后缀使用弧度或度。可用 `"extends": "default"` 编写覆盖配置。对象逐字段合并，数组整体替换。每次采集会保存展开后的配置。
- 使用 `view` 可以查看模型和操作关节。也可以按当前配置导出带相对网格路径的 MJCF。

```bash
.venv/bin/python -m viewpoint_sim view
.venv/bin/python -m viewpoint_sim export-model --output models/default_scene.xml
```

## 2. 实机工作站

在同一环境里安装实机相关的三个本地包，从仓库根目录启动：

```bash
uv pip install --python .venv/bin/python -e . -e ./real_viewpoint_planning -e './real_robot_control[desktop]'
.venv/bin/python -m pro630_control.desktop
```

1. **Settings** 填写 RoboFlow 主机地址、速度和现场确认的欧拉角顺序。点 **Read camera** 读取相机序列号和 RGB 内参，再用 **Import T_FC** 导入手眼标定。矩阵方向为 RGB 相机光学坐标到法兰坐标，导入时按实际标定单位选 `m` 或 `mm`。**Save settings** 保存设备与常用采样设置。
2. **Scene** 导入 PCD/PLY 时选择文件单位，并核对界面显示的毫米尺寸。点云应在工位 B 下，或先加载到工位 B 的变换 `T_B_cloud`，其平移列用毫米。已经连接设备时也可用 **Capture workcell** 获取现场点云。
3. 在 **Scene** 点 **Food box** 或 **Tray box** 编辑对应 ROI。点 **Pick tray Z** 设置食材接触的盘面高度。进入 **Plan & Capture** 后，点云作为只读预览。
4. **Plan & Capture** 填写每层离盘面的高度和照片数，点 **Generate poses** 可离线预览。首次实机采集建议先设一层一个点，在控制器上核对实际运动路径后再点 **Run capture**。

实机预览筛选视场、深度范围和视点差异。实际可达性、点间路径和现场间隙需要在控制器上核对。机械臂配置、采集命令和接线调试见 [实机操作说明](real_robot_control/README.md)。

只想打印规划器的候选点位时，可以运行下面的命令。它输出候选 ID、高度层和法兰位姿。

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
| [`viewpoint_sim/`](viewpoint_sim/) | MuJoCo 建模、运动学、碰撞、采图和回放。`cli.py` 是命令入口，`replay.py` 执行回放，`desktop.py` 是仿真桌面，`widgets.py` 是两套界面共用的控件。 |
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
