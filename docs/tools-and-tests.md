# 脚本、资源与测试

[模块手册](README.md)

## 工具脚本

命令示例从仓库根目录执行。设备探测和结果复核依赖与目标任务对应的 Python 环境。

| 源码 | 输入与输出 | 职责 |
| --- | --- | --- |
| [`scripts/setup.sh`](../scripts/setup.sh) | `bash scripts/setup.sh`，建立或复用 Linux / WSL 的 `.venv`。 | 用 uv 准备 Python 3.12 和锁定依赖，安装后调用 `viewpoint_sim check` 校验默认模型。 |
| [`scripts/setup.ps1`](../scripts/setup.ps1) | `powershell -ExecutionPolicy Bypass -File scripts/setup.ps1`，准备 Windows 的 `.venv`。 | 用 Windows 虚拟环境路径完成同样的安装与模型检查。 |
| [`scripts/prepare_robot.py`](../scripts/prepare_robot.py) | 读取官方 COLLADA `.dae`，重建对应 `.obj` 与 `mesh_conversion.json`。 | 校验 Z 向上，应用场景变换和原始长度比例，记录网格范围、面数及哈希。使用额外的 `trimesh`、`pycollada`，适用于更新模型资源。 |
| [`scripts/audit_clearance.py`](../scripts/audit_clearance.py) | `.venv/bin/python scripts/audit_clearance.py`，向终端打印不同距离余量下的检查结果。 | 在 MuJoCo 中从几何合格的视点采集可行 IK 解，比较单姿态、起点到目标和目标间关节插值，统计首次碰撞，并排除指定固定组合后估算限制间隙。输出描述抽样工况。 |
| [`scripts/probe_hardware.py`](../scripts/probe_hardware.py) | 传 `--robot-host`、`--camera-serial` 中至少一个，以及新目录 `--output`。写 `metadata.json`，启用相机时另写 `rgbd.npz`。 | 独立读 Pro 630 关节反馈或取一组 RealSense RGB-D，记录流内参、时间戳、尺度与 D 到 C 的外参。机器人侧只读取反馈。 |
| [`scripts/verify_results.py`](../scripts/verify_results.py) | 传入已有仿真结果路径，例如 `.venv/bin/python scripts/verify_results.py outputs/sim_quick_01`。 | 读取已有结果，在 MuJoCo 中重验关节路径和实际相机矩阵，核对安装变换、采样高度与扰动、几何及光轴差异、图像像素对齐和裁剪内容。 |

## 打包、配置和模型资源

| 文件或目录 | 用途 |
| --- | --- |
| [根 `pyproject.toml`](../pyproject.toml) | 仿真包元数据和 `viewpoint-sim` 命令。将 `assets`、`configs` 和共享规划源码纳入安装包。 |
| [规划包 `pyproject.toml`](../real_viewpoint_planning/pyproject.toml) | 单独安装 `viewpoint_planning`，并附带其默认 `config.json`。 |
| [实机包 `pyproject.toml`](../real_robot_control/pyproject.toml) | 安装 `pro630_control` 与工作站子包，定义 CLI 和桌面启动入口，并声明相机与桌面可选依赖。 |
| [`requirements-lock.txt`](../requirements-lock.txt) | 安装脚本读取的仿真依赖固定版本。 |
| [`assets/__init__.py`](../assets/__init__.py)、[`assets/mycobot_pro_630/`](../assets/mycobot_pro_630/) | 资源包标记，Pro 630 URDF、SRDF、网格及原始来源、转换记录、关节限位参考和许可。仿真构建模型使用其中的 URDF、SRDF 与 OBJ。 |
| [`assets/fonts/`](../assets/fonts/) | HTML 离线报告使用的 WOFF 字体及来源、许可。 |
| [`models/default_scene.xml`](../models/default_scene.xml) | 可交给 MuJoCo 查看器的 MJCF 文件，含相对网格路径。仿真主流程根据所选配置动态生成 MJCF。 |

## 测试覆盖

| 文件 | 验证内容 |
| --- | --- |
| [`tests/test_mujoco_workcell.py`](../tests/test_mujoco_workcell.py) | 仿真配置、共享算法接入、URDF 与 MuJoCo 的 FK 一致性、RGB-D 和分割对齐、非居中内参、食材掩码、裁剪、位置伺服、碰撞路径、采集和回放回调。 |
| [`tests/test_playback.py`](../tests/test_playback.py) | 速度更新、暂停、立即重放、终止、进度，以及英文界面主要控件的标签。 |
| [`tests/test_web.py`](../tests/test_web.py) | 浏览器服务状态、图像和命令令牌，视角输入校验，只读遥测协议及失效状态。 |
| [`tests/test_calibration.py`](../tests/test_calibration.py) | 刚体校验与投影、H 与 F 的合成顺序、report/project/reject 策略、640×360 默认绑定、旧 `camera.mount` 兼容、非刚体 `T_FC` 拒绝和 `frames` 报告。 |
| [`real_viewpoint_planning/tests/test_planning.py`](../real_viewpoint_planning/tests/test_planning.py) | 分层采样确定性、配置补齐与单位兼容、欧拉角转换、批量筛选、到位复核、独立 Depth 内外参、刚体矩阵和针孔模型验证。 |
| [`real_robot_control/tests/test_controller.py`](../real_robot_control/tests/test_controller.py) | 使用假 SDK 与时钟核对点位顺序、坐标和到位确认、停止、超时、异常及采图回调。 |
| [`real_robot_control/tests/test_camera.py`](../real_robot_control/tests/test_camera.py) | 双流帧号推进、原始深度和机器人元数据保存、采图失败时关闭流且不提交该样本。 |
| [`real_robot_control/tests/test_cloud_io.py`](../real_robot_control/tests/test_cloud_io.py) | PLY、PCD 格式读取、压缩点云颜色、毫米转换、导出和文件坐标到工位坐标的变换。 |
| [`real_robot_control/tests/test_cloud_view.py`](../real_robot_control/tests/test_cloud_view.py) | 三维旋转与缩放、正交投影、ROI 手柄、编辑锁定、Food 高度、Tray 角点和重叠像素深度。 |
| [`real_robot_control/tests/test_desktop_settings.py`](../real_robot_control/tests/test_desktop_settings.py) | 界面设置持久化，场景页 ROI 工具切换、空盘面高度、采样输入、相机识别和机器人默认矩阵。 |
| [`real_robot_control/tests/test_workcell.py`](../real_robot_control/tests/test_workcell.py) | 手眼导入、实测法兰与相机外参链、每层采样数量、校正算法、采集计划与输出、分辨率不一致时提前终止。 |

```bash
MUJOCO_GL=egl .venv/bin/python -m unittest discover -s tests -v
.venv/bin/python -m unittest discover -s real_viewpoint_planning/tests -v
.venv/bin/python -m unittest discover -s real_robot_control/tests -v
```

实机单元测试用模拟设备与固定数据验证软件逻辑。RoboFlow 位姿约定、现场标定、机械臂可达性、路径与实际 RGB-D 质量以设备联调和采集结果为准。
