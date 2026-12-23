# Viewpoint 中文手册

从 [Web GUI 操作指南](sphinx/source/components/web.rst) 开始，或直接查看 [六视点实验](sphinx/source/export.rst) 中的仿真画面、通过率和位置误差。完整的带编号图注、导航与搜索的版本请在本地构建。

![切换六个视点时的机械臂姿态、投影与指标](sphinx/source/media/views.gif)

## 构建 Sphinx 文档

在仓库根目录执行以下命令，使用 Python 3.11 至 3.13。

```bash
python -m pip install -e '.[docs]'
python docs/build.py
```

构建完成后，用浏览器打开 `docs/sphinx/build/html/index.html`。复制整个 `html/` 目录即可离线浏览。GitHub Actions 的 `docs` 任务也会生成名为 `docs-html` 的 HTML 制品。

| 主题 | 文档 |
|---|---|
| 第一次运行 | [安装与采集](sphinx/source/components/start.rst) · [命令参考](sphinx/source/components/cli.rst) · [Web GUI](sphinx/source/components/web.rst) |
| 原理和参数 | [坐标变换](sphinx/source/components/frames.rst) · [配置参考](sphinx/source/components/config.rst) · [采样与关节路径](sphinx/source/components/planning.rst) |
| 标定与实机 | [手眼标定](sphinx/source/components/calibration.rst) · [实机工作站](sphinx/source/components/workstation.rst) · [实机采集与安全](sphinx/source/components/real_robot.rst) |
| 实验验收 | [六视点对比](sphinx/source/export.rst) · [图像格式与复核](sphinx/source/components/data.rst) · [D405 分割](sphinx/source/components/segmentation.rst) |
| 二次开发 | [Python 接口](sphinx/source/components/api.rst) · [已知限制](sphinx/source/components/limitations.rst) · [常见问题](sphinx/source/components/troubleshooting.rst) |
| 维护与验证 | [公开接口](sphinx/source/reference/api.rst) · [开发检查](sphinx/source/reference/development.rst) |

## 重新生成演示数据

```bash
python -m pip install -e '.[sim,vision]'
viewpoint web --config docs/sphinx/source/demo.json --speed 5
```

打开 http://127.0.0.1:8765/ 并点击“运行仿真采集”。本次演示未连接实机。采集动图保留了浏览器左栏与中央面板，结果动图来自逐次点击 `report.html` 的下一张按钮。静态投影来自视点子目录的 `overlay.png`。更新截图时请同时核对 `views.json` 中的视点编号和表格数字。

## 模块与迁移说明

模块划分与文件位置的精简说明保留在本页；配置字段见 Sphinx 手册的[配置参考](sphinx/source/components/config.rst)，命令行工具见[命令参考](sphinx/source/components/cli.rst)。

项目采用 src 目录、延迟导入、配置校验和构建后端。一个 wheel 提供以下模块，使用方可以按需选择依赖。

| 旧代码 | 新模块 | 用途 |
|---|---|---|
| real_viewpoint_planning/viewpoint_planning | viewpoint.planning | 采样、到位评估、视点去重 |
| 两个包的 geometry 共用部分 | viewpoint.core.geometry | 变换、投影、几何计算 |
| viewpoint_sim/calibration.py 和 mapping.py | viewpoint.calibration | 手眼变换、坐标系和映射拟合 |
| viewpoint_sim 的工位和路径模块 | viewpoint.simulation | MuJoCo、关节路径、碰撞和回放 |
| real_robot_control/pro630_control | viewpoint.robot | RoboFlow、运动反馈、工位 |
| 相机、点云与 segment/food_mask.py | viewpoint.perception | RGB-D、点云读写与分割 |
| 采集、统计、报告 | viewpoint.acquisition | 仿真和实机数据导出、结果复核 |
| Tk 仿真界面与实机工作站 | viewpoint.gui.desktop | app 和 workstation |
| 仿真 Web 页面 | viewpoint.gui.web | HTTP 路由、页面与请求校验 |
| 仿真与实机应用服务 | viewpoint.service | 渲染线程、回放状态、工作站配置与采集 |

## 离线调用

完整的接口说明见 Sphinx 手册的[公开接口](sphinx/source/reference/api.rst)。

```python
from viewpoint import ViewpointPlanner
from viewpoint.planning import load_config
from viewpoint.calibration import frame_report

planner = ViewpointPlanner(load_config())
for candidate in planner.iter_candidates(0):
    if candidate.precheck.accepted:
        print(candidate.T_BF_target)
        break

print(frame_report())
```

`viewpoint plan` 使用理想反馈验证规划流程。仿真运行 `viewpoint simulate` 还会进行逆运动学和碰撞检查。两种模式使用的输入文件和单位不同。

## 文件位置

| 内容 | 默认路径 |
|---|---|
| 仿真工位 | src/viewpoint/configs/default.json |
| 机器人模型和字体 | src/viewpoint/assets/ |
| 规划初始值 | src/viewpoint/planning/config.json |
| 当前工作站的规划配置 | local/planning.local.json |
| 实机接入示例 | src/viewpoint/configs/robot_config.example.json |
| 实机控制器配置与界面设置 | local/robot_config.json 和 local/workstation.local.json |
| 仿真裁剪样例 | src/viewpoint/configs/jitter_and_crop.json |
| 仿真手眼安装矩阵 | src/viewpoint/configs/default.json（camera.T_FC） |
| D405 分割参数 | src/viewpoint/perception/config.json |

运行时的相对路径从当前工作目录计算。没有本地规划文件时，工作站使用包内初始值，保存后使用本地文件。迁移已有工位时请核对实测手眼矩阵、TCP、基座、关节映射和控制器地址。原仓库的现场配置和采集数据没有自动复制。

## 专用工具

原脚本以模块形式保留，使用 `python -m 模块名` 调用。以下工具按用途分组。涉及实机的工具可能连接现场设备，请先核对参数和目标地址。

| 模块前缀 | 工具 |
|---|---|
| viewpoint.calibration | analyze_robot_poses、record_robot_poses、capture_handeye_pose、auto_handeye_series、solve_handeye、diagnose_handeye |
| viewpoint.robot | probe_hardware、joint_step、closed_loop_check、execute_sim_target |
| viewpoint.perception | pi_grab_color、segment_real_models、measure_real_objects |
| viewpoint.simulation | make_camera_meshes、prepare_robot、make_real_board_config、audit_clearance |
| viewpoint.acquisition | verify_results、real_capture_run |

模型转换读取当前目录下的 assets/mycobot_pro_630，使用 meshes 扩展依赖。重新生成模型时从 src/viewpoint 运行。相机板网格工具也会写入当前目录的 assets。树莓派独立抓图文件位于 src/viewpoint/perception/pi_grab_color.py，需部署到远端配置指定的位置。

## 离线验收

```bash
viewpoint simulate --headless --output outputs/demo
python -m viewpoint.acquisition.verify_results outputs/demo
viewpoint capture --views outputs/demo --dry-run
```

原项目中的历史交接资料、机械装配压缩包、研究 PDF 和完整相机数据保留在原目录。新项目仅保留分割测试使用的 RGB 和深度图。示例场景见 [MJCF](models/default_scene.xml)。修改工位后可用 `viewpoint export-model` 重新导出。
