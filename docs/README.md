# 模块与迁移说明

项目使用 Pyseed 的 src 目录、延迟导入、配置校验和构建后端。一个 wheel 提供以下模块，使用方可以按需选择依赖。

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
| 仿真 Web 页面 | viewpoint.gui.web | HTTP 服务、相机视角与图像 |

## 离线调用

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
