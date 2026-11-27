# 代码模块手册

仓库实现了从食材和烤盘 ROI 到 RGB-D 数据集的两条流程。共享规划包负责候选采样和几何筛选。MuJoCo 在此基础上计算关节路径并渲染图像，实机工作站则把目标交给 RoboFlow，并在停稳后用 RealSense 采集。

| 文档 | 覆盖内容 |
| --- | --- |
| [共享位姿规划](planning.md) | 配置归一化、分层采样、Look-at、RGB 与 Depth 几何筛选、光轴去重、到位复核、控制方接口 |
| [MuJoCo 仿真](simulation.md) | 命令与桌面入口、工位建模、逆运动学、碰撞、路径、伺服执行、采图、裁剪、统计和回放 |
| [Pro 630 实机控制与工作站](real-robot.md) | CLI、RoboFlow 驱动、RealSense 采集、点云读写和变换、ROI 交互、计划预览和执行 |
| [脚本、资源与测试](tools-and-tests.md) | 安装脚本、模型资源、硬件探测、结果复核和各测试文件的覆盖范围 |

启动命令和典型工作流见[项目 README](../README.md)。

## 两条采集链路

- 仿真从 `viewpoint_sim.cli` 或仿真桌面进入。`viewpoint_sim.planner.run()` 调用共享候选采样，再做 IK、关节限位、碰撞与路径检查。执行到位后复核相机位姿和渲染结果，输出数据集与回放路径。 [仿真任务编排](../viewpoint_sim/planner.py)
- 实机 CLI 调用 `get_motion_points()`。工作站把现场内参、点云 ROI 和每层目标数传给 `motion_points_from_config()`。两条实机入口都经 `controller` 发送控制器 Base 系下的 TCP 目标，停稳后调用采图回调。 [CLI](../real_robot_control/pro630_control/__main__.py)、[工作站规划](../real_robot_control/pro630_control/workcell.py)、[实机执行](../real_robot_control/pro630_control/controller.py)

仿真与实机在同一份代码中共享采样、投影和去重规则。仿真有单独的任务循环和随机数流，实机批量接口按层独立初始化随机数。即使参数相同，两条链路也可能生成不同的候选序列。仿真受 IK、碰撞和渲染质量等额外条件约束，两侧最终接受的候选也可能不同。

## 坐标系与单位

变换用 4×4 刚体矩阵和列向量约定。`T_AB` 把 B 系中的点映射到 A 系。B 是 +Z 向上的工位坐标系，F 是机械臂法兰，C 和 D 分别是 RGB 和 Depth 光学系，光学系 +X 向右、+Y 向下、+Z 向前。实机另有控制器 Base 和所配置的工具 TCP。 [共享几何](../real_viewpoint_planning/viewpoint_planning/geometry.py)、[控制器坐标换算](../real_robot_control/pro630_control/controller.py)

| 表示 | 单位与含义 |
| --- | --- |
| 仿真配置与关节路径 | 几何长度用米，关节角用弧度，阈值按字段后缀识别度或弧度。 |
| 实机规划 JSON、工作站点云、机器人配置中的变换 | 当前示例使用毫米。4×4 矩阵的单位只影响平移列。内参用像素，角度按字段约定。 |
| 规划算法、控制器内部计算与位姿矩阵输出 | 平移统一用米。诸如 `height_above_tray_m` 的字段按米记录。 |
| 候选六维位姿 `MotionPoint.pose` | 长度单位、角度单位和欧拉轴序由 `motion_output` 配置，示例为毫米和度。它表示 B 系下的法兰。 |
| 实际发送给 RoboFlow 的六维点 | 毫米和度，欧拉轴序按机器人配置 `axes`。它表示控制器 Base 系下的 TCP。 |

## 从问题定位到代码

| 想调整的问题 | 优先看的模块 |
| --- | --- |
| 各层候选怎样生成，为什么少于请求数量 | [共享采样和筛选](planning.md) |
| 仿真相机拍到的背景太多，想调整裁剪 | [仿真采图、裁剪和报告](simulation.md#采图裁剪统计与报告) |
| 导入点云后大小、方向或 ROI 高度不对 | [点云与工位几何](real-robot.md#点云与工位几何) |
| 控制器点位、到位日志或停止逻辑有问题 | [实机入口与控制器](real-robot.md#入口与运动控制) |
| 想在采图文件里找到原图、深度或内参 | [RealSense 采集与保存](real-robot.md#realsense-采集与保存)、[仿真采图输出](simulation.md#采图裁剪统计与报告) |
| 想验证某项改动 | [测试覆盖](tools-and-tests.md#测试覆盖) |
