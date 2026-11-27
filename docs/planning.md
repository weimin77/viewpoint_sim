# 共享位姿规划

[模块手册](README.md) · [规划包对接说明](../real_viewpoint_planning/README.md)

代码位于 `real_viewpoint_planning/viewpoint_planning/`。它用配置中的 ROI、相机针孔模型和安装矩阵，计算带相机朝向的法兰目标。可在无机械臂、无相机的环境下生成候选和复核已记录的位姿。可达性、路径、实际遮挡和深度有效率由相应的执行与采集模块检查。

## 包入口与配置

### `__init__.py` — 公开接口

通过 `from viewpoint_planning import ...` 导入 `ViewpointPlanner`、`get_motion_points()`、`motion_points_from_config()`、`load_config()`、`matrix_to_euler_pose()` 和四种结果数据类。仿真从同一份源码引入底层几何与筛选函数。 [源码](../real_viewpoint_planning/viewpoint_planning/__init__.py)

### `config.py` — JSON 加载、单位转换与校验

- `load_config(path=None)` 默认读取模块旁的 `config.json`，与当前工作目录无关。可以向该函数传自定义路径。
- `validate_config()` 先复制输入。当前实机示例使用 `"units": "mm"`，把长度及变换的平移列转成米，内部配置写成 `m_rad`。兼容旧的 `mm_rad`、米制配置和若干带 `_mm` 后缀的旧字段。同一长度参数应只填写一次。
- `rigid_transform()` 检查 4×4 形状、有限数值、末行和旋转矩阵。 `mount_transform()` 优先使用 `camera.T_FC`，旧版可用 `camera.mount` 的平移和 RPY 表示。同一个 `T_FC` 既用于由相机求法兰目标，也用于由到位法兰还原相机。
- `camera.aligned_to_rgb: true` 用 RGB 内参补齐 Depth，并令 `T_CD` 为单位矩阵。分别规划 RGB 和 Depth 视场时，提供 `camera.depth` 和从 D 到 C 的 `camera.T_CD`。输入内参应描述校正后的针孔图像。光轴深度上下限由 `camera.depth_range` 提供。
- Food ROI 由同一 B 系下的两个对角点描述。Tray ROI 是按边界顺序给出的 4 个 3D 点。四角高度跨度不超过 1 mm 时可由均值推导盘面 Z；跨度更大时显式填写 `tray_z_B`。
- `sampling_with_defaults()` 供仿真和实机复用。默认每层 4 个点、最多 180 次尝试、最大倾角 40°、最小光轴夹角 6°、图像每侧留 10% 边距、Food ROI 外扩 3 mm。默认无 Z 扰动、无跨层去重、烤盘占比阈值为 0。随包示例把每层目标覆盖为 8。 [配置源码](../real_viewpoint_planning/viewpoint_planning/config.py)、[示例 JSON](../real_viewpoint_planning/viewpoint_planning/config.json)

## 候选的生成与筛选

### `pose_generation.py` — 采样光心与相机朝向

`sample_plane_position()` 从配置的 X、Y 区间独立均匀采样。`camera_position()` 用 `盘面 Z + 层高 + Z 扰动` 作为光心的 Z，其中扰动从对称区间采样。关闭扰动时直接取 0。`roi_center()` 取食材包围盒中心。`look_at_pose()` 让相机 +Z 轴朝向该中心，并用 `reference_up_B` 确定绕光轴的转角。`candidate_pose()` 返回光心、目标相机矩阵、名义层高和本次扰动。 [源码](../real_viewpoint_planning/viewpoint_planning/pose_generation.py)

### `geometry.py` — 刚体变换、投影和面积

`transform()`、`inv()` 和 `apply()` 构造、求逆、应用变换。`look_at()` 生成相机基向量，参考方向几乎与光轴平行时自动换用可用参考轴。`project()` 先把 B 系点变到相机系，再用 `fx, fy, cx, cy` 得到像素和光轴 Z。`image_contains()` 同时检查点在相机前方、像素有限并落在留边后的画幅内。

`box_vertices()` 展开轴对齐包围盒的 8 个角。`clip_polygon()` 将投影多边形裁到指定矩形，`polygon_area()` 求面积，`tray_ratio()` 返回相对于完整画幅或指定裁剪矩形的占比。`pose_error_between()` 返回平移距离（米）和相对旋转角（度）。 [源码](../real_viewpoint_planning/viewpoint_planning/geometry.py)

### `feasibility.py` — 对针孔模型做几何预检

`check_detailed(cfg, T_BC, height_index)` 顺序执行下述检查，返回几何指标和第一个失败原因。失败时保留当时已计算的部分指标。

| 顺序 | 检查 | 失败原因 |
| --- | --- | --- |
| 1 | 扩展后的 Food ROI 8 个角在 RGB 安全画幅内 | `food_out_of_rgb_fov` |
| 2 | 用 `T_BD = T_BC @ T_CD` 检查同一批角是否在 Depth 安全画幅内 | `food_out_of_depth_fov` |
| 3 | Food ROI 角点的 Depth 光轴 Z 均在量程内 | `depth_range` |
| 4 | 相机光轴与 B 系竖直向下的夹角在上限内 | `tilt` |
| 5 | 烤盘四角均位于 RGB 相机前方 | `tray_behind_camera` |
| 6 | 烤盘投影与 RGB 画幅相交的面积比例达到该层门槛 | `tray_ratio` |

Food ROI 要求整盒入画。Tray ROI 的占比使用裁到画幅后的投影面积，因此烤盘可以经过画幅边缘。这个占比根据标定和 ROI 算出。实际像素里有多少烤盘、遮挡或深度空洞，需要用采集数据确认。 [源码](../real_viewpoint_planning/viewpoint_planning/feasibility.py)

### `diversity.py` — 光轴差异

`comparison_axes()` 选当前层或所有层已接受的光轴。 `is_duplicate()` 在新光轴与任一已接受光轴的夹角小于阈值时判重复，`duplicate_reason()` 返回 `duplicate_axis`。开启跨层开关后，不同高度的相似方向也会竞争。`min_pairwise_angle_deg()` 用于报告最小两两夹角，少于两个方向时返回 `None`。 [源码](../real_viewpoint_planning/viewpoint_planning/diversity.py)

## 对外接口和结果

### `planner.py` — 单步与批量规划

| 入口或类型 | 用途 |
| --- | --- |
| `ViewpointPlanner(config)` | 校验配置，缓存手眼矩阵及逆矩阵。 `height_count` 是层数。 |
| `iter_candidates(height_index)` | 用 `seed` 与层索引派生该层随机数流。按尝试顺序产生 `Candidate`，包含几何失败的点，直到达到尝试上限。 |
| `Candidate` | 含 ID、零起始层索引、名义层高、Z 扰动、`T_BC_target`、`T_BF_target` 和 `precheck`。ID 如 `h00_c0001`，后半段是尝试序号。法兰目标为 `T_BC_target @ inv(T_FC)`。 |
| `evaluate_pose(T_BC, height_index)` | 复核任意相机位姿的几何。返回 `PoseCheck(accepted, reason, geometry)`。不可序列化的非有限像素在结果中转换为 `None`。 |
| `get_motion_points()` | 无参接口。读取包内 JSON，按层和采样顺序返回 `list[MotionPoint]`。每层只收几何合格且光轴不重复的目标，点耗尽时返回已选数量。 |
| `motion_points_from_config(cfg, counts=...)` | 内存配置入口。工作站可传每层一个正整数目标数。省略 `counts` 时各层共用 `target_per_height`。 |
| `MotionPoint` | 包含 `candidate` 和六维 `pose`，并提供 `id` 与 `height_index` 属性。 |

`evaluate_arrival(candidate, ...)` 接受一个实测矩阵。传法兰矩阵时以 `T_BF_actual @ T_FC` 换算相机。它对实际相机重新做几何筛选，比较可选的到位误差阈值，再对传入的已接受记录检查候选 ID 和实际光轴是否重复。`Arrival` 记录相机矩阵、实测相对盘面高度、误差和筛选结果。生产方可在实拍验收通过后将此记录加入自己的历史。当前仓库的实机 CLI 和工作站执行链调用的是控制器停稳与 TCP 容差检查，其 `MotionArrival` 是另一个数据类型。 [规划源码](../real_viewpoint_planning/viewpoint_planning/planner.py)、[实机控制源码](../real_robot_control/pro630_control/controller.py)

### `motion_interface.py` — 4×4 转六维欧拉位姿

`matrix_to_euler_pose(T, axes=..., length_unit=..., angle_unit=...)` 的输入矩阵平移用米。支持米或毫米、弧度或度。小写 `axes` 是固定轴，大写是随动轴，必须各含一次 X、Y、Z。提取欧拉角后始终按 `[x, y, z, rx, ry, rz]` 排列。该转换保留输入矩阵所表达的参考系，B 系法兰到控制器 Base 系 TCP 的变换在实机控制模块完成。 [源码](../real_viewpoint_planning/viewpoint_planning/motion_interface.py)

```python
from viewpoint_planning import get_motion_points

points = get_motion_points()
for point in points:
    if point.height_index == 0:
        print(point.id, point.pose)
```

### `example.py` — 演示结果与到位数据接口

示例把目标法兰位姿回填为模拟反馈，并调用 `evaluate_arrival()`。标准输出逐行写入通过检查的候选和到位结果 JSON，标准错误汇报每层的通过与拒绝统计。可传 `--config` 对照不同配置。 [源码](../real_viewpoint_planning/example.py)
