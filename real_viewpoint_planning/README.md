# 实机视点规划与到位筛选

Python 3.11 及以上可用，依赖 NumPy 和 SciPy。
对接接口用 Python 数据类传递位姿与筛选结果，也可用 `dataclasses.asdict()` 转为 JSON。

候选采样、Look-at、几何筛选和光轴去重由本目录的 `viewpoint_planning/` 维护，MuJoCo 仿真也调用这里的代码。更改这些算法时只需要修改这一处。实机包仍可单独安装。

## 运行示例

在本目录执行以下命令。示例把目标法兰位姿作为模拟回读，并把每个通过筛选的候选与回读写成一行 JSON。各层通过与拒绝统计输出到标准错误。

```bash
python -m pip install .
python example.py > accepted_views.jsonl
python -m unittest discover -s tests
```

已经安装 NumPy 和 SciPy 时，可以直接从本目录运行 `example.py`。
`viewpoint_planning/config.json` 保留了示例工位 ROI。实机使用前，核对当前相机内参和手眼矩阵，并把 ROI 换成现场数据。

## 接口

### 一次获取运动点位

运动方调用 `get_motion_points()` 即可获取按配置高度、采样顺序排列的法兰目标。函数会完成几何预检、目标光轴去重和欧拉角转换。

```python
from viewpoint_planning import get_motion_points

points = get_motion_points()
for point in points:
    print(point.id, point.height_index, point.pose)
```

函数读取包内的 `viewpoint_planning/config.json`，与调用时的工作目录无关。运动方在配置中的
`motion_output` 设置欧拉轴顺序 `axes`、平移单位 `length_unit` 和角度单位 `angle_unit`。
随包示例使用 `xyz`、`mm` 和 `deg`。联调时可用 `python -m pip install -e .`，这样改源码目录中的配置即可生效。

返回全部配置高度。需要单层时，可在结果里按 `point.height_index` 选取，第一层编号是 0。
`point.pose` 是 `[x, y, z, rx, ry, rz]`。点位仍表示工位 B 系下的法兰目标，
运动方负责转换到控制器 Base 或 TCP，并检查可达性和路径。单层最多返回 `target_per_height` 个，
候选耗尽时返回已通过的点。每个点还保留 `point.candidate`，用来复核实机回读。

### 分步生成与到位复核

| 步骤 | 接口 | 要传递的数据 |
|---|---|---|
| 生成候选 | `planner.iter_candidates(height_index)` | 返回候选 ID、层号、目标相机位姿 `T_BC_target`、目标法兰位姿 `T_BF_target` 和几何预检结果 `precheck`。 |
| 交给运动方 | 使用 `candidate.id` 和 `candidate.T_BF_target` | 预检通过后，运动方按法兰目标做 IK、碰撞与路径检查，并在到位后反馈该候选 ID 和实测法兰位姿。若驱动使用 TCP，由运动方按现场工具变换换算。 |
| 筛选到位位姿 | `planner.evaluate_arrival(candidate, T_BF_actual=..., accepted_views=history)` | 可改传实测的 `T_BC_actual`。结果包含实际相机位姿、实际光心高度、位置和旋转误差、筛选结果与拒绝原因。 |
| 处理实拍 | 用同一候选 ID 关联图像和到位位姿 | 采集方确认帧与到位状态匹配，并提供自己的图像与深度质量判定。整体通过后，调用方把本次 `Arrival` 加入 `history`，供后续去重。 |

运动接口接收 `[x, y, z, rx, ry, rz]` 时，可以使用以下转换。这里以固定轴 XYZ 顺序、毫米和度为例，参数按控制器实际约定选择。

```python
from viewpoint_planning import matrix_to_euler_pose

xyz_rpy = matrix_to_euler_pose(
    candidate.T_BF_target, axes="xyz", length_unit="mm", angle_unit="deg"
)
```

`axes` 小写表示固定轴，大写表示随动轴。输出始终按 `rx, ry, rz` 分列，即使旋转顺序是 ZYX。转换只改变表示和单位。如果运动接口使用控制器 Base 或工具 TCP，需要先换到对应坐标系和末端参考点。

`precheck.accepted` 和 `arrival.check.accepted` 都表示通过几何筛选。
到位筛选也会应用配置的位姿容差，并用实际光轴与已验收的视点去重。传入两个实际位姿、
位姿矩阵无效或层号非法时会抛出异常，调用方可记录接口错误。

```python
from viewpoint_planning import ViewpointPlanner, load_config

cfg = load_config()
planner = ViewpointPlanner(cfg)
history = []
for candidate in planner.iter_candidates(height_index=0):
    if not candidate.precheck.accepted:
        continue
    # 下面是对接方提供的调用，返回值应与当前 candidate.id 对应。
    measured_flange = move_and_read_flange(candidate.id, candidate.T_BF_target)
    arrival = planner.evaluate_arrival(
        candidate, T_BF_actual=measured_flange, accepted_views=history
    )
    if arrival.check.accepted and capture_and_validate(candidate.id):
        history.append(arrival)
        if len(history) == cfg["sampling"]["target_per_height"]:
            break
```

候选迭代器每层最多产生 `max_attempts_per_height` 条，包含几何拒绝，便于追踪原因。
同一配置和层号每次迭代的候选序列相同，层与层的随机序列独立。候选 ID 在一次采集任务内使用，
跨任务存储时可另带任务 ID。已有图像的姿态记录可以直接用 `evaluate_pose(T_BC, height_index)`
复核几何。

常见拒绝原因包括 `food_out_of_rgb_fov`、`food_out_of_depth_fov`、`depth_range`、
`tilt`、`tray_behind_camera`、`tray_ratio`、`arrived_pose_out_of_tolerance`、
`duplicate_axis` 和 `duplicate_candidate`。几何结果中的烤盘占比是投影面积比，深度量程也是
根据 ROI 计算的预计范围。遮挡、深度空洞和曝光等由实拍数据验收。

## 实机配置

- 示例 JSON 在顶部用 `"units": "mm"` 声明长度为毫米，长度字段无需单位后缀。加载时转换成米，位姿接口的平移仍用米。相机内参用像素，安装 RPY 用弧度，角度阈值字段按名称用度。旧的 `"units": "mm_rad"` 也能加载。
- 所有变换用 4×4 矩阵和列向量约定，`T_AB` 将 B 系的点变到 A 系。B 是以 +Z 向上的工位参考系，F 是法兰，C 是 RGB 光学系，D 是 Depth 光学系。两路光学坐标均为 +X 右、+Y 下、+Z 前。
- 把毫米制标定矩阵填入 `camera.T_FC`，其中右上角三个平移量用毫米，旋转部分保持原值。如果标定给的是法兰到相机的 `T_CF`，先求逆再填入。旧米制配置可继续用 `camera.T_FC` 或 `camera.mount`。模块先把安装平移换算成米，再按 `T_BF_target = T_BC_target @ inv(T_FC)` 算法兰目标，按 `T_BC_actual = T_BF_actual @ T_FC` 还原实际相机位姿。运动方和 ROI 测量方须使用同一 B 系。随包配置已填入本项目归档的 640×360 结果，`calibration` 字段记录来源和约 8.3e-7 的旋转投影修正；更换分辨率或重新标定后须同时替换 `T_FC` 与 `camera.rgb`。控制器侧的 `T_F_tcp` 必须与这里的假设一致，否则手眼矩阵立即失效。
- `camera.rgb` 填去畸变后 RGB 的尺寸和内参。已按同一去畸变 RGB 像素网格对齐的深度可以用 `aligned_to_rgb: true`，只需填一套内参。这个模式检查对齐画幅内的几何覆盖，实际深度空洞由采集方验收。需要单独检查原始 Depth 的视野时，删去该开关，填写 `camera.depth` 和 `camera.T_CD`。后者把 Depth 光学系变到 RGB 光学系，只有平移列用毫米。深度有效区间用 `camera.depth_range`。
- 在同一 B 系下填写 `roi.food_min_B`、`roi.food_max_B` 和按边界顺序排列的 `roi.tray_corners_B`。烤盘四角的 Z 跨度不超过 1 mm 时，默认用平均值作高度基准。超过 1 mm 时须填写 `roi.tray_z_B`。Food ROI 外扩量可用 `roi.margin` 覆盖。
- 在 `sampling` 填写 `x_B`、`y_B` 和 `heights_above_tray`。想开启 Z 扰动时填写 `z_jitter`。
- 正式采集时可用 `arrival.max_position_error` 和 `arrival.max_rotation_error_deg` 设置现场容差。省略或填 `null` 时只记录该项误差。正式采集前用多组实拍验证投影余量与到位容差。

示例配置显式设置每层目标 8 个视点、最多尝试 180 次。省略这两个参数时，每层默认目标 4 个、最多尝试 180 次。最大倾角默认 40°，
同层光轴至少间隔 6°，图像每侧留 10% 边距，Food ROI 外扩 3 mm。默认关闭 Z 扰动和跨层去重，
烤盘占比下限为 0。需要调参时，在对应段填入覆盖值。已有米制配置和带 `_mm` 后缀的旧配置均可加载。
同一参数只填一次。
