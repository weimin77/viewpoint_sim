# Pro 630 实机控制与工作站

[模块手册](README.md) · [实机操作说明](../real_robot_control/README.md)

实机包位于 `real_robot_control/pro630_control/`。CLI 根据包内规划配置预览或执行。工作站可先配置相机和机械臂，在工位点云上建立 ROI，再预览并执行当前任务。两条入口使用同一个 RoboFlow 驱动和 RealSense 取帧模块。

## 入口与运动控制

### `__init__.py` 与 `__main__.py` — Python 与 CLI 接口

`__init__.py` 公开 `run_motion()` 和 `MotionArrival`。可以给 `run_motion()` 传机器人配置、指定候选 ID 的顺序和自定义 `on_capture(arrival)`。回调同步执行，返回后才开始下一点。

`python -m pro630_control` 由 `__main__.py` 处理。默认只打印候选 JSONL，`pose_frame` 为 `planner_B_flange`，平移和角度单位由规划配置决定。提供 `--robot-config` 后，预览改为 `controller_base_tcp_mm_deg`，可用于与示教器核对。执行需显式传 `--execute`、机器人配置，及重复的 `--point` 或 `--all`。CLI 的 `--camera-serial` 与 `--capture-output` 成对使用。执行时逐行打印到位记录，启用相机时继续调用内置采图函数。 [Python 入口](../real_robot_control/pro630_control/__init__.py)、[CLI](../real_robot_control/pro630_control/__main__.py)

### `controller.py` — 连接、坐标换算、停稳和回调

`Settings.load()` 读取 RoboFlow 主机、速度、欧拉角约定、矩阵和反馈阈值。JSON 的矩阵平移按毫米输入，读入后转成米。`select_points()` 检查 ID 非空、存在且互不重复，按指定顺序取点。`connect_robot()` 使用 `pymycobot.ElephantRobot` 建立端口 5001 的连接，并在退出时关闭。 [源码](../real_robot_control/pro630_control/controller.py)、[配置示例](../real_robot_control/robot_config.example.json)

| 方向 | 计算 |
| --- | --- |
| 求控制器 TCP 目标 | `T_base_tcp_target = T_base_B @ T_BF_target @ T_F_tcp` |
| 从控制器 TCP 反馈恢复 B 系法兰 | `T_BF_actual = inv(T_base_B) @ T_base_tcp_actual @ inv(T_F_tcp)` |
| 从法兰反馈恢复 B 系 RGB 相机 | `T_BC_actual = T_BF_actual @ T_FC` |

`RoboFlow.move_and_wait()` 先确认机器人已启用、当前空闲且笛卡尔反馈有效。按机器人的 `axes` 将 TCP 目标转成毫米、度，发送 `set_coords` 并判断控制器应答。运动期间轮询状态与反馈，空闲且平移和旋转误差持续满足容差达到 `settle_s` 后，请求控制器确认完成，再读一次 TCP 验证。默认到位阈值为 2 mm 和 0.5°，轮询间隔 0.2 s，稳定确认时间 0.4 s，走点超时 30 s。运动命令发送阶段出现异常、取消或超时时会尝试 `task_stop()`，通讯失败会写入异常附注。

`execute_connected()` 使用现有连接顺序执行点位，`execute_points()` 为 CLI 和 Python 调用建立连接并加载规划配置。`MotionArrival` 记录候选 ID、层号、实测法兰和相机矩阵、相机距盘面高度及相对于目标的相机误差。停稳判断针对控制器 TCP，记录的误差针对相机，两者因安装偏置可能不同。随后立即调用采图回调。当前执行链在此处使用控制器到位判定，几何和光轴筛选发生在候选生成时。到位记录与采图帧通过软件顺序和候选 ID 关联。笛卡尔指令的插值及实际可达性由控制器负责，工位障碍和转移路径需用现场条件核对。

## RealSense 采集与保存

### `camera.py` — 流管理、RGB-D 与原图归档

`open_realsense()` 按序列号打开 RGB8 与 Z16 流。可请求 RGB 分辨率，其余流参数由设备协商。打开后先等待新帧，退出时停止相机。`_fresh_frames()` 取一组作为基准，再等待 RGB 和深度帧号都增长的帧组，超时预算为 5 秒。`RealSenseStream.capture()` 保留原始 RGB 和原始 Z16，通过 SDK 生成对齐 RGB 的深度。可选点云模式从原始深度生成 D 系点，过滤无效深度和纹理坐标，再按 RGB 纹理采颜色。返回相机元数据、图像字典和可选的点云。

`save_capture()` 在输出目录下的临时目录写完本点图像和元数据，再将该目录改名为候选 ID。`realsense_capture()` 将这个流程包装为 CLI 用的同步回调。它在一轮采集开始前打开相机，整轮复用同一个流。 [源码](../real_robot_control/pro630_control/camera.py)

| 每个候选目录中的文件 | 含义 |
| --- | --- |
| `rgb.png` | 原始 RGB 图像。 |
| `depth_z16.png` | 原始 16 位深度。像素值乘以 `camera.depth_scale_m` 得到米，0 表示无有效深度。 |
| `depth_aligned_z16.png` | 对齐到原始 RGB 像素网格的深度。 |
| `metadata.json` | `robot` 节保存到位反馈，`camera` 节保存设备、流内参、畸变、帧号、时间戳、深度比例和 `T_CD`。 |
| `rgb_rectified.png`、`depth_rectified_z16.png` | 工作站需要畸变校正或内参重映射时额外保存，保留原始图像。 |

## 点云与工位几何

### `cloud_io.py` — PCD/PLY 读写

`read_cloud(path, units)` 支持 PCD 的 ASCII、binary、binary_compressed（LZF），以及 PLY 的 ASCII 和大小端二进制顶点。解析 XYZ、分量颜色或适配的打包 RGB，缺色时使用默认显示色。过滤无效 XYZ，要求至少四个有效点。`units` 由用户选择，米输入乘 1000 后统一输出毫米坐标和 uint8 RGB。`write_ply()` 导出小端二进制 PLY，文件头标明工位 B 或 RGB 光学坐标。 [源码](../real_robot_control/pro630_control/cloud_io.py)

### `cloud_geometry.py` — 显示投影、ROI 控制点与高度

`OrthographicView` 在 XY 或 XZ 平面正交投影，支持屏幕到工作平面的反算，拖框不会随观察距离而改变测量单位。`OrbitView` 实现透视投影、适配、自由旋转、平移、锚定鼠标的缩放，以及把高度控制点拖动转换为 B 系 Z 位移。`box_handles()` 提供角、边和整体移动控制点，`resize_bounds()` 按控制点调整边界。

`estimate_food_height()` 在已有 Food XY 区域内用点云估计上下限。没有盘面时取分位数估计。有盘面时用盘面作下界，排除盘面附近与以下点，再从剩余点估计顶部。`ordered_tray_corners()` 按围绕中心的角度排序，并校验四个点能组成凸四边形。 [源码](../real_robot_control/pro630_control/cloud_geometry.py)

### `workcell.py` — 标定导入、点云注册和任务配置

- `read_transform_file()` 支持 JSON 4×4 数组、带矩阵名的 JSON 对象、空白分隔 TXT 和逗号分隔 CSV，验证刚体矩阵。`import_hand_eye()` 将 `T_FC` 写入毫米制规划配置，选择米制输入时只对平移列乘 1000。`set_camera_config()` 更新内参或深度范围，`write_json()` 通过临时文件替换目标 JSON。
- `Scene` 记录毫米制点云坐标和颜色，可带采集该点云的 RGB、相机信息、校正器及规划配置。`import_scene()` 先统一点云单位，再应用 `T_B_cloud`，该变换把文件坐标系映到 B 系，平移列用毫米。载入新的变换文件后，对下次点云导入生效。
- `capture_scene()` 在当前停稳位置获取一组已着色深度点。比较采集前后法兰位姿，差异超过 1 mm 或 0.3° 时返回错误。通过 `T_BD = T_BF_actual @ T_FC @ T_CD` 将点变到 B 系，最后转成毫米显示。这个场景覆盖当前相机观察到的可见表面。
- `open_cloud_preview()` 保持同一个 RealSense 流并连续获取点云。连接机械臂时，使用每帧采集前后的法兰反馈检查静止状态并换算到工位 B。只接相机时，使用 `T_CD` 将点转到 RGB 光学系。`save_cloud_file()` 保存指定帧，写完临时文件后再替换目标文件。导入标记为 RGB 光学系的 PLY 时需要提供 `T_B_cloud`。
- `Rectification` 根据设备 RGB 内参与畸变构造重映射，可对齐给定目标针孔内参。目标画幅需要与设备 RGB 分辨率一致。 `verify_food_coverage()` 根据候选预检的 Food ROI 投影，检查其包围矩形是否落在可用像素内。重映射使用 OpenCV，RGB 线性插值，对齐深度用最近邻。
- `make_plan()` 组合 Food 三维边界、Tray 的四个 XY 角和盘面 Z、各层高度与张数、内参及可选采样覆盖。默认以烤盘 XY 包围范围采样，使用对齐 RGB 的深度模型，调用共享包 `motion_points_from_config()`。返回任务配置、`MotionPoint` 列表以及按层统计的生成数量。 [源码](../real_robot_control/pro630_control/workcell.py)

## 工作站桌面

### `desktop.py` 与 `workstation/__init__.py` — 启动入口

`python -m pro630_control.desktop` 导入并调用 `workstation.app.main()`，后者创建 Tk 窗口和 `Workstation`。`workstation/__init__.py` 标记内部 GUI 子包。 [启动代理](../real_robot_control/pro630_control/desktop.py)、[子包标记](../real_robot_control/pro630_control/workstation/__init__.py)

### `workstation/layout.py` — 英文布局和控件绑定

`build_layout()` 创建 Settings、Scene、Plan & Capture 功能页，以及 Robot、Point Cloud 和 Camera 视图。这里注册表单按钮和事件，具体动作委派给 `Workstation`。`button()`、`field()` 等提供通用构件，主题和通用预览控件复用仿真的 `widgets.py`。 [源码](../real_robot_control/pro630_control/workstation/layout.py)

### `workstation/app.py` — 界面状态和任务编排

- `Workstation` 连接或断开 RoboFlow、读写 TCP、轮询关节反馈，并将反馈喂给 MuJoCo 机械臂模型用于显示。`worker()` 将设备任务提交到后台线程，`tick()` 在 Tk 主线程消费结果和消息，用于更新预览或报告错误。`Stop` 设置取消信号，正在执行的运动在轮询处处理它。
- 手眼矩阵导入、相机识别、点云读取或实时采集由界面调用下层模块。加载新场景会清掉原 ROI 与生成计划。 `scene_tab_changed()` 在离开 Scene 时关闭 ROI 编辑，再进入需重新点击工具按钮。
- `entered_layers()` 校验高度和张数，要求正值且层高唯一。`plan_views()` 要求场景、两个 ROI、盘面 Z 和已确认的 Food 高度，调用 `make_plan()` 后显示每层数量。据当前连接状态，列表显示规划 B 系法兰或控制器 Base 系 TCP 点位；点选一行高亮对应的相机视锥。ROI、内参或采样参数变化时，现有计划由 `_invalidate()` 清除。
- `run()` 要求已连接机械臂、已有非空计划、有效相机序列号和一个新输出目录。确认后调用 `collect()`；计划已生成的点少于配置目标时，确认框会展示两者的数量。 [源码](../real_robot_control/pro630_control/workstation/app.py)

### `workstation/cloud_view.py` — 点云绘制、ROI 编辑与位姿显示

`CloudView` 是 Tk Canvas 中的点云视图。它用点云分位数估计适配范围，抽样用于显示，重叠像素优先绘制较近的点。ROI 高度估计仍使用原始点云数据。

| 视图或工具 | 作用 |
| --- | --- |
| Top XY | 建立或修改 Food 与 Tray 的平面范围。两个 ROI 都有角、边和移动手柄。 |
| Side XZ | 查看工位 Z 高度，编辑 Food 的 XZ 边界。使用 Pick tray Z 工具时，点击盘面或移动高度手柄确定 Tray surface Z。 |
| 3D view | 浏览场景。启用 Food 编辑时，可拖动或双击 Top Z、Bottom Z 控制点修改高度。 |
| Food box / Tray box | 首次创建时开启拖框，已有区域直接编辑。Redraw box 才重新绘制已有区域。 |

Food 保存为三维轴对齐边界。Tray 在视图中是一个由 XY 四角加单一 Z 高度构成的平面。两者基于工位 B 系毫米坐标。工具未启用时可以浏览点云。 `pose_frustums()` 根据每个候选的 `T_BC_target` 和相机内参绘制视锥，列表选中项使用单独的高亮颜色。视锥表示相机位置和朝向，可随点云一起旋转检查。 [源码](../real_robot_control/pro630_control/workstation/cloud_view.py)

### `workstation/cloud_preview.py` — 独立实时预览与点云保存

`CloudPreview` 在后台线程连续取点云，只保留最新一帧待显示数据。预览沿用点云画布的旋转、平移和缩放操作。点击 **Save point cloud** 时锁定当前显示帧，选定路径后把完整点云写到 PLY。关闭窗口会停止相机流。 [源码](../real_robot_control/pro630_control/workstation/cloud_preview.py)

### `workstation/settings.py` — 设备配置、桌面偏好与表单解析

`read_robot_config()` 加载机器人参数并给矩阵补单位阵、给到位参数补默认值。机器人设置默认用 `real_robot_control/robot_config.json`，也可选择其他现场文件。`read_preferences()` 从 `real_robot_control/workstation.local.json` 加载设备选择、点云单位、变换、输出目录、采样层及覆盖项。`save_workstation_settings()` 把机器人配置和桌面偏好各写入本地 JSON，把 RGB 内参及深度范围写回规划 JSON。桌面层高、张数和高级采样覆盖保存在桌面偏好中供 GUI 恢复。`read_camera_setup()` 可在恰好检测到一台 RealSense 时自动填入序列号，并给出校正后的内参。`entered_number()` 负责给空值、类型或非有限值返回具体字段错误。`plan_summary()` 显示每层实际生成数，有缺额时附带烤盘尺寸。 [源码](../real_robot_control/pro630_control/workstation/settings.py)

### `workstation/capture.py` — 执行工作站计划

`collect()` 校验本轮配置，以规划的 RGB 尺寸打开相机。若点云来自工作站采集，会对比实时序列号和 Depth 到 RGB 外参。建好重映射并确认候选 Food 投影落在可用像素内后，建立输出目录并写 `plan.json`。计划含原始任务配置、各层请求数、候选 ID、相机及法兰目标和控制器 TCP 点位。走点中检查流配置是否变化，保存每个点的原始数据和必要的校正数据，并向界面推送保存后的相机预览与关节反馈。该模块复用 `execute_connected()`，相机异常会沿回调返回并结束本轮，先前已经保存的点位仍可读取。 [源码](../real_robot_control/pro630_control/workstation/capture.py)
