# MuJoCo 仿真模块

[模块手册](README.md) · [共享规划算法](planning.md)

仿真包位于 `viewpoint_sim/`。主流程是加载工位配置、构建模型、分层生成候选、规划并执行关节路径、从到位相机渲染、验收与保存。回放读取本次保存的配置和路径，可独立于采集运行。

## 入口与配置

### `__init__.py` 与 `__main__.py` — 仿真包与启动代理

`__init__.py` 标识仿真包并提供版本信息。在未检测到 X11 或 Wayland 显示的 Linux 环境下，它为未设置的 `MUJOCO_GL` 选择 EGL。`__main__.py` 将 `python -m viewpoint_sim` 转给 `cli.main()`，以返回值作为进程退出码。 [包入口](../viewpoint_sim/__init__.py)、[模块入口](../viewpoint_sim/__main__.py)

### `cli.py` — 子命令分发

| 命令 | 行为 |
| --- | --- |
| `gui` | 打开仿真桌面，可以运行、回放并查看采集预览。 |
| `web` | 启动浏览器仿真服务，复用同一模型、采集及回放流程；默认仅监听本机。 |
| `run` | 建立工位，运行分层采集。支持 `--config`、`--output` 和 `--gui` 或 `--headless`。 |
| `replay` | 读取已有结果，支持离屏校验、位置伺服回放选项、播放速度和 GIF 导出。 |
| `check` | 构建模型并报告初始关节位姿是否碰撞，同时列出关节名和裁剪、扰动设置。 |
| `frames` | 打印手眼标定链（H、F、T_FC）、刚体校验、模型光心位置；可传关节角或控制器 TCP 做诊断。不连接实机。 |
| `export-model` | 生成相对于目标目录引用网格的 MJCF。 |
| `view` | 打开 MuJoCo 查看器并持续执行仿真步，供交互浏览。 |

采集完整返回 0，候选耗尽而不足额返回 2。命令捕获的配置、目录或运行错误通常返回 1，中断返回 130。`check` 发现初始冲突也返回 2。 [源码](../viewpoint_sim/cli.py)

浏览器服务的仿真和实机反馈各在独立线程持有 MuJoCo 模型及渲染上下文。采集目录自动建立在 `outputs/`，回放限于本次服务完成的最新采集。可选 `--robot-host` 启用 RoboFlow 只读遥测，不发送实机运动指令；未启用时可独立做虚拟演示。遥测适配器复用一条持久 TCP 连接（默认 1 秒一次），失败才重连，连续失败按指数退避到 30 秒上限；每次采样新建连接会导致控制器 socket 解析器崩溃，见 [README](../README.md#浏览器仿真)。同一台机器人只运行一个轮询服务。页面还显示控制器基座系 TCP，XYZ 单位为 mm，RX/RY/RZ 单位为 deg、旋转约定为 Rz·Ry·Rx；TCP 和关节顺序读取，并非同步快照。实机关节按轴序直接显示，映射尚未现场验证，断线显示最后画面并标注状态，不能用作安全判断。两个视图各自支持拖动、缩放和预设视角。`--host` 可绑定可信局域网地址；服务无身份认证和 TLS，不应暴露到不可信网络。 [服务源码](../viewpoint_sim/web.py)、[遥测源码](../viewpoint_sim/telemetry.py)

双视图使用正方形渲染画面并铺满面板；面板比例不同时边缘会被裁切，可滚轮缩小或旋转视角查看。中间采集预览按原图比例占满栏宽，窄屏或矮屏改为纵向滚动布局。

浏览器中的腕部组件按图纸和照片重建：终端法兰圆环（⌀70×6 mm，URDF 未建模）→ **官方转接件**（74×70×6 mm 圆角板，无图纸，按照片近似）→ 打印转接板（72×66×3 mm 圆角板 R14 + 四颗 M3 螺钉头）→ D405 机身（42×42×23 mm 圆角板 R3）→ 深色前面板与镜头。圆角板由 `scripts/make_camera_meshes.py` 生成成 OBJ 网格（米制坐标），全部为展示用几何（geomgroup 4、无碰撞）；碰撞代理只保留相机机身方块。相机光心仍由实测 `camera.T_FC` 决定，与这些示意尺寸无关。关节映射写在 `robot.joint_mapping`（`q_urdf = signs * q_controller + offsets_deg`），已验收。`robot.tool` 和 `robot.base` 仍是声明值。控制器的姿态输出与 URDF 法兰姿态在宽工作空间内不一致，这条通道只记录、不参与几何。 [标定绑定源码](../viewpoint_sim/calibration.py)、[帧命令](#cli-py--子命令分发)

### `config.py` — 场景加载、默认项与校验

`load_config()` 默认读取 `configs/default.json`，也接受显式路径。自定义配置可用 `"extends": "default"` 继承默认场景，合并时对象递归覆盖，数组整体替换。加载会补齐机器人、运动、画质和共享采样默认值，还会展开对齐内参和盘面高度。验证覆盖相机尺寸、对齐条件、Food ROI、每层阈值、采样范围、裁剪模式和食材模型是否位于 ROI 内。

仿真配置用米和弧度作为基本单位，角度阈值按后缀可用度。当前仿真要求理想对齐的 RGB 与深度、相同内参和单位 `T_CD`。相机安装有三种写法，优先级从高到低：

| 写法 | 含义 |
| --- | --- |
| `camera.T_FC`（默认） | 实测米制法兰到相机矩阵，要求严格刚体；2026-12-04 用 FK 位姿 + 棋盘标定得到。 |
| `camera.hand_eye` + `robot.tool` | 归档手眼结果 `T_TCP<-camera`（毫米）与法兰到控制器 TCP 的 `F`；模型用 `T_FC = F @ H`。`rigid_policy` 取 `report`、`project` 或 `reject`。 |
| `camera.mount` | 旧的 `translation_F_m` 和 `rpy_FC_rad` 写法，保留给旧结果目录回放。 |

加载时会把解析结果写回 `camera.mount_matrix_m`、`camera.mount_source` 和 `camera.hand_eye_report`，并随 `config.json` 与采集记录一起保存，便于追溯当次图像用的是哪个安装矩阵。`rigid_policy: "project"` 会把非精确正交的旋转投影到最近的正交矩阵并记录修正量，归档文件本身不被修改。`robot.base` 只做声明和报告，在关节映射验收前不参与几何。`jitter_and_crop.json` 是小型覆盖配置，改为单个 330 mm 层、两张目标、8 mm 最大 Z 扰动以及 Tray ROI 裁剪。 [加载源码](../viewpoint_sim/config.py)、[默认配置](../configs/default.json)、[裁剪示例](../configs/jitter_and_crop.json)、[打包标记](../configs/__init__.py)

## 建模、运动学与执行

### `model_builder.py` — 从 URDF 和工位配置生成 MJCF

`build_model_xml()` 读 URDF 的关节原点、轴和限位，挂载各连杆网格和位置执行器。场景按 JSON 生成台面、顶部开放的烤箱与网架、烤盘、挡边、食材、自定义障碍物和相机支架。机器人显示网格和用于碰撞的几何分别命名。相机外壳与展示用 D405 几何按标定安装矩阵摆放；标定光心离法兰比外壳厚度更近时，碰撞外壳会被夹在法兰平面上，避免侵入手腕凸包。相机与 link5/link6 的自碰对随显示组件一起排除，因为这两个凸包包含 60 mm 法兰盘；相机与环境的碰撞检查保持开启。SRDF 禁用碰撞对和安装组件的固定相邻对写入 MJCF 的 `contact/exclude`。位置执行器和部分动力学参数使用示例值。 [源码](../viewpoint_sim/model_builder.py)

### `world.py` — MuJoCo 模型实例与渲染

`World` 持有 `MjModel`、`MjData`、关节及几何索引、碰撞器和按分辨率缓存的渲染器。`set_q()` 更新关节和前向运动学，`flange_pose()` 读取法兰位姿，`camera_pose()` 读取相机光学站点。 `collision(q)` 会改变当前仿真状态，调用者执行前需恢复路径起点。

`render()` 将光学坐标的 Y、Z 方向转换为 MuJoCo 渲染约定，设置内参，输出对齐的 RGB、光轴深度、逐像素 body ID。`isolated_food_masks()` 依次只渲染单个食材，得到理论无外物遮挡轮廓。`overview()` 使用独立观察角度生成工位全景。`execute()` 连接路径执行与界面刷新。`export_scene()` 输出带相对网格路径的模型。上下文退出时释放渲染器和自身创建的查看器。 [源码](../viewpoint_sim/world.py)

### `kinematics.py` — 正逆运动学与奇异性检查

`Kinematics` 依据 URDF 从法兰沿父子关节回溯构建运动链。 `fk(q)` 返回 B 系下法兰位姿，可同时返回解析几何雅可比。`solve()` 用多初值、有界最小二乘拟合目标平移和旋转。初值包括当前姿态、限位中点及随机样本。解需满足工作范围内的关节限位、平移和旋转误差、缩放后雅可比矩阵的最小奇异值阈值。它合并相近解，并按距当前关节的距离排序，让后续碰撞检查可尝试备选分支。 [源码](../viewpoint_sim/kinematics.py)

### `collision.py` — 关节限位和几何距离

`excluded_body_pairs()` 从生成的 MJCF 读取排除对。`geom_pairs()` 列出机器人自碰和机器人与场景的待测几何，跳过同体、已排除的自碰组合，以及固定在一起的基座和台面。 `joint_limit_violation()` 检查关节上下限及预留余量。`Checker.violation()` 先用包围球距离缩小范围，再调用 MuJoCo 求近邻几何精确距离。失败返回带几何名称的 `self_collision:...` 或 `environment_collision:...`。 [源码](../viewpoint_sim/collision.py)

### `motion.py` — 关节空间路径

`interpolate()` 按最大关节变化和指定分辨率细分一条边。`edge_free()` 和 `path_free()` 检查插值点。 `plan()` 先试直连，失败时用双向 RRT-Connect 搜索，连接后尝试通过已检查的边缩短路径，并再次确认整条路径。边检查分辨率影响验证密度及运行时间，其结果对应离散检查点。 [源码](../viewpoint_sim/motion.py)

### `execution.py` — 运动学与位置伺服执行

`kinematic()` 逐个设置插值关节角并检查碰撞。 `Servo.follow()` 按由边长、速度与加速度限制计算的时长生成平滑关节目标，交给 MuJoCo 位置执行器。`Servo.step()` 执行 `mj_step` 后刷新正运动学并检查当前状态。`Servo.settle()` 保持目标，直到关节误差和速度持续低于阈值，或在超时后报错。采图记录中的 `execution` 保存模式、步数、峰值关节速度和伺服模式下的到位状态。查看器刷新节奏独立于仿真步长。 [源码](../viewpoint_sim/execution.py)

## 采集任务编排与共享算法

### `planner.py` — 从候选到数据集

`plan_view()` 以指定关节起点和目标相机矩阵为输入。依次验证起始状态、目标几何和光轴差异，按手眼矩阵求法兰目标，枚举 IK 分支并做终点碰撞与转移路径检查。路径通过后，根据目标关节下的实际模型位姿复核几何和光轴，可再渲染预检。`ViewPlan` 带目标关节、路径节点和 IK 指标。

`run()` 按配置的高度顺序循环，XY、Z 扰动、IK、路径搜索各有随机数流。每次规划查询后恢复当前关节，再执行路径。到位后校验实际相机与目标的偏差、复查几何并重新渲染。通过的视点保存数据并加入光轴历史，以第一批满足条件的视点填满每层目标。执行失败或到位误差超标时保存候选现场并中止。到位后几何或画质失败时记录 `arrived_...`，并从实际到达的关节继续尝试。每个候选的尝试过程写入 `candidates.jsonl`，供排查通过率或执行错误。 [源码](../viewpoint_sim/planner.py)

任务目录的 `config.json` 保存展开后的配置，`views.json` 索引通过视点及其路径。仿真记录的 `height_above_tray_m` 是该次采样的名义层高加 Z 扰动。需要从实际到位姿态计算光心离盘面高度时，使用 `T_BC_actual[2][3] - roi.tray_z_B_m`。 [源码](../viewpoint_sim/planner.py)

### `pose_generation.py`、`diversity.py`、`feasibility.py` 与 `geometry.py` — 算法复用及本地适配

- `pose_generation.py` 和 `diversity.py` 转发共享采样、Look-at 和光轴去重。修改这些规则时编辑共享包内的实现。 [采样入口](../viewpoint_sim/pose_generation.py)、[去重入口](../viewpoint_sim/diversity.py)
- `feasibility.py` 调用共享几何筛选。`check_detailed()` 移除深度边距字段以匹配仿真报告格式。`check()` 失败时返回原因，成功时还去掉原始食材角点深度列表。 [源码](../viewpoint_sim/feasibility.py)
- `geometry.py` 重用共享刚体变换、针孔投影和多边形面积。另有用于输出的 `crop_box()`、`cropped_intrinsics()` 与 OpenGL 投影矩阵辅助函数。 [源码](../viewpoint_sim/geometry.py)

## 采图、裁剪、统计与报告

### `quality.py` — 逐食材图像验收

`assess()` 根据实际可见 body ID 和隔离轮廓计算可见像素、可见比例、有效深度比例和包围框，同时生成 16 位毫米深度和实例标签。实例标签中 0 代表背景，1 到 N 依照 `scene.foods` 顺序。食材像素和包围框过小、有效深度不足、食材触边会拒绝视点。遮挡比例在 `visibility_mode: report` 下记录，在 `enforce` 下按阈值拒绝。 [源码](../viewpoint_sim/quality.py)

### `acquisition.py` — 采集结果写盘

`inspect_capture()` 渲染图像、提取隔离食材轮廓，并调用 `quality.assess()`。`save_capture()` 为通过的视点保存以下文件。 [源码](../viewpoint_sim/acquisition.py)

| 文件 | 内容 |
| --- | --- |
| `rgb.png` | 完整 RGB 原图。 |
| `depth_mm.png`、`depth_z_m.npy` | 深度 PNG 单位毫米，无效为 0。NPY 保存量程掩码前的 float32 米制几何深度。 |
| `instance.png`、`food_mask.png` | 实例标签和由非零实例得到的二值食材掩码。 |
| `overlay.png`、`overview.png` | ROI 投影叠加图和工位全景。全景由 `planner.run()` 保存。 |
| `crop_*.png` | 启用 `tray_roi` 且裁剪通过时，同步切片的 RGB、深度、标签和食材掩码。 |
| `metadata.json` | 目标与实际位姿、执行统计、几何与图像指标、裁剪框和裁剪内参等。 |

裁剪框包住食材与烤盘投影，带像素边距，并限制在画幅内。`save_capture()` 检查裁剪边界及是否会损失可见食材标签，失败时登记 `crop_error` 并保留原图。裁剪输出大小随视点变化。 `K_crop` 更新宽高和主点 `cx, cy`。联动训练 RGB、深度与掩码时可使用同一预处理变换，并据此更新内参。

### `run_statistics.py` — 汇总每层结果

`height_row()` 计算通过数、目标数、尝试计数、拒绝原因和通过率。`build_summary()` 生成 `summary.json` 所用的结构，包含全局最小光轴夹角和仿真限制。`view_ids_ranked_by_ratio()` 为已采到的视点按烤盘原图占比排序，供事后查看。任务循环在挑选视点时按采样顺序验收。 [源码](../viewpoint_sim/run_statistics.py)

### `comparison.py` — 高度对照实验

`compare_heights()` 取第一个已接受视点，在相同 XY 下比较只改变 Z 与重新 Look-at 两种做法，记录投影中心偏移、相机及法兰矩阵和几何结果。有已接受视点时生成 `height_comparison.json`。实验记录的 `robot_checks_performed` 为 `false`。 [源码](../viewpoint_sim/comparison.py)

### `report.py` — 离线 HTML 报告

`make_report()` 将配置、视点记录和汇总嵌入 HTML，通过相对路径读取每个候选目录的图片。页面提供分高度浏览、原图与裁剪切换、采样点分布、拒绝计数等。有字体资源时把字体内嵌到 HTML。移交报告时保留原数据目录结构。 [源码](../viewpoint_sim/report.py)

## 桌面、控件与回放

### `desktop.py` — 仿真桌面流程

`SimulationDesktop` 组织配置和目录选择、场景视窗、采图与回放按钮、停止和状态显示。点击 **Run capture** 时使用 `planner.run()`，视点落盘后通过回调更新相机预览。点击 **Replay** 读取已保存路径和采集图像。运行期间通过轮询处理界面事件和取消。 [源码](../viewpoint_sim/desktop.py)

### `widgets.py` — 两套界面的共用控件

`SceneViewport` 将 MuJoCo 渲染嵌入 Tk 控件，支持视角旋转、平移、缩放和节流刷新。`CameraPreview` 将 PIL 图像按比例缩放到可用空间，保留标题或当前候选提示。主题函数集中设置字体、颜色和控件风格，也供实机工作站复用。 [源码](../viewpoint_sim/widgets.py)

### `playback.py` — 回放状态与控制面板

`Playback` 保存播放倍率、暂停、重放、退出和视点进度。`step()` 在执行中处理暂停、停止和重放；用 `Restart`、`Abort` 向回放循环传递状态。`Controls` 是独立 Tk 控制面板，刷新进度、速度和按键状态。 [源码](../viewpoint_sim/playback.py)

### `replay.py` — 执行已记录路径

`replay()` 读取本次 `config.json`、`views.json` 和 `path_q_rad`，每条路径先重新检查碰撞。普通回放逐点更新关节角，`--physics` 分支交给 `World.execute()`，实际执行模式来自保存的 `motion.execution_mode`。 `--gif` 走离屏运动学分支，将工位全景与腕部图像合成动画，与 `--physics` 互斥。回放接受界面回调以更新已保存的相机视图。 [源码](../viewpoint_sim/replay.py)
