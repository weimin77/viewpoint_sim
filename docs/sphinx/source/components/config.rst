配置参考
========

项目有三类 JSON 配置：仿真工位、独立规划和 D405 分割。另有实机控制器配置与界面偏好。
运行时相对路径从当前工作目录计算，因此请在同一个工作目录启动命令和工作站。

.. list-table:: 随包提供的配置
   :header-rows: 1

   * - 文件
     - 用途
     - 单位与特点
   * - ``src/viewpoint/configs/default.json``
     - MuJoCo 工位、机器人、相机、场景和仿真默认值
     - 长度米、角度弧度；带 ``_deg`` 的字段用度
   * - ``src/viewpoint/configs/jitter_and_crop.json``
     - 带高度抖动和 ``tray_roi`` 裁剪的仿真样例
     - 继承默认工位
   * - ``src/viewpoint/configs/robot_config.example.json``
     - 实机控制器连接、变换与到位参数模板
     - 平移毫米，运行时转换为米
   * - ``src/viewpoint/planning/config.json``
     - 独立规划样例
     - 顶层 ``units`` 为 ``mm``\ ；工作站默认优先读取 ``local/planning.local.json``
   * - ``src/viewpoint/perception/config.json``
     - D405 深度分割和畸变参数
     - 深度原始单位比例由 ``depth_scale_m`` 给出

配置合并与继承
--------------

仿真配置支持 ``"extends": "default"``\ 。加载过程：

1. 读取 ``src/viewpoint/configs/default.json``\ ；
2. 与调用方 JSON 做递归合并：字典逐字段合并，数组和标量整项替换；
3. 再与内置默认值合并，补齐缺省项。

因此只覆盖某个字典中的一项时，其余嵌套字段仍保留默认值。例如
``docs/sphinx/source/demo.json`` 只覆盖 ``sampling.heights_above_tray_m`` 和
``sampling.target_per_height``\ ，相机、场景和种子仍来自默认工位。

仿真配置字段
------------

单位与引擎
~~~~~~~~~~

``units`` 必须为 ``m_rad``\ ；``engine`` 必须为 ``mujoco``\ ；``robot.model`` 必须为
``myCobot Pro 630``\ 。配置校验失败时抛出 ``ValueError``\ ，并给出对应字段名。

机器人 ``robot``
~~~~~~~~~~~~~~~~

- ``urdf``\ 、``srdf``\ 、``flange_link``\ ：模型文件和法兰连杆名。
- ``base_position_B_m``\ 、``home_q_rad``\ ：机器人基座位置和初始关节角。
- ``joint_mapping``\ ：``signs`` 为六个 ±1，``offsets_deg`` 为六个有限值，``verified``
  必须是布尔值。映射公式为 ``q_urdf = signs * q_controller + offsets_deg``\ 。
- ``tool``\ ：``T_flange_tcp_mm`` 和 ``verified``\ 。仅在手眼使用 ``hand_eye`` 组合路径时参与
  ``T_FC = T_flange_tcp @ T_tcp_camera``\ 。
- ``base``\ ：``T_model_base_controller_base_mm`` 和 ``verified``\ ，目前只作为声明出现在
  帧报告中，不会自动应用到模型几何。
- ``ik_starts``\ 、``ik_position_tolerance_m``\ 、``ik_rotation_tolerance_deg``\ 、
  ``joint_limit_margin_rad``\ 、``min_scaled_jacobian_singular_value``\ ：逆解和筛选参数。

相机 ``camera``
~~~~~~~~~~~~~~~

- ``rgb``\ ：``width``\ 、``height``\ 、``fx``\ 、``fy``\ 、``cx``\ 、``cy``\ 。尺寸和焦距必须为正，
  主点必须位于图像内；畸变系数必须全为零，当前版本只接受已校正流。
- ``depth_range_m``\ ：必须满足 ``0 < near < far``\ 。
- ``aligned_to_rgb``\ ：设为 ``true`` 时把 ``depth`` 复制为 ``rgb`` 并令 ``T_CD`` 为单位阵。
  该字段与显式 ``depth``/``T_CD`` 互斥，同时出现会报错。
- 安装矩阵解析优先级为 ``hand_eye`` > ``T_FC`` > ``mount`` > ``mount_matrix_m``\ 。
  解析结果写入扩展配置的 ``camera.mount_matrix_m``\ ，来源记录在
  ``camera.mount_source``\ 。直接输入 ``T_FC`` 时会做严格刚体检查，不满足时报
  ``CalibrationError``\ 。
- ``hand_eye`` 形式使用 ``T_tcp_camera_mm`` 与 ``robot.tool.T_flange_tcp_mm`` 组合，
  支持 ``rigid_policy`` 的 ``report``\ 、``project``\ 、``reject``\ ，详见 :doc:`frames`。
- ``mount`` 旧形式使用 ``translation_F_m`` 和 ``rpy_FC_rad``\ 。

区域 ``roi``
~~~~~~~~~~~~

- ``food_min_B`` / ``food_max_B``\ ：三维食材包围盒，必须满足每一项 ``min < max``\ 。
- ``tray_corners_B``\ ：四个三维烤盘点。未显式给出 ``tray_z_B_m`` 时，如果四角高度
  跨度不超过 1 mm 则取平均高度；跨度超过 1 mm 必须显式指定 ``tray_z_B_m``\ 。
- ``margin_m``\ ：包围盒向外扩张量，默认 0.003 m。

采样 ``sampling``
~~~~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1

   * - 字段
     - 默认值或约束
     - 说明
   * - ``heights_above_tray_m``
     - 必填非空
     - 相机光心相对烤盘平面的层高，单位米。
   * - ``target_per_height``\ 、``max_attempts_per_height``
     - 4、180，必须为正整数
     - 每层目标数量和尝试预算。
   * - ``x_B_m``\ 、``y_B_m``
     - 必填且递增
     - 采样 XY 矩形范围。
   * - ``max_tilt_deg``\ 、``min_axis_angle_deg``
     - 40、6，范围 0 至 180
     - 最大倾角和最小光轴夹角。
   * - ``deduplicate_across_heights``
     - ``false``
     - 是否把其他层已接受的光轴也用于去重。
   * - ``reference_up_B``
     - ``[0, 1, 0]``
     - 构造 Look-at 姿态时的参考向上向量，不能为零向量。
   * - ``image_margin_fraction``
     - ``[0.1, 0.1]``\ ，范围 [0, 0.5)
     - 左右和上下保留的图像边距比例。
   * - ``z_jitter_m``
     - 0，非负
     - 高度随机抖动；每个层高必须大于抖动量。
   * - ``tray_min_ratio_by_height``
     - 每层一个，范围 [0, 1]
     - 烤盘投影面积占比下限；未给出时全为 0。

执行 ``motion``
~~~~~~~~~~~~~~~

``execution_mode`` 支持 ``kinematic`` 与 ``position_control``\ ；``edge_resolution_rad``
必须大于 0，``collision_margin_m`` 不得小于 0。仿真默认使用位置伺服，物理步长
``timestep_s`` 为 0.002 s，停稳判据和超时也在这里设置。

质量 ``quality`` 与后处理 ``postprocess``
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``quality`` 控制食材可见性、有效深度比例、最小像素数、最小包围盒边长和裁剪留边。
``visibility_mode`` 为 ``report`` 时只记录可见比例，为 ``enforce`` 时才按阈值拒绝遮挡。
``postprocess.crop_mode`` 只能为 ``none`` 或 ``tray_roi``\ ；裁剪失败会记录 ``crop_error``
并保留原图。具体输出字段见 :doc:`data`。

场景 ``scene``
~~~~~~~~~~~~~~

``scene.foods`` 中的食材位置和半尺寸必须落在 ``roi`` 的包围盒内，否则校验失败。
食物编号 ``instance.png`` 按该列表顺序编号。桌面、烤盘、烤箱和障碍物字段用于
MuJoCo 建模，修改后可用 ``viewpoint export-model`` 导出检查。

独立规划配置
------------

``src/viewpoint/planning/config.json`` 使用 ``units: "mm"``\ ，字段名可以是 ``_mm`` 或
对应的米字段。规划校验会：

- 把 ``_mm`` 字段转换为米，禁止同时给出 ``_mm`` 和米字段；
- 补齐采样默认值并校验 ``tray_corners_B``\ 、``tray_z_B_m``\ 、倾角和图像边距；
- 解析 ``camera.T_FC`` 或旧式 ``camera.mount``\ ，并检查刚体变换；
- 校验 ``arrival.max_position_error_m`` 和 ``max_rotation_error_deg``\ ，可为 ``null``\ 。

``camera.T_FC`` 在规划配置中是毫米平移还是米平移取决于转换规则：加载后统一为米。
写入 ``local/planning.local.json`` 时，工作站保存的是米制配置并移除旧的
``depth_range_mm`` 等兼容键。独立规划与仿真默认配置的标定矩阵来源不同，复用前应核对
批次和参考坐标系，详见 :doc:`frames`。

D405 分割配置
-------------

``src/viewpoint/perception/config.json`` 包含：

- ``streams.depth``\ ：深度内参、``depth_scale_m`` 和输出图像尺寸；深度流不支持畸变，
  非零 ``coeffs`` 会被拒绝。
- ``streams.color``\ ：彩色内参、畸变模型和系数；当前投影只接受
  ``inverse_brown_conrady`` 且系数非零的情况。
- ``depth_to_color``\ ：深度到彩色的旋转和平移，投影时使用 SDK 约定的旋转矩阵。
- ``segmentation``\ ：``depth_range_mm``\ 、``height_mm``\ 、``min_area_mm2``\ ，
  以及可选的 ``height_low_mm``\ （滞后低阈值）、``grow_max_px``\ （低阈值区域最大扩展半径）、
  ``refine_band_px``\ （GrabCut 边界带宽度）和 ``roi_xyxy``\ （像素 ROI 矩形，可为 null）。
  ``depth_range_mm`` 必须递增，``depth_scale_m`` 必须为正。

完整算法和错误条件见 :doc:`segmentation`。

安装项与依赖矩阵
----------------

.. list-table::
   :header-rows: 1

   * - 安装项
     - 主要依赖
     - 对应能力
   * - 基础包
     - NumPy、SciPy、defusedxml
     - 几何、规划、标定矩阵与配置校验；无图形和硬件依赖。
   * - ``sim``
     - MuJoCo 3.3.7、Pillow
     - 仿真、渲染、回放、报告和观察数据集。
   * - ``desktop``\ 、``web``
     - MuJoCo、Pillow
     - 分别为 Tk 桌面和内置 HTTP 服务；安装项本身只声明运行依赖。
   * - ``vision``
     - ``opencv-python-headless==4.14.0.94``\ 、Pillow
     - D405 分割、棋盘格和手眼求解。
   * - ``robot``
     - pymycobot
     - Pro 630 控制器、运动反馈和实机工具。
   * - ``camera``
     - pyrealsense2、Pillow
     - RealSense 图像与点云采集。
   * - ``workstation``
     - pymycobot、pyrealsense2、Pillow、固定版本 OpenCV、MuJoCo
     - 实机工作站桌面。
   * - ``meshes``
     - trimesh、pycollada
     - 模型网格转换工具。
   * - ``docs``
     - Sphinx、sphinx-rtd-theme、sphinx-intl
     - 构建中文手册；构建过程无需 MuJoCo 或硬件。
   * - ``dev``\ 、``test``
     - mypy、ruff、pytest、pytest-cov、build、twine 等
     - 开发检查、覆盖率、构建和测试。

OpenCV 固定在 4.x 的 ``4.14.0.94``\ ，原因是 OpenCV 5 移除了手眼求解使用的
``cv2.calibrateHandEye``\ 。升级前需要先确认替代实现并补充测试。

配置写入与备份
--------------

- 手眼矩阵导入、相机标定结果和工作站设置会写入 ``local/`` 下的 JSON；这些文件不进入发行包。
- ``write_json`` 使用同目录临时文件加原子替换，已有文件会保留权限位。
- 修改前建议备份原始矩阵和现场配置；重新标定不会自动更新历史采集记录。
- 校验规则集中在 ``viewpoint.planning.config``\ 、``viewpoint.simulation.config`` 和
  ``viewpoint.perception.food_mask``\ ，报错信息会给出需要核对的字段。常见问题见 :doc:`troubleshooting`。
