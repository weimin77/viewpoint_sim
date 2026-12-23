公开接口与兼容性
================

包根目录按需加载以下接口。只导入 ``viewpoint`` 时不会启动界面、连接机械臂或打开相机。
这些符号及其签名记录在 ``.github/misc/contracts/public_api.json``\ ，由
``python .github/misc/gates.py api`` 校验。

根模块符号
----------

.. list-table::
   :header-rows: 1

   * - 符号
     - 提供位置
     - 说明
   * - ``viewpoint.__version__``
     - ``viewpoint._private.version``
     - 读取已安装发行包的版本。未安装时可能返回 ``0.0.0+unknown``\ 。
   * - ``viewpoint.ViewpointPlanner(config)``
     - ``viewpoint.planning.planner``
     - 接收已解析的规划配置，提供候选枚举、位姿检查和到位评估。
   * - ``viewpoint.get_motion_points()``
     - ``viewpoint.planning.planner``
     - 使用默认配置返回运动点列表。每个点包含候选编号、层号和目标位姿；调用本身不会下发运动指令。
   * - ``viewpoint.compose_camera_mount(camera, robot=None)``
     - ``viewpoint.calibration.frames``
     - 组合工具和手眼变换。手眼矩阵来自 ``camera["hand_eye"]["T_tcp_camera_mm"]``\ 。
       返回以米为平移单位的安装矩阵和可序列化的校验报告。

安装基础包后，可以先检查默认点位：

.. code-block:: python

   import viewpoint

   points = viewpoint.get_motion_points()
   print(viewpoint.__version__, len(points))
   for point in points[:3]:
       print(point.id, point.height_index, point.pose)

``ViewpointPlanner`` 用法
-------------------------

构造与方法签名：

.. code-block:: python

   planner = ViewpointPlanner(config)
   planner.height_count
   planner.iter_candidates(height_index)
   planner.evaluate_pose(T_BC, height_index)
   planner.evaluate_arrival(
       candidate,
       *,
       T_BC_actual=None,
       T_BF_actual=None,
       accepted_views=(),
   )

- 构造时会对配置调用 ``validate_config``\ ，并把 ``seed`` 转为非负整数；非法配置抛出
  ``ValueError``\ 。
- ``height_count`` 是 ``sampling.heights_above_tray_m`` 的长度。
- ``iter_candidates(height_index)`` 按层生成 ``Candidate``\ ，包含通过和未通过几何预检的
  候选，编号格式为 ``h<层号>_c<尝试序号>``\ 。每层使用独立随机序列，调用方可以按任意顺序
  执行不同层。
- ``evaluate_pose(T_BC, height_index)`` 对任意相机位姿做几何检查，返回 ``PoseCheck``\ 。
  ``T_BC`` 必须是刚体变换；越界层号抛出 ``ValueError``\ 。
- ``evaluate_arrival`` 必须且只能提供 ``T_BC_actual`` 或 ``T_BF_actual`` 之一，内部用
  安装矩阵把法兰位姿转为相机位姿。它会检查几何可行性、位置/旋转误差、重复候选和
  光轴间距。只有图像验收成功后才应把返回的 ``Arrival`` 加入 ``accepted_views``\ 。

返回对象的字段
~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1

   * - 类型
     - 字段
     - 含义
   * - ``PoseCheck``
     - ``accepted``\ 、``reason``\ 、``geometry``
     - 几何判定结果、首个失败原因和已计算指标。无法表示为 JSON 的非有限浮点在指标中转为 ``None``\ 。
   * - ``Candidate``
     - ``id``\ 、``height_index``\ 、``base_height_above_tray_m``\ 、``z_jitter_m``\ 、
       ``T_BC_target``\ 、``T_BF_target``\ 、``precheck``
     - 采样目标位姿、法兰目标位姿和预检结果。平移单位为米，矩阵为嵌套列表。
   * - ``Arrival``
     - ``id``\ 、``height_index``\ 、``T_BC_actual``\ 、``height_above_tray_m``\ 、
       ``position_error_m``\ 、``rotation_error_deg``\ 、``check``
     - 实测到位记录和检查结果。``height_above_tray_m`` 由实际相机高度的 Z 分量减去
       ``roi.tray_z_B_m`` 得到。
   * - ``MotionPoint``
     - ``candidate``\ 、``pose``\ 、``id``\ 、``height_index``
     - 便于执行器使用的运动点。``pose`` 的格式由规划配置的 ``motion_output.axes``\ 、
       ``length_unit`` 和 ``angle_unit`` 决定。

其他模块入口
------------

- 标定矩阵工具：``viewpoint.calibration`` 导出 ``CalibrationError``\ 、``rigid_metrics``\ 、
  ``normalize_transform``\ 、``project_transform``\ 、``compose_camera_mount``\ 、
  ``declared_base_frame``\ 、``euler_zyx_matrix``\ 、``frame_report``\ 、
  ``format_frame_report``\ 。字段和策略见 :doc:`/components/frames` 与
  :doc:`/components/calibration`。
- 规划配置与转换：``viewpoint.planning`` 导出 ``load_config``\ 、
  ``matrix_to_euler_pose``\ 、``motion_points_from_config`` 以及
  ``Arrival``\ 、``Candidate``\ 、``MotionPoint``\ 、``PoseCheck``\ 、``ViewpointPlanner``\ 。
- 仿真与采集：``viewpoint.simulation``\ 、``viewpoint.acquisition`` 的字体和报告模块
  不在公开契约中，通过命令行或内部接口使用。结果字段见 :doc:`/components/data`。
- 视觉算法：``viewpoint.perception.food_mask`` 提供 ``segment_food``\ 、``run`` 等函数，
  详见 :doc:`/components/segmentation`。

兼容性约定
----------

- 根模块的 ``__all__`` 和 ``_LAZY`` 字典定义延迟加载表；新增或修改公开符号时，同时更新
  契约 JSON、本页示例和兼容性测试，并运行 ``python .github/misc/gates.py api --emit-checklist``\ 。
- 配置和结果 JSON 带 ``schema_version`` 或固定字段集合；增加字段时保留既有字段含义，
  删除或重命名字段需要同步更新文档、测试和结果复核脚本。
- 命令行入口和 ``viewpoint.services`` 入口依赖安装后的发行包元数据；修改
  ``pyproject.toml`` 中的入口或提供者后必须重新安装可编辑包。
