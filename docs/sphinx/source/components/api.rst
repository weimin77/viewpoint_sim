Python 接口与安装项
===================

按用途选择安装项
----------------

.. list-table::
   :header-rows: 1
   :widths: 24 30 46

   * - 安装项
     - 对应模块
     - 用途
   * - 基础包
     - core、planning、calibration
     - NumPy、SciPy 和 defusedxml 支持几何运算、候选生成、配置校验及矩阵检查。
   * - ``sim``
     - simulation、acquisition、gui
     - MuJoCo 和 Pillow 支持工位仿真、渲染、报告和回放。
   * - ``desktop``\ 、``web``
     - gui.desktop、gui.web、service
     - 声明桌面和 Web 界面的 MuJoCo/Pillow 依赖；界面入口由安装元数据加载。
   * - ``vision``
     - perception、calibration
     - OpenCV 支持已有 RGB-D 图像分割和棋盘格标定求解。
   * - ``robot``
     - robot
     - pymycobot 控制器和运动反馈工具。
   * - ``camera``
     - perception、service
     - pyrealsense2 图像与点云采集。
   * - ``workstation``
     - gui.desktop.workstation
     - 组合控制器、相机、视觉与仿真依赖。窗口由 Tk 提供。
   * - ``meshes``
     - simulation 模型工具
     - trimesh、pycollada 用于网格转换。
   * - ``docs``
     - docs/sphinx
     - 编译这份手册，无需 MuJoCo 或硬件。
   * - ``dev``\ 、``test``
     - 开发验证
     - mypy、ruff、pytest、pytest-cov、build、twine 等工具。

视觉依赖固定为 ``opencv-python-headless==4.14.0.94``\ ：OpenCV 5 移除了
``cv2.calibrateHandEye``\ ，手眼求解和测试需要 4.x 实现。完整依赖矩阵见 :doc:`config`。

独立规划与理想到位
------------------

下面只评估第 0 层，使用目标法兰位姿模拟完美反馈。示例不建立设备连接，也不计算仿真关节路径。
切换为真实反馈时，应传入同一工位坐标系下的实测位姿。

.. code-block:: python

   from viewpoint import ViewpointPlanner
   from viewpoint.planning import load_config

   config = load_config()
   planner = ViewpointPlanner(config)
   accepted = []
   for candidate in planner.iter_candidates(0):
       if not candidate.precheck.accepted:
           continue
       arrival = planner.evaluate_arrival(
           candidate,
           T_BF_actual=candidate.T_BF_target,
           accepted_views=accepted,
       )
       if arrival.check.accepted:
           accepted.append(arrival)
           print(arrival.id, arrival.height_above_tray_m)
       if len(accepted) == 2:
           break

* ``iter_candidates(layer)`` 也会产生未通过预检的候选。可统计 ``candidate.precheck.reason`` 诊断几何问题。
* ``evaluate_pose(T_BC, height_index)`` 对任意相机位姿做几何检查，返回的 ``PoseCheck`` 包含判定、原因与已计算的指标。
* ``evaluate_arrival`` 要求 ``T_BC_actual`` 和 ``T_BF_actual`` 二选一。返回值含位置误差、旋转误差与检查结果。用于实际流程时，图像验收成功后才把此记录加入 ``accepted_views``\ 。
* ``get_motion_points()`` 根据当前规划配置生成目标列表。``viewpoint robot`` 在未指定执行参数时仅打印预览。
* 方法签名、返回的 ``Candidate`` / ``PoseCheck`` / ``Arrival`` 字段和单位见 :doc:`/reference/api`。

``viewpoint plan`` 按独立规划配置分层，使用理想到位反馈。``viewpoint simulate`` 使用仿真工位配置并执行机器人检查。
即使两边种子相同，配置、分层随机序列及拒绝条件也会影响最终视点。跨流程比较时，应对齐矩阵和采样参数，不能只核对编号。

读取 D405 样例
--------------

仓库提供了一对已有的深度和彩色图。以下命令从磁盘读取数据，不会打开相机。

.. code-block:: bash

   viewpoint segment tests/perception/D405 --output outputs/d405_masks

.. container:: pair

   .. figure:: ../media/rgb_overlay.png
      :alt: D405 深度连通域经过标定投影至彩色棋盘图

      深度实例投影到 RGB 后的轮廓。注意鱼尾和玉米两端。

   .. figure:: ../media/refined_overlay.png
      :alt: 在彩色图上细化边界后得到的三个物体轮廓

      细化后的实例边界。本例从深度图得到三个实例。

样例深度流的 ``depth_scale_m`` 约为 0.0001，原始读数 1 000 约对应 100 mm。仿真输出的 ``depth_mm.png`` 每个单位则等于 1 mm。将两种文件送入同一个处理函数前必须先核对比例。

默认 ``perception/config.json`` 选择 100 至 800 mm 的深度范围、19 mm 的高度阈值和 1 600 mm² 的最小投影面积。
``depth_labels.png`` 位于深度图坐标系，``rgb_labels.png`` 为投影结果，``refined_labels.png`` 为进一步修正后的结果。
三类输出各有二值掩膜。这里的编号来自图像分割，不保证与仿真场景中的食材编号一致。
算法步骤、彩色畸变限制和错误条件见 :doc:`segmentation`。

.. code-block:: python

   from pathlib import Path
   import cv2
   from viewpoint.perception.food_mask import find_pair, segment_food

   depth_file, color_file = find_pair(Path("tests/perception/D405"))
   depth = cv2.imread(str(depth_file), cv2.IMREAD_UNCHANGED)
   color = cv2.imread(str(color_file), cv2.IMREAD_COLOR)
   result = segment_food(depth, color, color_order="BGR")
   print(result.depth_labels.max(), result.refined_mask.shape)

深度输入必须保留原始 16 位读数，彩色输入为三通道 uint8。OpenCV 默认读入 BGR，
使用其他库读入 RGB 时采用默认 ``color_order="RGB"``\ 。更换设备或分辨率后，应同步更新内参和深度比例。

切换到实机工作站
----------------

在具备图形显示与平台依赖的环境中，使用 ``python -m pip install -e '.[workstation]'`` 安装，
运行 ``viewpoint workstation`` 打开界面。可以从已有点云开始，核对单位、参考坐标系、食材区域与烤盘，然后生成预览。
界面布局、导入步骤、保存行为和常见检查顺序见 :doc:`workstation`；命令参数见 :doc:`cli`。

.. list-table:: 工作目录中的现场文件
   :header-rows: 1

   * - 文件
     - 含义
   * - ``local/robot_config.json``
     - 控制器参数、坐标变换和运动设置。字段结构参考包内 ``configs/robot_config.example.json``\ 。
   * - ``local/planning.local.json``
     - 工作站保存的规划和相机参数。文件缺失时回退到包内规划样例。
   * - ``local/workstation.local.json``
     - 窗口偏好、输出位置、采样设置及设备选择。

.. warning::

   更换启动目录可能改变读取的本地配置。接入设备前核对实际使用的工位参数。
   本手册的验证范围是离线仿真、数据复核和已有图片处理，未执行机械臂运动或在线抓图。
   实机入口的安全边界和失败处理见 :doc:`real_robot`。
