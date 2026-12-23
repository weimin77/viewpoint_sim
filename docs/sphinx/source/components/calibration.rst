手眼标定与机器人映射
====================

本页说明如何从已有棋盘格图像和机器人姿态求出腕部相机安装矩阵，以及如何检查
关节符号、控制器基座和法兰到 TCP 的映射。矩阵方向和刚体策略见 :doc:`frames`，
离线调用接口见 :doc:`api`。

假设与输出文件
--------------

手眼求解器固定在 640×360 D405 分辨率下工作，棋盘格为 11×8 个内角点、方格边长
25 mm。脚本内置该分辨率的内参矩阵和 5 参数畸变系数；更换相机或分辨率后需要先修改
``viewpoint/calibration/solve_handeye.py`` 中的常量，或改用新的标定结果。

手眼求解依赖 ``cv2.calibrateHandEye``\ 。OpenCV 5 已移除该函数，因此项目把
``opencv-python-headless`` 固定为 ``4.14.0.94``\ 。使用前确认当前环境：

.. code-block:: bash

   python -c "import cv2; print(cv2.__version__, hasattr(cv2, 'calibrateHandEye'))"

一次完整采集的输出位于 ``outputs/handeye_fk/``\ ：

.. code-block:: text

   outputs/handeye_fk/
   ├── poses.jsonl                 每个站位一行：索引、关节、T_BF_m、图像路径、drift_deg
   ├── pose_00.png ... pose_11.png 树莓派抓取并回传的棋盘格图像
   ├── detected/pose_00.png ...    solve_handeye 检测到角点后的预览图
   └── handeye_fk.json             求解结果与精度指标

站位记录中的 ``T_BF_m`` 是工位 B 下的法兰位姿，单位米；``image`` 是相对采集时
当前工作目录的路径。``capture_handeye_pose`` 和 ``auto_handeye_series`` 都使用
脚本常量中的关节映射 ``SIGNS`` 和 ``OFFSETS_DEG`` 把控制器角度转成模型角度，
再通过 URDF 正运动学得到 ``T_BF_m``\ 。

采集站位
--------

手动逐站采集
~~~~~~~~~~~~

适合在示教器上手动摆出姿态后逐一记录。控制器只读，不发送运动命令：

.. code-block:: bash

   python -m viewpoint.calibration.capture_handeye_pose \
       --host 10.12.94.245 --ssh pi405 --index 1 --out outputs/handeye_fk

流程如下：

1. 读取抓图前关节角；如果机器人处于 disabled 状态，打印提示并返回 3。
2. 通过 SSH 调用树莓派抓图脚本，把 PNG 拉回输出目录。
3. 再次读取关节角；如果抓图期间机器人被禁用，删除本次图片并返回 3。
4. 比较抓图前后关节角，最大变化超过 ``--settle-deg``\ （默认 0.2°）时删除图片并返回 2。
5. 通过 URDF 正运动学计算 ``T_BF_m``\ ，写入或更新 ``poses.jsonl`` 中对应 ``index`` 的记录。

脚本会覆盖同一 ``index`` 的旧记录，并按索引排序。建议至少采集 6 个不同姿态，
包括不同方向的旋转；少于 6 条时 ``solve_handeye`` 会直接退出。

自动站位序列
~~~~~~~~~~~~

``auto_handeye_series`` 围绕当前姿态执行小幅关节变化，默认 12 个站位：先记录基准姿态，
再依次让 J1 至 J6 做 ±2° 或 ±4° 的小步。每个站位都检查和重试，任何异常都会触发
``task_stop``\ ：

.. code-block:: bash

   # 只打印站位计划，不下发运动
   python -m viewpoint.calibration.auto_handeye_series --out outputs/handeye_fk

   # 确认工作空间后执行
   python -m viewpoint.calibration.auto_handeye_series \
       --execute --host 10.12.94.245 --ssh pi405 --out outputs/handeye_fk \
       --speed 200 --settle-deg 0.1 --settle-hold 0.4 --timeout 12

常用参数：

- ``--execute``\ ：真正发送 ``set_angles``\ ；没有该参数时只打印计划。
- ``--speed``\ ：控制器速度，必须不小于 100。
- ``--margin-deg``\ ：目标距关节限位的最小余量，默认 8°。
- ``--settle-deg`` / ``--settle-hold`` / ``--timeout``\ ：到位误差、稳定保持时间和超时。
- ``--drift-deg``\ ：抓图前后关节角允许的最大漂移，默认 0.2°。

执行流程在开始时检查 ``state_check`` 与 ``check_running``\ ，要求机器人已使能且静止；
每站先发送 ``task_stop``\ ，再发送 ``set_angles``\ ，轮询角度直到静止并保持稳定，然后抓图。
抓图前后角度漂移超限或 TCP 反馈异常会中止序列。

求解手眼矩阵
------------

.. code-block:: bash

   viewpoint calibrate --repo . --poses outputs/handeye_fk/poses.jsonl
   # 等价于
   python -m viewpoint.calibration.solve_handeye --repo . --poses outputs/handeye_fk/poses.jsonl

求解器对每个站位执行棋盘格检测和 ``solvePnP``\ ，再用法兰位姿与棋盘位姿调用
``cv2.calibrateHandEye`` 的 PARK 方法，输出 ``T_flange<-camera``\ （米）以及：

- ``mean_reprojection_px``\ ：各站位棋盘角点的平均重投影 RMS 像素误差。
- ``board_position_rms_mm`` / ``board_rotation_rms_deg``\ ：把同一个手眼矩阵作用到
  每个站位后，棋盘在基座系下的位置与姿态离散程度。
- ``intrinsics``\ ：求解时使用的内参、棋盘图案和方格尺寸。
- ``stations``\ ：参与求解的站位数量。

任何一张图没有检测到棋盘都会中止并报告对应的 pose 编号。求解前可以先检查：

.. code-block:: bash

   python -m viewpoint.calibration.diagnose_handeye

该脚本读取当前目录下的 ``outputs/handeye_fk/poses.jsonl``\ ，比较法兰与棋盘两套运动的
相对旋转角度：对每一对站位计算 ``flange`` 与 ``board`` 的相对转角差，打印检测数量、
角度差超过 0.5° 的站位对，以及角度差的均值、RMS 和最大值。若角度差整体很大，
说明法兰坐标链、棋盘检测或关节映射存在方向性问题，应先排查再采信求解结果。

写入配置
~~~~~~~~

求解得到的 ``T_flange_camera_m`` 可直接作为仿真或规划配置中的 ``camera.T_FC``\ ：

.. code-block:: json

   {
     "extends": "default",
     "camera": {
       "T_FC": [
         [-0.0073, 0.0062, 0.9999, 0.0371],
         [-0.4086, 0.9127, -0.0086, 0.0054],
         [-0.9127, -0.4086, -0.0042, 0.0060],
         [0.0, 0.0, 0.0, 1.0]
       ]
     }
   }

也可以使用组合形式：``camera.hand_eye.T_tcp_camera_mm`` 保存 ``T_TCP<-camera``\ ，
``robot.tool.T_flange_tcp_mm`` 保存 ``T_flange<-TCP``\ ，代码按
``T_FC = T_flange_tcp @ T_tcp_camera`` 组合。组合形式支持 ``rigid_policy`` 的
``report``\ 、``project``\ 、``reject`` 处理，规则见 :doc:`frames`。

写入后执行检查：

.. code-block:: bash

   viewpoint frames --config 你的配置.json --json

核对输出中的 ``camera_mount_source``\ 、``T_flange_camera_mm`` 和
``composed_metrics.rigid``\ 。矩阵通过刚体检查只说明形式正确，不能证明标定方向、
长度单位或现场安装没有变化。

机器人映射拟合
--------------

如果控制器报告的角度和 URDF 模型不一致，可以使用只读姿态日志拟合关节符号、
控制器基座和法兰到 TCP 的变换。

1. 记录姿态。``record_robot_poses`` 只读采样，不发送运动命令：

   .. code-block:: bash

      python -m viewpoint.calibration.record_robot_poses \
          --host 10.12.94.245,10.12.94.246 \
          --out outputs/robot_poses/poses.jsonl --max-poses 8

   默认每 0.5 秒采样一次，姿态稳定 1.5 秒后才记录；机器人处于 disabled 状态时等待并
   打印提示，通信失败按指数退避重试。相邻记录需要满足最小关节角变化或 TCP 位移。
   已存在的 ``poses.jsonl`` 会继续追加。

2. 拟合映射：

   .. code-block:: bash

      python -m viewpoint.calibration.analyze_robot_poses \
          --poses outputs/robot_poses/poses.jsonl --offsets --top 8

   脚本对 64 种关节符号组合先用相对旋转不变量排序，再对前几个候选做最小二乘拟合，
   得到 ``T_ctrl_model_base``\ 、``T_flange_tcp`` 和每个姿态的位置/旋转残差。结果写入
   ``outputs/robot_poses/mapping_report.json``\ 。``--offsets`` 额外拟合六个关节零位偏移，
   只是诊断项，不应直接当作已标定参数。

3. 把选定的符号、零位偏移、TCP 和基座变换写入机器人配置或仿真配置，并用
   ``viewpoint frames --controller-tcp ...`` 做诊断对比。默认配置中
   ``robot.joint_mapping.verified`` 为真时表示已有静态姿态验证；``robot.tool.verified``
   和 ``robot.base.verified`` 仍可能是占位声明，不能据此认为整条链都已完成标定。

精度与复核
----------

- 手眼求解至少使用 6 个姿态，并让旋转轴覆盖多个方向；只用平移变化会导致解不稳定。
- 查看 ``mean_reprojection_px``\ 、``board_position_rms_mm`` 和 ``board_rotation_rms_deg``\ ，
  它们反映棋盘检测与 FK/相机链的一致性，不是实机绝对精度保证。
- 更换相机镜头、支架、分辨率或控制器的关节映射后必须重新采集和求解。
- 求解与拟合脚本支持离线复算；重新标定不会自动修改历史配置，写入前保留原始矩阵以便对比。
