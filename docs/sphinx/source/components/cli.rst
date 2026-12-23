命令参考
========

``viewpoint`` 是统一入口，除 ``workstation`` 外都把参数转发给对应模块的 ``main()``\ 。
``python -m viewpoint`` 与安装后的 ``viewpoint`` 脚本等价。安装时还提供以下入口：

.. list-table:: 安装的脚本入口
   :header-rows: 1

   * - 入口
     - 目标
     - 说明
   * - ``viewpoint``
     - ``viewpoint.cli:main``
     - 统一命令入口，支持全部 ``viewpoint <command>`` 子命令。
   * - ``viewpoint-desktop``
     - ``viewpoint.gui.desktop.app:launch``
     - 直接打开 Tk 仿真桌面，等价于 ``viewpoint gui``\ 。
   * - ``viewpoint-web``
     - ``viewpoint.gui.web.app:serve``
     - 直接启动内置 HTTP 仿真服务，等价于 ``viewpoint web``\ 。
   * - ``viewpoint-sim``
     - ``viewpoint.simulation.cli:main``
     - 旧仿真命令行别名，子命令不含 ``viewpoint`` 前缀参数。
   * - ``pro630-control``
     - ``viewpoint.robot.__main__:main``
     - 直接调用 ``viewpoint robot`` 的点位预览与执行逻辑。
   * - ``pro630-workstation``
     - ``viewpoint.gui.desktop.workstation.app:main``
     - 直接打开 Tk 实机工作站，等价于 ``viewpoint workstation``\ 。

缺少可选依赖时，统一 CLI 会捕获 ``ModuleNotFoundError`` 并提示安装项，例如
``viewpoint.web`` 需要 ``sim``\ ，``viewpoint.segment`` 需要 ``vision``\ ，
``viewpoint.robot`` 需要 ``robot``\ ，相机相关操作需要 ``camera``\ 。

通用选项
--------

.. code-block:: bash

   viewpoint --help
   viewpoint --version

``--version`` 来自已安装发行包的元数据，未安装时可能显示 ``0.0.0+unknown``\ 。
统一 CLI 捕获 ``KeyboardInterrupt`` 返回 130；仿真或规划抛出的 ``ValueError``\ 、
``FileExistsError``\ 、``RuntimeError`` 打印到标准错误并返回 1。``check`` 发现初始姿态
碰撞时返回 2，仿真采集未达到目标数量时返回 2，实机命令在失败时返回非零状态。

仿真与检查
----------

``viewpoint check [--config PATH]``
   读取仿真配置并加载 URDF、碰撞模型和相机安装矩阵，输出 JSON。正常时
   ``home_collision`` 为 ``null`` 并返回 0；初始姿态存在碰撞时返回 2。
   该检查只验证起点，不验证后续路径。

``viewpoint frames [--config PATH] [--joints J1 J2 J3 J4 J5 J6] [--controller-tcp X Y Z RX RY RZ] [--json]``
   打印坐标系链、安装矩阵、刚体度量和当前关节姿态。``--joints`` 使用度；
   ``--controller-tcp`` 使用控制器基座系下的毫米和度。指定 ``--controller-tcp``
   时配置中必须包含 ``camera.hand_eye``\ ，报告中的偏移仅用于诊断。

``viewpoint export-model [--config PATH] [--output PATH]``
   把当前配置对应的场景导出为独立 MJCF，默认写入 ``models/default_scene.xml``\ 。
   网格仍按相对路径引用，迁移 XML 时要一起复制被引用的 OBJ，或在目标机器重新导出。

``viewpoint view [--config PATH]``
   打开交互式 MuJoCo 查看器和执行器控制，直到窗口关闭。

仿真采集与回放
--------------

``viewpoint run [--config PATH] [--output DIR] [--gui | --headless] [--speed FLOAT]``
   生成并采集新视点。``--output`` 默认 ``outputs/my_run``\ ，且目标目录必须为空或不存在；
   ``--speed`` 只影响 GUI 播放速度，默认 4.0，不改变保存的数据。
   ``viewpoint simulate`` 是 ``run`` 的别名。``viewpoint gui`` 是打开桌面仿真的另一种写法，
   支持 ``--config``\ 、``--result``\ （默认 ``outputs/demo``\ ）和 ``--speed``\ 。

``viewpoint replay [--result DIR] [--headless] [--gif PATH] [--physics] [--speed FLOAT] [--no-controls]``
   ``--result`` 默认 ``outputs/demo``\ 。普通模式按关节路径做运动学插值；
   ``--physics`` 交给 MuJoCo 位置伺服重新执行；``--gif`` 写入离线运动学预览动图并退出，
   不能与 ``--physics`` 组合。``--no-controls`` 不打开 Tk 速度与重置控制窗口。
   GUI 回放使用 ``Playback`` 与 ``Controls``\ ，无显示环境会回退到 ``--speed``\ 。

``viewpoint web [--config PATH] [--host ADDR] [--port PORT] [--speed FLOAT] [--robot-host HOST[,HOST...]] [--pi-ssh ALIAS] [--pi-grab-script PATH] [--real-speed INT]``
   启动内置 HTTP 服务，默认监听 ``127.0.0.1:8765``\ ，默认速度 4.0。
   ``--robot-host`` 可填单个主机或逗号分隔的候选列表，仅建立只读遥测连接；
   ``--pi-ssh`` 启用树莓派按需抓图，默认抓图脚本为
   ``/home/pi/realsense_ws/src/pi_grab_color.py``\ 。两者同时提供时才会启用
   Web 页面的逐点实机数采，``--real-speed`` 默认 400。
   接口、令牌和状态说明见 :doc:`web`。

``viewpoint plan [--config PATH]``
   使用独立规划配置做离线规划，用理想到位反馈验证采样、筛选和到位评估流程。
   每层输出候选与到位检查的 JSON 行，标准错误输出每层统计。
   与仿真采集不同，它不建立 MuJoCo 场景，也不做 IK、路径或碰撞检查。

标定与视觉
----------

``viewpoint calibrate [--repo PATH] [--poses PATH]``
   求解手眼矩阵。默认 ``--repo .``\ ，``--poses`` 默认
   ``outputs/handeye_fk/poses.jsonl``\ 。至少需要 6 个站位；棋盘格为 11×8 内角点、
   25 mm 方格，固定内参来自 640×360 D405。结果写入
   ``outputs/handeye_fk/handeye_fk.json``\ ，检测预览写入
   ``outputs/handeye_fk/detected/``\ 。完整流程见 :doc:`calibration`。

``viewpoint segment FOLDER [--output PATH] [--config PATH] [--depth PATH] [--rgb PATH] [--height-mm FLOAT] [--min-area-mm2 FLOAT]``
   分割一组原始 D405 深度图和彩色图。``FOLDER`` 用于自动寻找 ``depth*.png`` 与
   对应 ``rgb*.png``\ ；也可以用 ``--depth`` 和 ``--rgb`` 同时指定文件。
   默认输出目录为 ``outputs/d405_masks``\ 。算法与输出见 :doc:`segmentation`。

实机
----

``viewpoint robot [--robot-config PATH] [--execute] [--camera-serial SERIAL] [--capture-output DIR] [--point ID ... | --all]``
   默认只打印规划点位的预览 JSON；``--execute`` 需要 ``--robot-config``\ ，还需要
   ``--point`` 或 ``--all``\ 。``--camera-serial`` 与 ``--capture-output`` 必须成对提供，
   且仅在 ``--execute`` 时允许。执行时逐点移动到控制器 TCP 目标，
   可选地通过 RealSense 采集 RGB-D。详见 :doc:`real_robot`。

``viewpoint capture --views DIR [--host HOST] [--ssh ALIAS] [--limit N] [--speed INT] [--settle-deg FLOAT] [--timeout FLOAT] [--margin-deg FLOAT] [--out DIR] [--execute] [--dry-run]``
   读取已完成仿真的 ``views.json``\ ，把计划关节角转换为控制器关节角并在实机上回放，
   每个站位通过 SSH 抓取一帧 D405。``--limit`` 限制前 N 个视点，``--speed`` 默认 200
   且必须不小于 100。未给 ``--execute`` 或给 ``--dry-run`` 时只打印关节余量和步长，
   不下发运动指令。成功结果写入输出目录的 ``run.json``\ 。
   详细握手与安全边界见 :doc:`real_robot`。

``viewpoint workstation``
   打开 Tk 实机工作站。该命令由统一 CLI 直接调用模块 ``main()``\ ，不接收子命令参数；
   安装项为 ``.[workstation]``\ 。界面功能与现场配置见 :doc:`workstation`。

模块级工具
----------

除统一 CLI 外，部分工具保留为模块入口，使用 ``python -m 模块名`` 调用：

.. list-table::
   :header-rows: 1

   * - 模块
     - 用途
     - 常用入口
   * - ``viewpoint.calibration.record_robot_poses``
     - 只读记录控制器姿态日志
     - ``--host``\ 、``--out``\ 、``--max-poses``
   * - ``viewpoint.calibration.capture_handeye_pose``
     - 采集单个手眼站位并写入 ``poses.jsonl``
     - ``--index``\ 、``--out``\ 、``--host``\ 、``--ssh``
   * - ``viewpoint.calibration.auto_handeye_series``
     - 按站位计划自动走位并采集
     - ``--execute``\ 、``--speed``\ 、``--out``
   * - ``viewpoint.calibration.analyze_robot_poses``
     - 拟合关节符号、基座和工具变换
     - ``--poses``\ 、``--offsets``\ 、``--top``
   * - ``viewpoint.calibration.diagnose_handeye``
     - 比较法兰与棋盘运动的相对角度差
     - 读取 ``REPO/outputs/handeye_fk/poses.jsonl``
   * - ``viewpoint.robot.joint_step``
     - 单关节小步试运行
     - ``--joint``\ 、``--delta``\ 、``--execute``
   * - ``viewpoint.robot.closed_loop_check``
     - 目标点闭环到位检查
     - ``--execute``\ 、``--capture``
   * - ``viewpoint.robot.execute_sim_target``
     - 执行仿真目标附近的测试点
     - ``--dx``\ 、``--dz``\ 、``--execute``
   * - ``viewpoint.robot.probe_hardware``
     - 探测控制器与相机
     - ``--robot-host``\ 、``--camera-serial``\ 、``--output``
   * - ``viewpoint.perception.segment_real_models``
     - 处理真实采集图像
     - 参见模块帮助
   * - ``viewpoint.perception.measure_real_objects``
     - 测量真实烤盘上的模型
     - 读取 ``outputs/real_scene_models`` 与 ``outputs/real_scene_clean``
   * - ``viewpoint.perception.pi_grab_color``
     - 树莓派端抓图脚本
     - 由远程抓图命令调用
   * - ``viewpoint.simulation.make_camera_meshes``
     - 生成相机板网格
     - 写入当前目录的 ``assets``
   * - ``viewpoint.simulation.prepare_robot``
     - 转换机械臂模型网格
     - 需要 ``meshes`` 扩展
   * - ``viewpoint.simulation.make_real_board_config``
     - 生成真实烤盘场景配置
     - 需要已测量的 ``objects.json``
   * - ``viewpoint.simulation.audit_clearance``
     - 抽样检查路径间隙
     - 位置参数 ``config``\ 、``seed``\ 、``trials``
   * - ``viewpoint.acquisition.verify_results``
     - 复核一轮仿真输出
     - ``python -m viewpoint.acquisition.verify_results outputs/six``
   * - ``viewpoint.acquisition.real_capture_run``
     - 实机回放与抓图的旧入口
     - ``--views``\ 、``--execute``\ 、``--dry-run``

各模块的完整选项以 ``python -m <模块> --help`` 为准。涉及实机的模块会连接控制器、
相机或 SSH 远端，运行前应核对默认地址和输出目录。

环境与依赖提示
--------------

- 无显示器的 Linux 仿真可设置 ``MUJOCO_GL=egl``\ ；Tk 桌面仍需要图形显示和系统 Tk。
- RealSense 相关代码需要平台支持的 SDK；OpenCV 固定为 ``opencv-python-headless==4.14.0.94``\ 。
- 远程抓图使用系统 ``ssh`` 和 ``scp``\ ，默认超时 60 秒；SSH 目标、脚本路径和远端目录必须
  使用非空格的常规字符。
- 配置文件、单位与校验规则见 :doc:`config`；常见错误排查见 :doc:`troubleshooting`。
