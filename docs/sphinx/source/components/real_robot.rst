实机采集与安全边界
==================

项目包含仿真、离线规划和实机执行三条路径。仿真结果只能验证几何、逆解、碰撞和路径检查，
不能证明真实机械臂、相机和工位的安全性。所有会驱动电机的入口都需要显式确认，
但它们并不是急停或安全联锁的替代品。

实机入口一览
------------

.. list-table::
   :header-rows: 1

   * - 入口
     - 用途
     - 是否会驱动实机
   * - ``viewpoint robot``
     - 预览或执行规划点位，可选 RealSense 采集
     - 仅加 ``--execute`` 时驱动
   * - ``viewpoint capture``
     - 把已完成仿真的关节序列在实机回放并抓图
     - 仅加 ``--execute`` 时驱动
   * - ``viewpoint web --robot-host``
     - Web 右侧只读遥测与实时模型
     - 不驱动
   * - ``viewpoint web --pi-ssh``
     - Web“实机采图”按需抓一帧
     - 不驱动，但会操作远端相机
   * - ``viewpoint web --robot-host --pi-ssh``
     - 同时启用“实机数采”：规划一点、执行一点、抓一帧
     - 点击后驱动
   * - ``viewpoint workstation``
     - 连接、读取 TCP、移动 TCP、采集和批量运行
     - 点击运动按钮后驱动
   * - ``viewpoint.robot.*`` 模块工具
     - 关节小步、闭环检查、目标测试和硬件探测
     - 仅加 ``--execute`` 时驱动

硬件与通信前提
--------------

- 控制器通过 RoboFlow TCP 服务通信，默认端口 5001。``viewpoint robot`` 使用
  pymycobot 的 ``ElephantRobot`` 客户端；其他工具和 Web 遥测使用内置的
  ``RoboFlowTelemetry``\ ，只建立一个长连接并复用同一 socket。
- 相机通过 RealSense SDK 读取；树莓派抓图使用系统 ``ssh`` 和 ``scp`` 调用远程
  ``pi_grab_color.py``\ ，默认超时 60 秒。
- 远程用户名、脚本路径和远端输出目录会做字符校验，只接受

  .. code-block:: text

     SSH: [a-zA-Z0-9_][a-zA-Z0-9_.@-]*
     路径: (?:~\/)?[a-zA-Z0-9_./][a-zA-Z0-9_./-]*

  不接受空格或 shell 元字符。同一台机器人只运行一个轮询服务，每个服务会占用一个连接。

控制器配置
----------

``--robot-config`` 指向的 JSON 包含 ``Settings`` 字段：

.. list-table::
   :header-rows: 1

   * - 字段
     - 默认值
     - 含义与校验
   * - ``host``
     - 必填
     - RoboFlow 主机地址，不能为空字符串。
   * - ``speed``
     - 必填
     - Cartesian 速度，1 至 2000 的整数。
   * - ``axes``
     - 必填
     - 控制器欧拉角顺序，例如 ``xyz``\ ；必须可被姿态转换器解析。
   * - ``T_base_B``
     - 单位阵
     - 控制器基座到工位 B 的变换，文件平移单位为毫米，运行时转米。
   * - ``T_F_tcp``
     - 单位阵
     - 法兰到控制器 TCP 的变换，文件平移单位为毫米，运行时转米。
   * - ``position_tolerance_mm``
     - 2.0
     - 到位位置容差，必须为正有限数。
   * - ``rotation_tolerance_deg``
     - 0.5
     - 到位旋转容差，必须为正有限数。
   * - ``timeout_s``
     - 30.0
     - 移动超时；轮询间隔和稳定时间必须小于该值。
   * - ``poll_interval_s``
     - 0.2
     - 轮询周期。
   * - ``settle_s``
     - 0.4
     - 到位后需连续保持的时间。

示例结构见 ``src/viewpoint/configs/robot_config.example.json``\ 。
现场文件保存在当前工作目录的 ``local/robot_config.json``\ 。

``viewpoint robot``\ ：预览与执行
---------------------------------

不加 ``--execute`` 时只读取规划点位并打印：

- 指定 ``--point ID`` 时按给定顺序输出，缺少点位或重复 ID 会报错；
- 指定 ``--all`` 时按规划顺序输出全部点位；
- 同时给出 ``--point`` 和 ``--all``\ 、没有 ``--robot-config`` 或没有选择点位都会在参数解析阶段报错。

加 ``--execute`` 后：

1. 通过 ``connect_robot`` 启动 pymycobot 客户端并调用 ``start_client``\ ；连接失败直接退出。
2. 对每个点位，先检查 ``state_check`` 为真、``check_running`` 为假，再读取当前 TCP。
3. 计算控制器 TCP 目标并以 ``set_coords(...)`` 发送，要求回复 ``[ok]`` 或 ``ok``\ 。
4. 在超时前轮询：机器人静止且 TCP 位置/旋转进入容差并保持 ``settle_s`` 后，
   调用 ``wait_command_done()`` 并再次读取 TCP 确认。
5. 任何异常都会尝试发送 ``task_stop()``\ ；若停止命令失败，会把原因附在异常说明中再抛出。
6. 可选 ``--camera-serial`` 与 ``--capture-output`` 必须成对出现。每个点位到位后调用
   RealSense 采集，写入 ``rgb.png``\ 、``depth_z16.png``\ 、``depth_aligned_z16.png`` 和
   ``metadata.json``\ ，输出目录必须不存在。

``viewpoint capture``\ ：回放仿真视点
-------------------------------------

该命令读取已完成仿真目录中的 ``views.json``\ ：

1. 使用当前仿真配置的 ``robot.joint_mapping`` 把模型关节角转换为控制器关节角：
   ``q_ctrl = (q_model_deg - offsets_deg) / signs``\ 。
2. 对每个视点打印关节余量和相邻视点间的最大步长。
3. 只有指定 ``--execute`` 且未加 ``--dry-run`` 时连接控制器；默认和 ``--dry-run``
   都不会发送运动命令。
4. 通过 ``command_station`` 移动：要求机器人使能且静止，检查关节限位余量，
   发送 ``task_stop`` 和 ``set_angles``\ ，轮询静止与误差，在保持时间达到后再做一次
   角度和运行状态确认，最后读取 TCP 并返回到位记录。
5. 每个站位通过 SSH 抓取 D405 图像，结果写入输出目录的 ``run.json``\ 。
6. 成功结束后返回初始关节姿态；失败时发送 ``task_stop`` 并返回 1。

``--speed`` 必须不小于 100，避免过慢导致命令堆积；``--timeout``\ 、``--settle-deg``\ 、
``--margin-deg`` 和 ``--limit`` 可控制超时、到位误差、关节余量和视点数量。
输出目录默认是 ``outputs/real_run_<时间戳>``\ 。

遥测与只读模型
--------------

``RoboFlowTelemetry`` 读取四类命令：``state_check``\ 、``check_running``\ 、
``get_angles`` 和 ``get_coords``\ 。它支持逗号分隔的主机候选列表，依次尝试连接，
复用最近一次成功的连接；读取失败、协议异常、JSON 解析失败或反馈数值非法时会关闭
socket，下一次读取再重连。

- 校验要求返回的 ``enabled`` 和 ``moving`` 为整数 0/1，六个关节和 TCP 值都是有限数；
  关节角绝对值不能超过 360°。
- 机器人处于禁用状态时抛出 ``RobotDisabledError``\ ，不会把不可靠的反馈当作有效姿态。
- ``command()`` 与读取共用同一把锁，要求回复以 ``[ok]`` 结束，遇到 ``[error]`` 或
  ``[fail]`` 抛出协议错误，避免命令回复被轮询读取抢走。
- ``LiveTwin`` 在后台线程中按固定周期读取反馈并渲染模型。连续失败时按指数退避重试，
  上限默认 30 秒；超过 ``stale_after``\ （默认 3 秒）没有新反馈时状态显示为 ``stale``\ 。
  没有配置主机时状态为 ``offline``\ 。它不发送运动指令。

Web 服务中的实机功能
~~~~~~~~~~~~~~~~~~~~

- 只提供 ``--robot-host``\ ：启用只读遥测，Web 右侧显示实时模型和关节/TCP 读数。
- 只提供 ``--pi-ssh``\ ：启用按需单帧抓图，不连接机器人。
- 两者同时提供：额外启用逐点实机数采。服务会创建 ``RealRunner``\ ，
  每规划并接受一个视点就驱动机械臂到位、等待握手并抓图，任一步失败都会尝试
  ``task_stop`` 并停止任务。

每个轮询服务只应有一个实例；Web 页面默认监听回环地址，暴露到局域网会失去这层保护。

安全清单
--------

- 先核对 ``robot.joint_mapping``\ 、``robot.tool``\ 、``robot.base`` 和 ``camera.T_FC``\ ；
  配置中的 ``verified`` 标记只代表对应子项，不代表整套标定。
- 检查控制器速度、关节余量、工作空间障碍物和线缆，确认急停可用并有人员在旁。
- 先用 ``--dry-run`` 或 ``viewpoint robot`` 预览目标，再执行。
- 不要把仿真中的碰撞结果当作真实场景避障证据；模型不包含全部现场物体，
  碰撞检查也是离散采样。
- 远程抓图和实机运动都可能超时；失败后先确认机械臂状态和 ``task_stop`` 结果，
  再决定是否重试。
