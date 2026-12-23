实机工作站
==========

``viewpoint workstation`` 打开 Tk 实机采集工作站，用来核对机器人、相机、手眼矩阵、
点云、烤盘与食材区域，并在确认后生成和执行拍摄点位。界面分为三栏：

- 左侧 **Settings**\ 、**Scene**\ 、**Plan & Capture** 三个步骤页；
- 右侧 **Robot**\ （关节反馈三维视图）、**Point Cloud**\ （点云视图）、**Camera**\ （抓图预览）；
- 顶部状态文本与 **Save settings** 按钮。

安装与启动
----------

工作站需要 Tk、图形显示、RealSense SDK、pymycobot、MuJoCo 与 OpenCV：

.. code-block:: bash

   python -m pip install -e '.[workstation]'
   viewpoint workstation

旧脚本入口 ``pro630-workstation`` 直接调用同一界面。
所有相对路径都从当前工作目录计算；切换启动目录会读取不同的 ``local/`` 配置。
建议在仓库根目录启动，并在首次连接前核对现场参数。

现场配置文件
------------

.. list-table::
   :header-rows: 1

   * - 文件
     - 内容
     - 缺失时行为
   * - ``local/robot_config.json``
     - 控制器 host、速度、欧拉角顺序、``T_base_B``\ 、``T_F_tcp`` 和到位容差、
       超时、轮询、稳定时间。字段结构见 ``src/viewpoint/configs/robot_config.example.json``\ 。
     - 沿用内置占位值；只有通过 ``--robot-config`` 指定了其他不存在的文件时抛出 ``FileNotFoundError``\ 。
   * - ``local/planning.local.json``
     - 工作站的规划配置：相机内参、深度范围、手眼矩阵 ``camera.T_FC``\ 、
       ROI、采样范围和层高。
     - 回退到包内 ``src/viewpoint/planning/config.json``\ 。
   * - ``local/workstation.local.json``
     - 窗口偏好：机器人配置路径、相机序列号、矩阵和点云单位、输出目录、
       采样层列表、采样覆盖项和点云变换。
     - 使用内置默认值。

点击 **Save settings** 时，工作站先把当前内参、深度范围、层高和采样选项写入
``local/planning.local.json``\ ，再保存机器人配置和界面偏好；保存前会调用规划配置校验，
非法值不会写入。界面中修改的现场设置只有保存后才会影响下一次启动。

设置页（Settings）
------------------

机器人
~~~~~~

输入 RoboFlow host、速度、欧拉角序列（默认 ``xyz``\ ）并点击 **Connect**\ 。
连接后：

- **Robot** 视图显示由关节反馈驱动的 Pro 630 模型，并周期性刷新。
- **Robot options** 编辑位置/旋转容差、移动超时、轮询间隔和稳定时间；
  **Import B to Base** 与 **Import flange/TCP** 可从 JSON、TXT 或 CSV 载入
  ``T_base_B``\ 、``T_F_tcp``\ ，矩阵平移单位为毫米。
- 断开连接后运动按钮会禁用，避免误下发命令。

相机
~~~~

- **RealSense serial number** 可留空，由 ``resolve_serial`` 在只连接一台设备时自动选择；
  连接多台或没有设备时会提示具体序列号。
- **Read camera** 打开一次 RealSense，读取 RGB 内参、畸变模型和深度范围，并把
  ``Rectification`` 处理后的内参写入界面。需要图形环境之外的 SDK 支持。
- **Camera options** 修改 RGB 内参和允许的深度范围（毫米）。
- **Import T_FC** 从 JSON、TXT 或 CSV 导入 4×4 手眼矩阵，右侧选择文件单位 ``mm`` 或 ``m``\ 。
  导入后会写入当前规划配置的 ``camera.T_FC``\ ，并移除旧的 ``T_FC_mm``\ 、深度范围和
  ``depth_range_m`` 兼容字段；格式错误会拒绝保存。

TCP 定位
~~~~~~~~

**Read TCP** 读取控制器 TCP 位姿；**Move to TCP** 会驱动实机移动到输入的
``X Y Z RX RY RZ``\ （毫米、度）。这两个按钮属于实机运动控制，确认工作空间安全后再使用。

场景页（Scene）
---------------

点云来源
~~~~~~~~

- **Import PCD / PLY**\ ：读取 PCD 或 PLY 点云，选择文件单位 ``mm`` 或 ``m``\ 。
  默认按工位 B 坐标使用；如果点云在相机坐标系，需要先通过 **Set cloud transform**
  载入 ``T_B_cloud``\ （4×4 矩阵），或点击 **Clear transform** 清除。
- **Capture workcell**\ ：通过 RealSense 实时采集一帧彩色点云。采集前会检查规划配置中
  是否存在 ``camera.T_FC``\ ，读取法兰位姿并在采集前后做静止校验；机器人移动超过
  1 mm 或 0.3° 会拒绝该帧。
- **Save point cloud**\ ：把当前点云导出为 ``.ply``\ ；先写临时文件再替换目标，
  路径后缀不是 ``.ply`` 会被拒绝。
- **Preview point cloud**\ ：打开一个可旋转、平移、缩放的预览窗口，可连续刷新帧。

区域选择
~~~~~~~~

**Food box** 和 **Tray box** 在点云视图中绘制两个区域，支持拖拽角点缩放和平移。
视图提供 **Top XY**\ 、**Side XZ**\ 、**3D view**\ 、**Fit view** 等切换。
**Pick tray Z** 或直接输入 **Tray surface Z in workcell B (mm)** 设置烤盘表面高度。
烤盘四角会按极角排序并校验是否为凸四边形；点云高度或坐标不足时会在状态栏报错。
点击 **Preview point cloud** 或修改区域后，界面会重新计算食材包围盒、烤盘投影和高度范围。

规划与采集页（Plan & Capture）
------------------------------

**Sampling layers** 列出相机光心相对烤盘平面的高度（毫米）和每层目标照片数：

- **Add layer** / **Remove last** 增删层；层高必须为正且互不相同。
- **Sampling options** 编辑 X/Y 范围、最大尝试次数、最大倾角和最小光轴夹角等。
  留空字段使用点云烤盘范围和规划配置默认值。
- **New output directory** 指定本轮采集目录，不能覆盖已有非空目录。
- **Generate poses** 调用 ``make_plan``\ ，把当前 ROI、烤盘平面、采样范围和层高写入
  临时规划配置，生成运动点列表并显示在下方列表。
- **Run capture** 在机器人已连接且已生成点位时可用，逐点执行并采集；**Stop** 请求取消。
  执行期间运动按钮会被禁用，失败会停止并显示错误。

检查顺序
--------

1. 先读相机、导入手眼矩阵，确认内参和深度范围。
2. 采集或导入点云，核对单位与坐标系，选中食材区域和烤盘四角。
3. 设置层高，生成点位，在点云视图里逐个检查目标位置。
4. 核对机器人配置、关节映射、工具与基座变换后再连接和运行。
5. 运行前确认急停可用、工作空间清空；仿真通过不等同于实机路径安全。

与命令行的关系
--------------

工作站使用与仿真、规划相同的配置校验和点云/手眼模块，但界面不会自动运行
``viewpoint calibrate`` 或映射拟合工具；这些工具需要按 :doc:`calibration` 单独执行，
再把结果导入工作站。工作站保存的 ``local/planning.local.json`` 也会被
``viewpoint robot`` 和 ``viewpoint capture`` 等命令读取，修改前建议保留备份。
