公开接口与兼容性
==========================

包根目录按需加载以下接口。只导入 ``viewpoint`` 时不会启动界面、连接机械臂或打开相机。

* ``viewpoint.__version__`` 读取已安装发行包的版本。未安装时可能返回 ``0.0.0+unknown``。
* ``viewpoint.ViewpointPlanner(config)`` 接收已解析的规划配置。用 ``iter_candidates(height_index)`` 枚举指定高度的候选位姿，检查每个候选的 ``precheck`` 后再选择运动点。
* ``viewpoint.get_motion_points()`` 使用默认配置返回运动点列表。每个点包含候选编号、层号和目标位姿。调用本身不会下发运动指令。
* ``viewpoint.compose_camera_mount(camera, robot=None)`` 组合工具和手眼变换。手眼矩阵来自 ``camera["hand_eye"]["T_tcp_camera_mm"]``。返回以米为平移单位的安装矩阵和可序列化的校验报告。

安装基础包后，可以先检查默认点位。

.. code-block:: python

   import viewpoint

   points = viewpoint.get_motion_points()
   print(viewpoint.__version__, len(points))
   for point in points[:3]:
       print(point.id, point.height_index, point.pose)

接口签名与实现位置记录在 ``.github/misc/contracts/public_api.json``。修改接口时同步更新示例、契约和兼容性测试，并用 ``python .github/misc/gates.py api --emit-checklist`` 生成清单。
