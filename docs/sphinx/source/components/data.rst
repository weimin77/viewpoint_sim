数据格式与结果复核
==================

结果目录结构
------------

下图列出关键文件。网页任务的目录名以 ``web_`` 开头，命令行任务可用 ``--output`` 指定位置。
把报告交给同事时应连同视点子目录一起复制，报告会用相对路径读取图片。

.. code-block:: text

   outputs/six/
   ├── config.json             实际生效的完整配置
   ├── candidates.jsonl        所有尝试，每行一条 JSON
   ├── views.json              成功视点，按采集顺序排列
   ├── summary.json            分层统计与总体完成情况
   ├── height_comparison.json  固定 XY 的几何对照
   ├── report.html             可在浏览器中离线打开
   ├── h00_c0002/
   │   ├── metadata.json
   │   ├── overview.png
   │   ├── rgb.png
   │   ├── overlay.png
   │   ├── depth_mm.png
   │   ├── depth_z_m.npy
   │   ├── instance.png
   │   ├── food_mask.png
   │   └── crop_*.png         仅在成功裁剪时出现
   └── ...

``views.json`` 适合批量处理，单个文件夹中的 ``metadata.json`` 适合随图片传递。
复现实验时保留 ``config.json`` 及软件版本。相同种子有助于比较候选序列，运行耗时和浮点末位仍会受平台影响。

主要文件字段
~~~~~~~~~~~~

.. list-table::
   :header-rows: 1

   * - 文件
     - 内容
   * - ``config.json``
     - 展开并校验后的完整仿真配置，含解析出的 ``camera.mount_matrix_m`` 和
       ``camera.mount_source``\ 。
   * - ``candidates.jsonl``
     - 每行一次尝试。公共字段包括 ``id``\ 、``base_height_above_tray_m``\ 、
       ``height_above_tray_m``\ 、``z_jitter_m``\ 、``eye_B_m``\ 、``accepted`` 和 ``reason``\ 。
       失败尝试可能带 ``collision_detail``\ 、``capture_failures``\ 、``quality`` 或错误文本；
       执行阶段的失败记录还会包含 ``q_start_rad``\ 、``q_end_rad``\ 、``path_q_rad`` 和目标位姿。
   * - ``views.json``
     - 已接受视点的数组，结构同各视点 ``metadata.json``\ ，按接受顺序排列。
   * - ``summary.json``
     - ``schema_version``\ 、``engine``\ 、``robot_model``\ 、``created_utc``\ 、``seed``\ 、
       ``complete``\ 、``accepted_total``\ 、``heights``\ 、``minimum_axis_angle_deg``\ 、
       ``elapsed_seconds``\ 、``simulation_limits`` 和 ``view_ids_ranked_by_tray_ratio``\ 。
       每层 ``heights`` 行包含目标、尝试、接受数量、拒绝原因计数和通过率。
   * - ``height_comparison.json``
     - 对固定 XY 的 ``translate`` 与 ``relook`` 几何对照，每个高度一行，包含目标中心
       偏移像素、几何检查结果和 ``robot_checks_performed = false``\ 。
   * - ``report.html``
     - 自包含报告，读取内嵌的配置、汇总和视点数组；图片使用同目录相对路径。

单个视点 ``metadata.json``
~~~~~~~~~~~~~~~~~~~~~~~~~~

除上方汇总字段外，每个视点的 ``metadata.json`` 还记录：

- ``T_BC_target``\ 、``T_BC_actual``\ 、``T_BF_target``\ 、``T_BF_actual``\ 、``T_FC``\ ：
  目标/实际相机与法兰位姿，以及本次使用的安装矩阵；
- ``q_target_rad``\ 、``q_actual_rad``\ 、``path_q_rad``\ 、``ik``\ ：关节目标和路径；
- ``execution``\ ：执行模式、物理步数和最大关节速度；
- ``geometry``\ ：``food_uv``\ 、``tray_uv``\ 、``tray_ratio_raw``\ 、深度范围、倾角和边距；
- ``quality``\ ：每个食材的参考像素、可见像素、可见比例、有效深度比例、包围盒和标签名；
- ``crop_mode``\ 、``crop_bbox_xyxy``\ 、``crop_bbox_xywh``\ 、``K_crop``\ 、``tray_ratio_cropped``\ ；
  裁剪失败时增加 ``crop_error``\ ；
- ``label_definition`` 和 ``depth_definition``\ ：标签和深度数组的约定说明。

拒绝原因与统计速查
~~~~~~~~~~~~~~~~~~

常见拒绝原因包括几何检查的 ``food_out_of_rgb_fov``\ 、``food_out_of_depth_fov``\ 、
``depth_range``\ 、``tilt``\ 、``tray_behind_camera``\ 、``tray_ratio``\ 、``duplicate_axis``\ ，
以及流程阶段的 ``invalid_start``\ 、``ik_or_singularity``\ 、``path_not_found``\ 、
``arrived_*``\ 、``insufficient_food_pixels``\ 、``invalid_depth``\ 、``food_cut_by_image_border``\ 、
``occlusion``\ （仅在 ``visibility_mode`` 为 ``enforce`` 时）和 ``execution_failed``\ 。
``summary.json`` 的 ``complete`` 只在所有层都达到目标时为真；``accepted_total`` 是
实际保存的视点总数。查看 ``candidates.jsonl`` 时按 ``accepted`` 与 ``reason`` 聚合即可定位瓶颈。

深度与标签
----------

.. list-table::
   :header-rows: 1
   :widths: 27 29 44

   * - 文件
     - 形式
     - 用法
   * - ``rgb.png``
     - RGB 彩色图
     - 无辅助线，适合作为图像输入。``overview.png`` 是外部观察画面。
   * - ``depth_mm.png``
     - 单通道 16 位无符号整数，毫米
     - 光学 Z。背景和量程外像素为 0，统计前先排除。
   * - ``depth_z_m.npy``
     - float32 数组，米
     - 保留量程过滤前的几何深度。需要与 PNG 比较时，应只取有效像素。
   * - ``instance.png``
     - 单通道整数
     - 0 为背景，1 至 N 按 ``scene.foods`` 顺序编号。小整数直接显示时接近黑色。
   * - ``food_mask.png``
     - 单通道 8 位
     - 0 为背景、255 为食材。只区分前景，不保留不同物体的编号。
   * - ``overlay.png``
     - RGB 叠加图
     - 绿色为三维食材 ROI，黄色为烤盘，启用且成功裁剪时还有蓝框。

统计食材深度
------------

以下代码从首个有效视点出发，逐实例计算有效像素数量和深度中位数。数据根目录对应 :doc:`start` 的无窗口命令。

.. code-block:: python

   import json
   from pathlib import Path

   import numpy as np
   from PIL import Image

   root = Path("outputs/six")
   views = json.loads((root / "views.json").read_text(encoding="utf-8"))
   if not views:
       raise ValueError("本轮没有有效视点，请检查 candidates.jsonl")
   frame = root / views[0]["id"]
   depth = np.asarray(Image.open(frame / "depth_mm.png"))
   labels = np.asarray(Image.open(frame / "instance.png"))
   assert depth.shape == labels.shape
   for row in views[0]["quality"]:
       valid = (labels == row["instance_id"]) & (depth > 0)
       median = float(np.median(depth[valid])) if valid.any() else None
       print(row["name"], int(valid.sum()), median)

本次输出中，food_A、food_B、food_C 的有效像素数依次为 5 980、4 146、2 690，深度中位数依次为 288、251、284 mm。

光学 Z 沿镜头前方计量。若需要离光心的欧氏距离，先按内参反投影：
``X = (u - cx) * Z / fx``\ ，``Y = (v - cy) * Z / fy``\ ，再计算点 (X, Y, Z) 的模长。
用米构建点云时先把毫米读数除以 1000。

可见性与图像质量
----------------

对每个物体单独渲染参考轮廓，将场景中实际可见像素数除以该参考像素数，得到 ``visible_fraction``\ 。
第一张有效图中三个物体分别有 5 980、4 146、2 690 个可见像素。它们的有效深度比例均为 1。

* ``min_food_pixels = 100`` 和 ``min_food_bbox_side_px = 6`` 限制最小投影尺寸，任一不足会产生 ``insufficient_food_pixels``\ 。
* 食材可见像素中有效深度不足 98% 会产生 ``invalid_depth``\ 。轮廓碰到画幅边缘会产生 ``food_cut_by_image_border``\ 。
* 默认 ``visibility_mode = report`` 记录可见比例。改为 ``enforce`` 后才用 0.90 的阈值拒绝遮挡严重的候选。

裁剪与内参
----------

.. code-block:: bash

   viewpoint simulate --config src/viewpoint/configs/jitter_and_crop.json --headless --output outputs/crop

该样例使用 0.33 m 层高、0.008 m 抖动范围和 ``tray_roi`` 裁剪。系统先包住食材及烤盘的投影，
加上留边并限制在画幅内。若裁掉可见食材或边界非法，记录 ``crop_error``\ ，仍保留原图。

成功时按 ``crop_bbox_xyxy = [x0, y0, x1, y1]`` 取半开切片 ``image[y0:y1, x0:x1]``\ 。
裁剪不缩放图像，焦距保持不变，主点变成 ``(cx - x0, cy - y0)``\ 。优先读取记录中的 ``K_crop``\ 。
带 ``crop_`` 前缀的 RGB、毫米深度、实例图和前景掩膜共用这一矩形。比较跨视点的构图时应统一使用原图占比。

复核一轮采集
------------

.. code-block:: bash

   python -m viewpoint.acquisition.verify_results outputs/six

该命令读取配置、路径和图像，重建工位，检查关节路径、相机位姿链、标签与裁剪一致性。
本手册的六视点 Web 输出已通过复核。若任务中断导致汇总文件缺失，请先保留日志，再用新的输出目录复现。

``verify_results`` 的检查项
~~~~~~~~~~~~~~~~~~~~~~~~~~~

1. 汇总中的 ``engine`` 为 ``mujoco``\ 、``robot_model`` 为 ``myCobot Pro 630``\ ；
   ``views.json`` 数量等于 ``summary.json.accepted_total``\ 。
2. 每条 ``path_q_rad`` 在重建的工位中无碰撞；用 ``q_actual_rad`` 重新计算相机位姿，
   与 ``T_BC_actual`` 以及 ``T_BF_actual @ T_FC`` 一致（容差 1e-9）。
3. 实际与目标位置误差小于 IK 位置容差；高度抖动、目标高度和记录高度满足配置约束，
   且相机高度等于目标高度减去烤盘平面高度。
4. 目标位姿重新通过几何可行性检查；光轴与已比较视点的夹角不小于配置的最小角间距。
5. ``instance.png``\ 、``rgb.png``\ 、``depth_mm.png`` 尺寸一致，且 ``food_mask.png``
   与实例非零区域一致。
6. 裁剪相关：核对 ``crop_error`` 取值、裁剪模式、``crop_bbox_xyxy`` 和
   ``crop_*.png`` 是否存在，并逐像素比较裁剪图与原图切片。
7. 位置伺服模式下每条记录必须包含正的 ``execution.physics_steps``\ 。
