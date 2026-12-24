分割算法
========

分割模块面向原始、已对齐的 D405 RGB-D 图像对：先从深度图拟合支撑平面并分离高于平面的
物体，再把深度实例投影到彩色图，最后在彩色图上细化边界。它不依赖 MuJoCo，
输入是两张数组或已保存的图像文件。

命令行与数组调用
----------------

.. code-block:: bash

   viewpoint segment tests/perception/D405 --output outputs/d405_masks

也可以用 ``python -m viewpoint.perception.food_mask`` 调用模块主函数。参数：

- ``folder``\ ：图像目录。自动寻找 ``depth.png`` 或 ``depth_z16.png`` 与 ``rgb.png``\ ，
  或 ``depth_<后缀>.png`` 与 ``rgb_<后缀>.png``\ ；发现多组配对会要求用 ``--depth``
  和 ``--rgb`` 明确指定，缺少配对会报 ``FileNotFoundError``\ 。
- ``--depth`` 与 ``--rgb``\ ：同时指定原始深度图和彩色图，只给其中一个会报错。
- ``--output``\ ：输出目录，默认 ``outputs/d405_masks``\ 。
- ``--config``\ ：分割配置文件，默认随包的 ``perception/config.json``\ 。
- ``--height-mm`` 与 ``--min-area-mm2``\ ：覆盖配置中的高度阈值和最小投影面积。

数组接口：

.. code-block:: python

   from pathlib import Path
   import cv2
   from viewpoint.perception.food_mask import find_pair, segment_food

   depth_file, color_file = find_pair(Path("tests/perception/D405"))
   depth = cv2.imread(str(depth_file), cv2.IMREAD_UNCHANGED)
   rgb = cv2.imread(str(color_file), cv2.IMREAD_COLOR)
   result = segment_food(depth, rgb, color_order="BGR")
   print(result.depth_labels.max(), result.refined_mask.shape)

``segment_food`` 要求深度为二维 ``uint16``\ ，彩色为三通道 ``uint8``\ ，且形状与配置中的
深度、彩色内参一致；``color_order`` 只能是 ``"RGB"`` 或 ``"BGR"``\ 。深度输入必须保留
原始 16 位值，不要把仿真输出的毫米 PNG 直接当作原始深度送入；两种文件的
``depth_scale_m`` 含义不同。

处理流程
--------

1. 参数与平面拟合
~~~~~~~~~~~~~~~~~

``load_config`` 检查 ``depth_range_mm`` 满足 ``0 < lo < hi`` 且 ``depth_scale_m > 0``\ ，
并校验可选的 ``roi_xyxy``\ 是四个像素坐标。
``segment_depth`` 再检查：

- ``height_mm``\ 、``height_low_mm`` 和 ``min_area_mm2`` 必须为正，``height_low_mm``
  大于 ``height_mm``\ 时按 ``height_mm``\ 处理；
- ``grow_max_px`` 不能为负；
- 深度图必须是形状匹配的 ``uint16`` 数组；
- 深度流 ``coeffs`` 必须全为零，当前只支持已校正深度；
- ``roi_xyxy``\ （参数或配置）必须是图像范围内的整数矩形。

有效像素定义为非 65535 且深度落在 ``depth_range_mm``\ 内。程序取图像中央区域
（水平方向中央三分之一、垂直方向中央 45% 范围）的有效点做支撑平面拟合。
``fit_plane`` 使用固定随机种子采样，要求：

- 有效深度点不少于 100 个，否则报“有效深度点不足”；
- 平面法向量的 Z 分量绝对值大于 0.6，即平面需要朝向相机；找不到时报“未找到朝向相机的支撑平面”；
- 每轮精化后内点数量不少于总点数的 20%，否则报“平面内点不足”。

拟合输出单位法向量和正偏移，``height = offset - xyz @ normal``\ ，再保留高度不小于
``height_mm`` 的像素。因此背景平面被减去，凸起物保留下来。

2. 连通域与面积筛选
~~~~~~~~~~~~~~~~~~~

强种子和低阈值候选都先经过 9×9 椭圆结构元的开运算去噪，再做 8 邻域连通域分析。
ROI 外的候选像素在连通域筛选前被清除。每个像素按
``z^2 / (fx * fy)`` 估计平行于像面的投影面积（深度和焦距单位一致，结果为 mm²），
面积达到 ``min_area_mm2`` 后，继续检查贴近原图边界的细长区域。最小外接矩形长宽比
大于 3 且接触画框的像素数达到长边的 20% 时，视为托盘边缘并剔除。此规则也可能
滤掉贴着画框摆放的长条食材。保留区域按顺序重新编号为 1..N。
返回的实例图为 ``int32`` 或兼容数组，0 表示背景。

3. 投影到彩色图
~~~~~~~~~~~~~~~

``project_labels`` 对有效深度范围内的三维点调用 ``color_pixels``\ ：

- 用 ``depth_to_color`` 的旋转和平移把深度坐标点变换到彩色相机系；配置中的旋转按
  SDK 的列优先约定使用，平移单位为米，使用时乘以 1000 转为毫米；
- 得到 ``u = fx * X/Z + cx``\ 、``v = fy * Y/Z + cy``\ ；
- 彩色畸变系数非零时，只允许模型名后缀为 ``inverse_brown_conrady``\ ，并使用 5 个系数
  做逆 Brown-Conrady 投影；其他模型会报“不支持该彩色相机畸变模型”。

投影按最近表面优先：先按 Z 排序，同一彩色像素只保留最近的实例编号。由于正向投影
可能跳过个别像素，程序对缺失像素做 3×3 闭运算填补，但不会覆盖已观测到的背景。

4. 彩色图细化
~~~~~~~~~~~~~

细化保留全部深度投影标签。普通边缘最多搜索 20 像素，长宽比至少为 1.6 的实例
沿长轴两端扩大搜索，距离上限取长边的 52% 和 ``refine_band_px`` （默认 160）中的较小值。
设为 20 可限制扩展，设为 0 可直接返回投影标签。

- 使用红蓝差、归一化绿蓝差和绿色通道构造特征。深度内部为确定前景，边缘为可能前景。
  两端平滑且偏暖的像素也参与可能前景的初始化。其他实例的投影不参与扩展。
- GrabCut 后利用局部亮度变化与前景背景色差限制远处扩展，减少反光和纸张干扰。
  对候选区域先腐蚀，再保留与原始投影重叠达到原投影面积 5% 的部分，最后膨胀恢复边缘。
- 多个实例争用同一背景像素时，优先分配给最近的投影区域。
  细化只补充彩色图标签，无法恢复缺失的真实深度。颜色相近、强反光时仍可能误分。

输出文件
--------

``run`` 会创建输出目录并写出三组实例标签和掩膜：

.. code-block:: text

   outputs/d405_masks/
   ├── depth_labels.png      深度图坐标系下的实例编号
   ├── depth_mask.png        深度前景掩膜（0/255）
   ├── rgb_labels.png        投影到彩色图的实例编号
   ├── rgb_mask.png          RGB 前景掩膜
   ├── rgb_cutout.png        RGB + 掩膜组成的四通道图像
   ├── rgb_overlay.png       带轮廓和着色的叠加图
   ├── refined_labels.png    颜色细化后的实例编号
   ├── refined_mask.png      细化后前景掩膜
   ├── refined_cutout.png    RGB + 细化掩膜
   └── refined_overlay.png   细化后的叠加图

写文件失败会抛出 ``OSError``\ 。深度实例编号和 RGB/细化实例编号来自图像处理顺序，
与仿真场景中 ``scene.foods`` 的编号不保证一致。

常见失败与限制
--------------

- **有效点太少**\ ：深度图无效像素过多、ROI 或深度范围设置错误、支撑平面不在中央区域。
- **找不到朝向相机的平面**\ ：拍摄角度过大或平面被遮挡，使中央区域有效平面占比不足；
  算法要求平面法向与相机光轴足够接近。
- **内点不足**\ ：平面被其他物体大面积遮挡、深度噪声过大或深度范围裁掉了支撑平面。
- **彩色投影失败**\ ：彩色畸变模型不是 ``inverse_brown_conrady``\ ，或彩色与深度分辨率/对齐关系错误。
- **深度比例错误**\ ：把仿真毫米 PNG 或不同量程的原始深度直接输入，会得到错误高度和面积；
  先用 ``depth_scale_m`` 与 ``depth_range_mm`` 核对。
- **倾斜与遮挡**\ ：算法依赖单一主导支撑平面；物体互相遮挡、透明或紧贴平面时可能漏检或粘连，
  这只是二维投影分割，不是完整的三维场景重建。
- **性能**\ ：GrabCut 按实例在局部窗口运行，图像很大或实例很多时会明显变慢。

实现位置为 ``src/viewpoint/perception/food_mask.py``\ ，默认参数为
``src/viewpoint/perception/config.json``\ ；相关测试覆盖了平面拟合、投影遮挡、细化、
输入校验和样例运行。
