安装与第一次采集
======================

准备运行环境
-------------

从含有 ``pyproject.toml`` 的仓库根目录开始。项目要求 Python 3.11 至 3.13，本手册的运行结果使用 Linux、Python 3.12 和 MuJoCo 3.3.7。
在旧仓库中切换分支后，建议重新创建虚拟环境。旧版的可编辑安装可能仍指向三个独立的包。

.. code-block:: bash
   :caption: Linux 或 WSL

   python3.12 -m venv .venv
   source .venv/bin/activate
   python -m pip install -e '.[sim,vision]'
   python -m viewpoint --version
   viewpoint check

.. code-block:: powershell
   :caption: Windows PowerShell

   py -3.12 -m venv .venv
   .\.venv\Scripts\python.exe -m pip install -e ".[sim,vision]"
   .\.venv\Scripts\python.exe -m viewpoint check

``viewpoint`` 与 ``python -m viewpoint`` 使用同一入口。安装多个 Python 时，优先用虚拟环境内的解释器执行后者。
只运行采集仿真可省去 ``vision``。桌面窗口需要 Tk 与可用显示器，浏览器模式由服务端负责渲染。

读懂初始检查
-------------

``viewpoint check`` 载入 URDF、相机安装矩阵与工位几何。核对输出中的 ``engine`` 为 ``mujoco``、
``robot`` 为 ``myCobot Pro 630``、``joints`` 含六个关节。默认场景的 ``home_collision`` 应为 ``null``。
该字段只描述初始姿态。起点没有碰撞，后续路径仍可能被拒绝。

.. code-block:: bash

   viewpoint frames
   viewpoint frames --json
   viewpoint export-model --output models/default_scene.xml

第一条命令便于人读，第二条适合保存矩阵用于对比。最后一条生成 MuJoCo 场景文件，网格仍通过路径引用。
把 XML 拷贝到其他机器时要一起带上引用的 OBJ，或在目标机器重新导出。

复用六视点配置
---------------

:download:`下载 demo.json <../demo.json>`。如果已经检出仓库，可直接使用下方命令。
从网页下载的用户请把命令中的配置路径改为实际下载位置。

.. literalinclude:: ../demo.json
   :language: json
   :caption: docs/sphinx/source/demo.json

``extends`` 会先读取包内 ``configs/default.json``。字典逐层合并，数组整项替换。
这里保留相机、工位、碰撞模型和随机种子，只指定三层高度以及每层的目标数量。
高度按相机光心到烤盘平面的竖直距离定义。三个高度乘以两个目标，得到六张期望图像。

.. code-block:: bash
   :caption: 在浏览器中采集

   viewpoint web --config docs/sphinx/source/demo.json --speed 5

.. code-block:: bash
   :caption: 无窗口运行，输出到指定目录

   MUJOCO_GL=egl viewpoint simulate --headless --config docs/sphinx/source/demo.json --output outputs/six
   python -m viewpoint.acquisition.verify_results outputs/six
   viewpoint replay --headless --result outputs/six

第二组命令适用于有 EGL 支持的 Linux。它与浏览器是两种独立的启动方式，不需要同时运行。
在 Windows 上直接执行 ``viewpoint simulate`` 及后续参数。再次运行时使用新的输出目录，避免混入之前的结果。

判断是否完成
-------------

先查 ``summary.json`` 中的 ``complete`` 和 ``accepted_total``，再逐层看 ``heights``。
如果只得到五个视点，应找出未达标的那一层，按 :doc:`planning` 检查拒绝原因。
命令行仿真在未达标时返回退出码 2，仍可能留下可用的图像和报告。可用 :doc:`data` 中的脚本单独读取。

本地构建手册
-------------

.. code-block:: bash

   python -m pip install -e '.[docs]'
   python docs/build.py

打开 ``docs/sphinx/build/html/index.html``。构建时从项目配置读取版本号，图片和动图已随源码保存。
构建无需启动 MuJoCo 或接入硬件。脚本将 Sphinx 警告视为错误，便于及时发现失效链接或缺图。
