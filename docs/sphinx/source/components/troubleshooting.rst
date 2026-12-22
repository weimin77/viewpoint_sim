常见问题与复现检查
====================

浏览器与渲染
-------------

**命令能运行，但页面没有机械臂。**

先看服务终端是否显示监听地址。在启动服务的同一台机器访问 http://127.0.0.1:8765/api/state ，
检查 ``status`` 是否为 ``Ready`` 或包含具体错误。若端口已占用，改用 ``viewpoint web --port 8766`` 并更新浏览器地址。
页面的右侧仅在收到实机反馈时才显示模型，纯仿真只要求左侧有图像。

**在 WSL、容器或远程主机上出现 GLFW 或 X11 报错。**

在启动 Python 之前选择 EGL。先运行一次带实际渲染的采集，``check`` 单独成功不保证图像后端能创建上下文。

.. code-block:: bash

   export MUJOCO_GL=egl
   viewpoint web --config docs/sphinx/source/demo.json

如果 EGL 初始化失败，检查主机图形驱动与容器中的 EGL 库、设备可见性。
Tk 桌面窗口仍需要显示服务。服务器上的浏览器模式可以通过 SSH 本地端口转发访问，保留服务的回环监听。

**界面能开，但按钮返回错误。**

刷新页面获取当前服务的请求令牌。后台一次只执行一个任务，当前任务未结束时不能再开始一轮。
若服务已重启，旧结果不会自动载入，使用 ``viewpoint replay --result 结果目录`` 指定已完成的任务。

采集数量与结果文件
-------------------

**没有达到目标数量，如何定位问题？**

先统计所有尝试，随后按高度和失败原因检查。以下代码把未接受的候选按层归类。

.. code-block:: python

   import json
   from collections import Counter
   from pathlib import Path

   log = Path("outputs/six/candidates.jsonl")
   counts = Counter()
   for line in log.read_text(encoding="utf-8").splitlines():
       row = json.loads(line)
       if not row["accepted"]:
           counts[row["base_height_above_tray_m"], row["reason"]] += 1
   print(counts)

本例第一层出现两次 ``ik_or_singularity``。若主要是视场不足，先核对 ROI 和相机标定。
若主要是 ``duplicate_axis``，核对方向间距和期望数量。若主要是 ``path_not_found``，
检查当前起点、目标及工位模型。增加尝试次数之前先查清是哪一类问题。

**深度图或实例图看上去接近黑色。**

用保留位深的方式读取，再查看数据类型、最大值和非零像素数。毫米级读数在 16 位显示范围中只占很小一段，
实例图的编号也可能只有 0 至 3。需要检查轮廓时先看 ``food_mask.png``。具体读法见 :doc:`data`。

**报告有文字，图片无法打开。**

确认 ``report.html`` 与各视点目录处于同一层。若传输时只复制了 HTML，请补齐视点子目录。
若只有 ``config.json`` 和少量日志，先检查任务是否被停止或异常中断。

确认使用了正确的包
-------------------

.. code-block:: bash

   python -c "import sys, viewpoint; print(sys.executable, viewpoint.__file__, viewpoint.__version__)"
   python -m viewpoint --help
   python -m viewpoint check

可编辑安装应指向当前检出的 ``src/viewpoint``。若路径落在另一份仓库，请在本项目根目录重新执行安装。
为便于复现问题，记录项目版本、Python 版本、图形后端、完整命令、配置与失败候选编号。
共享日志前先去除现场设备地址、账号等信息。

维护文档
---------

源文件在 ``docs/sphinx/source``，首页为 ``index.rst``，实验页为 ``export.rst``，各专题位于 ``components/``。
图片使用相对路径引用，示例配置通过 ``literalinclude`` 插入。更新实验时应同步替换动图、静态图和表格，
再执行 ``python docs/build.py``，并在浏览器中检查图片、目录跳转和配置下载。
