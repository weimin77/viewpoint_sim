Viewpoint 视点规划与仿真采集
============================

myCobot Pro 630 的相机装在腕部。怎样从多个方向拍全食材，同时让机械臂能到达每个拍摄点？
本手册以一次 **三层、六视点** 的 MuJoCo 仿真为例，从浏览器中的关节运动追踪到每个视点的彩色图、深度图和实例标签。

.. figure:: media/capture.gif
   :width: 92%
   :alt: 浏览器中六轴机械臂沿规划路径移动，中央面板显示法兰位置、关节角和到位后的相机画面

   Web GUI 仿真采集实录。左边是工位观察视角，右边是界面中央的状态面板。录屏经过抽帧，运动速度请以仿真数据为准。

快速开始
--------

在仓库根目录、已激活的 Python 3.12 虚拟环境中执行以下命令。仅仿真无需连接机械臂、树莓派或深度相机。

.. code-block:: bash

   python -m pip install -e '.[sim]'
   viewpoint check
   viewpoint web --config docs/sphinx/source/demo.json --speed 5

打开 http://127.0.0.1:8765/ ，等待左下角出现 ``Ready``\ ，再点 **运行仿真采集**\ 。
完成后，点 **回放轨迹** 重看运动，或从结果目录打开 ``report.html``\ 。
没有图形桌面时可以直接执行 :doc:`components/start` 中的无窗口命令。

按任务阅读
----------

* **第一次看界面**　跟着 :doc:`components/web` 切换视角，分清外部观察相机与腕部相机。
* **查命令和参数**　见 :doc:`components/cli`，包括各子命令默认值、模块工具和退出码。
* **验收数据**　参照 :doc:`export` 比较不同高度的仿真图像与指标，再用 :doc:`components/data` 复核每一帧。
* **调整算法**　先核对 :doc:`components/frames` 中的单位和 :doc:`components/config` 中的字段，再用 :doc:`components/planning` 中的拒绝原因定位约束。
* **复用模块**　见 :doc:`components/api` 中的 Python 接口和 :doc:`components/segmentation` 中的 D405 算法。
* **接实机**　按 :doc:`components/calibration` 标定，再用 :doc:`components/workstation` 与 :doc:`components/real_robot` 核对现场流程和安全边界。

.. toctree::
   :numbered:
   :maxdepth: 2
   :caption: 操作与原理

   components/start
   components/web
   components/cli
   export
   components/frames
   components/config
   components/planning
   components/calibration
   components/data
   components/segmentation
   components/api
   components/workstation
   components/real_robot
   reference/api
   reference/development
   components/troubleshooting
   components/limitations

版本与许可
----------

当前构建版本为 |release|。业务代码许可见仓库的 ``docs/licenses/LICENSE-MIT``\ ，脚手架模板部分见 ``LICENSE`` 与 ``NOTICE``\ 。模型与字体保留各自的许可文件。
