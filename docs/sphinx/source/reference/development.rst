开发与验证
==========================

在仓库根目录安装开发依赖。界面从发行包读取 ``viewpoint.services`` 入口，修改入口后需要重新安装。Linux 的无显示器仿真测试可以使用 EGL，桌面窗口还需要系统提供 Tk 和图形显示环境。

.. code-block:: bash

   python -m pip install -e '.[dev,test,docs]'
   python .github/misc/gates.py selfcheck
   python .github/misc/gates.py lint
   python .github/misc/gates.py types
   python .github/misc/gates.py test
   python docs/build.py --clean
   python -m build

界面分工
--------

``viewpoint web`` 启动内置 HTTP 服务。页面与请求处理留在 ``gui/web``，渲染线程和回放状态由 ``service/simulation.py`` 管理。桌面仿真和工作站共用 Tk 控件，实机配置读写和采集流程分别位于 ``service/settings.py`` 和 ``service/capture.py``。核心规划与标定不依赖界面。

维护模板差异
----------------

``.github/project/scaffold.json`` 记录上游基线及每项差异的原因和移除条件。更新模板时逐项核对 ``.github/project/patches/viewpoint.patch``。离线环境可将 ``SCAFFOLD_SOURCE`` 指向对应版本的本地模板根目录，再运行 ``python .github/misc/gates.py scaffold``。

``test --prepare`` 生成测试与覆盖率报告，``test --verify-only`` 单独检查覆盖率下限。开发时可以分别执行，合并前应核对两项结果。文档的 HTML 输出位于 ``docs/sphinx/build/html``。清理时只重建 HTML 和 doctrees，保留同级的离线归档。
