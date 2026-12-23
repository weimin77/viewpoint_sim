开发与验证
==========

在仓库根目录安装开发依赖。界面从发行包读取入口：服务模块通过
``viewpoint.services`` 组（``simulation``\ 、``workstation``\ ）加载，桌面和 Web 命令通过
``console_scripts`` 组（``viewpoint-desktop``\ 、``viewpoint-web``\ ）加载。修改
``pyproject.toml`` 的入口或提供者后需要重新安装可编辑包。Linux 的无显示器仿真测试
可以使用 EGL，桌面窗口还需要系统提供 Tk 和图形显示环境。

.. code-block:: bash

   python -m pip install -e '.[dev,test,docs]'
   python .github/misc/gates.py selfcheck
   python .github/misc/gates.py lint
   python .github/misc/gates.py format
   python .github/misc/gates.py types
   python .github/misc/gates.py test
   python .github/misc/gates.py docs-contract
   python .github/misc/gates.py api
   python .github/misc/gates.py scaffold
   python docs/build.py --clean
   python -m build

门禁说明
--------

.. list-table::
   :header-rows: 1

   * - 命令
     - 检查内容
   * - ``selfcheck``
     - 模板自洽性、内置自测和项目自身配置。
   * - ``lint``\ 、``format``
     - Ruff 静态检查和格式检查；格式问题可用 ``gates.py format --fix``\ 。
   * - ``types``
     - 对 ``src/viewpoint`` 运行 mypy strict，使用项目 typings 和第三方类型桩。
   * - ``test --prepare``
     - 运行 pytest 并写入覆盖率 JSON/XML/HTML 报告，不执行下限判定。
   * - ``test --verify-only``
     - 只读取已有覆盖率报告并检查 ``[tool.pyseed.coverage] all = 90.0``\ 。
   * - ``test``
     - 合并执行测试和覆盖率下限检查。
   * - ``docs-contract``\ 、``api``
     - 检查文档构建入口、图片资源和公开 API 契约是否与文档一致。
   * - ``scaffold``
     - 检查模板基线、受控分叉台账和补丁。
   * - ``all``
     - 依次运行全部非修改性门禁。

覆盖率统计 ``viewpoint`` 源码并启用分支覆盖，排除 ``*/gui/*`` 和 ``*/_native/*``\ 。
``test --prepare`` 生成 ``build/reports/coverage.json``\ 、``coverage.xml`` 和
``htmlcov``\ ；开发时可以分两步执行，合并前确认两项都通过。新增测试优先放在现有测试
文件中，覆盖行为边界而非实现细节。

文档构建
--------

源文件在 ``docs/sphinx/source``\ ，以 ``.rst`` 编写，不依赖导入实现包或运行时文档字符串。
构建脚本 ``docs/build.py`` 会验证源目录结构、把 ``docs/images/`` 中的资源映射为
Gallery 约定文件名，并调用严格模式 Sphinx（``-W --keep-going``\ ）输出到
``docs/sphinx/build/html``\ 。本地没有安装 Sphinx 时先安装 ``.[docs]`` 或
``.[dev,test,docs]``\ ：

.. code-block:: bash

   python docs/build.py --validate-only
   python docs/build.py --clean
   python .github/misc/gates.py docs-contract
   python .github/misc/gates.py api

``conf.py`` 不启用 autodoc、viewcode、linkcode，且关闭源码页复制；公开接口通过
契约 JSON 和 ``.pyi`` stub 呈现。文档输出目录和暂存图片目录已在 ``.gitignore`` 中忽略。
修改实验数据或界面截图时，同步更新 ``media/`` 中的图片、动图、表格数字和示例命令。

界面分工
--------

``viewpoint web`` 启动内置 HTTP 服务。页面与请求处理留在 ``gui/web``\ ，渲染线程和回放
状态由 ``service/simulation.py`` 管理。桌面仿真和工作站共用 Tk 控件，实机配置读写和
采集流程分别位于 ``service/settings.py`` 和 ``service/capture.py``\ 。核心规划与标定
不依赖界面。服务提供者由 ``gui/providers.py`` 从已安装发行包元数据中解析，
命令入口由 ``interfaces.py`` 解析，GUI 与核心代码的依赖方向由 ``gui-contract`` 门禁检查。

维护模板差异
------------

``.github/project/scaffold.json`` 记录上游基线及每项差异的原因和移除条件。更新模板时
逐项核对 ``.github/project/patches/viewpoint.patch``\ 。离线环境可将 ``SCAFFOLD_SOURCE``
指向对应版本的本地模板根目录，再运行 ``python .github/misc/gates.py scaffold``\ 。
模板面文件（``.github/``\ 、技能清单、工作流等）受检查，项目面文件（``src/``\ 、``tests/``\ 、
``docs/``\ 、``pyproject.toml``\ 、``README.md``\ ）不在此检查范围内。

文档的 HTML 输出位于 ``docs/sphinx/build/html``\ 。清理时只重建 HTML 和 doctrees，保留
同级的离线归档。提交前建议至少执行 ``lint``\ 、``format``\ 、``types``\ 、``test``\ 、
``docs-contract``\ 、``api`` 和 ``scaffold``\ ；涉及文档改动时再执行 ``python docs/build.py --clean``\ 。
