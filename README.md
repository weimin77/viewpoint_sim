# Viewpoint

用同一套视点采样和筛选算法驱动 MuJoCo 仿真与 myCobot Pro 630 工作站。基础包只依赖 NumPy 和 SciPy。建议使用 Python 3.12，支持范围为 3.11 至 3.13。

[中文手册与构建方法](docs/README.md) · [Web GUI 操作指南](docs/sphinx/source/components/web.rst) · [六视点实验](docs/sphinx/source/export.rst) · [演示配置](docs/sphinx/source/demo.json)

![Web GUI 仿真采集实录，机械臂移动到不同视点并更新腕部相机预览](docs/sphinx/source/media/capture.gif)

## 快速开始

在项目根目录运行以下命令。Windows 的虚拟环境解释器为 `.venv\Scripts\python.exe`。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[sim,vision]'
viewpoint check
viewpoint frames
viewpoint plan
viewpoint gui
```

桌面需要 Tk 和图形显示。浏览器模式使用 `viewpoint web`，默认地址为 http://127.0.0.1:8765/ 。无显示器的 Linux 主机可设置 `MUJOCO_GL=egl`。

| 用途 | 命令 |
|---|---|
| 离线规划，使用理想到位姿态 | `viewpoint plan` |
| 仿真采集 | `viewpoint simulate --headless --output outputs/demo` |
| 回放 | `viewpoint replay --result outputs/demo` |
| 检查手眼变换 | `viewpoint frames --json` |
| 用已有棋盘格图像和位姿求解手眼矩阵 | `viewpoint calibrate --help` |
| 分割随测试提供的 RGB-D 图像 | `viewpoint segment tests/perception/D405` |
| 预览实机目标 | `viewpoint robot` |
| 离线检查实机采集序列 | `viewpoint capture --views outputs/demo --dry-run` |
| 启动实机工作站 | `viewpoint workstation` |

`python -m viewpoint` 与 `viewpoint` 等价。保留了 `viewpoint-sim`、`pro630-control`、`pro630-workstation` 三个命令。Python 导入路径已统一为 `viewpoint.*`，详见[模块与迁移说明](docs/README.md)。

## 环境与数据

- 仅规划可执行 `python -m pip install -e .`。实机工作站使用 `python -m pip install -e '.[workstation]'`，需要平台支持 RealSense SDK。
- 配置文件随包提供。工作站在当前目录的 `local/` 读写现场设置。采集和分割默认输出到 `outputs/`。这两个目录均不进入发行包。
- 仿真默认使用米和弧度，实机规划输入默认使用毫米。两份配置保留各自的标定数据。迁移没有重新标定设备。
- `capture` 和 `robot` 在指定 `--execute` 时可发出实机运动命令。仿真结果不能证明实机路径安全。使用前需核对现场标定、关节映射和工位条件。

## 开发验证

界面通过安装时注册的入口加载服务。从旧版切换后请在当前虚拟环境重新执行下方安装命令。远程抓图使用系统的 ssh 和 scp，默认超时 60 秒。主机填写 SSH 别名或 user@host，脚本和输出路径使用不含空格的常规路径。

```bash
python -m pip install -e '.[dev,test,docs]'
python .github/misc/gates.py selfcheck
python .github/misc/gates.py test
python .github/misc/gates.py lint
python .github/misc/gates.py types
python -m build
```

为保留 Tk 和内置 HTTP 界面，构建后端会包含 gui 子包，并限制源码分发收录的目录。CI 测试矩阵覆盖 Linux、Windows 和 macOS 的 Python 3.11 至 3.13。自动发布与独立 GUI 打包默认关闭。业务代码沿用 [MIT](docs/licenses/LICENSE-MIT)，模板部分保留 [Apache-2.0](LICENSE) 和 [NOTICE](NOTICE)，模型和字体附有各自的许可文件。
