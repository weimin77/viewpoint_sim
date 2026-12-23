# Viewpoint

用同一套视点采样和筛选算法驱动 MuJoCo 仿真与 myCobot Pro 630 工作站。基础包依赖 NumPy、SciPy 与 defusedxml。建议使用 Python 3.12，支持范围为 3.11 至 3.13。

[中文手册与构建方法](docs/README.md) · [命令参考](docs/sphinx/source/components/cli.rst) · [手眼标定](docs/sphinx/source/components/calibration.rst) · [Web GUI](docs/sphinx/source/components/web.rst) · [实机工作站](docs/sphinx/source/components/workstation.rst) · [演示配置](docs/sphinx/source/demo.json)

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
| 启动桌面仿真 | `viewpoint gui` 或 `viewpoint-desktop` |
| 启动 Web 仿真 | `viewpoint web` 或 `viewpoint-web` |
| 查看 Web 服务参数 | `viewpoint web --help` |

`python -m viewpoint` 与 `viewpoint` 等价。安装包提供 `viewpoint`、`viewpoint-desktop`、`viewpoint-web`、`viewpoint-sim`、`pro630-control`、`pro630-workstation` 六个脚本入口；其中 `viewpoint-desktop`、`viewpoint-web` 和 `pro630-workstation` 直接打开桌面、浏览器或实机工作站界面，`viewpoint-sim` 与 `pro630-control` 是旧的命令行别名。完整参数、默认值和退出码见[命令参考](docs/sphinx/source/components/cli.rst)。Python 导入路径已统一为 `viewpoint.*`，详见[模块与迁移说明](docs/README.md)。

## 环境与数据

- 仅规划可执行 `python -m pip install -e .`。实机工作站使用 `python -m pip install -e '.[workstation]'`，需要平台支持 RealSense SDK。
- 配置文件随包提供。工作站在当前目录的 `local/` 读写现场设置。采集和分割默认输出到 `outputs/`。这两个目录均不进入发行包。
- 仿真默认使用米和弧度，实机规划输入默认使用毫米。两份配置保留各自的标定数据。迁移没有重新标定设备。
- `viewpoint capture`、`viewpoint robot` 和 `viewpoint workstation` 在指定 `--execute` 或连接后可以发出实机运动命令。仿真结果不能证明实机路径安全。使用前需核对现场标定、关节映射、工具与基座变换、关节限位和工位条件；详细边界见[实机采集与安全](docs/sphinx/source/components/real_robot.rst)。
- 视觉依赖固定为 `opencv-python-headless==4.14.0.94`，因为 OpenCV 5 移除了 `cv2.calibrateHandEye`。完整依赖矩阵和安装项说明见[配置参考](docs/sphinx/source/components/config.rst)与 [Python 接口](docs/sphinx/source/components/api.rst)。

## 开发验证

界面通过安装时注册的入口加载服务。从旧版切换后请在当前虚拟环境重新执行下方安装命令。远程抓图使用系统的 ssh 和 scp，默认超时 60 秒。主机填写 SSH 别名或 user@host，脚本和输出路径使用不含空格的常规路径。

```bash
python -m pip install -e '.[dev,test,docs]'
python .github/misc/gates.py selfcheck
python .github/misc/gates.py test
python .github/misc/gates.py lint
python .github/misc/gates.py types
python .github/misc/gates.py docs-contract
python .github/misc/gates.py api
python docs/build.py --clean
python -m build
```

为保留 Tk 和内置 HTTP 界面，构建后端会包含 gui 子包，并限制源码分发收录的目录。CI 测试矩阵覆盖 Linux、Windows 和 macOS 的 Python 3.11 至 3.13。自动发布与独立 GUI 打包默认关闭。业务代码沿用 [MIT](docs/licenses/LICENSE-MIT)，模板部分保留 [Apache-2.0](LICENSE) 和 [NOTICE](NOTICE)，模型和字体附有各自的许可文件。
