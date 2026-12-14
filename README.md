# Lite3 · 基于原厂开发

面向 Lite3 四足机器人的巡检开发项目。在现有原厂 ROS 2 定位、导航和建图环境上，提供桌面巡检控制台、本地 RViz、地图管理、广角视频与 YOLO11n 识别，以及恢复的 RTK 客户端源码。

本版本对应当前本地开发代码。原厂相关源码与恢复副本保存在 `restored/`；当前控制台使用 `ui/` 和 `ui/backend/`。机载现存软件包含历史配置与改动，本仓库不是厂家签名的原版发行包。

![Lite3 巡检控制台](ui/screenshots/navigation.png)

## 功能

- **巡检控制台**：地图选择、PCD/PGM/YAML 一致性核验、加载原厂导航、设置初始位姿、单点导航、原厂多点巡航、路线保存和加载、取消、返回初始点、结束当前导航。
- **原厂建图**：接入现存 Faster-LIO，显示 XYZ 点云；使用独立输出目录，保存 PCD 后转换并同步地图三件套。
- **本地 RViz**：在 x86_64 开发端渲染地图、TF、路径和点云，通过 SSH 传输原生 ROS 消息。
- **广角视觉**：同时显示广角原图与 Jetson YOLO11n 识别画面，可选 5/10/15/20 FPS。
- **RTK 源码**：恢复的串口、GNSS、NTRIP、状态与存储模块，配置与账号由部署环境提供。

导航继续调用原厂 NDT/Nav2 和 Task.py；视觉提供观测与检测信息。当前适配器不新增底盘速度发布器。建图直接复用机载原厂 Faster-LIO 节点，通过进程专用挂载隔离地图输出，UI 显示点云和路线，具体实现见[最新使用说明](docs/本地RViz与UI建图导航使用说明.md)。

## 环境与部署前提

| 位置 | 已使用的环境与前提 |
| --- | --- |
| 开发端 | Ubuntu 20.04、Python 3.8、PyQt5、NumPy、PyYAML、OpenSSH；地图转换与 RViz 使用 ROS 2 Galactic |
| Jetson | 已有 ROS 2 Foxy、原厂 Mid-360 驱动、NDT/Nav2、Faster-LIO 与控制器运行环境 |
| 视觉推理 | Jetson 已有 CUDA/TensorRT、PyCUDA、OpenCV、广角 RTSP 服务及兼容的 YOLO11n TensorRT engine |
| 连接 | 开发端能 SSH 访问 Jetson，准备已核验的主机密钥和自己的认证方式 |
| RTK | Python 3、pyserial；NTRIP 凭据通过部署环境注入 |

仓库包含源码和配置，**不包含完整机载安装环境、模型、地图、恢复用依赖包或构建结果**。新机器克隆后需按机器人环境补齐这些资源；恢复源码不能直接作为整机刷机包。

## 快速开始

当前 Ubuntu 已安装桌面快捷方式 **Lite3 巡检控制台**，可双击启动，也可在应用菜单搜索 Lite3。再次点击会优先唤起已有窗口，无需打开终端。启动不自动发送导航或运动指令。

迁移项目目录后，在新位置重新安装快捷方式：

```bash
python3 scripts/install_desktop_app.py
```

桌面启动日志保存在 `~/.local/state/lite3-console/`。原有命令行入口继续保留：

```bash
git clone https://github.com/duyipei/Lite3.git
cd Lite3
bash navigation/start_factory_console.sh
```

默认启动不连接导航。离线演示：

```bash
bash navigation/start_factory_console.sh --demo
```

演示需要本地地图；将自己的地图三件套放入 `maps/factory/`，也可通过 `--map` 指定 YAML。演示使用合成点云，不发送机器人操作。

### SSH 与本地资源

界面中填写自己的 `用户@Jetson地址` 和私钥路径，或使用已加载私钥的 SSH agent。代码默认地址保留自开发环境，部署时应替换为实际地址。UI、视频和恢复脚本使用项目中的 `recovery/known_hosts`，该文件不随仓库发布。

在可信终端核对 Jetson SSH 主机公钥指纹，再保存主机密钥，例如（替换为实际地址）：

```bash
mkdir -p recovery/private maps/factory results
chmod 700 recovery/private
ssh -o UserKnownHostsFile="$PWD/recovery/known_hosts" \
    -o StrictHostKeyChecking=ask ysc@JETSON_IP true
```

需要密码认证时，在本机交互终端执行 `python3 scripts/store_ssh_password.py`。密码仅保存在被 Git 忽略的私密目录，不写入命令参数或仓库。

将自己的 `地图名.pcd`、`地图名.pgm`、`地图名.yaml` 放入 `maps/factory/`，确保 YAML 图片引用正确。机载三件套也需准备并通过 UI 核验。

### 连接与导航

```bash
bash navigation/start_factory_console.sh --connect --map maps/factory/YOUR_MAP.yaml
```

依次核验地图、加载所选地图、设置初始位姿，等待新 TF 和原厂 NDT 有效匹配。现场确认定位、净空和自主模式后，再显式执行目标或巡航。地图点击用于编辑；单点使用原厂 NavigateToPose，多点复用原厂 Task.py。

### 建图与地图转换

在 UI 正常结束导航后，进入建图页，用全新地图名开始建图。保存结束后，UI 下载并核验 PCD，调用原厂地图转换工具生成 PGM/YAML，回读核验并同步。建图和导航互斥。

本地转换前，需准备 `scripts/env_map_tools.bash` 引用的 Galactic 依赖，并构建 `map_tools_ws/src/` 中的 `octomap_server`。已有构建环境中使用：

```bash
source scripts/env_map_tools.bash
python3 scripts/convert_pcd_local.py maps/factory/YOUR_MAP.pcd
```

恢复依赖目录 `dependencies/rootfs/` 和 `map_tools_ws/install/` 未上传。环境恢复步骤及兼容性见[恢复记录](docs/恢复记录.md)与[地图工具补丁](docs/map_converter_compatibility.patch)。

### 本地 RViz

先配置 SSH，通过 `python3 scripts/deploy_console.py` 部署适配器到新的机载版本目录，生成本地 `results/console_release.json`。部署脚本沿用开发环境认证辅助模块，执行前需核对 `scripts/remote_access.py`、`scripts/deploy_console.py` 中的目标地址。

```bash
bash navigation/start_local_rviz.sh maps/factory/YOUR_MAP.yaml
# 建图点云显示：关闭已有 RViz 后增加 --mapping
```

RViz 使用本地 localhost 隔离域 93；地图转换使用隔离域 83。建图点云保持原始 `camera_init` 坐标语义，不能当作导航 `map` 中已定位的数据。

### 广角与 YOLO

模型和视觉服务已在 Jetson 准备好时：

```bash
bash navigation/start_factory_console.sh --vision --vision-fps 5
```

推理在 Jetson 执行，开发端通过 SSH 隧道接收视频。部署脚本只传视觉源码、测试和配置，不传模型、不安装依赖。新设备请先阅读[视觉恢复记录](docs/视觉功能恢复.md)及[视觉模块说明](vision/README.md)；后者保留部分旧 UI 历史说明，当前双画面行为以前者为准。

## 目录

| 路径 | 内容 |
| --- | --- |
| `ui/` | 当前 PyQt5 前端、状态管理、地图工作流和 SSH 适配器 |
| `navigation/` | 控制台与本地 RViz 启动入口 |
| `rviz/` | 本地 RViz 与 ROS 消息传输 |
| `vision/` | YOLO11n、视频预览、Jetson 部署与测试 |
| `scripts/` | 地图转换、拉取、校验、版本部署和恢复辅助工具 |
| `map_tools_ws/src/` | 本地 octomap 地图转换工具源码 |
| `restored/factory/` | 恢复的原厂相关工作空间、配置与脚本 |
| `restored/rtk/` | 恢复的 RTK 客户端源码与离线测试 |
| `restored/ui/` | 恢复的历史后端与文档，供参考和已有接口复用 |
| `docs/` | 使用说明、恢复记录与验证范围 |

`backups/`、`secure/`、`recovery/`、`maps/`、`results/`、`dependencies/`、模型及构建输出均为本地资源，按 `.gitignore` 排除。第三方嵌套 Git 元数据不发布；第三方源码及现有许可证保留。

## 验证与当前限制

可在开发端执行不连接机器人的测试：

```bash
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s ui/tests -v
python3 -m unittest discover -s vision/tests -v
PYTHONPATH=restored/rtk python3 -m unittest discover -s restored/rtk/tests -v
```

2026-12-09 的记录包含真实 SSH 连接、地图核验与加载、本地 RViz、广角及识别画面，以及静止建图、保存、转换和同步的验证。**实机运动导航、多点巡航、返程及实体停车仍需现场验收。** 隔离域模拟 Action 测试不代表真实行走验证；`live_*`、隔离 Action 和视觉耐久脚本可能连接设备，应按各文档前提单独执行。

本次上传前本地复查（2026-12-10）：UI 40 项通过；视觉 12 项中 9 项通过，3 项因执行环境禁止创建网络套接字而未通过；RTK 37 项中 33 项通过，4 项因本地缺少 pyserial 而未通过。本次未进行机载部署或实机运动测试。

详细资料：

- [本地 RViz、导航与建图最新使用说明](docs/本地RViz与UI建图导航使用说明.md)
- [新版 UI 与早期验证记录](docs/新UI使用与验证.md)
- [视觉恢复与实测](docs/视觉功能恢复.md)
- [RTK 串口与固定解检查](docs/RTK串口与固定解检查_20261209.md)
- [项目恢复记录](docs/恢复记录.md)

历史记录中的绝对路径、机载地址、结果文件与备份位置对应原开发环境，不随克隆自动生成。第三方组件遵循各自目录内许可证，复用或分发前请查阅对应条款。
