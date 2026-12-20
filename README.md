# Lite3 四足机器人巡检 / 建图 / 导航系统

面向 Lite3 四足机器人（原厂 ROS 2 定位、导航与建图环境）的巡检开发项目。在保留原厂 Mid-360 驱动、NDT/Nav2、Faster-LIO 和运动控制接口的基础上，提供 PyQt5 桌面巡检控制台、原厂一键建图与地图同步、室外 RTK 辅助建图与地理配准、RTK 自动初始位姿、人工键盘接管、广角视频 YOLO11n 识别、本地 RViz、地图备份与恢复脚本。

本仓库对应当前本地开发代码，不是厂家签名的发行包。原厂相关恢复副本保存在 `restored/`；当前控制台使用 `ui/` 与 `ui/backend/`。所有新增功能均不修改原厂文件、systemd 服务或 RTK 客户端配置。

![Lite3 巡检控制台](ui/screenshots/navigation.png)

## 主要功能

### 巡检控制台（`ui/`）

- **原厂导航接入**：选择本地地图、核验机载 PCD/PGM/YAML 三件套与地图指纹、加载原厂 NDT/Nav2、设置初始位姿、单点导航、多点巡航（复用原厂 `Task.py`）、路线保存/加载、取消当前点、返程初始点、结束当前导航进程。
- **原厂一键建图**：复用机载 Faster-LIO 与独立地图输出目录，UI 实时显示点云、轨迹和 IMU 初始化进度；结束后自动下载并校验 PCD、转换 PGM/YAML、回读校验并同步到机载，新地图自动进入地图列表。
- **室外 RTK 辅助建图**：建图页可选“室外 RTK 辅助建图（仅室外）”，启动前检查 RTK 服务与 `RTK_FIXED` 固定解，建图中记录 LIO 轨迹与 GNSS 数据，结束后自动生成地图地理参考（`map_georeference.yaml`）并上传地图包。
- **RTK 自动初始定位**：基于地理参考、GNSS 桥接与双天线航向，向原厂 NDT 提供初始位姿提示；默认“实用放宽模式”（估算外参 + 短基线噪声航向平滑 + 增大协方差），仍保留严格模式开关。
- **人工键盘接管**：显式确认现场净空后接管控车，接管会取消当前任务并等待导航退出，不会自动恢复。
  - 按住 `空格` + `W/S` 前进/后退，`A/D` 转向，`Q/E` 左右平移。
  - 速度调节按钮 `-0.05` / `+0.05`：每按一次速度增减 **0.05 m/s**，范围 **0.05–0.50 m/s**（默认 0.15 m/s，转向速度按比例 0.10–1.00 rad/s，平移速度同基础速度）。
  - 松开空格、窗口失焦、焦点进入输入框或心跳超时都会停止并归零；接管通过原厂 `/cmd_vel` 与独立看门狗进程执行。
- **广角视觉**：同时显示广角原图与 Jetson YOLO11n 识别框，支持 5/10/15/20/25/30 FPS；推理在 Jetson 执行，开发端通过 SSH 接收视频与检测结果。
- **实时电量**：优先显示原厂 `BatteryState`，不可用时通过只读 SSH 通道读取底盘状态包电量；断连或数据过期显示 `—`。
- **本地 RViz**：在 x86_64 开发端渲染地图、TF、路径与点云，通过 SSH 传输原生 ROS 消息，Jetson 不运行 RViz。

### RTK 阶段一（`rtk_stage1/`、`rtk_stage1_ws/`）

- GNSS Bridge：只读 `/run/lite3-rtk/latest.json`，发布 `/gnss/fix`、`/gnss/heading`、`/gnss/status`、`/gnss/time_reference`。
- 同步建图记录：`rtk_sync_recorder` 记录 `/Odometry`、`/path`、`/gnss/*` 等 JSONL，并自动录制 rosbag2。
- 地理配准：`build_georeference.py` 完成时间同步、杆臂补偿与鲁棒 SE(3) 配准，输出地理参考与对齐报告。
- 自动初始定位节点：`rtk_pose_initializer_node` 仅在室外真实会话、地理参考 `VALID`、定位有效时发布初始位姿，不伪造精度、不发送运动指令。
- 独立室外建图/导航入口：`scripts/factory_rtk_mapping.sh`、`scripts/factory_rtk_navigation.sh`。
- **RTK 建图仅限室外**：UI 勾选+确认、命令行 `--outdoor`、机载 sidecar 检查多层强制；非 `RTK_FIXED` 会拒绝开始。

### 独立备份脚本（`scripts/factory_rtk_mapping_backup.sh`）

不依赖 Qt/UI 进程的室外 RTK 原厂建图备份入口，复用既有原厂建图、转换、同步与地理参考流程，并在转换前把原始 PCD/RTK 记录复制到 `~/Lite3_Factory_Maps/.raw_backups/` 并记录 SHA256：

```bash
# 独立启动室外 RTK 建图（必须显式 --outdoor）
bash scripts/factory_rtk_mapping_backup.sh start outdoor_map_001 --outdoor
# UI 扫图中失败：请求原厂正常保存并完成后续流程
bash scripts/factory_rtk_mapping_backup.sh save <地图名>
# 扫图已保存后失败：续跑下载/转换/同步/地理参考
bash scripts/factory_rtk_mapping_backup.sh resume <地图名>
# 查看状态 / 手动备份 / 从机载恢复本机缺失批次
bash scripts/factory_rtk_mapping_backup.sh status <地图名> [--remote]
bash scripts/factory_rtk_mapping_backup.sh backup <地图名>
bash scripts/factory_rtk_mapping_backup.sh recover <地图名> [--latest]
```

### 其他

- `vision/`：广角视频 YOLO11n 推理、Jetson 部署与测试。
- `stress_test/`：地图、UI、视频与导航压力测试。
- `map_tools_ws/src/`：本地 `octomap` 地图转换工具源码。
- `restored/factory/`、`restored/rtk/`、`restored/ui/`：恢复的原厂/历史工作空间与源码，供参考和接口复用。

## 环境与部署前提

| 位置 | 已使用的环境与前提 |
| --- | --- |
| 开发端 | Ubuntu 20.04、Python 3.8、PyQt5、NumPy、PyYAML、OpenSSH；地图转换与 RViz 使用 ROS 2 Galactic |
| Jetson | 已有 ROS 2 Foxy、原厂 Mid-360 驱动、NDT/Nav2、Faster-LIO 与控制器运行环境 |
| 视觉推理 | Jetson 已有 CUDA/TensorRT、PyCUDA、OpenCV、广角 RTSP 服务及兼容的 YOLO11n TensorRT engine |
| 连接 | 开发端能 SSH 访问 Jetson，准备已核验主机密钥和认证方式 |
| RTK | Python 3、pyserial；`lite3-rtk-client.service` / `lite3-rtk-tunnel.service` 正常运行，NTRIP 凭据由部署环境提供 |

仓库只包含源码、配置和离线测试，**不包含完整机载 ROS 环境、模型、地图、凭据、恢复用依赖包、构建结果和实机日志**。`backups/`、`secure/`、`recovery/`、`maps/`、`results/`、`dependencies/` 等均按 `.gitignore` 排除。新机器克隆后需自行准备上述资源。

## 快速开始

### 1. 启动巡检控制台

当前 Ubuntu 已安装桌面快捷方式 **Lite3 巡检控制台**；迁移目录后重新安装：

```bash
python3 scripts/install_desktop_app.py
```

命令行入口（默认不连接导航，不自动发送任何运动或目标）：

```bash
git clone https://github.com/duyipei/Lite3.git
cd Lite3
bash navigation/start_factory_console.sh
```

离线演示需要本地地图（将自己的地图三件套放入 `maps/factory/`）：

```bash
bash navigation/start_factory_console.sh --demo
```

常用参数：`--connect`（启动后仅连接并核验所选地图）、`--map <本地YAML>`、`--mapping`（直接打开建图页）、`--vision --vision-fps 20`（启动/复用识别服务并显示识别画面）。演示模式不发送任何机器人操作。

### 2. SSH 与本地资源配置

界面中填写自己的 `用户@Jetson地址` 和私钥路径，或使用已加载私钥的 SSH agent。代码默认地址沿用开发环境，部署时必须替换。UI、视频和恢复脚本使用 `recovery/known_hosts`（不随仓库发布），首次使用应在可信终端核对主机公钥指纹并保存：

```bash
mkdir -p recovery/private maps/factory results
chmod 700 recovery/private
ssh -o UserKnownHostsFile="$PWD/recovery/known_hosts" \
    -o StrictHostKeyChecking=ask ysc@JETSON_IP true
```

需要密码认证时，在本机交互终端执行 `python3 scripts/store_ssh_password.py`；密码只保存在被 Git 忽略的私密目录，不写入命令参数、日志或仓库。将自己的 `地图名.pcd/.pgm/.yaml` 放入 `maps/factory/`，确保 YAML 图片引用正确；机载地图需预先准备并通过 UI 核验。

### 3. 连接与原厂导航

```bash
bash navigation/start_factory_console.sh --connect --map maps/factory/YOUR_MAP.yaml
```

操作顺序：核验机载三件套 → 加载所选地图 → 设置初始位姿 → 等待新 TF 与原厂 NDT 有效匹配 → 现场确认定位/净空/自主模式 → 显式执行单点或巡航。地图点击只编辑目标；单点调用原厂 `NavigateToPose`，多点复用原厂 `Task.py`。取消、返程与结束导航进程均经过退出确认，不会重放旧目标。

### 4. 人工键盘接管

在导航页右侧“人工接管 · WASD”区域：

1. 勾选“已确认现场净空、遥控器允许 ROS 控制”；
2. 点击“人工接管 · WASD”，UI 会先取消当前任务并等待原厂导航进程退出；
3. 显示“键盘接管已启用”后，按住 `空格` + `W/S` 前后、`A/D` 转向、`Q/E` 左右平移；
4. 使用 `-0.05` / `+0.05` 按钮每次增减 0.05 m/s（默认 0.15 m/s，范围 0.05–0.50 m/s）；
5. 松开按键、按 `Esc`、窗口失焦或连接异常时自动停止归零，遥控器可随时接管。

### 5. 原厂建图与地图转换

UI 建图：正常结束导航并使机器狗静止 → 进入“建图观测” → 输入全新地图名并勾选现场确认 → “开始原厂建图” → 等待提示“初始化完成，可以遥控扫图” → 现场遥控扫图 → “结束建图并生成地图”。UI 会自动完成 PCD 下载校验、转换、回读校验和三件套同步。建图与导航互斥。

勾选“室外 RTK 辅助建图（仅室外）”并确认室外开阔环境与 `RTK_FIXED` 后，流程会额外启动 RTK sidecar、记录 LIO/GNSS 数据并生成/上传地理参考地图包；未勾选时原厂建图流程不变。

本地地图转换（需先准备 `scripts/env_map_tools.bash` 引用的 Galactic 依赖并构建 `map_tools_ws/src/`）：

```bash
source scripts/env_map_tools.bash
python3 scripts/convert_pcd_local.py maps/factory/YOUR_MAP.pcd
```

### 6. 本地 RViz

```bash
bash navigation/start_local_rviz.sh maps/factory/YOUR_MAP.yaml
# 建图点云显示：关闭已有 RViz 后增加 --mapping
bash navigation/start_local_rviz.sh maps/factory/YOUR_MAP.yaml --mapping
```

RViz 使用开发端隔离域 93，地图转换使用隔离域 83；建图点云保持 `camera_init` 坐标语义，不是导航 `map` 下已定位数据。

### 7. RTK 阶段一命令（Jetson）

```bash
cd /home/ysc/lite3_patrol_project
# 接口与离线检查
bash scripts/factory_rtk_mapping.sh gnss-check --duration 5
bash scripts/factory_rtk_mapping.sh self-test
# 室外 RTK 辅助原厂建图（必须带 --outdoor）
bash scripts/factory_rtk_mapping.sh start MAP_ID --outdoor
bash scripts/factory_rtk_mapping.sh status
bash scripts/factory_rtk_mapping.sh stop --extrinsics rtk_stage1/config/gnss_extrinsics.yaml
# 仅当地理参考 VALID 时才允许启动自动初始定位
bash scripts/factory_rtk_navigation.sh start MAP_ID [--execute]
bash scripts/factory_rtk_navigation.sh stop
```

外参配置位于 `rtk_stage1/config/gnss_extrinsics.yaml`（当前为估算值，`UNCONFIRMED`，默认放宽模式使用并如实记录假设与协方差）；获得实测值后更新数值并设 `confirmed: true` 即可。严格模式可通过 `--strict-extrinsics` 或 `heading_mode: strict` 启用。

### 8. 广角与 YOLO

```bash
bash navigation/start_factory_console.sh --vision --vision-fps 5
```

模型、视觉服务和 Jetson 推理环境需按 [视觉模块说明](vision/README.md) 提前部署；开发端只接收视频与检测结果，不发送运动指令。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `ui/` | PyQt5 前端、状态管理、地图工作流、手动接管、电量、视频与 SSH 适配器 |
| `ui/backend/` | 机载内存适配器：原厂接口、建图隔离、导航作业、手动控制看门狗、电量等 |
| `navigation/` | 控制台与本地 RViz 启动入口 |
| `rviz/` | 本地 RViz 与 ROS 消息传输 |
| `vision/` | YOLO11n、视频预览、Jetson 部署与测试 |
| `rtk_stage1/` | RTK 阶段一配置、脚本、离线测试与文档（虚拟机侧） |
| `rtk_stage1_ws/src/rtk_stage1/` | GNSS 桥接、地理配准、初始定位等 ROS 2 包源码 |
| `scripts/` | 地图转换/拉取/校验/部署辅助、原厂建图与 RTK 建图/备份脚本 |
| `map_tools_ws/src/` | 本地 octomap 地图转换工具源码 |
| `restored/` | 恢复的原厂/RTK/历史 UI 源码与离线测试 |
| `stress_test/` | 地图、UI、视频与导航压力测试 |
| `docs/` | 使用说明、恢复记录与验证范围 |
| `ui/tests/` | UI、建图、RTK 集成、手动控制等离线测试 |

## 测试

在开发端执行（不连接机器人）：

```bash
# UI 离线测试（含手动控制、建图、RTK 集成、备份脚本等）
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s ui/tests -v

# RTK 阶段一单元测试
python3 -m unittest discover -s rtk_stage1/tests -v

# 视觉与恢复 RTK 客户端离线测试（部分用例依赖 pyserial 或网络权限）
python3 -m unittest discover -s vision/tests -v
PYTHONPATH=restored/rtk python3 -m unittest discover -s restored/rtk/tests -v
```

单独运行 RTK 备份脚本离线测试：

```bash
python3 -m unittest ui.tests.test_rtk_mapping_backup -v
```

`live_*`、隔离 ROS 域和真实 SSH 测试脚本可能连接设备或启动建图/导航进程，执行前请阅读对应文档与脚本前提。

## 安全边界与当前限制

- 导航与建图调用原厂 NDT/Nav2、Faster-LIO 与 `Task.py`；RTK 阶段一脚本不发送任何运动指令。
- 人工键盘接管仅在显式确认与接管流程后通过原厂 `/cmd_vel` 发布低速速度，包含租约超时归零、独立看门狗与父进程零速度兜底。
- RTK 建图仅限室外且要求 `RTK_FIXED`；模拟/诊断数据不能冒充正式地图；正式地理参考必须 `VALID`。
- **尚未完成实机验收的部分**：实机运动导航、多点巡航、返程与实体停车；室外真实 RTK+Faster-LIO 完整建图/自动初始定位；真实校园地图配准精度；实机键盘行走。文中所述离线测试与隔离域结果不代表实机运动验收。
- 恢复源码副本不能直接作为整机刷机包；历史文档中的绝对路径、机载地址、结果与备份路径对应原开发环境。

## 相关文档

- [本地 RViz、UI 原厂导航与建图使用说明](docs/本地RViz与UI建图导航使用说明.md)
- [新版 UI 与早期验证记录](docs/新UI使用与验证.md)
- [视觉功能恢复与模块说明](docs/视觉功能恢复.md) / [vision/README.md](vision/README.md)
- [RTK 串口与固定解检查](docs/RTK串口与固定解检查_20261209.md)
- [RTK 阶段一交付报告](rtk_stage1/docs/00_final_stage1_report.md)
- [下一次室外真实建图与自动初始定位操作手册](rtk_stage1/docs/06_next_outdoor_test_manual.md)
- [实用放宽模式说明](rtk_stage1/docs/08_relaxed_assumptions_policy.md)
- [UI 原厂建图与 RTK 辅助建图集成说明](rtk_stage1/docs/09_ui_rtk_mapping_integration.md)
- [独立室外 RTK 原厂建图备份脚本说明](rtk_stage1/docs/10_rtk_mapping_backup_script.md)
- [项目恢复记录](docs/恢复记录.md)

第三方组件遵循各自目录内许可证；复用或分发前请查阅对应条款。
