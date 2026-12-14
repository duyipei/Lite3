# Lite3 地图、UI、视频与导航压力测试

室内地图作为对照，**室外原图作为 1 倍基线**，逐级扩展到 10 倍。代码与数据均独立保存，不修改原厂文件、UI 保护上限、视觉模型、RTK 服务或运动控制。

默认室内：`maps/factory/indoor_20261211_02.yaml`，1,115,762 点、99,752 栅格。默认室外：`maps/factory/lite3_outdoor.yaml`，4,583,210 点、8,529,444 栅格。10 倍为 45,832,100 点、85,294,440 栅格。可用 `--indoor`、`--outdoor` 指定其他地图。

扩展采用平移拼接，保持原始分辨率和尺度。PCD 按块写出，保留原始字段；不是把同一批点原地重复，也不是只放大文件头。扩展 PGM 沿地图 X 方向拼接。所有生成数据带 `TEST_ONLY.json`，不得用于实机导航。

## 执行命令（均在 Ubuntu 开发端的项目目录）

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project

# 只检查地图并生成 1～10 倍计划，不制造负载、不连接机器狗
python3 -m stress_test.run plan

# 当前 UI 的完整地图加载、点云显示、分级 CPU 测试
python3 -m stress_test.run run --target ui --levels 1-10 \
  --cpu-duty 0,50,75 --cpu-workers 2 --seconds 60

# 显示通道测试：地图背景固定为基线，增加合成点云覆盖范围
python3 -m stress_test.run run --target ui --workload cloud-only \
  --levels 1-10 --cpu-duty 0,50,75 --seconds 60

# 连上 Jetson 后：真实视频 + 本机 UI + 独立原厂导航实例并行
python3 -m stress_test.run run --target both --video --workload cloud-only --levels 1-10 \
  --cpu-duty 0,50,75 --cpu-workers 2 --jetson-cpu-workers 2 --seconds 600

# 只读观察当前正式导航、NDT 状态、视频服务与系统资源
# 不启动导航、不改变当前地图、不发送目标
python3 -m stress_test.run observe --robot ysc@10.119.1.171 --seconds 600
```

默认各级包含室内对照。`--seconds` 是每个成功启动的测试实例的运行时长，不含地图生成/上传；地图加载阶段也会采样资源。CPU duty 是**每个附加负载进程的占空比**，实际总 CPU 使用率以采样为准。`--cpu-workers` 控制 VM 负载进程数，`--jetson-cpu-workers` 单独控制 Jetson，避免把 VM 的 8 核设置误用于 Jetson。

`--output` 可指定一个尚不存在的结果目录，程序不覆盖已有结果。CI 或后台执行可加 `--offscreen`；此模式验证真实 Qt 绘制代码和事件循环，**不能视为实际桌面显示器/GPU 验收**。

## 两类 UI 测试的区别

- `map-and-cloud`：用当前 UI 的真实地图加载器读取扩展 PGM。当前上限是 16,777,216 栅格，因此本项目室外 **2 倍及以上会安全拒载**。记录为 `capacity_rejected`，不是闪退，也不能标为已运行大地图通过。
- `cloud-only`：保持基线地图加载规模，用真实 PCD 的虚拟平移采样驱动当前 UI 的点云编码、解码、历史缓存和绘制。沿用现有每帧最多 4000 个显示点、最多 32000 个历史点的限制。**不测量全量 ROS 点云反序列化，也不把 UI 4000 点显示成功当成 NDT 已加载几千万点。**

视野裁剪、点云抽样和保护上限都会影响曲线，10 倍的绘制时间不一定比 1 倍高。结果记录保留点数、视野内点数及视口缩放，便于解释；不会为追求负载而修改正式 UI 的限制。

## Jetson 导航与视频测试

`--target both` / `jetson` 会在 Jetson 新建：

```text
/home/ysc/lite3_patrol_project/stress_tests/stress_时间戳_随机ID/
  code/stress_test/
  datasets/场景名/
    TEST_ONLY.json
    map.pcd / map.pgm / map.yaml
    run_PID/   # 原厂节点日志、资源样本、规划结果
```

使用当前 Foxy 及原厂安装的 `hdl_localization_composition`、Nav2 和原厂参数。NDT 参数从实际原厂 launch 的字面参数读取，只替换 PCD 路径；额外未知启动选项会拒绝执行，避免猜测配置。Nav2 读取原厂 `lite_nav2.yaml`，不启动 RViz 或底盘驱动。

测试域固定为 `ROS_DOMAIN_ID=90..99`（默认 96）、`ROS_LOCALHOST_ONLY=1`，并重映射测试速度话题。测试入口在正式域或非本地域会拒绝运行。不会向正式 `/navigate_to_pose`、`/initialpose` 或速度接口发送数据。

规划探针只在隔离域发送 **ComputePathToPose**，选择原始第一个地图块内已确认净空的约 1 米路线，不给控制器发送行走目标。没有回放时使用明确标记的静态测试 TF，测试地图加载与规划容量；**这不证明 NDT 初始化、定位匹配、避障或真实导航通过**。

需要测量 NDT 匹配时，提供 Jetson 上已有的、与该基线地图对应的同步 rosbag：

```bash
python3 -m stress_test.run run --target both --video --workload cloud-only --levels 1-10 \
  --cpu-duty 0,50,75 --seconds 600 --bag /home/ysc/实际同步数据包目录
```

回放只允许传感器、里程计、TF、初始位姿话题进入隔离域，不回放速度/导航命令。检测当前 rosbag2 是否支持 `--clock`，不支持就拒绝回放。回放模式使用仿真时间，不修改系统时钟或原厂算法。包内需要有匹配的传感器、TF 和初始化依据；未收到有效 NDT 状态时报告未验证，不伪造收敛。

生产域仅启动**只读观察者**，记录当前已有导航的成功/取消/中止状态及 NDT 状态；不会启动、重启或取消正式任务。可在现场人员自行测试原厂导航时用 `observe` 收集数据。

`--video` 复用 Jetson 已运行的真实广角 YOLO 预览服务，通过独立 SSH 隧道接收；不启动/停止识别服务，不使用 D435i 或模拟视频。请先确认现有 UI 已能看到真实识别画面。记录实际帧率、预览中断和恢复、HTTP 错误、模型进程/运行批次变化、丢弃帧、软件画面龄期。跨机时钟未确认时只报告保守软件龄期，不包含相机曝光/内部编码时延。

联合稳定性示例选择 `cloud-only`，使 UI 在栅格容量上限内持续显示并接收视频，而隔离 NDT/Nav2 仍加载完整扩展地图。完整大栅格是否能在当前 UI 加载，由独立的 `map-and-cloud` 测试给出；两项结果不会混为通过。

`both`/`jetson` 在 SSH 不通时会停止于预检；请求 `--video` 时必须先收到两帧递增的真实视频，否则也不开始施压。需要独立测试本机时使用 `--target ui` 并省略 `--video`，避免将原本未连接的设备误判为压力导致断联。

## 自动保护、清理与结果

- 默认最低可用内存 1024 MiB，最高温度 85℃；温度接口不存在时报告未知，不假定正常。
- 上传大 PCD 前做保守 NDT 内存预检（原始点数据的 8 倍加内存余量），运行时持续检查。预检拒绝是保护结果，**不是实测出的 NDT 极限**。
- UI 超过 10 秒无心跳、子进程异常退出、原厂测试节点出现致命日志时记录并终止本级；内存/温度或 UI 无响应触发时停止继续升压。
- CPU 附加载荷为低优先级、有占空比进程；控制器退出后停止。测试子进程有父进程死亡信号；SSH 断开/心跳失联时只清理本次创建的隔离进程。
- `Ctrl+C` 中止测试；不通过进程名清理，不杀正式导航或识别进程，不删除原文件、原地图和已有结果。
- 原始地图及实际读取的原厂参数有完整性记录。生成数据和日志保留，便于复核；PCD 全部保留时，1～10 倍合计约 8.1 GB/端，上传和测试分别计时。

每次输出目录在终端首行 `RESULTS=...`：

```text
plan.json                    # 点数、栅格数、相对室内规模、保护预估
REPORT.md / summary.csv      # 分级结果、与同 CPU 档室内基准的对比
report.json                  # 全部状态，明确真实视频/Jetson/NDT 是否实际测到
original_integrity.json      # 原地图是否不变
场景_cpu占空比/
  result.json
  vm_resources.jsonl         # 每核心 CPU、进程 CPU/RSS/HWM、温度、内存、GPU(可用时)
  jetson_stream.jsonl        # Jetson 资源与隔离导航结果(连接成功时)
  ui/result.json / ui_samples.jsonl / TEST_ONLY.png
  ui.log / cpu_*.log
```

`completed` 表示对应软件阶段正常结束，不代表室外实机验收。`capacity_rejected`、`resource_budget_rejected`、`blocked_ssh`、`not_exercised`、`crashed` 分别表示容量保护、资源预检、连接阻塞、缺少测试条件和实际异常退出；不要合并为“通过”。相机没有真实帧时不会统计成零次断联通过。

返回码：0 为活动阶段正常结束（容量拒载仍在报告中单列），1 为本机工作进程异常，2 为连接/资源保护等未完成条件，130 为人工中止。查看报告中的逐项状态。

## 本次验证范围

已用本机地图执行短时完整地图 11 组、抽样点云与 0/50/75% CPU 33 组，以及 8 核 90% CPU 档的室内/室外代表场景。它们是短时离线 Qt 检查，没有完成 10 分钟稳定性验收。Jetson SSH 当前超时，因此真实摄像头、原厂 NDT/Nav2 并发结果未验收，代码需在连接恢复后按上述入口执行。

离线契约测试：

```bash
python3 -m unittest stress_test.test_stress -v
```

包括原地图保护、真实平移点数扩展、截断文件拒绝、范围校验、内存温度保护、生产 ROS 域拒绝，以及杀死测试控制器后附属测试进程退出。无需连接机器狗。
