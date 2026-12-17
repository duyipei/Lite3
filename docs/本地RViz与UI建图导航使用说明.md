# 本地 RViz、UI 原厂导航与建图（2026-12-09）

本轮已实现三个入口：虚拟机本地 RViz、UI 中加载地图与原厂导航交互、UI 中原厂 Faster-LIO 建图及地图保存同步。原厂文件未被改写，未发送实机导航目标、速度或底盘运动指令。运动导航尚未实测，不能将软件接口测试等同于行走验收。

## 1. 开发端启动

以下命令均在 Ubuntu 虚拟机执行：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_factory_console.sh --connect --map maps/factory/indoor_20261209_1_edit.yaml
```

打开 UI、连接并只读核验所选地图，不自动发布初值或导航目标。地图与 Jetson YOLO 识别画面各占一半，UI 仅接收识别画面，继续使用已有视频接口。需要显式启动已部署视觉服务时再增加 `--vision --vision-fps 20`；默认目标为 20 FPS，实际帧率以界面指标为准。

单独打开本机 RViz：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_local_rviz.sh maps/factory/indoor_20261209_1_edit.yaml
```

RViz 可执行程序为虚拟机 `/opt/ros/galactic/lib/rviz2/rviz2`，不是 SSH X11 转发。CPU、OpenGL 和界面渲染在 x86_64 虚拟机；Jetson 只运行传感器、原厂定位导航及轻量数据端点。已实测地图显示约 19 FPS；实际帧率受虚拟机窗口、软件渲染和消息量影响。

VMware NAT 不要求新增桥接网卡：原生 ROS 消息通过现有认证 SSH 通道传输；虚拟机 ROS 仅使用 localhost、ROS_DOMAIN_ID=93。静态地图从本地三件套加载并与机器人核验，成本地图以完整快照传输，实时点云显示副本上限约 12,000 点、3 Hz；不影响原厂算法输入和输出。动态和静态 TF 保留原始坐标与时间戳。

由于当前设备时间戳与系统 Unix 时间不同，桥接只在虚拟机隔离域发布显示用 `/clock`，本地 RViz 使用 `use_sim_time=true`。没有在 Jetson 发布 `/clock`，没有调整系统时钟、重写传感器时间戳或改变原厂 TF。首次 SSH/ROS 环境加载允许较长等待；运行中失联仍会禁止发送新请求，不重放旧目标。

UI 的“本机 RViz”按钮使用同一入口。一次只运行一套本地 RViz；切换地图或建图配置前先关闭已有 RViz 窗口。建图显示可在关闭现有窗口后使用：

```bash
bash navigation/start_local_rviz.sh maps/factory/indoor_20261209_1_edit.yaml --mapping
```

此时地图 YAML 仅用作显示会话的本地资源，实时建图点云使用原厂 `camera_init` 坐标系，不等同于导航 map，也不会发送导航目标。

## 2. UI 导航流程

1. 连接机器狗，选择所需 YAML。
2. 点击“核验机载三件套”。校验 PCD、PGM、YAML 的 SHA256，不能仅凭同名认定已同步。
3. 点击“加载所选地图”。复用或启动唯一原厂 Mid-360 驱动，再使用独立 launch 副本选择指定 PCD/YAML 并启动现有 NDT/Nav2；不自动发送目标。若正在使用其他地图，先“结束当前导航进程”再加载，避免并行定位或静默切图。
4. 等待地图一致和原厂 `/initialpose` 接收接口就绪。在地图中点选并拖动朝向，或填写坐标，点击“设置初始位姿”。也可在本机 RViz 用 2D Pose Estimate；但 UI 的返程初始点由 UI 自己明确设置和保存。
5. 等待初值之后的新 TF，以及原厂 `/status` 连续有效匹配确认。进程存在、Action 被发现或单独有 TF 都不能证明定位成功。UI 不放宽或替换 NDT 判定。
6. 确认点云与地图及现场位置吻合，勾选“定位、净空及原厂自主模式已确认”。选择单点目标，或编辑/加载地图绑定的巡航路线，再点击执行。
7. 单点使用原厂 NavigateToPose；多点复用已审查并校验过的原厂 Task.py 及其最近点起始、循环执行逻辑。取消巡航先退出 Task 再取消原厂目标，避免 Task 再次发送目标。
8. “一键返回初始点”先取消当前任务，收到取消应答并确认后续任务状态已退出后，才向原厂发送一次返程目标；“结束当前导航进程”先取消，再正常结束已识别的原厂 launch。没有新增速度发布器。

按钮不可用时，其悬浮提示和页面提示给出具体原因。顶部区分导航未加载、等待 NDT 确认、定位导航已确认和正在建图，避免将进程已启动误显示为完全就绪。

地图判断还核对原厂 `global_map_server` 的 `globalmap_pcd` 参数，防止只验证二维栅格却实际加载了另一张 NDT 点云。

修复了两处时间基准错误：UI 初始位姿确认使用远端 TF 序号和后续匹配状态，不再将 Unix 初值时间与设备 TF 时间直接比较；点云新鲜度用雷达测量时间和接收时效判断，不再误判全部设备点云过期。

## 3. UI 原厂建图流程

1. 连接机器狗，正常结束导航并让机器狗静止。
2. 进入“建图观测”，使用全新的地图名，勾选现场确认，点击“开始原厂建图”。UI 调用与终端相同的 `scripts/factory_mapping.py`，自动检查 Jetson、原厂雷达和 IMU。
3. 保持静止，直到界面提示“初始化完成，可以遥控扫图”。提示来自原厂 Faster-LIO 的 IMU 初始化和首帧点云日志。通过现场遥控器扫图，UI 可查看原厂实时点云和轨迹。
4. 停稳后点击“结束建图并生成地图”。脚本向本次原厂建图发送与 Ctrl+C 同样的终端信号，等待点云正常保存并恢复旧地图目录。
5. 脚本自动下载并核验本次 PCD，使用原厂 my_octomap 转换，再用 Galactic map_server 逐格回读。三件套同步到 Jetson 后，新地图进入地图下拉列表。
6. 本次 PCD 已正常保存时，保留相同地图名即可点击“继续上次批次”重试下载、转换或同步。点击“查看本批次日志”可查看本机结果和日志。请等待批次结束后关闭界面。

### 从虚拟机终端一键建图

```bash
python3 scripts/factory_mapping.py
```

脚本默认按日期和时间命名，也可在命令末尾指定新地图名。先正常结束导航，让机器狗静止，按回车确认开始。脚本检查 Jetson 的时间同步和原厂服务，复用已有雷达驱动，缺少驱动时启动原厂雷达。看到 `IMU Initial Done` 和点云输出后，用现场遥控器扫图。停稳后按一次 Ctrl+C，等待原厂入口保存点云并恢复旧地图目录。

脚本会下载并核验本次 PCD，在虚拟机转换出 PGM 和 YAML，经 Galactic map_server 逐格回读后同步至 Jetson 的 `/home/ysc/lite_cog_ros2/system/map/`。完成的批次保存在 `~/Lite3_Factory_Maps/<地图名>/`，巡检控制台的地图下拉列表会自动刷新。脚本在桌面会话中会打开或激活巡检控制台，使用 `--no-ui` 可只同步地图。已有窗口可从下拉列表选择新地图。

本次 PCD 已正常保存时，可用 `python3 scripts/factory_mapping.py --resume <地图名>` 继续同一批次的下载、转换或同步。

如果 UI 的保存请求已发出，但 Faster-LIO 仍在处理点云，停稳后可在虚拟机终端运行 `python3 scripts/factory_mapping.py --save-active <地图名>`，核对本次批次身份并请求正常保存。

### 输出隔离方式

UI 和终端使用机载 `start_factory_mapping_named.sh`，沿用 `faster_lio/launch/mapping_c16.launch.py` 的原厂参数。命名入口临时隔离原厂 `system/map`，正常结束后恢复并校验旧目录。新建的 PCD 归档到本次机载批次，再下载到虚拟机。同步阶段先核对同名文件，已有文件内容不同即停止。

UI 显示 `/cloud_registered` 的 XYZ 点云与原厂轨迹。若原厂配置关闭 `/path` 发布，UI 根据原厂 `/Odometry` 显示轨迹。显示抽样与建图和保存相互独立。

## 4. 旧版实际验收

| 项目 | 实际结果 |
|---|---|
| 本地单元与控件测试 | 40 项通过，含时间基准、初始化条件、取消/返程顺序和输出隔离 |
| 真实 UI 地图准备 | 已通过核验并加载 `indoor_20261209_1_edit`；初始位姿按钮可用，未初始化时执行按钮正确禁用 |
| 本地 RViz | x86_64 Galactic 进程，真实地图显示约 19 FPS；SSH 消息通道连接正常，Jetson 无 RViz 进程 |
| 真实 UI 静止建图 | 接收到真实点云，显示历史 12,559 点，原厂程序正常结束 |
| PCD 保存 | `ui_static_20261209_223514.pcd`，107,570 点，SHA256 `f838a0e516fc72998ab917402b389176fc480cf373911f1221eb189e9d64f91a` |
| 原厂转换与同步 | UI 自动完成 PGM/YAML 转换、ROS 回读和新名称同步；完整静态流程约 88 秒 |
| 原厂文件保护 | 建图前已有 19 个地图文件指纹及原厂建图 ELF 均保持不变 |
| RTK | 客户端与隧道保持原 PID 1232、1896；服务运行，未重启或修改配置；硬件拔下与 Fixed 状态不在本轮验收范围 |
| 隔离 Action 往返 | 已通过：1 条初值、2 个目标及 2 次取消；设备时间与 Unix 时间混用场景下确认正常，速度发布者为 0 |
| 运动导航 | 未执行，不能据上述结果宣称实机行走导航已通过 |

`ui_static_...` 是机器人静止时生成的软件验收地图，不替代用户室内扫图。原始测试失败和重试日志也保留，最终通过记录位于 `results/ui_live_recovery/progress.json`。

Action 接口测试在 Jetson **localhost、ROS_DOMAIN_ID=94** 中使用明确标记 TEST_ONLY 的模拟定位和 ActionServer，核查真实控制台适配器、ROS 初值消息、目标接受及取消往返；该域没有 MotionSender、MotionReceiver 或 `/cmd_vel` 发布者。模拟接口结果不得描述为实机运动导航结果。

复查软件测试（开发端执行）：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s ui/tests -v
python3 scripts/test_isolated_action.py
```

第二条仅在 Jetson localhost/domain 94 的 TEST_ONLY 模拟 Action 环境运行，报告为 `results/isolated_action_result.json`。真实静态 UI 验证脚本会结束当前导航并进行一轮静止建图，属于影响现有进程的测试，不应与正式任务同时运行。

## 5. 文件、部署与回退

| 路径 | 作用 |
|---|---|
| `navigation/start_local_rviz.sh`、`rviz/run_local.py` | 本地 RViz、地图 server 和数据端点的启动及清理 |
| `rviz/factory_rviz_transport.py` | 复用恢复的消息桥，增加现有认证、点云限流、地图版本及 NDT 条件校验 |
| `ui/backend/console_readiness.py` | 初值、匹配状态、TF 与时间基准判断 |
| `ui/backend/console_factory_jobs.py` | 准备原厂传感器和所选地图的导航入口 |
| `ui/backend/factory_isolated_mapping.py` | 原厂建图节点复用、进程级输出隔离、完整性核验 |
| `ui/backend/factory_console_map_service.py`、`factory_console_agent.py` | UI 建图/导航请求和实际 ROS 状态接口 |
| `ui/core.py`、`ui/window.py`、`ui/map_workflow.py` | 操作状态、按钮原因、建图保存转换同步 |
| `ui/app.py`、`ui/transport.py` | 指定地图/连接入口和首次连接等待 |
| `scripts/deploy_console.py` | 部署到新版本目录，不覆盖旧部署 |
| `ui/tests/` | 单元、真实静态 UI 和隔离 Action 验证入口 |

修改前备份：`backups/console_rviz_mapping_20261209T222004/`。机载新版本在 `/home/ysc/lite3_patrol_project/console_v3/releases/`，本地 `results/console_release.json` 记录具体版本与 SHA256；UI 适配器从本地代码加载到远端内存，不改原厂安装目录。

停止可视化：关闭本机 RViz 窗口或运行终端 Ctrl+C，只清理本地 RViz/map_server/本次 SSH 端点，不停止机载导航。机载导航用 UI“结束当前导航进程”；建图用“保存并结束建图”。停止新增节点后，原厂入口仍可独立使用：

```bash
# 以下在 Jetson 执行；不要与同类运行进程重复启动。
source /opt/ros/foxy/setup.bash
bash /home/ysc/lite_cog_ros2/system/scripts/lidar/start_livox.sh
# 在另一个 Jetson 终端，使用指定地图的原厂导航副本入口：
python3 /home/ysc/lite3_patrol_project/scripts/factory_named_maps.py navigation indoor_20261209_1_edit --rviz local
```

原厂默认建图脚本保持原样，但其固定保存路径可能覆盖默认地图；本轮新增 UI 独立保存入口解决的是该项覆盖问题，回退不应把测试地图写回默认 `lite3.pcd`。不需要回退 RTK、隧道、CUDA、TensorRT、ROS 或 YOLO 模型，它们未被修改。


## 2026-12-10 控件交互更新

地图、巡航路线、视频帧率下拉框及 X/Y/朝向数字框均禁止滚轮改值；使用右侧下拉箭头、上下箭头、鼠标点击或键盘操作。地图视口滚轮缩放保持可用。现场导航确认项显示独立方框和对勾，默认不自动勾选。已通过 45 项离线 UI 测试；控件预览见 `ui/screenshots/explicit_controls_detail_20261210.png`。当前已运行窗口没有被重启，下次重新打开 UI 时加载新控件；未修改机载导航或发送目标。

## 2026-12-10 导航退出确认与电量读取

修复了退出后旧 Action 目标、lifecycle 状态及未应答请求残留的问题。现在“结束当前导航进程”先取消当前目标/巡航，再请求正常退出，最后根据实际进程确认完成。仅收到退出请求应答不会显示完成；20秒仍未退出会提示检查日志，不自动强杀或重发导航。非交互式 Foxy launch 只向父进程发送一次 SIGINT，由 launch 转发给子进程，避免重复中断清理。

确认退出后，UI 清除旧初值确认和等待状态。下一轮请点击“加载所选地图”，重新设置初始位姿并等待 NDT 确认，再执行目标。若只想取消当前任务而保留定位/Nav2，可使用“取消当前点”或“取消多点巡航”。重新打开旧 UI 窗口才能加载本次前端与内存适配器修复。

55项本地回归测试通过；Jetson 的 localhost ROS 域94完成两轮模拟退出、重新加载和重新初始化，3个模拟目标均可接受和取消，测试域速度发布者为0。未重演正式导航进程退出或真实运动测试。首次隔离测试在第二次设置初值后误用了之前的就绪快照，已修正测试等待条件为初值之后的新 TF 和收敛状态，重测通过。记录位于 `results/ui_stop_battery_20261210/`。备份位于 `backups/ui_stop_battery_20261210_153957/`。

实时电量的真实来源是底盘向 Jetson UDP 43897 发送的状态帧：code=2305，data size=208，`RobotState.battery_level` 为0～100百分比。当前已审查版本包含 `robot_policy_state` 字段，不能照搬其他 SDK 版本的字节偏移。原厂头文件与[官方状态接口说明](https://developer.deeprobotics.cn/docs/lite3/interfaces/control/state/)均有 `battery_level`，但当前原厂 MotionReceiver 没有发布 ROS 电量话题。

开发端执行以下命令，采样2秒后返回最后一次真实电量及样本数：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
python3 scripts/read_robot_battery.py --seconds 2
```

命令复用受限认证文件，经 SSH 调用 `sudo tcpdump -p` 复制指定状态包，不绑定原厂 UDP 端口、不修改服务、不发送运动指令；密码仅通过标准输入传给 sudo。无权限、无包或协议不匹配时明确报错，不推测电量。原始包与解码验证分别保存在 `recovery/private/battery_state_passive_20261210.pcap` 和 `results/battery_passive_check_20261210.json`，最新实读见 `results/ui_stop_battery_20261210/latest_live_battery.json`。

UI 顶部电量栏现已接通持续实时数据：已有新鲜 BatteryState 时优先使用；没有该话题时，自动建立独立只读 SSH 电量通道，从底盘状态包读取 `battery_level`。正常打开 UI 即可显示，无需额外运行电量脚本或加载导航。显示约每秒刷新，低于20%使用橙色，断连或数据超过3秒显示“—”。鼠标停在电量上可查看数据来源或连接错误。

新通道复用受限认证文件，sudo 密码通过标准输入发送，不写入配置、参数或日志。`tcpdump -p` 不启用混杂模式，打开捕获后降权为登录用户，不绑定 UDP 43897。每次采集设置30秒退出上限，UI 自动换新通道，避免退出窗口后无限残留进程。关闭窗口或断开机器狗连接时，UI 清理自己持有的读取连接；不会重启原厂服务。SSH/权限不可用时只显示未知，不影响建图、导航和视频通道。

新增 `ui/battery.py`；`ui/backend/console_battery.py` 支持分段 pcap 解码与缓冲限额；`ui/window.py` 接入电量栏，`ui/app.py` 补充退出清理。61项本地测试通过。真实 xcb 窗口已验证连续刷新、30秒后自动换通道和停止读取后立即清空；截图与结果位于 `results/ui_live_battery_20261210/`，修改前备份位于 `backups/ui_live_battery_20261210_155314/`。该验证没有连接导航适配器或发送运动指令，原厂文件未修改。
