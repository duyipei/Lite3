# 本地 RViz、UI 原厂导航与建图（2026-12-09）

本轮已实现三个入口：虚拟机本地 RViz、UI 中加载地图与原厂导航交互、UI 中原厂 Faster-LIO 建图及地图保存同步。原厂文件未被改写，未发送实机导航目标、速度或底盘运动指令。运动导航尚未实测，不能将软件接口测试等同于行走验收。

## 1. 开发端启动

以下命令均在 Ubuntu 虚拟机执行：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_factory_console.sh --connect --map maps/factory/indoor_20261209_1_edit.yaml
```

打开 UI、连接并只读核验所选地图，不自动发布初值或导航目标。广角原始画面及 Jetson YOLO 画面继续使用已有视频接口。需要显式启动已部署视觉服务时再增加 `--vision --vision-fps 5`。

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

1. 正常结束当前导航，保持机器人静止。
2. 进入“建图观测”，填写全新地图名，例如 `indoor_20261209_2`。禁止使用已有地图名或默认 `lite3`。
3. 勾选静止及现场遥控确认，点击“开始原厂建图”。若传感器刚准备，等待雷达与 IMU 数据就绪后再次点击；不会启动第二个雷达驱动。
4. UI 显示 `/cloud_registered` 的真实 XYZ 点云，可旋转、缩放及适应视图。室外/室内扫图移动仅由现场人员使用原厂遥控器完成。
5. 点击“保存并结束建图”。正常 SIGINT 退出 Faster-LIO，等待 PCD 保存完成；保存退出期限延长至 90 秒，避免默认五秒期限过早终止保存。
6. UI 自动下载 PCD，检查 SHA256，复用恢复的原厂 my_octomap 转换为 PGM/YAML，再用 Galactic map_server 回读核验。随后以新名字同步三件套到 Jetson，新增地图进入列表。
7. 转换或同步失败时原始 PCD 和日志保留；可点击“转换并同步已保存地图”重试。成功记录会持久保存，重开 UI 不会无故重复转换同一建图批次。

建图和导航互斥。关闭 UI 不会粗暴终止机载程序；有建图、保存或转换时会提示。需要停止建图时使用保存入口，重新连接也能读取已有会话记录。

### 输出隔离方式

原厂 Faster-LIO ELF 内只有一处硬编码的 `/home/ysc/lite_cog_ros2/system/map/lite3` 路径常量。本轮为每次建图创建独立可执行副本，只用**等长的相对路径常量**替换这 40 个字节，保留其余字节不变；没有修改原厂 ELF、源码、IEKF、iVox、外参或 c16 参数。不能使用 NUL 补齐短字符串，因为编译器可能保留 C++ 字符串长度。

程序在独立 job 目录运行，PCD、Log/traj.txt 和 ROS 日志均保存于该批次目录。每次保留 `binary_isolation.json`、原厂二进制 SHA256、原地图指纹和最终保存记录。没有移动、重命名、覆盖或挂载替换原厂地图目录。

实际机器人启动的仍是现存 Faster-LIO 算法；只更换副本中的保存路径和 launch 退出等待期限。现存 c16/Mid-360 配置差异和机载 NDT 历史改动未被悄悄“修正”，本轮也没有把现存安装版本宣称为厂家签名的纯原版发布物。

## 4. 实际验收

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
| `ui/backend/factory_isolated_mapping.py` | 独立建图可执行副本与保存路径隔离、完整性核验 |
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
