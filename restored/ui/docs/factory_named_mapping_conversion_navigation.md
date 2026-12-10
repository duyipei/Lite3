# Lite3 原厂建图、地图转换保存与选图导航命令说明

更新日期：2026-12-07，桌面控制台新增原厂建图、保存、下载、虚拟机转换与地图三件套同步。机载建图入口的实际启动仍待开机验收。

## 原厂建图已接入同一界面（2026-12-07）

仍在 Ubuntu 虚拟机运行下文 `navigation/start_factory_console.sh`，点击 **原厂建图 / 地图管理**。启动界面、打开面板均不连接机器狗，也不启动 ROS 或建图。

1. 开机后点击主界面 **连接机器狗**。如果原厂雷达尚未运行，点击 **启动原厂雷达**；已有雷达继续复用。先正常取消并退出导航，不自动停止其他终端的服务。
2. 打开地图管理，选择 **室内新名称 / 室外新名称** 或填写唯一名称。确认机器狗静止、导航已退出；雷达、IMU 有新数据且时间同步后，点击 **1. 开始原厂建图**。扫图移动由操作者在现场通过遥控器完成，界面不发送模式或速度指令。
3. **2. 停止并保存 PCD** 仅发一次正常退出请求。必须等待显示 **PCD 已保存并通过校验**；“正在保存”、SSH 断线、关掉面板都不等于保存成功。不要在保存期间断电。重新连接后可查询和停止同一机载会话，不重放旧请求。
4. 从已验收记录中选择 PCD，点击 **3. 下载选中 PCD**。下载先写 `.part`，SHA256、大小和 PCD 校验全部通过才成为正式输入。已有本地 PCD 时可直接选择，无需联网。
5. 点击 **4. 在虚拟机转换并校验**。继续使用既有原厂 `my_octomap`、Galactic map_server 回读工具及原参数，隔离为 localhost domain 83。每次生成新的 `results/factory_console_map_convert_*/conversion/ready/`，包含同名 PCD、PGM、YAML；不改地图原点、分辨率和 PCD。大地图转换可能较久，进度及完整日志路径显示在面板中；文件处理在后台，不占用相机刷新定时器。
6. 导航和建图均退出后，点击 **5. 同步三件套到 Jetson**。先上传项目结果暂存目录，复核三件套 SHA256、PGM/YAML 几何及相对图像路径，再安装到 `/home/ysc/lite_cog_ros2/system/map/<名称>.*`。默认名 `lite3` 禁止写入；不同内容的同名旧图拒绝覆盖；相同内容可以重试；YAML 最后安装。旧地图保留。
7. 同步验收后点击 **6. 加入导航地图列表**，关闭面板，回到主界面选择该地图并按既有原厂流程启动导航、人工初始化。自定义地图列表会保存，重开界面仍可选择。安装或添加地图都不自动启动导航，也不替换运行中的导航地图。

**实现边界：**沿用原厂 Faster-LIO launch，项目侧只在本次会话副本中移除 Jetson RViz；原厂建图节点及其参数不变。启动时暂时保护原厂固定 `system/map` 输出目录，正常退出后恢复并核对旧图，命名 PCD 保存在机载项目结果目录。未知 launch 结构、未恢复的 `map_hold_*`、重复导航进程、缺失保存结果均阻止继续，不强行修复机载目录。若异常退出，请保留本次 manifest 和日志。

本轮机器狗关机，**未同步机载文件、未运行真实建图或导航**。已通过本地 Mock、隔离 Foxy 通信测试和一份合成 PCD 的原厂转换/回读测试。首次开机使用仍须现场确认真实 Faster-LIO launch、输入话题、退出保存和原地图恢复，之后验证下载与机载安装。适配器按既有方式在显式连接时载入内存，建图工作目录固定保存当次包装器，不依赖旧版机载项目脚本，也不改原厂安装文件。

## 原厂导航交互界面（2026-11-28）

在 **Ubuntu 虚拟机桌面终端**打开：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_factory_console.sh
```

不必 source Galactic 或机载 ROS 环境。启动时不连接机器狗、不启动导航。机器狗关机时也能选图、编辑和保存路线；离线查看示例画面可运行 `bash navigation/start_factory_console.sh --demo`，该模式明确显示“演示数据”，禁用全部机器人操作。

界面使用顺序：

1. 填写 SSH 地址和已有密钥路径，点击 **连接机器狗**。通过现有 SSH 认证，在机载内存中加载项目侧适配器；不覆盖原厂 Python、C++ 或安装文件，不修改网络和 ROS 设置，不自动启动导航。
2. 选择本地地图。内置原始 `lite3_outdoor`、编辑版 `lite3_outdoor_edit_20261125`、室内 `lite3_indoor_20261124`；也可添加本地 YAML。**原厂地图名**对应机载 `system/map/<名称>.pcd/.yaml/.pgm`。添加本地 YAML 不会自动上传地图，也不会改变正在运行的机载导航。
3. 已有原厂雷达或导航时继续复用。尚未运行时，分别点击 **启动原厂雷达**、**启动所选地图的原厂导航**。导航沿用既有地图适配函数，只生成本次会话的路径及无机载 RViz 的 launch，使用原厂 CPU NDT、Nav2、Navfn、DWB、STVL；不引入项目 Velocity Gate、VOA Bridge 或其他控制器。
4. 选择 **初始位姿**，在地图上点选并拖动箭头，再点 **发送初始位姿**。消息发往原厂 `/initialpose`。绿色标记仅表示收到了推进中的 `map → base_link` TF，不能单独证明 NDT 已正确对齐；仍需结合现场位置和必要的 RViz/原厂日志核对。
5. 用户通过遥控器手动开启原厂自主模式，核对定位和现场净空后勾选确认。界面不能读取或伪造运动主机自主模式，不包含 ARM 或模式切换按钮。
6. **单点导航**：选择单点目标，在图上点选并拖动朝向，或填写 X、Y、朝向，点击 **发送单点目标**。使用原厂 `nav2_msgs/action/NavigateToPose`；蓝色线为原厂 `/plan`，没有自研规划器。点击地图只编辑点位，不自动运动。
7. **多点巡航**：选择添加巡航点，逐点添加并编辑、排序；支持保存/载入带地图指纹的路线，以及导入/导出原厂 JSON 点位。此版使用原厂录点器默认的平地低速点位；含其他步态的文件拒绝导入，避免静默更改。点击 **启动原厂循环巡航 (Task.py)** 后，适配器核对机载五份原厂源码 SHA256，将它们原样复制到项目本次结果目录，点位放在私有 `../data`，再执行原厂 `Task.py`。不替换原厂已有点位目录，不用自研循环或 FollowWaypoints 替代原厂 Task。
8. 原厂 Task **先去最近点，再按编号持续循环**，不是一圈自动停止；会运行其原有心跳、连续步态和低速步态逻辑。巡航期间不要从 RViz 追加目标。原厂失败后等待等行为保留，异常应取消并现场接管，不反复重启任务。
9. 点击 **取消目标 / 停止巡航**：先请求结束本界面启动的原厂 Task，再调用原厂 Action 的取消接口；它会取消当前原厂导航目标，包含其他客户端/RViz 的当前目标。应答不等于实体停止，仍需现场确认。然后可退出本界面启动的导航；不会停止原厂 transfer、相机服务或其他终端启动的导航。

**实时相机与电量：**UI 显示运动主机广角彩色相机 `rtsp://192.168.1.120:8554/test`。使用独立 SSH TCP 转发，由虚拟机解码，显示副本最多 640×360、15 FPS；视频以独立 33 ms 定时器取最新帧，不受导航状态 500 ms 刷新周期限制，相机下方显示实际更新帧率。网络接收时间超过 1.5 秒即清除，不排队追赶旧帧。解码工作进程有超时重启和进程组清理，不使用导航指令通道传输视频。Jetson 仍承担 SSH 转发开销，不增加机载解码节点；D435i 及原厂导航感知保持原样。电量自动发现 `sensor_msgs/msg/BatteryState`，仅显示有效 `percentage`。官方 [Lite3 协议](https://github.com/DeepRoboticsLab/Lite3_ROS/blob/ros2-foxy/src/transfer/include/protocol.hpp) 的 `RobotState` 已包含 `battery_level`，但当前 MotionReceiver 没有发布电池话题。本次仅确认获取位置，未修改原厂接收程序、未另行绑定 43897，也未把 X30 电池协议用于 Lite3。后续可在现有接收器解析 2305 状态帧处增加只读 BatteryState 发布，需另行编译与核验。没有接口、NaN 或过期数据仍显示“未知”。

**断线：**保留界面与编辑点位，不自动重连、重发目标或恢复巡航；收到旧会话/过期交互令牌的请求拒绝执行，取消请求不因令牌过期被拦截。断开界面不会自动取消机载任务。已发送但未确认或仍在执行的任务会保留本地不确定标记，重新连接后应先取消并确认停止，再发送新目标。原厂 Task/NDT/Nav2 的本次日志与进程记录位于机载项目 `results/factory_console_*` 和 `.factory_console_jobs.json`，原厂源码、地图及稳定 CPU 安装保持原状。

**链路核对：**目标与初始位姿发送前核对唯一 NDT/controller/planner/BT 进程的原厂安装路径，发现重复进程、项目安全门/VOA Bridge/Shadow 等混用时拒绝新目标；不自动停止未知进程。安装路径核对不能代替厂商发布二进制签名或现场定位验收。原厂 Task 源码 SHA256 不符、依赖缺失或 UDP 20001 被占用时也拒绝启动，不修改厂商代码来强行运行。

本轮仅完成本地开发、离线 GUI 和隔离的 Foxy 假服务器测试；未连接、部署到 Jetson，未启动原厂导航/Task，未执行真实目标或运动。机载源码版本、电量接口、真实深度、定位及巡航仍需连接后逐步验收。

## 当前 RViz 使用方式

**机器狗关机时，在虚拟机本地执行：**

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_local_factory_rviz.sh --offline --map lite3_outdoor
```

编辑后的室外图使用 `--map lite3_outdoor_edit_20261125`；室内图使用 `--map lite3_indoor_20261124`。三套路径登记在 `navigation/local_factory_rviz/maps.json`。原始 PGM/YAML 不做重写，分辨率、原点、像素和 trinary 阈值保持原样。无参数启动默认也是离线模式，不会执行 SSH。

本地 RViz 使用独立 Foxy 环境 `/home/duyipei/.local/share/lite3_factory_rviz/foxy_20261127`，ROS 固定为 **domain 93 + localhost-only**。显示服务器只发布 `/factory_rviz/map`、连接状态和标记，不加入机载 domain 0，不运行定位、规划或运动控制。窗口标题和红色标记显示 `OFFLINE / GOALS BLOCKED`。

### 机器狗重新开机后

**本轮尚未同步到 Jetson。必须先备份并同步项目侧的 `scripts/factory_rviz_transport.py` 和 `scripts/factory_rviz_state.py`，再验证。新协议为 v2，旧机载桥不能与新版配用；版本不符时保持目标禁止状态。原厂程序、算法参数和地图均不需要修改或重新编译。**

机载导航仍按后文启动，原厂雷达、NDT、Nav2、STVL、DWB、MotionSender 不变。在没有本地窗口时，虚拟机执行：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_local_factory_rviz.sh --connect --map lite3_outdoor_edit_20261125
```

地图名必须与机载选择一致。若离线窗口已经打开，则使用下面的本地命令请求连接，窗口不重启：

```bash
bash navigation/start_local_factory_rviz.sh --reconnect
```

这条命令只提交本地连接请求；机器狗未开机时不要执行。在线模式断流后保留窗口，按 2/4/8/15 秒上限重试。恢复后先进行协议、静态地图占据数据/几何和心跳往返校验，期间目标与初始位姿请求不缓存。旧时间戳、旧会话及过期未发送请求不会在恢复后重放。

完整静态地图不再走 SSH。Jetson 仅发送实际 `/map` 的尺寸、原点、分辨率及占据数据摘要；与本地文件不一致时阻止目标。Costmap 在桥内先应用更新，再发送限频完整快照；不会任意丢补丁后继续显示不完整地图。TF、点云、局部路径等使用最新值及队列期限，保留原消息时间戳。收发队列载荷合计上限 64 MiB，包括在途包；额外 ROS 消息对象、地图缓存和序列化临时内存不包含在该载荷指标中。

若断流时某目标已发送、但尚未收到接受应答，界面显示 `GOAL_STATE_UNKNOWN` 并继续禁止新目标，避免把通信失败误当成机器人没有执行。先通过原厂途径确认/取消目标并确认现场停止，再显式确认本地状态。当前提供本地服务 `/factory_rviz/acknowledge_goal_state`（`std_srvs/srv/Trigger`）；它只清除本地不确定标记，**不会发送取消、速度或模式命令**。不要仅因看到 `Send goal call failed` 就重复点击目标。

关闭本地 RViz 不能作为机器狗已经停止的证据。正常退出仍应先取消目标、现场确认静止，再在机载导航终端 Ctrl+C。临时断连不自动取消或重发机载目标。

### 图形兼容与记录

默认使用系统 OpenGL。每次运行仅在会话目录复制 RViz 渲染资源，在索引地图着色器链接时将图像和调色板采样器绑定到不同纹理单元；原 Foxy 资源和动态库不覆盖。当前 VMware 支持所需 `GL_ARB_shading_language_420pack` 扩展。系统和软件渲染都已实际加载 3366×2534 地图，未再出现该 GLSL 错误，正常退出返回 0。初轮退出异常另定位到缓存了已销毁的启动画面窗口：现仅识别归属本次 RViz 的正常主窗口，关闭前重新核对，并处理 X11 BadWindow，防止启动器异常退出后遗留进程。可用 `--render software` 对照软件渲染，用 `--no-shader-compat` 对照原资源；短时图形测试不等于长时间稳定性验收。

日志在 `results/local_factory_rviz_<时间>_<PID>/`：`viewer.log`、`display.log`、`transport_attempt_*.log`、`connection.json` 和 `manifest.json`。超限日志含端点、收/发队列、消息 ID、载荷大小、队列字节数、限额、控制事件数、年龄和累计丢弃数。传输异常不再直接向 RViz 发送 SIGINT。

本轮验证只涉及虚拟机本机 GUI、Foxy 接口、假对端和 Mock；没有连接 Jetson，没有真实导航目标或运动。机载集成、真实网络抖动、目标接受/取消、TF 与 Costmap 时效仍待开机后验收。

本轮离线结果：98 项单元/Mock/相关回归通过，6 项 Foxy 接口假对端检查通过，实际 RViz 在 3 次假链路重连期间保持同一个窗口（6 项检查通过）。系统/软件渲染均加载大地图且正常退出；实际本地 ROS 图确认 RViz 订阅断连标记。证据、修改前备份和本轮 Diff 在 `results/lite3_rviz_offline_fix_20261127_152203/`。这不代表 Jetson 联机或真实导航已经验收。

---

以下建图、转换及机载启动步骤保留自 2026-11-24 的操作记录；本轮没有执行这些联网或机载步骤。下文历史结果中的“今天”指当时的记录日期。

本流程使用 **Jetson 原厂 Faster-LIO 建图 → 虚拟机原厂工具转换 → 原厂 CPU NDT + Nav2/Navfn/DWB/STVL 导航 → 原厂 MotionSender**。项目侧入口只负责命名、文件保护、转换结果校验和地图路径选择，不运行项目 Velocity Gate、视觉初始化、VOA Bridge 或自研任务执行器。

**先看当前状态：**

- 今天的 `lite3_outdoor.pcd/.pgm/.yaml` 已同步到 Jetson 的 `/home/ysc/lite_cog_ros2/system/map/`，旧地图保留。使用这张图不需要重新建图或转换。
- 命名入口已在虚拟机实现。首次部署或更新时使用第 2 节同步脚本；机载文件的同步与检查结果以本次部署回执为准。
- 命名与转换工具合计 30 项离线测试通过；已用今天保存的 8,529,444 个栅格验证新保存逻辑，逐格一致、原点与分辨率一致。退出信号修复已在 Jetson Foxy 上通过普通 Python 子进程验证；真实 Faster-LIO 建图保存仍待现场复测。
- 本文是供用户手动执行的命令说明；同步文件和 `--check` 检查不启动建图、定位或导航，也不切换模式或发送运动指令。

## 1. 主机、终端和地图名称

| 项目 | 实际位置 |
|---|---|
| Ubuntu 虚拟机项目 | `/home/duyipei/Lite3_Projects/lite3_patrol_project` |
| Jetson SSH | `ysc@10.119.1.171` |
| 虚拟机 SSH 密钥 | `/home/duyipei/.ssh/id_ed25519_cyberdog` |
| Jetson 项目 | `/home/ysc/lite3_patrol_project` |
| 原厂程序 | `/home/ysc/lite_cog_ros2` |
| 导航地图三件套目录 | `/home/ysc/lite_cog_ros2/system/map` |

完整顺序：

```text
Jetson：原厂雷达 → 按名称建图 → Ctrl+C 正常保存 PCD
虚拟机：下载 PCD → 转换 → 保存同名三件套 → map_server 回读校验
Jetson：同步三件套 → 选择地图启动导航 → RViz 初始定位 → 人工设置目标
```

建议使用三个终端：

- **虚拟机工作终端**：同步脚本、下载 PCD、地图转换、上传地图。第 5～7 节尽量在同一个虚拟机终端执行，以保留变量。
- **Jetson 终端 A**：原厂雷达驱动；运行期间保持打开。
- **Jetson 终端 B**：原厂建图或原厂导航；二者不能同时运行。

本文新建图示例统一使用：

```bash
FACTORY_MAP_NAME=lite3_indoor_20261124
```

可以改成 `lite3_indoor`、`lite3_outdoor_20261125` 等。名称只允许字母、数字、下划线、短横线，长度 1～64；同一次流程各终端必须填写相同名称。建议每次新建图使用新名称。

## 2. 首次同步命名入口

**在虚拟机执行。** 只同步命名入口和桥接文件，不同步整套工作区，也不覆盖原厂安装文件。

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project

SSH_KEY="$HOME/.ssh/id_ed25519_cyberdog"
JETSON=ysc@10.119.1.171

scp -i "$SSH_KEY" \
  scripts/factory_named_maps.py \
  scripts/factory_rviz_transport.py \
  scripts/factory_rviz_state.py \
  "$JETSON:/home/ysc/lite3_patrol_project/scripts/"

scp -i "$SSH_KEY" \
  navigation/start_factory_mapping_named.sh \
  navigation/start_factory_nav_named.sh \
  navigation/start_factory_nav_headless.sh \
  "$JETSON:/home/ysc/lite3_patrol_project/navigation/"
```

`navigation/convert_factory_map_named.sh` 和 `scripts/convert_factory_map_named.py` 仅在虚拟机使用，不需要上传到 Jetson。

导航时打开 Jetson 终端 A、B，分别从虚拟机新开终端执行：

```bash
ssh -i ~/.ssh/id_ed25519_cyberdog ysc@10.119.1.171
```

第 4 节的原厂**建图**入口仍在 Jetson 启动建图 RViz，建图终端使用 `ssh -Y`。`-Y` 只是 X11 转发，不等于本地运行。导航使用独立的本地入口，不需要 NoMachine。在需要 X11 建图窗口的终端检查：

```bash
echo "$DISPLAY"
```

若为空，先解决 SSH X11 转发，不要把“导航节点已启动”当成“RViz 已成功显示”。

## 3. 上电检查和原厂雷达启动

### 3.1 Jetson 终端 A：检查现状

```bash
source /opt/ros/foxy/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

date -Is
timedatectl show -p NTPSynchronized --value
systemctl is-active transfer_ros2.service

pgrep -af 'run_mapping_online|run_mapping_offline|my_octomap|hdl_localization_composition|controller_server|planner_server|bt_navigator|velocity_gate|voa_costmap_bridge.py'
pgrep -af livox_ros_driver2_node
```

继续前应满足：

- 时间同步输出 `yes`；否则先完成授时，不要在导航运行中手工大幅校时。
- 原厂 `transfer_ros2.service` 为 `active`。若未运行，先检查其状态，不猜测启动其他运动程序。
- 没有另一套建图、定位、Nav2 或自研控制器。进程检查不自动停止任何服务。
- 已运行的雷达驱动继续复用；不要重复启动。

`pgrep` 未匹配到进程时没有输出并返回非零，属于正常检查结果。

### 3.2 仅在雷达驱动未运行时启动

仍在 **Jetson 终端 A**：

```bash
bash /home/ysc/lite_cog_ros2/system/scripts/lidar/start_livox.sh
```

保持该终端打开。如果驱动已经运行，跳过这条命令。

可在另一个 Jetson 检查终端确认数据：

```bash
source /opt/ros/foxy/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 topic info /rslidar_points
ros2 topic info /imu/data
```

## 4. 按指定名称建图并保存 PCD

**Jetson 终端 B 执行。** 先退出已有导航，机器狗的现场行走与遥控操作由用户负责。

```bash
cd /home/ysc/lite3_patrol_project

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

FACTORY_MAP_NAME=lite3_indoor_20261124

# 只检查环境和命令，不启动建图、不移动地图目录
bash navigation/start_factory_mapping_named.sh "$FACTORY_MAP_NAME" --check

# 检查成功后，启动原厂 Faster-LIO
bash navigation/start_factory_mapping_named.sh "$FACTORY_MAP_NAME"
```

实际建图仍调用原厂 `faster_lio/mapping_c16.launch.py`，沿用原厂参数。

入口显式使用 `ros2 launch --noninteractive`。包装器创建了独立进程会话，因此必须由 Foxy launch 将包装器转发的 SIGINT 继续发送给建图节点。旧入口缺少此选项，曾在 Ctrl+C 后 5 秒升级到 SIGTERM，导致未执行原厂退出保存；该退出信号问题已修复，用户命令不需要改变。

扫图完成后：

1. 让机器狗静止。
2. 在 **建图终端 B** 按一次 **Ctrl+C**，等待保存和退出。
3. 等待终端打印 `PCD_SAVED=完整路径`，再继续下载或关机。

新 PCD 保存位置类似：

```text
/home/ysc/lite3_patrol_project/results/
  factory_named_mapping_lite3_indoor_20261124_<时间>_<PID>/
    lite3_indoor_20261124.pcd
    manifest.json
    console.log
```

每次建图使用独立结果目录。入口临时隔离原厂固定的 `system/map` 输出目录，确认建图进程退出后恢复旧目录，新 PCD 单独保存，不替换已有导航地图。

**异常退出注意：** 如果强制断电、进程被强杀，或者提示“仍有建图/导航进程”，旧目录可能仍保存在 `/home/ysc/lite_cog_ros2/system/map_hold_*`。此时不要盲目重新运行建图或手工覆盖目录；先确认残留进程已结束，再依据本次 `manifest.json` 中的路径恢复。正常流程以 `PCD_SAVED` 为完成标志。

## 5. 将本次 PCD 下载到虚拟机

**以下回到虚拟机工作终端。** 不要在 Jetson 的 SSH 终端执行虚拟机路径。

下面自动选择同名地图最近一次建图记录；如果最近一次没有成功完成，就报错，不会悄悄选更早的旧地图。

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project

SSH_KEY="$HOME/.ssh/id_ed25519_cyberdog"
JETSON=ysc@10.119.1.171
FACTORY_MAP_NAME=lite3_indoor_20261124

REMOTE_PCD="$(
  ssh -i "$SSH_KEY" "$JETSON" python3 - "$FACTORY_MAP_NAME" <<'PY'
import json
from pathlib import Path
import re
import sys

name = sys.argv[1]
if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", name):
    raise SystemExit("地图名称非法")
root = Path('/home/ysc/lite3_patrol_project/results')
records = list(root.glob('factory_named_mapping_' + name + '_*/manifest.json'))
if not records:
    raise SystemExit('找不到该名称的建图记录')
latest = max(records, key=lambda path: path.stat().st_mtime_ns)
data = json.loads(latest.read_text())
if data.get('name') != name or data.get('phase') != 'complete':
    raise SystemExit('最近一次建图未完成，请检查：' + str(latest))
pcd = Path(data['pcd_output'])
if not pcd.is_file() or pcd.stat().st_size == 0:
    raise SystemExit('建图记录中的PCD缺失或为空')
print(pcd)
PY
)"

test -n "$REMOTE_PCD"
printf '本次下载：%s\n' "$REMOTE_PCD"

VM_PCD_DIR="$(mktemp -d "$PWD/results/map_input_${FACTORY_MAP_NAME}_XXXXXXXX")"
PCD_INPUT="$VM_PCD_DIR/$FACTORY_MAP_NAME.pcd"

scp -i "$SSH_KEY" "$JETSON:$REMOTE_PCD" "$PCD_INPUT"

# 核对传输前后的 PCD SHA256
REMOTE_SHA_LINE="$(ssh -i "$SSH_KEY" "$JETSON" "sha256sum -- '$REMOTE_PCD'")"
printf '%s  %s\n' "${REMOTE_SHA_LINE%% *}" "$PCD_INPUT" | sha256sum -c -

printf 'PCD_INPUT=%s\n' "$PCD_INPUT"
```

必须确认 `scp` 成功、最后的 SHA256 检查为 `OK`。如果前面的任意命令失败，不继续转换。下载完成后，虚拟机转换本身不需要机器狗在线。

## 6. 虚拟机转换、保存同名三件套并校验

**虚拟机工作终端执行，沿用第 5 节变量。** 如果换了终端，重新填写 `FACTORY_MAP_NAME` 和实际 `PCD_INPUT` 路径。

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project

# 每次使用新的输出目录；工具拒绝覆盖已有结果目录
MAP_RESULT="$PWD/results/converted_${FACTORY_MAP_NAME}_$(date +%Y%m%d_%H%M%S)"

# 只检查输入及现有转换工具是否齐全
bash navigation/convert_factory_map_named.sh \
  "$FACTORY_MAP_NAME" "$PCD_INPUT" \
  --output "$MAP_RESULT" --check

# 检查成功后开始转换
bash navigation/convert_factory_map_named.sh \
  "$FACTORY_MAP_NAME" "$PCD_INPUT" \
  --output "$MAP_RESULT"
```

工具复用今天已经编译和验证过的原厂 `my_octomap`，不需要在 Jetson 重做转换。虚拟机需保留整个工具目录，不能只留下输出地图：

```text
results/lite3_vm_factory_map_conversion_20261124_164621/
```

转换过程：

1. 使用原厂转换参数，只替换输入 PCD 路径。
2. 在仅本机可见的 ROS Domain 83 运行转换，不连接机器人 ROS 图。
3. 保存原始栅格及原厂输出文件。
4. 使用未知灰度 `128` 保存三值地图，保留原始栅格原点精度和分辨率，不改变占据/空闲阈值。
5. 使用虚拟机真实 Galactic `map_server` 回读，逐格比较地图、核对原点。
6. 校验成功后复制并核对 PCD，打印 `MAP_READY=.../ready`。本次转换及回读节点会退出，不需要手动一直保留转换器运行。

**只把 `ready/` 作为可同步结果，不使用 `output/` 中保留的原始保存文件。**

```bash
ls -lh "$MAP_RESULT/ready"

python3 - "$MAP_RESULT" <<'PY'
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
manifest = json.loads((root / 'manifest.json').read_text())
if manifest.get('phase') != 'complete':
    raise SystemExit('转换未完成，不能同步')
report = json.loads((root / 'evidence/named_map_roundtrip.json').read_text())
if not report.get('roundtrip_passed') or report.get('mismatched_cells') != 0:
    raise SystemExit('地图回读校验失败，不能同步')
print(json.dumps(report, ensure_ascii=False, indent=2))
PY
```

成功时输出目录包含：

```text
ready/
  lite3_indoor_20261124.pcd
  lite3_indoor_20261124.pgm
  lite3_indoor_20261124.yaml
```

三种文件各自用途：

| 文件 | 用途 |
|---|---|
| PCD | 原始三维地图，供原厂 NDT 定位；内容不变 |
| PGM | 二维占据栅格，供 Nav2 地图服务器与规划使用 |
| YAML | 引用同名 PGM，并记录分辨率、原点和阈值 |

如果工具报告超时或失败，保留本次 `mapper_console.log`、`map_saver_console.log` 和 `manifest.json` 排查。不要拿不完整结果启动导航。

### 已知转换性能问题

今天的点云在 0.05 m 体素配置下触发 PCL 索引溢出，实际没有降采样；原厂转换器还会定时重复处理整张点云。本入口没有修改这些原厂算法行为，仍可能转换较慢，但取图完成后会结束本次转换节点。它们与 NDT 自己的降采样、配准是不同路径，不能据此判定 NDT 也降采样失败。

## 7. 同步地图三件套到 Jetson，保留已有地图

重新连接网络、确认 Jetson 上没有建图和导航会话，再在 **虚拟机工作终端**执行。沿用 `MAP_RESULT`、`FACTORY_MAP_NAME`、`SSH_KEY`、`JETSON`。

先在虚拟机生成校验清单并上传到独立暂存目录：

```bash
(
  cd "$MAP_RESULT/ready"
  sha256sum -- \
    "$FACTORY_MAP_NAME.pcd" \
    "$FACTORY_MAP_NAME.pgm" \
    "$FACTORY_MAP_NAME.yaml" > ../SHA256SUMS
)

REMOTE_STAGE="/home/ysc/lite3_patrol_project/results/map_upload_${FACTORY_MAP_NAME}_$(date +%Y%m%d_%H%M%S)"

ssh -i "$SSH_KEY" "$JETSON" "mkdir -- '$REMOTE_STAGE'"

scp -i "$SSH_KEY" \
  "$MAP_RESULT/ready/$FACTORY_MAP_NAME.pcd" \
  "$MAP_RESULT/ready/$FACTORY_MAP_NAME.pgm" \
  "$MAP_RESULT/ready/$FACTORY_MAP_NAME.yaml" \
  "$MAP_RESULT/SHA256SUMS" \
  "$JETSON:$REMOTE_STAGE/"
```

确认上传成功后，再核对暂存文件、复制到原厂地图目录并再次校验：

```bash
ssh -i "$SSH_KEY" "$JETSON" bash -s -- "$REMOTE_STAGE" "$FACTORY_MAP_NAME" <<'REMOTE'
set -euo pipefail
stage="$1"
name="$2"
map_dir=/home/ysc/lite_cog_ros2/system/map

[[ "$name" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$ ]]
test -d "$map_dir"

cd "$stage"
sha256sum -c SHA256SUMS

# 已有同名文件只允许复用相同内容；先检查，再复制任何新文件。
for suffix in pcd pgm yaml; do
  destination="$map_dir/$name.$suffix"
  if [[ -e "$destination" || -L "$destination" ]]; then
    cmp -- "$stage/$name.$suffix" "$destination"
  fi
done

for suffix in pcd pgm yaml; do
  cp -n -- "$stage/$name.$suffix" "$map_dir/$name.$suffix"
done

cd "$map_dir"
sha256sum -c "$stage/SHA256SUMS"
printf '地图三件套同步并校验完成：%s\n' "$name"
REMOTE
```

必须看到三件套校验全部 `OK`。此步骤不改原厂 `lite3.*` 默认文件，也不修改启动脚本。

如果同名地图内容不同，`cmp` 会报错并停止，不覆盖原文件。建议从建图开始使用带日期的新名称，不要强制覆盖旧地图。若复制或校验中断，先检查结果完整性，不直接启动导航。

## 8. 选择对应地图并启动原厂导航

**Jetson 终端 B 执行。** 原厂雷达保持运行；建图与转换进程应已退出。

```bash
cd /home/ysc/lite3_patrol_project

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

FACTORY_MAP_NAME=lite3_indoor_20261124

# 检查同名三件套、YAML图像引用和原厂launch结构；不启动ROS
bash navigation/start_factory_nav_headless.sh "$FACTORY_MAP_NAME" --check

# 检查成功后，仅在Jetson启动原厂定位与Nav2
bash navigation/start_factory_nav_headless.sh "$FACTORY_MAP_NAME"
```

另开**虚拟机本地终端**（不是 SSH 终端）：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
FACTORY_MAP_NAME=lite3_indoor_20261124  # 本地终端不会继承 Jetson 终端的变量
bash navigation/start_local_factory_rviz.sh --connect --map "$FACTORY_MAP_NAME"
```

如果本地窗口已打开，直接复用，不要重复启动。

启动日志应打印 `MAP_NAME`、`PCD`、`YAML`，三者必须对应本次选择的地图。

入口复用机载原厂安装目录中的 `lite_localization.launch.py`，生成本次会话的 launch，替换 PCD/YAML 路径并使用只移除 RViz 启动动作的原厂 Nav2 launch 副本。原厂安装文件不变。定位仍使用 CPU `NDT_OMP + DIRECT1`，不调用项目 GPU 启动链，不修改算法参数、TF 外参或地图坐标。日志应有 `RVIZ=LOCAL_VM`。

这个入口会启动定位与 Nav2；**它不会自动发送目标，不会切换遥控器模式，也没有项目交互终端的 `ARM`/`DISARM` 指令。**

不要同时运行原厂默认 `start_nav.sh`、项目 `scripts/navigation_start.sh`、Shadow Nav2、项目 Velocity Gate、VOA Bridge 或多点任务程序。

## 9. RViz 人工初始定位与运行状态检查

### 9.1 RViz 操作

1. 将 **Global Options → Fixed Frame** 设置为 `map`。
2. 检查 `/factory_rviz/map` 本地二维地图已显示；它应与 Jetson 实际加载的 `/map` 匹配，连接状态应通过地图校验。
3. 本地 RViz 默认显示 `/rslidar_points`，SSH 显示采样上限 2 Hz，不改变机载定位或 STVL 的输入频率。本轮通道没有传输额外 `/aligned_points` 和 `/globalmap` 显示点云，以免增加 NDT 显示计算与大地图传输负载。
4. 机器狗保持静止，点击 **2D Pose Estimate**。
5. 在地图上点击机器狗实际位置并拖动箭头，设置真实朝向；初始位姿话题为 **`/initialpose`**。
6. 等待 NDT 配准，检查墙体、柱子等稳定结构与地图基本重合，位置和朝向与现场一致，再观察一段时间确认没有明显跳变。

不要把画面出现、点云存在或 Action Server 存在，单独当成定位成功。定位不稳定时，不发送运动目标。

### 9.2 Jetson 独立检查终端

```bash
source /opt/ros/foxy/setup.bash
source /home/ysc/lite_cog_ros2/navigation2-foxy/install/setup.bash
source /home/ysc/lite_cog_ros2/nav/install/setup.bash

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 node list
ros2 action list -t
ros2 action info /navigate_to_pose

ros2 lifecycle get /map_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator

ros2 topic info /rslidar_points
ros2 topic info /local_costmap/costmap
ros2 topic info /global_costmap/costmap

# 核对真实速度连接；只读，不发布速度
ros2 topic info /cmd_vel -v
ros2 topic info /cmd_vel_corrected -v
```

按当前原厂命名，Nav2 生命周期节点应为 `active`，`/navigate_to_pose` 应存在 Action Server。若实际节点名不同，以 `ros2 node list` 为准，不能因为某条查询失败就重复启动一套导航。

速度通道检查应确认原厂 Nav2 输出与 `/motion_sender` 连接。MotionSender 历史源码同时订阅 `/cmd_vel` 和 `/cmd_vel_corrected`；如果当前还存在项目 Gate、独立 VOA 或其他速度发布者，先确认归属，不能混用两个来源继续测试。

可分别执行以下持续观察命令，结束时只在该观察终端按 Ctrl+C：

```bash
ros2 run tf2_ros tf2_echo map base_link
```

```bash
ros2 topic hz /odom
```

## 10. 导航运行：由用户在 RViz 设置目标

这一步会产生真实运动。先确认现场通道、原厂遥控器接管和停止功能可用，并由用户通过遥控器手动进入官方自主导航模式。

1. 确认第 9 节的定位、TF、Costmap 和速度连接检查通过。
2. 在 RViz 使用原厂 **Navigation2 Goal** 工具设置目标；当前配置类为 `nav2_rviz_plugins/GoalTool`。
3. 首次选择地图白色可通行区域内的近距离目标，拖动箭头设置目标朝向，只发送一次。
4. 观察全局路径、局部轨迹、实时障碍与实际机器狗运动是否一致。
5. 到达后，既看原厂 Navigation 2 面板的任务结果，也确认机器狗实际位置和静止状态。

需要取消时，点击 RViz **Navigation 2** 面板的 **Cancel**。紧急情况直接使用原厂遥控器接管或急停，不等待 SSH 或 RViz 响应。

不使用 `ros2 topic pub /cmd_vel` 测试运动，不在本流程运行项目巡航脚本。旧地图录制的目标点不能因为文件名相似就直接套用到新地图。

## 11. 退出导航与切换地图

正常退出：

1. 在 RViz 点击 **Cancel** 取消正在执行的目标。
2. 确认机器狗已经静止，用户通过遥控器完成手动接管/退出自主模式。
3. 在 **导航终端 B** 按 **Ctrl+C**，等待本次机载定位和 Nav2 退出；本地 RViz 可保留用于下次导航，也可关闭窗口。关闭本地窗口本身不会取消机载目标。
4. 只读检查有无残留：

```bash
pgrep -af 'run_mapping_online|my_octomap|hdl_localization_composition|controller_server|planner_server|bt_navigator'
```

5. 如果雷达是本次在终端 A 手工启动且不再需要，在 **雷达终端 A** 按 **Ctrl+C**；不要停止不属于本次会话的原厂服务。

不使用 `pkill -f`、`killall` 清理未知进程。原厂常驻 transfer、相机服务不需要随导航停止。

切换地图必须先完整退出上一套导航，再修改名称启动，例如：

```bash
cd /home/ysc/lite3_patrol_project

# 例：切回今天已经同步的室外地图
bash navigation/start_factory_nav_headless.sh lite3_outdoor --check
bash navigation/start_factory_nav_headless.sh lite3_outdoor
```

每次更换地图或重启定位后，都要在所选地图上重新设置实际初始位姿。

## 12. 使用今天已有的 lite3_outdoor：最短路径

如果只想使用今天已经完成转换和同步的地图，**跳过建图、下载、转换、地图上传**：

1. 完成第 2 节新入口同步。
2. 按第 3 节检查并启动原厂雷达，保持终端 A。
3. 在 Jetson 终端 B 执行（不需要 X11 转发）：

```bash
cd /home/ysc/lite3_patrol_project
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

bash navigation/start_factory_nav_headless.sh lite3_outdoor --check
bash navigation/start_factory_nav_headless.sh lite3_outdoor
```

4. 在虚拟机本地执行 `bash navigation/start_local_factory_rviz.sh --connect --map lite3_outdoor`，按第 9～11 节设置初始位姿、检查、人工发送目标和退出。若已有同图离线窗口，执行 `bash navigation/start_local_factory_rviz.sh --reconnect`；原始室外图与编辑版不可混用。

## 13. 常见错误及日志位置

| 提示/现象 | 应做的检查 |
|---|---|
| `已有建图/导航进程` | 正常退出上一套会话，确认进程归属，不强杀未知服务 |
| Ctrl+C 后约 5 秒出现 `exit code -15`，随后没有 PCD | 确认已同步退出信号修复版；启动检查输出应包含 `ros2 launch --noninteractive`。不要拿旧 `lite3.pcd` 当成本次新图 |
| `原厂map目录不存在` / `仍有建图/导航进程` | 检查最近建图 manifest 和 `map_hold_*`，确认是否发生异常中断 |
| `地图三件套缺失` | 检查 `system/map/<名称>.pcd/.pgm/.yaml`，名称不是项目旧地图目录 ID 的自动别名 |
| `YAML图像引用与所选地图名称不一致` | 使用 `ready/` 中同名 PGM/YAML；不要只改 YAML 文件名而漏改 image |
| `结果目录已存在` | 换一个新输出目录，保留历史结果 |
| `虚拟机转换依赖不存在` | 保留今天完整的转换工具目录与 Galactic 环境；不要在 Jetson 执行 VM 转换入口 |
| PCL `Integer indices would overflow` | 当前大范围点云可能未降采样，转换会变慢；不是本次修改过 NDT 精度 |
| 转换超时、`map_server` 回读不一致 | 保留日志，不使用失败输出；不要绕过校验同步 |
| `cmp` 不一致 / SHA256 不是全部 `OK` | 同名旧地图或传输内容不一致，保留旧图，查明后再继续 |
| 导航 RViz 不显示 | 在虚拟机桌面执行本地入口，检查 `DISPLAY`、SSH 通道及 `results/local_factory_rviz_*/`；不重复启动完整导航 |
| `No valid path` / `No valid trajectories` / TF 过期 | 暂停运动，检查地图目标、Costmap、定位与 TF；命名/转换通过不等于这些问题已修复 |

日志位置：

```text
Jetson 建图：
  ~/lite3_patrol_project/results/factory_named_mapping_<名称>_<时间>_<PID>/
    manifest.json
    console.log
    ros_logs/

虚拟机转换：
  $MAP_RESULT/
    manifest.json
    mapper_console.log
    map_saver_console.log
    evidence/named_map_roundtrip.json
    ready/

Jetson 导航：
  ~/lite3_patrol_project/results/factory_named_navigation_<名称>_<时间>_<PID>/
    manifest.json
    native_named.launch.py
    console.log
    ros_logs/
```

## 14. 验证依据与边界

- [首轮命名与转换工具验证记录](../results/lite3_named_map_entries_20261124_182215/evidence/conversion_entry_validation.json)：首轮 28 项离线测试通过，真实历史栅格的离线编码检查无差异；本轮另增加两项非交互退出参数回归，共 30 项。
- [Foxy 退出信号修复验证](../results/lite3_named_mapping_shutdown_fix_20261124_203034/evidence/native_probe_report.json)：使用实际 Foxy launch 和普通 Python 子进程，复现旧入口失败并验证修复后收到 SIGINT、保存模拟 PCD。没有启动真实建图、定位或导航节点。
- [今天原始转换验证记录](../results/lite3_vm_factory_map_conversion_20261124_164621/evidence/validation.json)：原始转换及真实 Galactic `map_server` 回读的 12 项一致性检查通过。
- [lite3_outdoor 同步回执](../results/lite3_named_map_sync_20261124_172028/evidence/sync_complete_outdoor.json)：机载三件套 SHA256 一致，旧 `lite3.pcd` 保留，当时没有启动导航。

这些记录证明文件、路径适配和已检查逻辑，不证明新命名入口已经完成 Jetson 原生验收，也不证明新地图已经通过真实定位、障碍物正确性、导航与遥控停止测试。现场运行以当前设备状态和实际日志为准。
