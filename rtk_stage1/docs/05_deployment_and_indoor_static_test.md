# 任务九/十 C：Jetson 部署与室内静态设备测试报告

## 1. Jetson 部署结果（2026-12-17，上海时间 09:15–09:40）

- 部署位置（独立工作空间，不写原厂目录）：
  - 源码与配置：`/home/ysc/lite3_patrol_project/rtk_stage1/`
  - 独立 Overlay 工作空间：`/home/ysc/lite3_patrol_project/rtk_stage1_ws/`（`src/` 含 `rtk_stage1`、`faster_lio` 隔离副本、`faster_lio_interface` 副本）
  - 启动入口：`/home/ysc/lite3_patrol_project/scripts/factory_rtk_mapping.sh`、`factory_rtk_navigation.sh`
- 编译结果：
  - `faster_lio_interface`、`faster_lio`（隔离副本，仅 `pcd_save.output_path` 参数）、`rtk_stage1` 三个包均编译成功；
  - 隔离可执行：`rtk_stage1_ws/install/faster_lio/lib/faster_lio/run_mapping_online`；
  - 节点入口：`gnss_bridge`、`rtk_pose_initializer`、`rtk_sync_recorder`、`rtk_self_test`；
  - `ros2 pkg prefix rtk_stage1` 与 `faster_lio` 均解析到独立工作空间。
- 部署过程中发现并修复的问题（均不改动原厂文件）：
  1. `package.xml` 维护者邮箱 `lite3-dev@local` 不合法，`catkin_pkg` 解析失败导致 colcon 把包当成普通 Python 包，`ros2 run rtk_stage1` 报包不存在；改为合法邮箱后重新识别为 `(ros.ament_python)` 并编译通过。
  2. ROS 2 Foxy `NavSatStatus.service` 是 uint16 位掩码（非字符串），原 Bridge 赋值字符串导致定时器异常；已改为整数服务位，精确定位固定解类型在 `/gnss/status` JSON 中完整保留，初始化节点从 `/gnss/status` 读取 `fix_type/gga_quality`。
  3. 初始化节点错误导入 `time_sync.utc_now_iso`（实际在 `bridge_core`）；已修正。
  4. rclpy Foxy 同一 logger 不能在 info/warn 间切换严重级别；已统一为 info。
  5. 相对输出目录导致 LIO 启动参数相对路径找不到配置文件；已统一解析为绝对路径，并增大高负载下 `ros2 topic info` 超时。
- 部署包内容与源文件一致；Jetson 上离线自测 `self-test` 29/29 单元测试通过、仿真端到端通过（结果目录 `rtk_stage1/results/self_test_jetson_20261217/`）。

## 2. 真实 GNSS Bridge 话题发布测试（窗边真实 UM982）

- 命令：`bash scripts/factory_rtk_mapping.sh gnss-check --duration 4`
- 结果目录：`rtk_stage1/results/gnss_check_20261217_v3/`
- 实测（2026-12-17T01:25 UTC 左右）：
  - RTK 服务：`lite3-rtk-tunnel.service=active`、`lite3-rtk-client.service=active`；串口设备存在（只检查存在，不打开串口）。
  - 快照新鲜可读；`fix_type=RTK_FIXED`、`gga_quality=4`、`position_valid=true`；参与定位卫星 23、跟踪 26；HDOP 1.5；差分龄期 1.0 s；海拔 H=90.3802 m、椭球高 h=82.0023 m 字段关系与解释正确。
  - GNSS 测量时间 `2026-12-17T01:25:13.000Z`，本地位置接收 `01:25:13.077Z`，航向接收 `01:25:13.123Z`；Bridge 发布的 NavSatFix header 时间戳来自 GNSS 测量时间。
  - GNSS Bridge 真实话题计数：`fix=3, heading=3, status=3, time_reference=3`（4 s 内）。
  - 消息一致性检查全部通过：`fix_status_valid`、`fix_altitude_matches_ellipsoid_height`、`latlon_finite`、`heading_valid_flag_consistent`、`fix_header_stamp_matches_gnss_time` 均为 true。
  - 双天线航向：`valid=true`、`heading=259.6077°`、`heading_std_deg=18.5979°`、`baseline_length_m=0.085 m`、`SOL_COMPUTED/NARROW_INT`；质量门槛判定 `usable=false`（`heading_std_too_large`, `baseline_too_short`）。
  - 机器人重启后接收机曾经历 `NO_FIX → SINGLE → RTK_FIXED` 收敛过程（2026-12-17 01:16–01:25 UTC 观测），属于正常信号收敛；测试报告如实记录，不修改接收机模式或账号。
  - 数据标签：`REAL_GNSS_DIAGNOSTIC_ONLY`、`mapping_session=null`、`georeference_eligible=false`；接口检查总体通过（EXIT_CODE=0）。

## 3. 室内 Faster-LIO 静态同步采集测试（C 类验收）

- 命令：`bash scripts/factory_rtk_mapping.sh indoor-check --duration 25 --output-dir .../results/indoor_check_20261217_v3`
- 结果目录：`rtk_stage1/results/indoor_check_20261217_v3/`（含 `indoor_check.json`、`lio.log`、`recorded/*.jsonl`、`lio_trajectory.csv`、`rtk_trajectory.csv`、`bag_info.txt`、`lio_indoor_static.pcd`、`lio_faster_lio_traj.txt` 等）。
- 测试过程与结果：
  - 前置：确认无其他建图/导航进程；检测到 `/rslidar_points` 无发布者而 `/imu/data` 有唯一发布者，按允许方式启动原厂 Mid-360 驱动（`start_livox.sh`），测试结束后已停止该驱动并确认 `/rslidar_points` 发布者恢复为 0。全程未发送任何运动指令。
  - 隔离 Faster-LIO：使用原厂 `c16.yaml` 原文 + 仅追加 `pcd_save.output_path=<会话目录>/lio_indoor_static.pcd` 生成隔离配置（程序回读校验其他参数逐项一致）；日志确认 `Using C16 Lidar`、`lidar_type 4` 与正常结束保存；PCD 保存在独立会话目录（7,137,563 字节，SHA256 `ec399b89...`），未写入原厂地图目录；Faster-LIO 自身轨迹文件 581 行。
  - GNSS Bridge 与同步记录器运行于 ROS_DOMAIN_ID=0，记录：
    - `odometry.jsonl`: 331 条，frame `camera_init` / child `body`；
    - `path.jsonl`: 329 条；`fix/heading/status/time_reference` 各 38 条（实时 RTK 全程 `RTK_FIXED`，38/38 position_valid=true 且 heading_valid=true）；
    - 时间戳实测：LIO header 戳为 steady 时钟域 1242.68–1275.68 s，本地接收 Unix epoch 为 1797471591–1797471628 s，`header - receive` 中位数 ≈ -1,797,470,348.62 s；与审计结论一致，CSV 同时保留 header 与本地接收时间，时间同步模块据此估计时钟偏差；
    - 导出 `lio_trajectory.csv`（331 行）和 `rtk_trajectory.csv`（38 行，带 `REAL_GNSS_DIAGNOSTIC_ONLY` 标签、`georeference_eligible=false`）。
  - rosbag2 原始录制：`bag/bag_0.db3`，153.0 MiB，时长 30.395 s，共 2,995 条消息，10 个话题全部录到：`/rslidar_points` 298、`/imu/data` 1677、`/Odometry` 301、`/path` 299、`/tf` 298、`/tf_static` 2、`/gnss/fix` 30、`/gnss/heading` 30、`/gnss/status` 30、`/gnss/time_reference` 30；`absent_topics=[]`。
  - 实时探针计数（2.5 s）：odometry 25、fix/heading/status/time_reference 各 2。
  - 停止流程：通过 SIGINT 依次停止 bag、recorder、bridge、LIO（LIO 正常保存 PCD/轨迹），无残留 `run_mapping_online`/`gnss_bridge`/`rtk_sync_recorder`/`ros2 bag record` 进程；本次启动的原厂雷达也已停止。
  - 原厂文件：检查前后 7 个关键文件（原厂地图 lite3.pcd、Faster-LIO 原厂二进制、c16.yaml、建图 launch、hdl launch、RTK 客户端/gnss.py）SHA256 全部一致。
  - 资源占用：测试前后内存总量 7,019,132 KB，可用内存 3,504,756 → 3,549,824 KB（无明显下降/泄漏）；loadavg 测试前 10.12/13.20/9.45、测试后 11.24/13.03/9.70。机器狗上原本运行的视觉检测进程（~67% CPU、~29% 内存）、RealSense（~55% CPU）与 transfer 进程是主要负载来源，我们的进程已全部退出。
  - 结果标记：`ok=true`、`reasons=[]`、`data_source=REAL_GNSS_DIAGNOSTIC_ONLY`、`mapping_session=null`、`georeference_eligible=false`、`outdoor_session=false`、`rtk_mapping_supported=false`；不生成任何地理参考文件。

## 4. 正式导航入口拒绝逻辑测试

- `bash scripts/factory_rtk_navigation.sh start nonexistent_map` → 退出码 2，`GEOREFERENCE_NOT_FOUND`（拒绝自动初始化）。
- `bash scripts/factory_rtk_navigation.sh start sim_isolated_test --georeference <SIMULATION_ONLY yaml>` → 退出码 2，`GEOREFERENCE_NOT_VALID`，原因包含 `data_source_not_real_mapping_session`、`simulation_data_forbidden`、`rtk_mapping_outdoor_only`、`extrinsics_unconfirmed` 等。
- 未执行正式室外导航；`navigation start --execute` 代码路径保留，但需要地图状态真正为 `VALID`（目前尚无真实室外建图与已确认外参）。

## 5. 测试期间的环境事件记录（如实说明）

- 09:27–09:37 期间，机器狗上一个非本次 RTK 测试启动的 `console_v2` UI 导航会话（`run_navigation.py` + 原厂 `hdl_localization` + Nav2 + Mid-360 驱动）在运行，`indoor-check` 检测到冲突并拒绝启动（前两次尝试分别记录了相对路径配置与 busy 进程问题，已修复并保留日志于 `rtk_stage1/results/jetson_attempts/`）。
- 经用户明确授权后，仅停止该遗留导航会话及其启动的雷达/导航进程（未触碰 transfer、Realsense、RTK 服务或其他进程），随后 `indoor-check` 一次通过。
