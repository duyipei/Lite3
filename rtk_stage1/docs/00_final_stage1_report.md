# Lite3 第一阶段交付报告：原厂 Faster-LIO 地图地理配准与 RTK 自动初始定位

日期：2026-12-17（上海时间）。阶段范围：仅第一阶段（同步建图/地理配准 + RTK 自动初始位姿），未实现运行期 RTK 融合，未做室外运动测试。
新增项目约束：**RTK 建图仅限室外使用，其他情况不支持**（已在代码、状态机、脚本与文档中强制落实）。

> 2026-12-17 更新：根据现场反馈（无法实测外参、双天线基线受设备限制无法加长），默认策略已放宽为“估算外参 + 放宽平滑航向 + 增大协方差，辅助 NDT 精细定位”，详见 `08_relaxed_assumptions_policy.md`；原严格模式仍可通过配置/参数启用。

## 16 项交付索引

| # | 交付项 | 位置 / 结论 |
|---|---|---|
| 1 | 原厂 Faster-LIO 和 NDT 架构审计 | `rtk_stage1/docs/01_factory_audit_faster_lio_ndt.md`；关键发现：Mid-360 逐点时间戳被 C16Handler 忽略、无逐点去畸变；雷达/IMU/输出为 steady 时钟域；原厂 PCD 硬编码写原厂地图路径；hdl 通过 `/initialpose` 重置 NDT 并受 `/leg_odom2` 人工门限约束 |
| 2 | 原厂文件备份位置及 SHA256 | `backups/factory_rtk_stage1_20261216T085926Z/`（584 项主备份 + 766 项 build 补充，共 1,350 项，1,029,776,469 + 33MB）；本地/远端校验全部一致；manifest/基线见备份目录 |
| 3 | 独立开发环境路径 | 虚拟机：`rtk_stage1/`、`rtk_stage1_ws/`；Jetson：`/home/ysc/lite3_patrol_project/rtk_stage1/`、`.../rtk_stage1_ws/`、`.../scripts/factory_rtk_*.sh`；独立 build/install/log、独立地图/结果目录 |
| 4 | 新增/修改文件清单 | 详见 `02_backup_and_dev_environment.md` 第 3 节；新增 ROS 包 `rtk_stage1`（核心库 + 3 节点 + 自测）、Faster-LIO 隔离副本（仅 `pcd_save.output_path` 参数）、脚本/配置/测试/文档；未修改原厂文件 |
| 5 | GNSS Bridge 话题及消息字段 | `/gnss/fix` = `sensor_msgs/NavSatFix`（frame `wgs84`，altitude=椭球高，header.stamp=GNSS 测量时间，status 映射：RTK_FIXED/RTK_FLOAT→GBAS_FIX(2)、DGPS→SBAS_FIX(1)、SINGLE→FIX(0)、NO_FIX→-1 且位置 NaN，协方差仅用接收机报告值 `DIAGONAL_KNOWN`）；`/gnss/heading` = `std_msgs/String` JSON（valid、heading_deg、heading_std_deg、baseline_length_m、solution_status/type、heading_definition、gnss_time、received_at、age_s 等，无效时 null、不伪造 yaw）；`/gnss/status` JSON（fix_type、gga_quality、position_valid/data_valid/stale、serial/NTRIP/RTCM、卫星数/HDOP/差分龄期、精度、航向质量、totals、reasons、数据来源标签等）；`/gnss/time_reference` JSON（gnss_time、gnss_utc_tod、position/heading_received_at、system_minus_gnss_s、clock_consistent_with_gnss、本地发布系统时间等）。全部只读 `/run/lite3-rtk/latest.json`，不打开串口 |
| 6 | 窗边真实 GPS 测试报告 | `rtk_stage1/docs/03_real_gnss_window_test.md`；10 分钟连续采集与 Bridge 真实发布测试均完成 |
| 7 | 实际 RTK 状态和卫星数据 | 窗边 10 分钟：600/600 `RTK_FIXED`(Q=4)，20–24 颗使用/26–30 跟踪，HDOP 0.7–1.4，差分龄期 1.0 s，RTCM +505,232 B/+3,712 帧，无串口断连，静态位置标准差约 0.005/0.027/0.017 m；重启后现场检查经历 NO_FIX→SINGLE→RTK_FIXED 收敛，测试时 RTK_FIXED、23/26 颗、HDOP 1.5 |
| 8 | 双天线航向是否可用 | 通道真实有效、解析正确（`SOL_COMPUTED/NARROW_INT`，`heading_valid=true`），但当前基线仅 0.0705–0.0953 m、std 6.7–20.9°（中位 ~14°），**不满足质量门槛（≤5°、≥0.2 m），不可用于自动初始化**；节点会拒绝（`heading_std_too_large`,`baseline_too_short`），不使用 yaw=0/航迹角，保留人工初始化回退 |
| 9 | Faster-LIO 数据采集测试结果 | 室内静态 `indoor-check` 通过：隔离 C16 配置生效，PCD（7.14 MB）与轨迹保存到独立目录，Faster-LIO 未写原厂地图；recorder 得 `/Odometry` 331、`/path` 329、`/gnss/*` 各 38 条；rosbag2 153 MiB/30.4 s/2,995 条/10 话题全录；详见 `05_deployment_and_indoor_static_test.md` |
| 10 | SE(3) 模拟配准结果 | `04_simulation_and_offline_tests.md`：旋转误差 0.0281°、平移误差 0.0174 m、RMSE 0.066 m、P95 0.1055 m，剔除外点 18/162，尺度固定 1.0；退化轨迹/异常/门禁均验证；结果目录 `rtk_stage1/results/self_test_20261216_0915`、`self_test_jetson_20261217` |
| 11 | 自动初始位姿模拟测试结果 | 离线：位置误差 0.0145 m、姿态误差 0.0281°；隔离 ROS 端到端（DOMAIN 97）：正向发布 1 条 `PoseWithCovarianceStamped`（frame map）误差同上，4 项拒绝用例（生产模式拒绝模拟/无效地图、低质量航向拒绝、测试模式拒绝生产 `/initialpose` 话题）全部通过；结果目录 `rtk_stage1/results/relocalize_sim_20261217_v5/` |
| 12 | Jetson 部署结果 | 独立 overlay 三包编译安装成功（faster_lio_interface / faster_lio 隔离副本 / rtk_stage1），`ros2 pkg prefix` 正常；部署/测试中修复了 package.xml 邮箱、NavSatStatus.service 类型、初始化工导入、rclpy logger 级别、相对路径与 CLI 超时等问题；详见 `05_deployment_and_indoor_static_test.md` |
| 13 | 原厂文件未被修改证据 | `rtk_stage1/results/factory_integrity_final.json`：1,350 项（主备份 584 + build 补充 766）`unchanged: true`，missing 0、sha256_mismatches 0、metadata_changes 0、extra_files 0；室内测试前后关键文件哈希一致 |
| 14 | 尚未完成的室外测试清单 | 未进行：室外运动建图；校园真实 RTK+Faster-LIO 同步轨迹采集与正式地图地理配准；真实地图自动初始定位/NDT 自动重定位实测；室外导航测试；真实校园配准精度与厘米级误差独立测量；实测并确认外参；双天线基线调整后航向验收。均不得以当前室内/模拟数据冒充完成 |
| 15 | 下一次室外真实建图与自动定位操作手册 | `rtk_stage1/docs/06_next_outdoor_test_manual.md` |
| 16 | 故障回退命令 | `rtk_stage1/docs/07_rollback_and_commands.md` |

## 关键常用命令

```bash
# Jetson
cd /home/ysc/lite3_patrol_project
bash scripts/factory_rtk_mapping.sh self-test
bash scripts/factory_rtk_mapping.sh gnss-check
bash scripts/factory_rtk_mapping.sh indoor-check
bash scripts/factory_rtk_mapping.sh start MAP_ID --outdoor   # 仅室外，缺 --outdoor 直接拒绝
bash scripts/factory_rtk_mapping.sh status
bash scripts/factory_rtk_mapping.sh stop --extrinsics rtk_stage1/config/gnss_extrinsics.yaml
bash scripts/factory_rtk_navigation.sh relocalize sim_isolated_test   # 隔离模拟测试
bash scripts/factory_rtk_navigation.sh start MAP_ID [--execute]       # 非 VALID 一律拒绝
bash scripts/factory_rtk_navigation.sh stop

# 虚拟机校验原厂完整性
python3 rtk_stage1/scripts/verify_factory_baseline.py
```

## 结果文件位置（虚拟机项目）

- 自测/仿真：`rtk_stage1/results/self_test_20261216_0915/`、`self_test_jetson_20261217/`
- 窗边真实 GNSS：`rtk_stage1/results/real_gnss_window_test/window_20261216T090228Z/`、`gnss_check_20261217_v3/`
- 隔离初始定位：`rtk_stage1/results/relocalize_sim_20261217_v5/`
- 室内静态检查：`rtk_stage1/results/indoor_check_20261217_v3/`（完整 153 MiB rosbag 保留在机器狗同一会话目录的 `bag/` 下）
- 原厂完整性：`rtk_stage1/results/factory_integrity_final.json`
- 部署日志：`rtk_stage1/results/deploy_build.log`、`deploy_log.txt`

## 未泄露/未提交声明

- 文档与结果不包含 RTK 账号密码、SSH 私钥；窗边经纬度原始数据仅保存在受限结果目录，不在文档中展开。
- 未提交或推送 GitHub；未发送任何机器狗运动指令；原厂文件与 systemd/RTK 服务配置未改动。
- 测试期间停止过一个非本次启动的遗留 UI 导航会话，已获得用户明确授权，仅停止该会话进程及其启动的雷达/导航进程。
