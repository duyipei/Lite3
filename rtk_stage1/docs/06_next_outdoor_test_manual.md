# 下一次室外真实建图与自动初始定位操作手册

> 重要约束：**RTK 建图仅限室外使用，其他情况不支持**。`mapping start` 必须带 `--outdoor`。
>
> 2026-12-17 更新（详见 `08_relaxed_assumptions_policy.md`）：默认采用**实用放宽模式**——外参可以使用配置中的估算值（当前 `rtk_stage1/config/gnss_extrinsics.yaml` 已按 Mid-360 官方安装位置向后 20 cm、向上 30 cm 填为 `(-0.013, 0, 0.700) m`，标记 `UNCONFIRMED` 并记录假设/不确定度）；双天线短基线噪声航向默认放宽（std ≤30°、基线 ≥0.05 m）并做多帧圆周平滑，用于给 NDT 一个粗略初始 yaw。仍要求室外真实同步建图、时间同步有效、配准质量合格，且模拟/诊断数据不能冒充正式地图。

## 0. 出发前必须完成的准备（缺一不可）

1. **确认原厂文件未被改动（可选但推荐）**：在虚拟机执行
   ```bash
   cd /home/duyipei/Lite3_Projects/lite3_patrol_project
   python3 rtk_stage1/scripts/verify_factory_baseline.py
   ```
   期望 `unchanged: true`（1,350 项，0 不匹配 0 缺失）。
2. **外参（默认已有估算值，可继续优化）**：`rtk_stage1/config/gnss_extrinsics.yaml` 已填入基于官方 Mid-360 外参的估算值：主天线 `[-0.013, 0, 0.700] m`、`uncertainty_m=[0.10,0.10,0.10]`，`confirmed: false` / `status: UNCONFIRMED`。默认放宽模式会直接使用该估算值，在 georeference/initializer 中标记 `assumed_zero`/`assumptions`/`warnings` 并用不确定度放大协方差。若后续实测到精确外参，改为实测值并设 `confirmed: true`/`status: CONFIRMED` 即可；若希望严格要求实测外参，可在离线构建时加 `--strict-extrinsics` 或设置 `heading_mode: strict`、`allow_assumed_extrinsics: false`。同步到机器狗：
   ```bash
   # 在虚拟机把填好的外参同步到机器狗
   rsync -a -e "ssh -F /dev/null -o UserKnownHostsFile=recovery/known_hosts -o StrictHostKeyChecking=yes ..." \
     rtk_stage1/config/gnss_extrinsics.yaml ysc@10.119.1.171:/home/ysc/lite3_patrol_project/rtk_stage1/config/
   ```
   （如现场直接在 Jetson 编辑该文件亦可。）
3. **双天线航向（已放宽）**：默认 relaxed 门槛 `heading_std_deg ≤ 30°`、`baseline_length_m ≥ 0.05 m`、解类型 `NARROW_INT/NARROW_FLOAT`；节点对最近 5 帧有效航向做圆周平均后作为粗略初始 yaw，并按原始航向标准差增大 yaw 协方差，NDT 负责精细收敛。当前硬件实测基线约 0.08 m、std 约 7–20° 在默认模式下可用。若仍出现航向被拒或 NDT 无法收敛，可配置 `fallback_map_yaw_deg`（人工给地图粗略 yaw）或改用原厂 RViz 2D Pose Estimate 人工初始化。严格模式（`heading_mode: strict`, ≤5°/≥0.2 m/NARROW_INT）仍保留可用。
4. **硬件与网络**：
   - 机器狗电量充足、急停与现场操作者就位；遥控器/原有运动控制保持原厂方式（本阶段脚本不发送任何运动指令）。
   - RTK：`lite3-rtk-tunnel.service`、`lite3-rtk-client.service` active；NTRIP 认证正常；UM982 串口 by-id 存在且唯一。
   - 机器狗放在室外开阔处，天线朝向开阔天空，等待 `RTK_FIXED` 稳定（建议至少连续 30 s）。
5. **确认没有其他建图/导航进程冲突**：`rtk_pose_initializer`/`indoor-check`/`mapping` 都会检查；如 UI 已开导航需先停止。

## 1. 室外 GNSS 与接口现场检查

在 Jetson（或经 SSH 到机器狗）执行：

```bash
cd /home/ysc/lite3_patrol_project
bash scripts/factory_rtk_mapping.sh gnss-check --duration 5
```

验收标准：
- 输出“总体接口检查：通过”（退出码 0）；
- `fix_type=RTK_FIXED`、`position_valid=true`、HDOP 合理、`diff_age_s` 约 1 s、`satellites_used` 足够；
- Bridge 四个话题均有消息、一致性全 true（椭球高字段、GNSS 测量时间与本地接收时间、航向标志一致）；
- 记录本次结果目录到测试日志；若双天线航向门槛 `usable=false`，自动初始化将不可用（记录实际数值，不修改接收机工作模式/账号）。

## 2. 室外 RTK 辅助建图（原厂 Faster-LIO 隔离副本）

```bash
cd /home/ysc/lite3_patrol_project
bash scripts/factory_rtk_mapping.sh start MAP_ID --outdoor
```

- **必须带 `--outdoor`**；不带时脚本直接拒绝并退出 2。`MAP_ID` 只允许字母/数字/下划线/短横线，长度 1–64，且不能与已有地图/会话冲突（建议如 `lite3_outdoor_20261218_01`）。
- 脚本会：
  1. 检查 RTK 服务与总线无冲突；
  2. 在 `rtk_stage1/maps/<MAP_ID>/session_<UTC>/` 建立会话目录并写入 `metadata.json`（`data_source: REAL_MAPPING_SESSION`、`mapping_session: MAP_ID`、`outdoor_session: true`、`georeference_eligible: true`）；
  3. 用原厂 `c16.yaml` 原文 + 仅追加 `pcd_save.output_path=<session>/lite3.pcd` 的隔离配置启动无 RViz 原厂 Faster-LIO（独立 overlay 二进制）；
  4. 启动 GNSS Bridge（`REAL_MAPPING_SESSION`、`mapping_session=MAP_ID`、`georeference_eligible=true`）；
  5. 启动 `rtk_sync_recorder`（录制 `/Odometry`、`/path`、`/gnss/*` 等为 JSONL）与 rosbag2 原始录制（`/rslidar_points`、`/imu/data`、`/Odometry`、`/path`、`/gnss/*`、`/tf`、`/tf_static`，仅录制当前存在的话题）；原厂雷达若未运行需按提示启动（或先用现有原厂流程启动机器狗传感器）。
- 运行中监控：
  ```bash
  bash scripts/factory_rtk_mapping.sh status
  ```
  检查进程存活、当前 RTK 状态与记录的会话目录；建议每次看 `RTK_FIXED` 且差分龄期正常。
- **轨迹规划建议**：让机器狗（原厂遥控/UI 原本方式）沿包含转弯、不同朝向和高度变化的闭合/往返路线缓慢行走，轨迹要有足够二维展开（不要直线往返或原地静止），覆盖未来导航区域；尽量保持连续 `RTK_FIXED`，减少室内/遮挡段。记录任何必然的信号中断位置（会影响地图形变与配准残差）。
- 停止并保存（建议原厂方式平稳停下后执行）：
  ```bash
  bash scripts/factory_rtk_mapping.sh stop --extrinsics /home/ysc/lite3_patrol_project/rtk_stage1/config/gnss_extrinsics.yaml
  ```
  - 脚本通过 SIGINT 依次停止 rosbag、recorder、bridge、Faster-LIO（等待 Faster-LIO 最多 60 s 保存 PCD 和轨迹），不会强杀正常保存过程；不会停止并非本会话启动的传感器/服务。
  - 自动调用 `build_georeference`：从录制数据匹配 GNSS 测量时间与 LIO（时钟偏差估计 + 线性插值 + 四元数 SLERP + 过期/异常样本过滤 + 杆臂补偿），执行鲁棒 SE(3) 配准，生成文件在会话目录：`map_georeference.yaml`、`alignment_report.json`、`matched_trajectory.csv`、`lio_trajectory.csv`、`rtk_trajectory.csv`、`alignment_preview.png`、`lite3.pcd`、`gnss_extrinsics.yaml`。
  - 若状态为 `VALID`，自动将地图包复制提升到 `rtk_stage1/maps/<MAP_ID>/`。
  - 若状态不是 `VALID`，按 `rejection_reasons` 处理：
    - `EXTRINSICS_UNCONFIRMED`：外参未实测/未确认或文件不对；确认后离线重跑：
      ```bash
      python3 rtk_stage1/scripts/stage1_cli.py build-georeference \
        --session-dir /home/ysc/lite3_patrol_project/rtk_stage1/maps/<MAP_ID>/session_<UTC> \
        --extrinsics /home/ysc/lite3_patrol_project/rtk_stage1/config/gnss_extrinsics.yaml \
        --outdoor --out-dir /home/ysc/lite3_patrol_project/rtk_stage1/maps/<MAP_ID>
      ```
      或直接用 `rtk_stage1/scripts/build_georeference.py`（相同参数）。
    - `TIME_SYNC_INVALID`：检查录制长度、时间戳连续性、是否时钟跳变；不要修改系统时钟后再采旧数据。
    - `INSUFFICIENT_DATA`：匹配样本太少（RTK 未固定/轨迹太短/中断太多），补齐后重新室外采集。
    - `DEGENERATE_TRAJECTORY`：轨迹近似直线/静止/空间范围太小，重新规划含转弯和高度变化的路线采集。
    - `ALIGNMENT_FAILED`：检查 `alignment_report.json` 的残差 RMSE/P95、内点比例、分段残差（局部形变）、外参/杆臂/时间同步；不得用缩放/非刚性变换掩盖。
- 关于 PGM/YAML 导航栅格：本阶段自动产物以地理参考与 PCD/轨迹/报告为主；若 Nav2 需要 `lite3.pgm/lite3.yaml`，沿用现有项目/原厂独立流程从会话 PCD 生成并放入同一地图包，保持原厂 PCD/PGM/YAML 源文件不变。

## 3. 室外自动初始定位（RTK 自动代替手动画 2D Pose Estimate）

前置：`rtk_stage1/maps/<MAP_ID>/map_georeference.yaml` 状态 `VALID`，其中 `data_source=REAL_MAPPING_SESSION`、`outdoor_session=true`、`georeference_eligible=true`、`time_sync.valid=true` 且非 simulation；放宽模式下 `extrinsics.status` 可为 `ASSUMED_ZERO_UNCONFIRMED`（`assumed_zero=true`，使用估算外参并增大协方差），但若设 `allow_assumed_extrinsics=false` 则仍需 `CONFIRMED`；地图包内 `lite3.pcd` 的 SHA256 与文件一致；`gnss-check` 显示双天线航向在 relaxed 门槛下 `usable=true`（否则使用 `fallback_map_yaw_deg` 或人工初始化）。

1. **只读校验（不发布任何位姿）**：
   ```bash
   bash scripts/factory_rtk_navigation.sh start MAP_ID --georeference /home/ysc/lite3_patrol_project/rtk_stage1/maps/MAP_ID/map_georeference.yaml --extrinsics /home/ysc/lite3_patrol_project/rtk_stage1/maps/MAP_ID/gnss_extrinsics.yaml --pcd /home/ysc/lite3_patrol_project/rtk_stage1/maps/MAP_ID/lite3.pcd
   ```
   默认不加 `--execute` 为干跑：校验通过输出 `VALID_GEOREFERENCE_READY` 与计划（退出码 0）；任何状态不合法均退出码 2 并给出原因。
2. **启动原厂定位/导航**：用现有原厂/项目入口（例如原 UI 或 `navigation/start_factory_nav_headless.sh MAP_ID` 所加载的对应地图，或按现场联调确认的方式加载该地图包 `lite3.pcd`）启动 `hdl_localization`（NDT_OMP/DIRECT1，`specify_init_pose=False`）与 Nav2；确认 `map` 话题、`map -> base_link` TF 链路和 `/status`（`hdl_localization/ScanMatchingStatus`）存在。首次使用新地图包时需现场核对原厂定位入口指向的 PCD 一致。
3. **启动 RTK 自动初始位姿节点**（会向原厂 `/initialpose` 发布一次 `PoseWithCovarianceStamped`，frame `map`）：
   ```bash
   bash scripts/factory_rtk_navigation.sh start MAP_ID --georeference /home/ysc/lite3_patrol_project/rtk_stage1/maps/MAP_ID/map_georeference.yaml --extrinsics /home/ysc/lite3_patrol_project/rtk_stage1/maps/MAP_ID/gnss_extrinsics.yaml --pcd /home/ysc/lite3_patrol_project/rtk_stage1/maps/MAP_ID/lite3.pcd --execute
   ```
   - 节点要求：连续 `required_consecutive_fixes`（默认 3）个新 RTK 固定解样本、GNSS 数据与航向最新且未过期、航向满足门槛、外参与地理参考校验通过；发布成功后状态 `POSE_PUBLISHED`，并订阅原厂 `/status` 在 `has_converged=true` 时报告 `NDT_CONFIRMED`。
   - 实际调试可查看节点日志与状态话题 `/rtk_stage1/initializer_status`（JSON）。
   - **机器狗在确认 NDT 收敛前不得移动**；若长时间未收敛/被拒绝，回退到原厂 RViz 2D Pose Estimate 人工初始化流程。
4. **结束/回退**：
   ```bash
   bash scripts/factory_rtk_navigation.sh stop     # 只停止本脚本启动的 initializer 进程
   ```
   原厂定位/导航按其既有方式停止。

## 4. 室外验收记录清单

- [ ] 室外 `gnss-check` 结果目录及摘要（真实 `RTK_FIXED`、Bridge 一致性通过、航向门槛实测结果）
- [ ] 外参实测记录（数值、测量方式、确认人/日期）与 `gnss_extrinsics.yaml`（CONFIRMED）
- [ ] 建图会话目录：`metadata.json`（outdoor_session=true）、`lio.log`、`bag_info`、rosbag2、录制 JSONL
- [ ] `map_georeference.yaml`（状态 VALID、PCD SHA256、ENU 原点、SE(3) 变换、残差、样本数、数据来源、iso 模拟标记 false）
- [ ] `alignment_report.json`（RMSE/P95/内点比例/剔除计数/分段残差/可观测性）、`matched_trajectory.csv`、`alignment_preview.png`
- [ ] 自动初始定位：`navigation start` 干跑通过；`--execute` 后 `/rtk_stage1/initializer_status` 到 `POSE_PUBLISHED` 且 `/status` 报告 `has_converged`；或记录人工初始化回退原因
- [ ] 结束后 `verify_factory_baseline.py` 仍 `unchanged: true`
- [ ] 所有进程停止、无残留日志/状态

## 5. 明确禁止事项

- 室内/非室外使用 RTK 建图（脚本已强制拒绝 `start` 无 `--outdoor`）。
- 使用窗边 `REAL_GNSS_DIAGNOSTIC_ONLY` 或 `SIMULATION_ONLY` 数据生成/冒充正式 `VALID` 地图。
- 未测外参时手工把状态改成 `CONFIRMED`；用缩放/非刚性变换强行让配准“通过”。
- 在双天线航向不可靠时伪造 yaw=0 或用运动航迹角（COG）冒充机头方向。
- 修改原厂 Faster-LIO/NDT/Nav2/地图文件；修改系统时钟；修改 RTK 账号或接收机工作模式。
- 在本阶段流程内自动发送运动指令（建图路线仍由现场人员按原厂遥控方式操作）。
