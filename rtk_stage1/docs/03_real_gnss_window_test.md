# 任务三：室内窗边真实 UM982 GNSS 硬件与接口测试报告

- 数据标签：`data_source: REAL_GNSS_DIAGNOSTIC_ONLY`，`mapping_session: null`，`georeference_eligible: false`。
- 测试时间（UTC）：2026-12-16T09:02:28.902Z 至 09:12:28.941Z（上海时间 17:02–17:12，连续 10 分钟）。
- 天线位置：室内窗边；机器狗静止。未修改 RTK 账号、接收机模式、串口参数或任何服务配置；采集程序只读 `/run/lite3-rtk/latest.json`，不打开串口。
- 原始数据目录：`rtk_stage1/results/real_gnss_window_test/window_20261216T090228Z/`
  - `positions.jsonl`（600 条完整快照 + 本地接收时间）、`positions.csv`（同内容表格）、`summary.json`、`metadata.json`
  - 所有记录均带 `REAL_GNSS_DIAGNOSTIC_ONLY` / `mapping_session: null` / `georeference_eligible: false` 标签。

## 1. 实际获得的 RTK 状态和数据

| 指标 | 实测结果 |
|---|---|
| 定位状态（fix_type / GGA Quality） | 600/600 采样均为 `RTK_FIXED`（Quality=4）；`position_valid=true`、`data_valid=true`、`stale=false` 全部成立 |
| 唯一快照/GNSS 历元数 | 591 个唯一快照时间戳、591 个唯一 GNSS 历元（1 Hz 采集 600 次，约 3 次跨秒导致间隔 >1.5 s，最大 2.034 s，无 >2.5 s 中断） |
| 卫星数 | 参与定位 20–24（中位 22）；跟踪 26–30 |
| HDOP | 0.7–1.4 |
| 差分龄期 | 1.0 s（全窗口恒定） |
| 位置数据龄期（快照内） | 0.003–0.953 s；快照年龄 0.086–1.186 s |
| 椭球高与关系 | 海拔 H、大地水准面差 N、椭球高 h=H+N 字段完整解析；窗口内椭球高 82.16–82.26 m（静态变化约 0.10 m） |
| 位置稳定性（窗边静止） | ENU 标准差 E/N/U ≈ 0.005/0.027/0.017 m；最大水平偏离中心 0.116 m；相邻采样最大水平跳变 0.073 m |
| GNSS 时间与本地时钟 | `system_minus_gnss_s` 0.063–0.354 s；`clock_consistent_with_gnss=true` 全部成立；`position_received_at` 与 `heading_received_at` 均已记录 |
| NTRIP/RTCM | `caster_connected=true`、`ntrip_state=CONNECTED` 全部成立；鉴权失败 0；RTCM 写入字节增加 505,232 B（约 842 B/s），帧计数增加 3,712 帧 |
| 串口/持久化 | `serial_connected=true` 全部成立；`serial_disconnect_count=0`；`persistence_ok=true` 全部成立 |
| 接收机精度估计 | σ纬/经/高 中位数 0.0408 / 0.0157 / 0.0411 m（BESTNAVA，接收机 1σ 估计，非外部实测精度） |
| 观测质量 | 窗口内无 NO_FIX/SINGLE/DGPS/FLOAT 退化；进入窗口前客户端 events 记录曾经历 NO_FIX→SINGLE→DGPS→RTK_FIXED 收敛，进入固定解后保持稳定 |

## 2. 双天线航向实测结论

- 客户端在整个 10 分钟窗口内均报告 `heading_valid=true`、`heading_solution_type=NARROW_INT`、`heading_solution_status=SOL_COMPUTED`，`heading_deg` 有效解析（575 个不同值/600 采样）。
- 但实测质量为：
  - `heading_std_deg` 范围 6.70–16.71°（中位 14.28°，P5/P95 8.74/15.72°）；
  - `baseline_length_m` 仅 0.0705–0.0953 m（中位 0.0796 m）；
  - 航向角在 234°–277° 间随机抖动，圆周合成均值 261.9°、合成向量长度 R=0.994，等价圆周标准差约 6.2°。
- 结论：**UM982 双天线航向输出通道真实存在且可解析，但当前基线仅约 8 cm，航向标准差 7–17°，不满足自动初始定位的航向质量门槛（≤5° 且基线 ≥0.2 m）**。按阶段要求：
  - Bridge 如实发布 `heading_valid` 和原始 `heading_deg`/`heading_std_deg`/`baseline_length_m`，不伪造精度；
  - `rtk_pose_initializer` 实测配置下会拒绝该航向（`heading_std_too_large`、`baseline_too_short`），不使用 yaw=0，也不使用运动航迹角（COG）冒充机头方向，保留原厂人工初始化作为回退；
  - 需要在室外测试前检查/加长双天线基线或核实安装配置。

## 3. 数据使用边界

- 本报告和窗口数据仅用于验证 UM982 接收机、NTRIP/RTCM、GGA/UM982 协议解析、坐标与时间字段、GNSS Bridge 接口。
- 窗边坐标不作为校园地图 ENU 原点，不与历史 Faster-LIO 轨迹配对，不用于生成任何 `map_georeference.yaml`（状态机对 `REAL_GNSS_DIAGNOSTIC_ONLY` 直接返回 `INSUFFICIENT_DATA`）。

## 4. GNSS Bridge 真实发布补充测试（2026-12-17 01:25 UTC，Jetson）

- 命令：`bash scripts/factory_rtk_mapping.sh gnss-check --duration 4`，结果目录 `rtk_stage1/results/gnss_check_20261217_v3/`。
- 机器人重启后接收机先经历 `NO_FIX → SINGLE → RTK_FIXED` 收敛；测试时 `fix_type=RTK_FIXED`、`gga_quality=4`、`position_valid=true`，参与卫星 23、跟踪 26、HDOP 1.5、差分龄期 1.0 s；海拔 H=90.3802 m 与椭球高 h=82.0023 m 字段关系正确。
- Bridge 在 4 s 内真实发布：`/gnss/fix` 3 条、`/gnss/heading` 3 条、`/gnss/status` 3 条、`/gnss/time_reference` 3 条；NavSatFix header 时间戳等于 GNSS 测量时间，`position_covariance_type=2`（接收机报告的 ENU 对角协方差），`status.service=1` 为 GPS 服务位掩码，精确定位类型在 `/gnss/status` JSON 中完整保留。
- 一致性检查全部通过：`fix_status_valid`、`fix_altitude_matches_ellipsoid_height`、`latlon_finite`、`heading_valid_flag_consistent`、`fix_header_stamp_matches_gnss_time` 均为 true；接口检查总体通过（退出码 0）。
- 双天线航向：`valid=true`、`heading=259.6077°`、`heading_std_deg=18.5979°`、`baseline_length_m=0.085 m`、`SOL_COMPUTED/NARROW_INT`；自动初始化质量门槛拒绝（`heading_std_too_large`, `baseline_too_short`），不伪造航向、不使用 yaw=0 或航迹角。
- 所有发布消息均带 `data_source=REAL_GNSS_DIAGNOSTIC_ONLY`、`mapping_session=null`、`georeference_eligible=false`。
