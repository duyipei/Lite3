# 实用放宽模式说明（2026-12-17 更新）

## 背景

现场设备条件：无法精确测量 RTK 天线外参；双天线基线受结构限制只能约 8 cm，航向噪声大。实际目标调整为：**利用 RTK Fixed 提供较准确的全球位置，投影到原厂地图坐标系给出初始位置提示，辅助原厂 NDT 做精细匹配**，不要求外参和航向达到计量级精度。

因此默认策略从“外参未确认/航向精度不足直接拒绝”改为下面“**显式假设 + 放宽门槛 + 如实记录 + 增大协方差**”模式；仍保留严格模式开关。

## 1. 外参：UNCONFIRMED 估算值默认可用

`rtk_stage1/config/gnss_extrinsics.yaml` 已填入估算值（**非实测**）：

- 参考云深处 Lite3 原厂 Mid-360 校准外参（来自原厂驱动 `MID360_config.json`：`x=187 mm, y=0, z=400 mm, pitch=18°`；项目 `visual_initialization.yaml` 注释同样记为 `t=(.187,0,.400)m`）。
- 估算规则（按用户提供）：
  - 向机器狗后部移动约 20 cm：`x = 0.187 - 0.200 = -0.013 m`
  - 比 Mid-360 高出约 30 cm：`z = 0.400 + 0.300 = 0.700 m`
  - `y = 0.0 m`
- 写入值：`primary_antenna.translation_m: [-0.013, 0.0, 0.700]`，`uncertainty_m: [0.10, 0.10, 0.10]`，`source` 字段说明来源，`confirmed: false`，顶层 `status: UNCONFIRMED`。
- `lio_body_to_base_link`: `[0,0,0]` / 单位四元数（依据 `/imu/data` 的 `frame_id=base_link`，未实测，`confirmed: false`）。
- `dual_antenna`: 基线长度 0.08 m（来自 RTK 实测 `baseline_length_m` 中位数），航向安装偏角假设 0°（未测）。
- 使用规则（`extrinsics.get_transforms(..., allow_assumed=True)`）：
  - 若配置中有数值（当前估算值），**直接使用这些数值**（不再强制归零）；
  - 只有缺失字段才回落到零（杆臂零/body 单位/偏角零）；
  - 结果标记 `status: ASSUMED_ZERO_UNCONFIRMED`、`assumed_zero: true`、`confirmed: false`，并在 `georeference`/初始位姿结果的 `assumptions` 与 `warnings` 中逐项列出哪些是估算/假设值；
  - 初始位姿协方差加入 `uncertainty_m²`（当前 0.1 m 每轴）；若配置未给 uncertainty 则默认 0.5 m。
- 地理参考和初始位姿默认接受该模式（`allow_assumed_extrinsics=True`）；原厂/用户若之后获得实测外参，只需更新 `gnss_extrinsics.yaml` 数值并设 `confirmed: true`/`status: CONFIRMED`，计算自动使用精确值。
- 仍可启用严格模式：`build_georeference.py --strict-extrinsics` 或调用 `build_georeference(..., allow_assumed_extrinsics=False)` / `validate_georeference(..., allow_assumed_extrinsics=False)`，此时外参 `UNCONFIRMED` 仍返回 `EXTRINSICS_UNCONFIRMED`。

> 估算误差来源与量级：天线真实位置相对估算 ±0.1 m；Faster-LIO body 若与 base_link 有偏差；双天线基线方向角未标定（影响初始 yaw 而非位置）。对 NDT 初始猜测（初始搜索半径 3 m）通常可接受，NDT 会完成精细收敛；若 NDT 未收敛，恢复人工 2D Pose Estimate。

## 2. 航向：默认放宽并平滑

- 默认 `heading_mode: relaxed`：
  - 接受门槛：`heading_std_deg ≤ 30°`、`baseline_length_m ≥ 0.05 m`、解类型 `NARROW_INT` 或 `NARROW_FLOAT`（`SOL_COMPUTED`/`NARROW_INT` 实测满足）。
  - 节点对最近 `heading_smooth_samples=5` 帧有效航向做**圆周平均**（`R = atan2(mean sin H, mean cos H)`）后再按 `Yaw_ENU = 90° - (H + install_offset)` 转地图朝向；原始 `heading_std_deg` 仍用于门槛和协方差（不缩小不确定性）。
  - 结果记录 `yaw_source: dual_antenna_heading`、`heading_mode: relaxed`、`warnings: [relaxed_dual_antenna_heading_used, ...]`，协方差中 yaw 方差按原始航向标准差计算（可能很大，如实反映“粗略初始 yaw”）。
- 可选完全人工回退：设置参数 `fallback_map_yaw_deg`（地图坐标系 yaw，度）。当航向无效或不满足门槛时使用该粗略朝向，并标记 `yaw_source: fallback_map_yaw`、按 `fallback_yaw_uncertainty_deg`（默认 45°）增大 yaw 方差。未配置回退且航向完全不可用时仍拒绝（不默默用 0°）。
- 严格模式仍可用：`heading_mode: strict`，恢复旧门槛 `≤5° / ≥0.2 m / NARROW_INT`。
- 当前硬件（基线约 0.08 m，航向 std 约 7–20°）在默认 relaxed 模式下会被接受为**粗略初始朝向**；如果实测航向偶尔超 30°，节点会拒绝并可在网络/卫星稳定后重试。

## 3. 仍然保留的安全/质量门禁

放宽的只是受硬件限制的外参和航向门槛，以下仍然强制：

- RTK 建图仅限室外（`start` 无 `--outdoor` 直接拒绝；非室外 `REAL_MAPPING_SESSION` 返回 `UNINITIALIZED/rtk_mapping_outdoor_only`）。
- `REAL_GNSS_DIAGNOSTIC_ONLY` / `SIMULATION_ONLY` 数据不能生成/冒充正式地图；正式地图仍要求 `REAL_MAPPING_SESSION` + `outdoor_session=true`。
- PCD SHA256 校验；地理参考状态必须 VALID；时间同步有效；配准质量/退化轨迹/非刚性检查；无 RTK_FIXED 不发布有效位置；NavSatFix 不伪造精度/协方差；不发送运动指令。
- 原厂文件、systemd、RTK 客户端配置不修改。

## 4. 配置与测试更新

- 默认参数见 `rtk_stage1/config/stage1_defaults.yaml` 的 `extrinsics` / `heading` / `initializer` 段。
- 初始位姿节点参数：`heading_mode`、`heading_max_std_deg`、`heading_min_baseline_m`、`heading_solution_types`、`strict_heading_*`、`heading_smooth_samples`、`allow_assumed_extrinsics`、`assumed_antenna_uncertainty_m`、`fallback_map_yaw_deg`、`fallback_yaw_uncertainty_deg` 等（默认即实用放宽模式）。
- 测试：
  - 单元测试 31 项全部通过（新增：模板估算外参 assumed 模式、噪声/短基线航向 relaxed 接受 + strict 拒绝 + fallback yaw、零假设外参状态机路径等）。
  - 离线自测新增 `extrinsics_assumed_zero_allowed` 门禁通过，其余仿真/门禁结果保持（`rtk_stage1/results/self_test_relaxed_20261217/`、Jetson `self_test_relaxed_jetson_20261217/`）。
  - 隔离 `/initialpose` 端到端测试新增生产模式用例：UNCONFIRMED 外参 + 噪声短基线航向（std=18.6°, baseline=0.085 m）在隔离域正常发布 1 条 `map` 帧初始位姿，状态标记 `extrinsics_assumed_zero=true`、`yaw_source=dual_antenna_heading`、`heading_mode=relaxed`（结果目录 `rtk_stage1/results/relocalize_relaxed_20261217_v3/`）。
  - 严格模式回归仍通过（`extrinsics_unconfirmed_strict_mode`、strict heading 拒绝用例）。
