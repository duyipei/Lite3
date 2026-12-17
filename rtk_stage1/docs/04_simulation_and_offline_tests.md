# 任务六/七/十 B：离线模拟与算法自测试报告（SIMULATION_ONLY）

所有结果目录均带 `data_source: SIMULATION_ONLY`、`simulation_only: true`、`georeference_eligible: false`。

## 1. 单元测试与端到端仿真自测（虚拟机 + Jetson 均通过）

- 运行命令：`bash scripts/factory_rtk_mapping.sh self-test`（Jetson）/ `python3 -m rtk_stage1.self_test`（开发端）。
- 结果目录：
  - 虚拟机：`rtk_stage1/results/self_test_20261216_0915/`
  - Jetson：`rtk_stage1/results/self_test_jetson_20261217/`
- 单元测试：29 项全部通过（0 失败 0 错误），覆盖 WGS84/ECEF/ENU 转换与往返、四元数/SO(3)/SLERP、航向到 ENU yaw 转换（`Yaw_ENU = 90° - H` 与安装偏角）、外参解析与杆臂等效点、时钟偏差估计与时间插值/过期拒绝、异常样本过滤、鲁棒 SE(3) 配准、退化拒绝、状态机门禁、初始位姿生成与拒绝、GNSS Bridge 快照新鲜度/无效数据不伪造、非固定解不上报假位置、无效航向不输出 yaw 等。
- 仿真场景：已知 `R_true`（含 3°/-2.2° 倾斜与 42° 旋转）和 `t_true`，180 s 3D 轨迹，LIO 10 Hz 加位置/姿态噪声，GNSS 1 Hz 加定位噪声、时间偏差/延迟、天线杆臂、8% 异常点、RTK_FLOAT/超差差分龄期/NO_FIX 混合质量。
- 配准结果（`self_test_report.json`）：
  - 地理参考状态：`SIMULATION_ONLY`（`valid=false`，`georeference_eligible=false`）
  - 旋转误差：**0.0281°**；平移误差：**0.0174 m**
  - 内点 RMSE：0.0660 m；P95：0.1055 m；最大内点残差：0.1338 m
  - 内点数 144，配准剔除异常点 18，内点比例 0.889
  - GNSS 侧拒绝计数：`fix_type_not_allowed` 7、`diff_age_too_large` 6、`position_invalid` 5、`query_outside_trajectory` 1
  - 尺度：`scale_applied=1.0`（禁止非刚性/缩放）
- 模拟自动初始位姿：状态 `POSE_READY`，位置误差 **0.0145 m**，姿态误差 **0.0281°**，ENU 本体误差 0.0145 m；低质量航向被拒、NO_FIX 被拒、模拟地理参考用于生产模式被拒。
- 状态机门禁全部通过：
  1. `REAL_GNSS_DIAGNOSTIC_ONLY` 窗边数据 → `INSUFFICIENT_DATA`（`diagnostic_only_data_not_eligible`）
  2. 非室外 `REAL_MAPPING_SESSION` → `UNINITIALIZED`（`rtk_mapping_outdoor_only`，落实室外专用约束）
  3. 原厂 `gnss_extrinsics.yaml`（UNCONFIRMED）→ `EXTRINSICS_UNCONFIRMED`
  4. 时间同步校验失败 → `TIME_SYNC_INVALID`
  5. 共线退化轨迹 → `DEGENERATE_TRAJECTORY`
  6. 仅单元测试夹具模拟的“已确认外参 + 室外真实会话”路径 → `VALID` 且校验通过（`valid_path_fixture_only: true`，不写正式地图）
  7. PCD SHA256 篡改 → `pcd_sha256_mismatch` 检出
- 生成文件：`map_georeference_sim.yaml`、`matched_trajectory.csv`、`alignment_preview.png`、`sim_test_map.pcd`、`self_test_report.json`。

## 2. 隔离环境 `/initialpose` ROS 端到端测试（Jetson，ROS_DOMAIN_ID=97）

- 命令：`bash scripts/factory_rtk_navigation.sh relocalize sim_isolated_test`
- 结果目录：`rtk_stage1/results/relocalize_sim_20261217_v5/result.json`
- 隔离条件：`ROS_DOMAIN_ID=97`、`ROS_LOCALHOST_ONLY=1`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`，`production_initialpose_used=false`，发布话题 `/rtk_stage1_test/initialpose`，不接触正式 `/initialpose`。
- 5 项用例全部通过：
  1. **positive_simulation_publish**：收到 1 条 `PoseWithCovarianceStamped`（frame `map`），相对真值位置误差 0.0145 m、姿态误差 0.0281°，协方差为有限值，状态 `WAITING_FOR_RTK → POSE_PUBLISHED`。
  2. **production_refuses_simulation_georef**：生产模式加载 SIMULATION_ONLY 地理参考被拒（`REFUSED_GEOREFERENCE`，原因含 `georeference_not_valid`、`simulation_data_forbidden`、`data_source_not_real_mapping_session`、`rtk_mapping_outdoor_only`、`extrinsics_unconfirmed` 等），未发布任何位姿。
  3. **production_refuses_invalid_map**：无效/诊断数据地图被拒，未发布位姿。
  4. **low_quality_heading_refused**：航向标准差/基线不达标被拒（`REFUSED_HEADING`，`heading_std_too_large`, `baseline_too_short`），未发布位姿，无非零 yaw 回退。
  5. **test_mode_refuses_production_topic**：测试模式试图使用 `/initialpose` 被配置守卫拒绝（`REFUSED_CONFIG`）。

## 3. 已实现算法与约束要点

- 坐标：WGS84 经纬度 + 椭球高 → ECEF → ENU，原点固定写入 `map_georeference.yaml` 永久复用。
- 配准：完整三维刚体 SE(3)（`p_ENU = R p_MAP + t`，无缩放）；RANSAC + Huber-IRLS；几何可观测性/退化/likely 非刚性形变检查并输出残差、P95、分段残差。
- 时间同步：对 LIO steady 时钟域与 Unix 时钟/ GNSS 测量时间做鲁棒时钟偏差估计（中位数 + MAD + 最大残差门限）；位置线性插值 + 四元数 SLERP；轨迹外推拒绝、样本间隔/过期拒绝、GNSS 延迟合理区间检查；不使用行号匹配，不修改系统时钟。
- 天线外参：`gnss_extrinsics.yaml` 生产模板为 `UNCONFIRMED`（数值为 null，不编造）；`gnss_extrinsics_sim.yaml` 仅用于模拟测试并标记 `SIMULATION_ONLY`。杆臂补偿在配准（等效天线点）和初始位姿（减去 `R_enu_base * t_base_antenna`）两处实现。
- 航向：仅使用 UM982 双天线基线航向（`heading_definition: clockwise_true_north_ANT1_to_ANT2`），`Yaw_ENU = 90° - (H + install_offset)`；质量门槛默认 `heading_std_deg ≤ 5°`、`baseline_length_m ≥ 0.2 m`、解类型 `NARROW_INT`；无效时拒绝发布，不使用 yaw=0、不使用运动航迹角（`course_over_ground_deg` 在 Bridge 中置 null）。
- 数据资格：`REAL_GNSS_DIAGNOSTIC_ONLY` / `SIMULATION_ONLY` / `REAL_MAPPING_SESSION` 严格隔离；只有室外真实同步建图会话且外参确认、时间同步有效、配准合格才可能 `VALID`。
