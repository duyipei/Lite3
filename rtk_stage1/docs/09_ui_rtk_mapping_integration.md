# UI 原厂建图与室外 RTK 辅助建图集成说明

## 1. 在界面上的变化

"建图观测"页面 → "原厂一键建图"表单新增：

- 复选框 **"室外 RTK 辅助建图（仅室外）"**：勾选后表示使用 RTK 辅助建图流程；仅在室外允许使用。
- 复选框 **"已确认在室外开阔环境，RTK 当前为 Fixed 固定解"**：勾选 RTK 辅助建图后才可用，必须勾选才能点击开始。
- 状态文本 **RTK 辅助建图状态**：
  - 未勾选时显示"RTK 辅助建图未启用（仅原厂建图）"；
  - 勾选后提示室外/固定解要求；
  - 建图中每约 3 秒更新实时状态（`RTK_FIXED`、卫星数、差分龄期、已记录的 LIO 轨迹条数 / RTK 样本条数）；
  - 结束后显示地理参考状态（VALID/失败原因）与机载保存路径；
  - 阶段日志（检查/记录/分析/地理参考/警告/完成）同时写入下方详情和日志。
- **未勾选 RTK 时，原有"原厂一键建图"行为、参数、地图转换/同步流程完全不变**。

## 2. 勾选 RTK 后的完整流程

1. 桌面 `scripts/factory_mapping.py --ui-worker ... --rtk --rtk-outdoor` 启动（`--rtk` 缺少 `--rtk-outdoor` 直接拒绝；脚本入口再次强制室外确认）。
2. 前置检查：原厂雷达/IMU、原厂命名建图入口检查（原有 PREFLIGHT）；随后在 Jetson 上启动 RTK sidecar（`stage1_cli.py ui-sidecar start --outdoor`）：
   - 强制检查 `lite3-rtk-client.service`、`lite3-rtk-tunnel.service` 为 active；
   - 读取 `/run/lite3-rtk/latest.json`，要求快照新鲜、定位有效且 `fix_type=RTK_FIXED`；否则在启动建图前明确报错（不会进入建图、不会改动地图目录）；
   - 启动 `gnss_bridge`（`REAL_MAPPING_SESSION`、`mapping_session=<地图名>`、`georeference_eligible=true`）；
   - 启动 `rtk_sync_recorder`（写出 `/Odometry`、`/path`、`/gnss/fix`、`/gnss/heading`、`/gnss/status`、`/gnss/time_reference` JSONL，带 `REAL_MAPPING_SESSION` 标签）；
   - 后台等待原厂 Faster-LIO 发布 `/Odometry` 后自动启动 `ros2 bag record` 录制原始话题（`/rslidar_points`、`/imu/data`、`/Odometry`、`/path`、`/gnss/*`、`/tf`、`/tf_static`）。
3. 原有原厂命名建图流程照常启动原厂 Faster-LIO（原厂算法/配置/二进制不变，PCD 隔离仍沿用原厂命名建图备份/恢复机制）；界面继续显示原厂点云/轨迹/IMU 初始化进度，同时 RTK 状态文本实时更新。
4. 点击"结束建图并生成地图"后：原厂 Faster-LIO 正常保存 PCD 并恢复原厂地图目录；随后自动停止 RTK sidecar（依次停止 rosbag、recorder、bridge，写 `stop_result.json`），完成原有的 PCD 下载、虚拟机 my_octomap 转换、Galactic map_server 回读、机载三件套同步与校验。
5. 地图同步完成后自动计算 RTK 地理参考（本地虚拟机，`build_georeference.py`，使用 `rtk_stage1/config/gnss_extrinsics.yaml` 当前估算外参、室外真实会话、时间同步/鲁棒 SE(3) 配准）：
   - 生成本地批次 `rtk/` 目录：`map_georeference.yaml`、`alignment_report.json`、`matched_trajectory.csv`、`lio_trajectory.csv`、`rtk_trajectory.csv`、`alignment_preview.png`、`gnss_extrinsics.yaml`、`lite3.pcd`；
   - 生成 `rtk/map_package/` 并上传到 Jetson `/home/ysc/lite3_patrol_project/rtk_stage1/maps/<地图名>/`（含 `lite3.pcd`、`map_georeference.yaml`、`gnss_extrinsics.yaml`、轨迹 CSV、报告、预览图，以及本次转换出的 `<name>.pgm/<name>.yaml`；上传后核对 SHA256）；
   - 地理参考状态（VALID 及假设/警告信息、匹配样本数、RMSE 等）通过界面状态文本/日志显示；
   - 若地理参考未通过（如 RTK 中途失锁导致样本不足、退化轨迹、配准失败），**不会丢失已生成的地图三件套**，界面显示 `RTK_WARNING` 及原因，本地 `~/Lite3_Factory_Maps/<name>/rtk/result.json` 保留诊断。
6. 续跑（"继续上次批次"）：若批次启用了 RTK 且尚未完成地理参考，续跑会自动停止可能残留的 sidecar、收集记录并补算/上传地理参考。

## 3. Jetson 端 sidecar 命令（由 UI 流程自动调用，也可手工排查）

```bash
# 启动（必须显式 --outdoor；要求 RTK 服务 active 且当前 RTK_FIXED）
python3 /home/ysc/lite3_patrol_project/rtk_stage1/scripts/stage1_cli.py ui-sidecar start \
  --name <地图名> --token <批次令牌> --outdoor
# 状态（实时 RTK 与录制计数，供 UI 轮询）
python3 .../stage1_cli.py ui-sidecar status --token <批次令牌>
# 停止并汇总（幂等；先停 rosbag/recorder/bridge）
python3 .../stage1_cli.py ui-sidecar stop --token <批次令牌>
```

数据目录：`/home/ysc/lite3_patrol_project/rtk_stage1/results/ui_mapping_rtk/<地图名>_<token>/`
（`metadata.json`、`recorded/*.jsonl`、`bag/`、`bridge.log`、`recorder.log`、`bag.log`、`state.json`、`stop_result.json`）。
最终地图包：`/home/ysc/lite3_patrol_project/rtk_stage1/maps/<地图名>/`；本地批次：`~/Lite3_Factory_Maps/<地图名>/rtk/`。

## 4. 约束与当前验证状态

- **RTK 建图仅限室外**：UI 勾选 + 确认框 + `--rtk-outdoor` + sidecar `--outdoor` 四层约束；缺少任一确认都会被拒绝。
- 建图前要求 RTK 服务 active 且 `RTK_FIXED`；若当前 `NO_FIX`/串口未连接/不是固定解，会在启动原厂建图前失败并显示具体原因。
- 未启用 RTK 时原流程零改动；所有原有 UI/建图测试保持通过（227 项 UI 测试全部通过）。
- 新增离线测试（`ui/tests/test_rtk_mapping.py` 6 项，全部通过）：
  - 未室外确认/缺少 `--rtk-outdoor` 被拒；
  - RTK 界面勾选/确认门控与传入进程参数；
  - RTK 状态/阶段事件显示；
  - `FactoryMappingProcess` 参数拼接与室外守卫；
  - 用模拟录音数据走通 `finalize_rtk_ui`：生成 `VALID` 地理参考（记录估算外参假设）、地图包打包与远端上传校验。
- 在 Jetson 上实测了 sidecar 拒绝路径：无 `--outdoor` 返回 `RTK_MAPPING_OUTDOOR_ONLY`；当前 RTK USB 未连接/`NO_FIX` 时返回 `RTK_NOT_FIXED` 并阻止建图；`ui-sidecar stop` 对不存在批次返回明确错误。
- **尚未实机验证**：由于当前机器狗 RTK USB 设备不在（`/dev/ttyUSB*` 不存在、`serial_connected=false`、`NO_FIX`），真实的"UI 勾选 RTK → 室外建图 → 生成地理参考"完整流程待接回 RTK 天线并在室外 RTK Fixed 条件下验证；本地已通过模拟录音数据完整验证了后半段（地理参考生成 + 地图包上传）以及全部前端交互逻辑。

## 5. 界面失败时的独立备份脚本

新增独立于界面的室外 RTK 原厂建图备份入口：`scripts/factory_rtk_mapping_backup.sh`（实现 `scripts/factory_rtk_mapping_backup.py`），支持 `start`（独立启动）、`save`（扫图中界面失败时请求正常保存并续跑）、`resume`（扫图后阶段失败续跑）、`status`、`backup`、`recover`（本机批次缺失时从机载恢复）。脚本在转换前把原始 PCD/RTK JSONL/manifest 复制到 `~/Lite3_Factory_Maps/.raw_backups/<name>__<batch>/` 并校验 SHA256，详细用法与验证状态见 `rtk_stage1/docs/10_rtk_mapping_backup_script.md`。
