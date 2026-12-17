# 原厂备份、隔离开发环境与文件清单

## 1. 原厂文件备份（2026-12-16）

- 备份目录（虚拟机项目内）：`backups/factory_rtk_stage1_20261216T085926Z/`
  - `rootfs/`：按 Jetson 绝对路径保存的原厂文件副本
  - `manifest.sha256`：584 个文件/符号链接的 SHA256 清单
  - `remote_baseline.json`：Jetson 侧原始路径、SHA256、大小、mtime、权限基线
  - `result.json`：备份汇总与校验结果
  - `paths.txt`：备份的 Jetson 源路径列表
- 备份范围：`slam/src/faster_lio`、`slam/src/faster_lio_interface`、`slam/install/faster_lio`、`slam/src/pcd2grid`、`nav/src/hdl_localization`、`nav/install/hdl_localization`、`nav/src/dr_nav2`、`system/scripts`、`system/map`（全量原厂地图）、`driver/mid360_ws/src`、Mid-360 安装 launch/config/lib、`/opt/lite3-rtk`、4 个相关 systemd unit，以及既有命名建图入口 `start_factory_mapping_named.sh`、`factory_named_maps.py`。
- 校验结果：584 项全部本地 SHA256 与远端基线一致（`verified: true`），缺失 0、不匹配 0，总大小 1,029,776,469 字节。详细日志：`rtk_stage1/results/backup_factory_stage1.log`。
- 备份脚本：`rtk_stage1/scripts/backup_factory_stage1.py`。

## 2. 独立开发环境结构

```text
lite3_patrol_project/
├── backups/factory_rtk_stage1_20261216T085926Z/
├── rtk_stage1/
│   ├── config/      gnss_extrinsics.yaml（UNCONFIRMED）、gnss_extrinsics_sim.yaml（SIMULATION_ONLY）、
│   │                factory_c16_reference.yaml（原厂配置参考副本）、stage1_defaults.yaml、
│   │                factory_baseline_sha256.json
│   ├── scripts/     stage1_cli.py、build_georeference.py、collect_real_gnss_window.py、
│   │                isolated_initializer_test.py、ros_probe.py、deploy_stage1.py、
│   │                backup_factory_stage1.py、verify_factory_baseline.py
│   ├── launch/      lio_isolated.launch.py（无 RViz 的独立 Faster-LIO 启动）
│   ├── tests/       test_core.py、test_registration_georef.py
│   ├── maps/        独立地图/会话输出目录（原厂地图目录不写入）
│   ├── results/     自测试、窗边 GNSS、室内静态检查、部署日志等
│   └── docs/        本阶段文档
├── rtk_stage1_ws/
│   └── src/
│       ├── rtk_stage1/          独立 ROS 2 包（纯 Python 核心库 + GNSS Bridge / initializer / recorder）
│       ├── faster_lio/          原厂源码隔离副本（仅新增 pcd_save.output_path 参数）
│       └── faster_lio_interface/ 原厂消息定义隔离副本
└── scripts/
    ├── factory_rtk_mapping.sh   RTK 辅助建图 / gnss-check / indoor-check / self-test 入口
    └── factory_rtk_navigation.sh relocalize（隔离模拟）/ start（正式导航入口）
```

- `rtk_stage1_ws` 在 Jetson 上独立编译（`rtk_stage1_ws/build`、`install`、`log`），不写入 `/home/ysc/lite_cog_ros2`。
- 原厂 Faster-LIO 的隔离副本与原厂唯一代码差异记录在 `rtk_stage1/docs/faster_lio_isolated_overlay.patch`：仅增加 `pcd_save.output_path` 参数并在为空时拒绝写入原厂路径。算法代码、全部算法参数与 `c16.yaml` 原值不变。
- 每次运行的隔离配置生成在会话目录中，内容为原厂 `c16.yaml` 原文加上一行 `pcd_save.output_path`，程序会回读校验其它参数逐项相等。
- 新增地图、录制和 georeference 输出写入 `rtk_stage1/maps/<MAP_ID>/session_<UTC>/`，保存时若状态为 `VALID` 才提升到 `rtk_stage1/maps/<MAP_ID>/`；原厂 PCD/PGM/YAML 内容不变。

## 3. 新增/修改文件清单

虚拟机仓库新增（不改动原有 UI/视觉目录）：

| 路径 | 用途 |
|---|---|
| `rtk_stage1_ws/src/rtk_stage1/` | ROS 2 包：`geodesy.py`、`transforms.py`、`heading.py`、`extrinsics.py`、`time_sync.py`、`registration.py`、`georeference.py`、`initial_pose.py`、`bridge_core.py`、`session_io.py`、`trajectory_io.py`、`png_preview.py`、`simulation.py`、`self_test.py`、`gnss_bridge_node.py`、`rtk_pose_initializer_node.py`、`sync_recorder_node.py` |
| `rtk_stage1_ws/src/faster_lio/` | 原厂 Faster-LIO 隔离副本（仅 PCD 路径参数化） |
| `rtk_stage1_ws/src/faster_lio_interface/` | 原厂消息定义副本 |
| `rtk_stage1/config/*`、`rtk_stage1/scripts/*`、`rtk_stage1/launch/*`、`rtk_stage1/tests/*`、`rtk_stage1/docs/*` | 配置、脚本、测试与文档 |
| `scripts/factory_rtk_mapping.sh` | 建图/检查入口（室外建图强制 `--outdoor`） |
| `scripts/factory_rtk_navigation.sh` | 初始定位隔离测试/正式导航入口 |

Jetson 部署位置：`/home/ysc/lite3_patrol_project/rtk_stage1/`、`/home/ysc/lite3_patrol_project/rtk_stage1_ws/`、`/home/ysc/lite3_patrol_project/scripts/factory_rtk_*.sh`。**未修改任何原厂文件**；最终一致性验证见 `rtk_stage1/results/factory_integrity_final.json`。

> 新增约束：RTK 建图仅在室外使用，其他情况不支持。`mapping start` 缺少 `--outdoor` 时直接拒绝（退出码 2）；`build_georeference`/状态机对非室外 `REAL_MAPPING_SESSION` 返回 `UNINITIALIZED` 并拒绝生成 VALID 地理参考；`indoor-check` 仅做室内静态链路检查，标记 `REAL_GNSS_DIAGNOSTIC_ONLY`，不产生任何地理参考。
