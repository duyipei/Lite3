# 独立于界面的室外 RTK 原厂建图备份脚本

## 1. 文件

- `scripts/factory_rtk_mapping_backup.sh`：入口（在虚拟机项目根目录运行）
- `scripts/factory_rtk_mapping_backup.py`：实现（复用 `scripts/factory_mapping.py` 的既有原厂建图、备份恢复、转换、回读、同步及 `build_georeference.py` 地理参考流程）
- `ui/tests/test_rtk_mapping_backup.py`：离线测试

脚本不修改任何原厂文件，不发送机器狗运动指令，不依赖 Qt/UI 进程；RTK 建图仍**仅限室外**，`start` 必须显式带 `--outdoor`，并在 Jetson 上由既有 sidecar 检查 RTK 服务与 `RTK_FIXED` 固定解。

## 2. 命令用法

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project

# 1) 完全独立于 UI 启动一次室外 RTK 原厂建图（新地图名）
bash scripts/factory_rtk_mapping_backup.sh start outdoor_map_001 --outdoor
# 交互提示确认室外/Fixed/静止后按回车开始。
# 扫码结束后：按 回车 或 Ctrl+C —— 脚本会通过机载已验证的 STOP_CAPTURE 路径
# 请求原厂建图正常保存（不会强杀进程），随后自动：
#   保存并恢复原厂地图目录 -> 下载/校验 PCD -> 原始数据备份 -> 转换 ->
#   Galactic map_server 回读 -> 上传地图三件套 -> RTK 地理参考/地图包上传。

# 2) UI 正在扫码时界面失败/卡死：请求原厂正常保存并完成后续全部流程
#    <name> 必须与 UI 输入框中的地图名称一致（例如 indoor_20261217_153000 或自定义名）
bash scripts/factory_rtk_mapping_backup.sh save <name>

# 3) 扫码已完成并保存，但 UI 在下载/转换/同步/RTK 地理参考阶段失败：继续完成批次
bash scripts/factory_rtk_mapping_backup.sh resume <name>

# 4) 查看本机批次/备份目录（--remote 时额外查询机载建图阶段与 RTK sidecar）
bash scripts/factory_rtk_mapping_backup.sh status <name> [--remote]
bash scripts/factory_rtk_mapping_backup.sh status

# 5) 手动把本地批次的原始与最终数据复制到独立备份目录
bash scripts/factory_rtk_mapping_backup.sh backup <name>

# 6) 本机批次目录丢失/损坏：从 Jetson 已完成任务恢复原始数据并继续完成批次
bash scripts/factory_rtk_mapping_backup.sh recover <name>
# 若机载存在多个已完成同名批次，需显式指定：
bash scripts/factory_rtk_mapping_backup.sh recover <name> --batch <机载批次目录名>
# 或明确选择最新完成批次：
bash scripts/factory_rtk_mapping_backup.sh recover <name> --latest
```

所有命令支持 `--robot <user@host>`（默认沿用批次记录的 Jetson 地址或 `ysc@10.119.1.171`）与 `--key <ssh私钥>`（留空时沿用 UI 相同的已保存认证/默认认证方式，不会输出凭据）。

## 3. 数据防丢机制

### 3.1 扫图过程中（UI 失败）

- 机载 `factory_named_maps.py` 的 `run_native` 对 `SIGHUP/SIGTERM/SIGINT` 都会向原厂 Launch 转发 `SIGINT` 并等待其正常退出；因此即使 UI 的 SSH 连接断开，机载建图也会走正常保存并在 `finally` 中恢复原厂地图目录（若进程仍在扫图，`save` 还会通过 `STOP_CAPTURE` 校验 PID/cmdline 后发送 `SIGINT`）。
- `save <name>` 的流程：
  1. 通过机载 `STOP_CAPTURE` 请求原厂正常保存（若已经保存则返回 `complete`）；
  2. 等待 `WAIT_CAPTURE` 并核对 PCD 名称/批次/SHA256/点数、原地图恢复记录；
  3. 调用与 UI 相同的 `run_batch(..., resume=True)` 完成 sidecar 停止、PCD 下载、转换、回读、同步与 RTK 地理参考。
- `resume <name>` 若发现机载仍处于 `capturing`，会**拒绝强杀或中断扫码**，并明确提示改用 `save <name>`。

### 3.2 扫图结束后（下载/转换/同步/地理参考失败）

- 扫图完成后的 PCD 已由机载原厂命名入口复制到 `results/factory_named_mapping_<name>_<时间>_<pid>/<name>.pcd`，原厂旧地图已恢复；该任务目录与 RTK sidecar 目录（`rtk_stage1/results/ui_mapping_rtk/<name>_<token>/`，含 `recorded/*.jsonl`、`bag/`、`stop_result.json` 等）均保留在 Jetson，不会被脚本删除。
- 在 `PCD_VERIFIED` 阶段（下载校验通过后、开始转换前），脚本先把以下原始数据复制到独立备份目录并记录 SHA256：
  - `raw/<name>.pcd`
  - `manifest.json`
  - `rtk/recorded/*.jsonl`、`rtk/meta/*.json`（从本机批次或机载 sidecar 同步）
  - 若有失败项写入 `backup.json` 的 `warnings`，不阻塞地图转换与安装（原始数据仍在 Jetson 和本地批次目录）。
- 批次完成后 `backup_final` 再把最终地图三件套（`final/map/<name>.pcd/.pgm/.yaml`）、最终 `manifest.json`、同步回执以及 `rtk/` 下的 `map_georeference.yaml`、`alignment_report.json`、轨迹 CSV、预览图和 `result.json` 一并复制并更新 `backup.json`。
- 备份位置：

  ```text
  ~/Lite3_Factory_Maps/.raw_backups/<name>__<batch>/
    backup.json
    manifest.json
    raw/<name>.pcd
    rtk/recorded/...
    rtk/meta/...
    final/map/<name>.pcd  # 与 raw/<name>.pcd 校验一致，优先硬链接同 inode
    final/map/<name>.pgm
    final/map/<name>.yaml
    final/rtk/...
    final/manifest.json
    final/sync_result.json
  ```

  `backup.json` 记录 `map_name`、`batch`、`pcd_sha256`、所有备份文件的 `bytes/sha256/source`、`remote_job_path`、`remote_rtk_dir`、`remote_rosbag_path`、`final_complete`、`rtk_result` 与 `warnings`。rosbag 目录默认不下载（体积大），路径记录在 `remote_rosbag_path`，始终保留在 Jetson 原位置。

### 3.3 本机批次目录丢失/损坏（`recover`）

- 查询 Jetson `results/factory_named_mapping_<name>_*` 中 `phase=complete`、原地图已恢复、`operator_stopped=true` 且 PCD SHA256/点数与 manifest 一致的批次；存在多个完成批次时必须用 `--batch` 或 `--latest`。
- 先将远端原始 PCD 与 RTK 记录下载到独立备份目录并校验，再重建本机 `~/Lite3_Factory_Maps/<name>/` 批次状态（含 `artifact` 和匹配到的 RTK sidecar 信息），继续走既有下载/转换/回读/同步/地理参考流程。
- 若本机同名目录已存在但缺少有效 `manifest.json`，**不会覆盖或删除**该目录；只完成原始数据备份并明确报错。

## 4. 约束与验证

- **仅室外**：`start` 缺少 `--outdoor` 直接返回码 2；未通过 sidecar 的 RTK 服务/固定解检查时不会启动原厂建图。
- 不修改原厂文件；不发送运动命令；不输出 RTK 账号密码或 SSH 私钥内容。
- UI 建图仍在运行时，`save`/`resume` 若遇到本批次本地锁被占用会明确提示等待，不会强杀另一个脚本进程；此时可先查看 `status <name> --remote` 或等待原 UI 后台进程收尾。
- 离线测试（`python3 -m unittest ui.tests.test_rtk_mapping_backup -v`）9 项全部通过：室外/交互终端守卫、`start` 的 RTK 参数与保存管道、原始/最终备份与校验、`save` 正常保存续跑、`resume` 拒绝中断正在扫图的批次、`recover` 远端恢复、防覆盖保护以及仅凭已确认室外的 sidecar 元数据才恢复 RTK 数据。相关既有测试（`test_rtk_mapping`、`test_factory_terminal`）同时通过。
- 当前尚未进行真机实测（测试时 Jetson `10.119.1.171:22` 连接超时）；首次实机建议先在室外按 `06_next_outdoor_test_manual.md` 完成 RTK 检查后，用新地图名执行 `start` 流程，再演练一次 `save`/`resume`/`recover`。
