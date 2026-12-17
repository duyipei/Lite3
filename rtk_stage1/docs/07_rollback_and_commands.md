# 故障回退命令

本阶段所有改动均位于项目独立目录，**没有修改任何原厂文件、systemd 服务配置或 RTK 客户端配置**。正常回退只需停止新增进程并可选择删除新增目录；原厂文件校验见最后。

## 1. 停止本阶段启动的进程（只按记录 PID 与命令标记停止，不误杀其他服务）

在 Jetson 上执行：

```bash
# 停止 RTK 辅助建图会话（按状态文件记录的 PID/命令行标记，先 SIGINT，等待保存 PCD/轨迹）
bash /home/ysc/lite3_patrol_project/scripts/factory_rtk_mapping.sh stop

# 停止自动初始位姿节点（由 navigation start --execute 启动的初始化工进程）
bash /home/ysc/lite3_patrol_project/scripts/factory_rtk_navigation.sh stop

# 查看建图状态与会话目录
bash /home/ysc/lite3_patrol_project/scripts/factory_rtk_mapping.sh status
```

手工核对残留（示例，只查看）：

```bash
ps -eo pid,etime,args | grep -E "run_mapping_online|lio_isolated.launch.py|gnss_bridge|rtk_sync_recorder|ros2 bag record|rtk_pose_initializer" | grep -v grep
```

若脚本状态文件丢失导致残留，确认上面列出的确为本次启动的进程后，向该 PID/进程组发送 SIGINT；**不要**用 `pkill -f Python/ros2` 之类的宽泛命令，也不要停止 `transfer_ros2.service`、`realsense_ros2.service`、`lite3-rtk-*.service` 或原厂传感器/导航进程（除非现场操作者另有授权）。

## 2. 恢复测试期间临时启动的原厂传感器

- `indoor-check` 如检测到 `/rslidar_points` 无发布者，会启动原厂 Mid-360 驱动（`start_livox.sh`），并在检查正常结束/异常清理时停止它（结果 JSON 的 `factory_lidar_stop`/`rslidar_publishers_after_lidar_stop=0`）。如中途异常残留：
  ```bash
  ps -eo pid,args | grep -E "start_livox.sh|msg_MID360_launch.py|livox_ros_driver2_node" | grep -v grep
  # 核对 PID 后：
  kill -INT <对应PID>
  ```
- 若现场希望雷达继续运行，直接重新执行原有 `start_livox.sh` 或既有 UI/流程即可；本阶段不改变这些入口。

## 3. 可选：移除本阶段部署文件（不影响原厂）

停止全部本次相关进程后，可删除新增的独立目录/脚本（不影响原厂文件）：

```bash
rm -rf /home/ysc/lite3_patrol_project/rtk_stage1 \
       /home/ysc/lite3_patrol_project/rtk_stage1_ws
rm -f /home/ysc/lite3_patrol_project/scripts/factory_rtk_mapping.sh \
      /home/ysc/lite3_patrol_project/scripts/factory_rtk_navigation.sh
```

（删除前如需保留结果，先 `rsync` 回开发端；虚拟机项目里的源码/备份/结果副本不受影响。）

## 4. 如原厂文件被误改：从本阶段备份恢复

虚拟机备份：`backups/factory_rtk_stage1_20261216T085926Z/rootfs/`（584 文件主备份 + `supplement_build/rootfs/` 766 项 build 产物，SHA256 基线 `remote_baseline.json`、`remote_baseline_build.json`）。恢复前先确认目标路径，示例（仅针对具体被改文件，不要整目录盲目覆盖）：

```bash
# 在虚拟机，以恢复某个文件为例（xx 为目标相对路径，如 home/ysc/lite_cog_ros2/system/map/lite3.pcd）
rsync -a --numeric-ids -e "ssh -F /dev/null -o UserKnownHostsFile=$PWD/recovery/known_hosts -o StrictHostKeyChecking=yes ... " \
  backups/factory_rtk_stage1_20261216T085926Z/rootfs/home/ysc/lite_cog_ros2/... \
  ysc@10.119.1.171:/home/ysc/lite_cog_ros2/...
```

注意：本阶段实际校验证明原厂文件**没有被修改**（见下），正常无需恢复。

## 5. 回退后核验

在虚拟机执行：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
python3 rtk_stage1/scripts/verify_factory_baseline.py
```

期望输出 `unchanged: true`（1,350 项全部一致，0 缺失 0 不匹配）；最新结果在 `rtk_stage1/results/factory_integrity_final.json`。在 Jetson 也可执行 `bash scripts/factory_rtk_mapping.sh verify-factory`（使用部署的 `factory_baseline_sha256.json`）。

服务状态核对（正常应为）：

```bash
systemctl is-active transfer_ros2.service realsense_ros2.service lite3-rtk-client.service lite3-rtk-tunnel.service
# 期望均为 active；nav.service 保持原状 inactive
```

## 6. 本阶段未修改/未触碰清单

- 未修改：原厂 Faster-LIO 源码/安装/配置、hdl_localization/NDT 配置、dr_nav2/Nav2 配置、原厂地图文件、Mid-360 驱动与 launch、`/opt/lite3-rtk` 客户端、systemd unit、系统时钟、RTK 账号/接收机模式。
- 未发送机器狗运动指令；未提交/推送 GitHub。
- 唯一一次停止非本阶段进程：经用户明确授权，停止遗留的 console_v2 UI 导航会话（`run_navigation.py`、其启动的 hdl_localization/Nav2/livox 驱动），未触碰其他服务。
