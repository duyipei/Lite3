# 任务一：原厂 Faster-LIO / Mid-360 / hdl_localization 架构审计（只读）

审计时间：2026-12-16（上海时间）。全部为只读审查，原厂文件未修改。

## 1. 运行环境

- Jetson：`lite`，NVIDIA Jetson Xavier NX，Ubuntu 20.04.6，ROS 2 Foxy，Python 3.8.10，用户 `ysc`。
- 工作空间：`/home/ysc/lite_cog_ros2/`。
- 当前 active 服务：`transfer_ros2.service`、`realsense_ros2.service`、`lite3-rtk-client.service`、`lite3-rtk-tunnel.service`；`nav.service` inactive。
- 当前运行传感器：`livox_ros_driver2_node`（remap `/livox/lidar -> /rslidar_points`，frame `rslidar`，10 Hz）、`motion_receiver`（发布 `/imu/data`，frame `base_link`，200 Hz）、RealSense。

## 2. Faster-LIO 实际版本与配置

| 项目 | 实测值 |
|---|---|
| 源码 | `/home/ysc/lite_cog_ros2/slam/src/faster_lio/` |
| 安装可执行 | `/home/ysc/lite_cog_ros2/slam/install/faster_lio/lib/faster_lio/run_mapping_online` |
| 启动方式 | `ros2 launch faster_lio mapping_c16.launch.py`；节点名 `faster_lio_online`，可执行 `run_mapping_online` |
| 配置文件 | `slam/install/faster_lio/share/faster_lio/config/c16.yaml`（与源码 config 逐字节一致） |
| 配置 SHA256 | `3cbfd88139dd37dd30337ab8de7b147bd3917adb4258a7f2cddfc9181971a1fa` |
| Launch SHA256 | `31fa711b1562988820d3d93b9ae03a1db20eed2fc8f8dfd215749f9fe4f8fc6d` |
| `laser_mapping.cc` SHA256 | `e04fc967ac53fdc16ef642db83b98cbae427f5c2516242c06cdb38f70767bf48` |
| `pointcloud_preprocess.cc` SHA256 | `8c4512cf351613dcb6fee58bca9cf267f192f736be6c2b47b111465624f21717` |

关键参数（`c16.yaml`）：

- `common.lid_topic: /rslidar_points`，`common.imu_topic: /imu/data`，`common.time_sync_en: true`
- `preprocess.lidar_type: 4`（走 `C16Handler`），`scan_line: 16`，`blind: 1.0`，`time_scale: 1e-3`
- `mapping.extrinsic_T: [0.075, 0.0, 0.023]`，`extrinsic_R` 为绕 Z 轴 90° 的矩阵；`extrinsic_est_en: true`
- `publish.path_publish_en: false`，`scan_publish_en: true`，`scan_bodyframe_pub_en: true`
- `pcd_save.pcd_save_en: true`，`pcd_save.interval: 0`（仅退出时保存一个 PCD）；`path_save_en: true`
- `ivox_grid_resolution: 0.3`，`ivox_nearby_type: 18`

## 3. 话题、坐标系、时间戳、输出

| 项目 | 实测结果 |
|---|---|
| 激光输入 | `/rslidar_points`，`sensor_msgs/msg/PointCloud2`，唯一发布者 `livox_lidar_publisher`，frame_id `rslidar`，约 10 Hz（5 s 内 50 帧） |
| IMU 输入 | `/imu/data`，`sensor_msgs/msg/Imu`，唯一发布者 `motion_receiver`，frame_id `base_link`，约 200 Hz（5 s 内 1000 条）。另存在 `/livox/imu`（frame `livox_frame`，200 Hz，Unix 时间戳），Faster-LIO 不订阅 |
| 位姿输出 | `/Odometry`（`nav_msgs/msg/Odometry`），`header.frame_id=camera_init`，`child_frame_id=body`；同时发布 TF `camera_init -> body` |
| 轨迹话题 | `/path`（`nav_msgs/msg/Path`，frame `camera_init`）。原厂 `c16.yaml` 中 `path_publish_en: false`，因此正常运行时不发布 `/path`；轨迹仍保存在进程内并在退出时写入 `./Log/traj.txt`（`#timestamp x y z q_x q_y q_z q_w`） |
| 点云输出 | `/cloud_registered`（world）、`/cloud_registered_body`（body frame）等 |
| 时间基准 | `/rslidar_points.header.stamp` 与 `/imu/data.header.stamp` 为 `CLOCK_MONOTONIC`（boot/steady 时钟，实测约 2416 s），**不是 Unix epoch**（系统时间约 1797411429 s）。Faster-LIO 输出 `/Odometry` 时间戳沿用该时钟域。 |
| PCD 保存 | 原厂硬编码 `/home/ysc/lite_cog_ros2/system/map/lite3.pcd`（`laser_mapping.cc` 第 826、943 行）；SIGINT 退出时 `Finish()` 写入。独立副本仅增加 `pcd_save.output_path` 参数实现路径隔离，见 `faster_lio_isolated_overlay.patch` |
| 地图坐标系 | Faster-LIO 的 `camera_init`，PCD 点坐标与 `camera_init` 一致；原厂 hdl_localization 将 PCD 作为 NDT globalmap，对应其 `map` 帧（`/initialpose` 使用 `map` 帧） |

## 4. Mid-360 适配审计结论（证据，不修改原厂算法）

1. **实际消息字段**：`/rslidar_points` 为 `PointCloud2`，width=21120，height=1，point_step=26，字段为 `x/y/z/intensity`（float32，offset 0/4/8/12）、`tag`（uint8，offset 16）、`line`（uint8，offset 17）、`timestamp`（PointField 声明为 FLOAT64，offset 18）。驱动源码 `lddc.cpp` 中该字段实际是 `LivoxPointXyzrtlt.timestamp`（`uint64_t`），单位为纳秒且已减去帧 `base_time`：实测点 0 为 0，最后点约 103.6 ms，覆盖约 100 ms 帧周期。
2. **驱动时间戳**：`lddc.cpp` 的 `InitPointcloud2Msg` 在 ROS2 下使用 `rclcpp::Clock(RCL_STEADY_TIME).now()` 作为 `header.stamp`，因此点云时间戳为 steady 时钟域。
3. **Faster-LIO 预处理未使用 Mid-360 逐点时间**：`c16.yaml` 使用 `lidar_type: 4` -> `C16Handler`。`leishen_ros::Point` 结构只注册 `x y z intensity`，`C16Handler` 不读取 `tag/line/timestamp`，也不设置 `added_pt.curvature`（`PointType=pcl::PointXYZINormal`，逐点时间字段保持 0）。
4. **影响**：
   - 所有点的 `curvature=0`，`SyncPackages()` 中 `points.back().curvature/1000 < 0.5*lidar_mean_scantime_` 恒成立（`lidar_mean_scantime_` 默认 0.0），`lidar_end_time_ = lidar_bag_time_`（取消息 header 时间）。点云去畸变按逐点时间分箱的逻辑实际不生效，等效于忽略帧内运动畸变；
   - `preprocess.scan_line: 16`、`time_scale: 1e-3` 在 C16 路径中不被使用；
   - `common.time_sync_en: true` 只会在激光与 IMU header 时间差 >1 s 时做一次性自同步补偿（`timediff_lidar_wrt_imu_ = lidar + 0.1 - imu`）；实测两者均在 steady 时钟域且量级一致，不是与 GNSS 的外部时间同步。
5. **外参/坐标**：Faster-LIO 配置内 LiDAR→IMU 外参为 `[0.075,0,0.023]` 与绕 Z 90° 旋转；运行中的 Mid-360 launch 发布静态 TF `base_link -> rslidar` 全 0（identity）。原厂 hdl launch 源码中存在一个 `0.16,0,0.47,yaw=1.57` 的静态 TF 函数，但 `generate_launch_description()` 未加入，实际运行时以驱动 launch 的 identity TF 为准。
6. **处理方式**：按要求仅记录证据与影响，未修改原厂 Faster-LIO 算法、驱动或配置。独立工作空间副本只把硬编码 PCD 输出路径改为参数 `pcd_save.output_path`（默认空；为空时拒绝写入原厂路径），算法和全部参数逐字节一致。

## 5. 原厂 hdl_localization + NDT 初始化流程

| 项目 | 实测值（源码配置） |
|---|---|
| Launch | `nav/src/hdl_localization/launch/lite_localization.launch.py`（安装副本与源码一致） |
| 地图 PCD | `/home/ysc/lite_cog_ros2/system/map/lite3.pcd`（参数 `globalmap_pcd`） |
| 节点 | `hdl_localization_composition`，参数 `odom_child_frame_id: base_link`、`use_imu: true`、`cool_time_duration: 2.0`、`enable_robot_odometry_prediction: false`、`t_diff: 0.25` |
| 配准 | `reg_method: NDT_OMP`，`ndt_neighbor_search_method: DIRECT1`，`ndt_neighbor_search_radius: 3.0`，`ndt_resolution: 1.5`，`downsample_resolution: 0.5` |
| 初始化 | `specify_init_pose: False`、`use_global_localization: False`；`/initialpose` 类型为 `geometry_msgs/msg/PoseWithCovarianceStamped`，frame_id 建议 `map`（回调本身不校验 header.frame_id/时间戳/协方差） |
| 输入 | `/velodyne_points` remap 到 `/rslidar_points`，`/gpsimu_driver/imu_data` remap 到 `/imu/data`；另订阅 `/globalmap`、`/initialpose`、`/leg_odom2` |
| /initialpose 处理 | `InitialPoseCallback` 重置 `PoseEstimator(registration, p, q, cool_time_duration)`；同时把人工位姿锚定到当前 `/leg_odom2`，受 `manual_pose_translation_gate=0.75 m`、`manual_pose_yaw_gate=0.436 rad`、auto-reanchor 门限约束 |
| 匹配确认 | `PublishScanMatchingStatus` 发布 `/status`（`hdl_localization/msg/ScanMatchingStatus`），含 `has_converged`、`matching_error`、`inlier_fraction`、`relative_pose` |
| 定位输出 | `/odom`（`header.frame_id=map`，`child_frame_id=base_link`）、`/patrol/registration_odom`（child `ndt_registration`）、`/patrol/ndt_candidate`、`/aligned_points`；TF `map -> base_link`（发布时 translation.z 被强制置 0，orientation 保留完整四元数） |
| 目标坐标系 | PCD 地图坐标（即 Faster-LIO `camera_init` 轨迹坐标）作为 NDT 的 `map` 坐标系；`/initialpose` 位姿应表达 `base_link` 在该 `map` 帧中的位姿 |

## 6. RTK 现有接口审查

- 进程：`/usr/bin/python3 -u /opt/lite3-rtk/lite3_rtk_client.py`，systemd `lite3-rtk-client.service`；SSH 隧道 `lite3-rtk-tunnel.service`。
- `/run/lite3-rtk/latest.json`（schema `lite3-rtk/2`）已包含任务二要求的全部结构化字段：`latitude_deg`、`longitude_deg`、`altitude_msl_m`、`ellipsoid_height_m`、`geoid_separation_m`、`gnss_time`（GNSS 测量时间）、`position_received_at`/`heading_received_at`（本地接收时间）、`gga_quality`、`fix_type`、`satellites_used/tracked`、`hdop/pdop/vdop`、`diff_age_s`、`sigma_lat_m/sigma_lon_m/sigma_alt_m`、`position_covariance_enu_m2`（`covariance_type: DIAGONAL_KNOWN`，接收机估计 1σ，非外部实测精度）、`heading_deg`、`heading_valid`、`heading_std_deg`、`baseline_length_m`、`heading_solution_status/type`、`heading_definition`、`serial_connected`、`caster_connected`、`ntrip_state`、`rtcm_*`、`persistence_ok` 等；客户端同时按 1 Hz 写入 `/var/log/lite3-rtk/positions.jsonl`。
- 结论：现有结构化接口完整，**无需修改 RTK 客户端**。新增 GNSS Bridge 只读该快照文件，不打开串口。
- 航向注意：`heading_valid` 由客户端依据 `SOL_COMPUTED` 等状态置位，但实测 `heading_std_deg` 约 7–17°、`baseline_length_m` 仅 0.07–0.10 m，说明双天线基线过短。Bridge 与自动初始化节点保留原始标志，并在初始化节点用 `heading_std_deg ≤ 5°`、`baseline_length_m ≥ 0.2 m`、解类型 `NARROW_INT` 的质量门槛拒绝不可靠航向（不回退 yaw=0，也不用航迹角）。
