# Lite3 广角 YOLO11n 开发、部署与实测报告

本文件保留首次 5 FPS 验收数据。后续默认目标频率已提高到 20 FPS，并集成原厂 UI，当前使用方式和新实测见 [帧率与 UI 更新报告](ui_fps_report.md)。

日期：2026-12-08。开发目录：`/home/duyipei/Lite3_Projects/lite3_patrol_project/vision`。机载部署目录：`/home/ysc/lite3_vision`。

## 1. 总体结论

已完成“现有广角视频 → Jetson TensorRT GPU 检测 → 英文标签、置信度、检测框 → 虚拟机独立窗口显示”的实际运行链路。用户现场确认：“你刚刚打开的就是广角相机”。默认 5 FPS 的连续识别测试处理 3,051 帧，处理跨度 609.97 秒，平均 5.000 FPS，CUDA 异常为 0，正常释放资源并退出。

| 验收项目 | 结论与证据 |
|---|---|
| 找到指定广角相机 | 已通过。现有 RTSP 地址实测可读，真实画面由用户确认；源码和历史硬件记录相互对应 |
| 真实广角输入 | 已通过。H.264 1280×720，独立单帧、连续读取和原始画面预览；未使用 D435i 作为检测输入 |
| Jetson TensorRT GPU 推理 | 已通过。现有引擎、TensorRT 8.5.2.2、CUDA 事件计时，手动管理 CUDA 主上下文 |
| COCO 通用实时检测 | 已通过。全部 80 类、默认 5 FPS；10 FPS 配置实测平均 9.87 FPS |
| 虚拟机实时画面 | 已通过。570 秒 GUI 测试平均 4.89 FPS；关闭窗口不结束机载检测 |
| 独立启停与断流恢复 | 已通过。定时退出、SIGINT、SIGTERM、窗口关闭和测试连接中断恢复均实测 |
| 原厂导航代码保持原样 | 已通过。任务开始时已有的 1,876 个受 Git 跟踪文件内容未被本任务修改；新增内容全部在 `vision/` |
| 真实导航/定位/避障并行验收 | **未验证**。测试时没有 NDT、原厂导航或 VOA 任务在运行；没有发送运动或导航指令 |

最终交付时检测程序已正常停止，模型及完整源码保留，可以按第 5 节启动。

## 2. 广角相机与环境检查

### 2.1 网络与源码证据

- 当前可达的机器狗 SSH：`ysc@10.119.1.171`，主机名 `lite`。
- `192.168.1.103:22` 从虚拟机复核仍为 `No route to host`。机器狗自己的 eth0 仍配置这个地址，不能因此推定虚拟机可以访问。
- 虚拟机网卡为 `ens33=192.168.1.104/24`、`ens37=172.16.11.130/24`；实际 SSH 通过可达的无线地址完成。
- [已有预览代码](../../scripts/factory_console_camera.py) 登记 `rtsp://192.168.1.120:8554/test`，通过专用 SSH 转发读取视频。
- [第二相机硬件记录](../../docs/2026-09-24_second_camera_connection.md) 的“已确认连接”记录 LRCP F1080P、USB ID `1bcf:2cc8`、运动主机 `/dev/video0`；`/dev/video1` 是同一设备的另一节点。
- 该历史记录中的视频管线为 V4L2 MJPEG 1280×720、配置 30 FPS，经 `mpph264enc` 编成 H.264，MediaMTX 提供 RTSP。
- 现有 `rtsp_camera.py` 是项目可选桥接器。首次检查时 `/front_camera/image_raw` 没有运行中的发布者，因此本模块直接读取已存在的 RTSP 服务，没有启动该桥接器或其他相机驱动。
- 本地 `Lite3_MotionSDK` 的公开源码、头文件中未找到可直接使用的图像/RTSP 读取 API。现有 Jetson transfer 源码承担状态、控制及原厂功能启停，未发现广角图像发布接口。

运动主机对 Jetson 发起的 ysc/root SSH 和虚拟机 ProxyJump 的 ysc SSH 均拒绝密钥认证。本次没有更改其登录方式，因而没有重新读取该主机的相机设备占用、服务配置和原厂 APP 代码。硬件型号、USB 节点及编码管线的这些细节属于已有项目记录；**本次直接核实的是 RTSP 视频、编码、分辨率、实际读取，以及用户对广角画面的现场确认**。原厂 APP 是否直接使用同一路流仍未独立验证。

项目登记的是一路 LRCP 广角视频，没有获得另一台广角相机的可靠证据。没有在本次测试中重新完成运动主机的全部 USB 摄像头枚举。

### 2.2 实际视频参数

| 参数 | 实测或证据 |
|---|---|
| 输入接口 | `rtsp://192.168.1.120:8554/test`，RTSP over TCP |
| 编码与色彩格式 | ffprobe：H.264、yuv420p；OpenCV 输出 uint8 BGR8 |
| 分辨率 | 1280×720 |
| 初始连续采样 | 507 帧 / 19.992 秒，25.310 FPS |
| 输入帧间隔 | 平均 39.51 ms，P95 43.99 ms |
| 打开至首帧 | 2.577 秒，属于连接启动耗时 |
| 10 分钟测试输入 | 15,438 帧，25.298 FPS，无读流错误、无重连 |
| 其他时段 | 部分后续短测约 20.25–20.29 FPS；不把配置值 30 FPS 当作稳定实测值 |
| 相机曝光到解码/显示延迟 | **无法测得**：流没有可验证的曝光时间戳；接收时间不能代替曝光时间 |

ffprobe 的 `avg_frame_rate=30/1`、估计 `r_frame_rate=101/4` 已保存；性能结论使用实际连续读取统计。原始帧间存在画面变化，未使用静态图片模拟相机。

与 D435i 的区别：D435i 位于 Jetson 的 RealSense ROS 节点，彩色话题 `/camera/color/image_raw` 为 424×240 RGB8；本模块从机内运动主机的 RTSP 服务读取 1280×720 广角图像。检测代码没有订阅 D435i。测试中的 D435i 订阅只用于独立的只读健康观测。

所有新相机客户端均读取现有 RTSP 服务，不打开或抢占 `/dev/video*`，不重启服务、不修改相机配置。原始预览期间还成功进行了另一条 ffprobe 读取，证明现有 RTSP 服务可以服务多个读者。本次没有原厂 APP 同时观看的对照条件，不能据此声称其播放性能已专项验收。

### 2.3 依赖与引擎

Jetson 实际核对：Ubuntu 20.04 / L4T 35.4.1、Python 3.8.10、ROS 2 Foxy、OpenCV 4.9.0、NumPy 1.23.1、TensorRT 8.5.2.2，CUDA 设备名 `Xavier`。现有 rclpy、sensor_msgs、cv2、PyCUDA 可用。OpenCV 的 FFmpeg 可用，GStreamer 后端不可用，因此使用现有 FFmpeg 后端。没有安装 vision_msgs、PyTorch 或 Ultralytics 等机载依赖。

开发端复核为 PyTorch 2.4.1+cpu、TorchVision 0.19.1+cpu、Ultralytics 8.3.40、ONNX 1.15.0、NumPy 1.24.4、OpenCV 4.10.0。GUI 使用虚拟机已有的系统 OpenCV 4.2.0 和 PyQt5。

复用的模型文件大小为 7,389,633 字节；加载前后 SHA256 一致：

```text
c6c2df905345e5f4e66bd5b7dc40b4f4d9a3b90528e76789e319e614dc2cf1b2
```

实际引擎绑定为 `images (1,3,640,640) FP32` 与 `output0 (1,84,8400) FP32`。没有重新导出或构建引擎。现有 FP16 内部加速保持原样，输入输出仍使用 FP32。功耗模式查询显示 `MODE_20W_6CORE`；部分受权限保护的 sysfs 参数只读查询失败，没有提升权限或修改功耗、时钟、系统 Python、ROS、CUDA、TensorRT。

## 3. 代码与接口

本次新增以下文件，原有导航、定位、避障、Velocity Gate 及速度接口改动为 **0**。

| 文件（相对于 `vision/`） | 功能 |
|---|---|
| `.gitignore` | 排除 artifacts、模型、虚拟环境、日志、core dump、缓存 |
| `README.md` | 部署、日常操作、接口和测试说明 |
| `config/detector.yaml` | 模型、已验证 RTSP 来源、全部类别、5 FPS、阈值及显示配置 |
| `scripts/settings.py` | 配置校验及相对模型路径解析 |
| `scripts/camera_adapter.py` | RTSP 解码、单个最新帧缓存、超时、重连、原始画面采集和预览 |
| `scripts/tensorrt_inference.py` | TensorRT 8.5 绑定缓冲、预热、CUDA 事件及同线程资源生命周期 |
| `scripts/yolo_processing.py` | Letterbox、RGB/FP32/CHW、80 类、无 objectness 的后处理、类别感知 NMS、原图坐标与绘制 |
| `scripts/test_image.py` | Jetson 单图推理、图像、结构化结果、原始张量及耗时保存 |
| `scripts/compare_pytorch.py` | 开发端官方 PT 权重与 TensorRT 的相同输入配置对照 |
| `scripts/detector_node.py` | 独立实时循环、ROS 输出、统计、状态、异常与退出清理 |
| `scripts/latest_http.py` | 回环 HTTP 最新 JPEG/结果/状态，有界并发、过期及 socket 超时 |
| `scripts/view_detection.py` | 虚拟机 SSH 隧道、最新图像读取、Qt 窗口、显示 FPS 与断开处理 |
| `scripts/manage.py` | 独立启动、停止、状态；校验 PID 出生时间、会话 ID 和进程命令 |
| `scripts/health_probe.py` | 只读 ROS 频率、TF、原厂节点及视觉输出观测，支持选择话题 |
| `deployment/deploy.sh` | 仅部署本模块源码、配置、测试、文档；不传模型、不安装依赖 |
| `deployment/run_detector.sh` | 机载前台启动、Foxy/Cyclone 环境及独立日志目录 |
| `deployment/vision.sh` | `start / stop / status` 统一入口 |
| `deployment/view.sh` | 虚拟机显示入口，隔离 ROS/虚拟环境的 GUI 插件路径 |
| `tests/test_vision.py` | 8 项预处理、坐标、全部类别、NMS、非有限输出和有界新鲜度测试 |
| `tests/run_fault_checks.py` | 通过测试自己的 TCP 转发验证断流、无旧帧推理和恢复 |
| `tests/run_window_close_check.py` | 向自己的窗口发送正常关闭事件，确认检测继续并验证 SIGINT |
| `tests/run_cuda_cycles.py` | 真 GPU 连续创建/销毁、初始化失败清理、无效输入和跨线程拒绝 |
| `docs/validation_report.md` | 本报告 |

原始证据、图片、JSON、运行日志保存在开发端 `vision/artifacts/` 和 Jetson `results/`、`logs/`，均未加入 Git。未执行 commit、push、reset 或分支切换。

### 实现约定

- 相机线程、模型主线程和显示传输解耦；模型只初始化一次，处理尚未消费的新序号，过期帧不推理。默认 5 FPS 主动跳过约 20 FPS 输入，不建立待处理图像队列。
- CUDA 主上下文的创建、push、执行、GPU 缓冲释放、TensorRT 对象销毁、GC、pop/detach 都由同一主线程完成。没有使用 `pycuda.autoinit`。缓冲和 stream/event 在模型实例内复用。
- 标准 640×640 Letterbox，无拉伸、无去畸变。当前 1280×720 对应上下各填充 140 像素，再转 RGB、归一化、NCHW FP32。
- ONNX 最后存在 Sigmoid 后拼接输出；84 通道为 xywh 与 80 类概率。代码不增加 objectness、不重复 Sigmoid，按类别 NMS，消除填充并裁剪到原图。
- 检测 JSON 坐标基于原始 1280×720；JPEG 默认缩到 960×540，JSON 另列 `annotated_width/height`。
- 检测结果时间戳是 **RTSP 解码接收时间**，`frame_id` 明确标为未标定。未发布相机 TF、位置、控制或障碍物消息。

ROS 输出全部使用 best effort、volatile、keep last 1：

| 接口 | 类型 | 内容 |
|---|---|---|
| `/patrol/vision/detections` | `std_msgs/String` | JSON：时间、图像尺寸、序号、class_id/name、confidence、bbox_xyxy、耗时 |
| `/patrol/vision/image_annotated/compressed` | `sensor_msgs/CompressedImage` | JPEG，有订阅者时发布 |
| `/patrol/vision/status` | `std_msgs/String` | 1 Hz 模型、相机、FPS、耗时、内存与错误计数 |

虚拟机 Galactic 与 Jetson Foxy 在相同 domain 0/Cyclone 的默认网络探测中，10 秒收到 `/imu/data` **0 条**，只发现本机探测节点。DDS 直连本次未通过，没有修改网络或 DDS 配置。显示选用项目已有的 **SSH 转发**：Jetson 只在 `127.0.0.1:8765` 提供最新 JPEG，虚拟机每次请求一帧，服务端最多 4 个并发请求、0.5 秒 socket 超时。窗口内也只有一个最新图像槽，没有图像发送队列、RViz 依赖或导航传输级联。

## 4. 实际验证与性能

### 4.1 单图与数值对照

真实广角图片与标准图片均在 Jetson 推理，带框 JPEG、JSON 和原始输出已保存。标准图使用已有 Ultralytics 安装包内的 `assets/bus.jpg`，没有另行下载模型或图片。

最终源码复测结果如下。对照权重为开发端现有官方 `yolo11n.pt`，两端均固定 640×640、Letterbox auto=False、conf=0.25、IoU=0.45、max_det=300、全部类别。

| 图片 | 检测结果一致性 | 匹配框 IoU | 最大框坐标偏差 | 最大检测置信度偏差 |
|---|---|---|---|---|
| 广角实拍 | 两端均为 2 个 person 框，无未匹配框 | 0.99772–0.99839 | 0.331 px | 0.00094 |
| 标准 bus.jpg | 两端均为 1 bus + 4 person，无未匹配框 | 0.99403–0.99908 | 0.647 px | 0.00238 |

原始输出全部形状为 `(1,84,8400)`；类别分数平均绝对偏差约 `3.90e-7`（广角）、`3.44e-7`（bus）。框与类别对照通过，没有 TensorRT 特有的坐标错位或异常大量检测。真实图中预训练模型可能对同一人给出不同尺度框；这在两端一致，并不加入目标跟踪或规则修正。

初次对照发现 Ultralytics 8.3.40 的 PT `pre_transform` 即使传入 rect=False 仍自动启用最小矩形填充，造成参考输入不同。已在对照工具中使用其官方 LetterBox 显式 auto=False，再做最终比较，原始不一致结果也保留在 artifacts 中。

参考实现核对：[Ultralytics 8.3.40 预处理](https://github.com/ultralytics/ultralytics/blob/v8.3.40/ultralytics/data/augment.py)、[后处理](https://github.com/ultralytics/ultralytics/blob/v8.3.40/ultralytics/utils/ops.py)；旧版异步绑定 API 的接口依据为 [NVIDIA IExecutionContext 文档](https://developer.nvidia.com/docs/drive/drive-os/6.0.5/public/drive-os-tensorrt/api-reference/docs/python/infer/Core/ExecutionContext.html)，并已在本机 TensorRT 8.5.2.2 实际执行验证。

### 4.2 默认 5 FPS 的连续测试

统计主体为 `endurance_5fps_10min`，3,051 帧；运行期间未发送运动指令。以下耗时为实际画面检测，不使用 trtexec 随机输入成绩替代。

| 指标 | 实际结果 |
|---|---|
| 广角相机输入帧率 | 25.298 FPS；独立初测 25.310 FPS |
| 广角相机输入分辨率 | 1280×720 |
| YOLO 实际识别帧率 | 平均 **5.000 FPS**；末段窗口 5.002 FPS |
| 平均预处理耗时 | **7.71 ms** |
| 平均 GPU 推理耗时 | **19.60 ms**，CUDA events，仅执行阶段 |
| 平均后处理耗时 | **15.72 ms** |
| 平均完整检测耗时 | **48.35 ms**，预处理 + H2D/执行/D2H + 后处理 |
| P95 完整检测耗时 | **57.65 ms** |
| 绘制和 JPEG 后的平均处理耗时 | 74.58 ms，尚不含网络传输 |
| 解码接收到检测结果平均耗时 | 93.80 ms；P95 119.09 ms，不能当作曝光延迟 |
| 全机 GPU 占用率 | 平均 **12.60%**，采样范围 0–98%，595 个 1 秒采样 |
| CPU 占用率 | 检测进程平均 **69.39% 单核口径**；全机 6 核平均 **49.19%** |
| 内存占用变化 | 全机平均 3184.90 MiB，对照空闲采样 2237.82 MiB；检测进程稳定阶段 RSS 约 1.90 GiB，20 秒后至末段增加约 **2.15 MiB** |
| 开发端显示帧率 | **4.89 FPS**，570.01 秒 GUI 测试，显示 2,780 帧 |
| 连续运行时间 | 检测跨度 **609.97 秒**；进程总生命周期 620.59 秒（含初始化/清理） |
| CUDA 异常次数 | **0** |
| 推理错误 / 重复处理序号 | 0 / 0 |
| 相机读流错误 / 重连 | 0 / 0 |
| 被主动跳过的输入帧 | 12,383；属于 25 FPS 输入、5 FPS 识别的最新帧采样策略 |
| 温度 | CPU 平均 45.41°C、最高 47°C；GPU 平均 42.52°C、最高 43°C |
| 退出 | exit_code=0，cuda_resources_released=true |

GPU/全机 CPU 采样包含原有进程，不能理解为 YOLO 独占占用。17 秒空闲资源采样与 595 秒运行采样长度不同，不能把差值当作精确的因果增量。RSS 包含 CUDA/TensorRT 动态库及共享页，不应直接与全机物理内存增量相加。进程结束后的 tegrastats RAM 回到约 2231 MiB。

其他实际测试：

- **10 FPS 配置**：445 帧 / 44.984 秒，平均 9.870 FPS；完整检测平均 48.60 ms、P95 61.16 ms；虚拟机平均 9.813 FPS。未承诺每个调度时隙都达到 10 FPS。
- **原始广角 GUI**：75 秒显示 697 帧，平均 9.84 FPS，证明可以在推理接入前单独观看原图。
- **长时间 GUI**：出现 3 次请求/连接错误后自动继续，未导致检测退出；过期帧拒绝和重复帧拒绝均为 0，没有持续增长的延迟。接收端保守估计的解码后图像年龄平均 181.13 ms、最大 965.66 ms。
- **慢速消费者**：45 秒内每次取图后等待 2 秒，共显示 22 帧。图像序号从 772 跳到 1870，平均年龄 285.02 ms、最大 512.86 ms；收到的是最新图，没有积压队列逐张补播。
- **断流恢复**：仅关闭测试自己的回环 RTSP 转发。处理帧数在断流前、断流状态及随后 3 秒保持 24；旧图接口返回 HTTP 204。恢复转发后处理帧数增长到 39，随后 SIGTERM 正常退出。原始相机服务一直运行。
- **关闭窗口**：真实 X11 WM_DELETE_WINDOW 关闭测试窗口，窗口进程 exit=0；机载处理帧数从 20 增长到 40，检测继续。随后 SIGINT 正常退出并释放 CUDA。
- **CUDA 连续生命周期**：同一 Python 进程连续 4 次真实创建、推理、释放模型全部通过；每轮无效输入被拒绝，错误线程调用被拒绝，回到主线程仍可推理。缺失引擎文件导致初始化失败后，也可以继续成功创建模型。没有 Segmentation fault。
- **离线数学与有界缓存测试**：虚拟机和 Jetson 的 8 项测试均通过。覆盖全部 80 类、类别感知 NMS、无 objectness/额外 Sigmoid、Letterbox 坐标与裁剪、非有限输出、重复/过期帧及 HTTP 最新槽。

### 4.3 原厂进程与传感器并行检查

原厂 RealSense、Livox、sensor_checker、jetson2motion、jetson2app、静态 TF 进程在连续测试前后 PID 均保持一致（2503、9616、2502、2500、2498、9618）。未发现这些进程因本模块退出或被重启。

| 只读观察话题 | 初始对照 | 5 FPS 并行，长测初段 |
|---|---|---|
| D435i 彩色图 | 29.41 Hz | 29.82 Hz |
| D435i 深度原图 | 24.68 Hz | 21.81 Hz |
| D435i 深度点云 | 29.67 Hz | 30.06 Hz |
| 激光雷达点云 | 9.62 Hz | 9.84 Hz |
| 机体 IMU | 188.22 Hz | 189.35 Hz |
| 视觉结果 / JPEG | 无发布者 | 4.96 / 4.90 Hz |

以上是同时订阅多个大话题的 Python 观察端统计。后续仅订阅三项相机话题，彩色图为 29.99 → 30.00 Hz，深度点云为 29.98 → 29.99 Hz；深度原图仍观察到 29.50 → 26.17 Hz，最大接收间隔约 0.481 秒。

因此进一步只订阅深度原图，分别做 20 秒停止检测/开启检测的对照：两次均收到 **600 帧**，频率为 **29.9825 → 29.9850 Hz**，最大接收间隔为 **45.95 → 56.75 ms**。单话题复核未复现持续降频，说明多话题观察端的接收结果需要谨慎解读。原始多话题掉帧记录全部保留，没有把它们当作不存在；这些测试仍不能替代真实原厂消费者的现场验收。

没有运行中的 NDT/导航/VOA 任务；`/tf` 在基线及并行观察中均未收到动态消息，因此 **NDT 匹配耗时、TF 延迟、原厂避障输出时效、真实导航资源竞争和行走安全性未验证**。静态传感器与进程存活检查不能替代现场导航测试。

## 5. 可直接使用的操作命令

### Ubuntu 虚拟机：部署

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
ROBOT=ysc@10.119.1.171
bash vision/deployment/deploy.sh "$ROBOT"
```

部署前先正常停止正在运行的本模块；部署脚本会检查已有引擎，并拒绝覆盖正在运行的检测会话。默认配置会随源码更新，自定义配置请另存。

### Ubuntu 虚拟机：启动并查看

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
ROBOT=ysc@10.119.1.171
ssh -o BatchMode=yes "$ROBOT" 'bash /home/ysc/lite3_vision/deployment/vision.sh start'
bash vision/deployment/view.sh --robot "$ROBOT"
```

冷启动包括模型加载、预热和视频首帧等待，实测约 10 秒。窗口可用 q、Esc 或关闭按钮退出，检测继续；再次运行 `view.sh` 可重新查看。

### Ubuntu 虚拟机：停止、状态

```bash
ROBOT=ysc@10.119.1.171
ssh -o BatchMode=yes "$ROBOT" 'bash /home/ysc/lite3_vision/deployment/vision.sh stop'
ssh -o BatchMode=yes "$ROBOT" 'bash /home/ysc/lite3_vision/deployment/vision.sh status'
```

### Jetson 机器狗：本地启停

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh start
bash deployment/vision.sh status
bash deployment/vision.sh stop
# 需要 10 FPS 时，在停止后重新启动
bash deployment/vision.sh start --fps 10
bash deployment/vision.sh stop
```

前台启动及 Ctrl+C 测试：

```bash
cd /home/ysc/lite3_vision
bash deployment/run_detector.sh
```

### Jetson 机器狗：日志与资源

```bash
cd /home/ysc/lite3_vision
LITE3_VISION_LOG=$(python3 -c 'import json; from pathlib import Path; print(json.loads(Path("results/runtime.json").read_text())["log"])')
LITE3_VISION_PID=$(python3 -c 'import json; from pathlib import Path; print(json.loads(Path("results/runtime.json").read_text())["pid"])')
tail -n 40 "$LITE3_VISION_LOG"
ps -p "$LITE3_VISION_PID" -o pid,etime,pcpu,pmem,rss,args
tegrastats --interval 1000
```

`tegrastats` 用 Ctrl+C 结束；只影响这个监控命令。各会话结果在 `results/<会话名>/summary.json`，包括真实退出码和 CUDA 释放状态。详细运行事件日志 5 MiB 轮转，最多保留 3 份。

原始相机采集、单图、官方 PT 对比、CUDA 循环、断流和窗口关闭的重跑命令见 [README](../README.md)。机器狗保持静止即可完成这些测试。

## 6. 遗留与交付边界

已通过的软件功能：指定广角输入、GPU 推理、全部类别后处理、画面绘制、实时显示、结构化 ROS 输出、5 FPS 长时间运行、独立启停、断流恢复及正常资源清理。

尚未验证：真实导航/定位/避障任务与视觉同时运行时的表现；动态 TF/NDT 指标；原厂 APP 视频是否同源及同时观看性能；广角曝光时间与真实拍摄到显示延迟。相机标定、跟踪、空间定位、事件判断及训练均不在本次实现范围内。

资源与观测事项：模型加载后的进程 RSS 约 1.90 GiB，原厂导航启动后的内存和 GPU 竞争必须另行现场检查；多话题深度原图观察端曾出现掉帧，单深度话题对照两端均约 29.98 Hz、未复现持续降频。不能宣称全部原厂消费者已经完成专项验收。默认 5 FPS 适合作为本阶段已实测的运行配置。

没有剩余的软件输入或依赖阻塞。涉及实际行走的验收需要用户现场操作，本次没有代替用户启动运动。

## 7. 原始交付证据索引

以下路径相对于开发端 `vision/`，大文件及运行数据均由 `.gitignore` 排除：

- `artifacts/validation_results.json`：合并的结构化结果。
- `artifacts/wide_raw.jpg`：真实广角单帧。
- `artifacts/single_wide_final/`、`artifacts/single_bus_final/`：Jetson 图像、检测 JSON、原始输出。
- `artifacts/comparison_wide_final/`、`artifacts/comparison_bus_final/`：官方 PyTorch 图像与逐框对照。
- `artifacts/endurance_5fps_10min/`：全部 3,051 帧事件及最终状态、统计、截图。
- `artifacts/endurance_viewer/window.png`、`viewer.json`：虚拟机真实 Qt 窗口及 570 秒显示统计。
- `artifacts/slow_viewer/`、`artifacts/viewer_10fps/`：慢速读取及 10 FPS 显示证据。
- `artifacts/fault_disconnect_reconnect/fault_report.json`：实际连接中断与恢复。
- `artifacts/window_close_check/window_close_report.json`：关闭窗口不影响检测、SIGINT 清理。
- `artifacts/audit/cuda_cycles.json`：4 次真 GPU 模型生命周期检查。
- `artifacts/audit/tegrastats_*.log`、`*_summary.json`：资源原始采样及统计。
- `artifacts/audit/health_*.json`：ROS 只读对照；`factory_process_continuity.json`：原厂进程存活。
- `artifacts/audit/camera_interface_evidence.json`、`source_evidence/`、`ffprobe.json`：来源及接口证据。
- `artifacts/audit/git_status_before.txt`、`tracked_hashes_before.json`：原有修改保留的基线。

Jetson 对应结果位于 `/home/ysc/lite3_vision/results`，操作系统或原厂目录没有部署改动。
