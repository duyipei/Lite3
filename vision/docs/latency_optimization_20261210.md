# Lite3 广角 YOLO11n 软件链路优化记录（2026-12-10）

结果目录：`results/vision_latency_20261210_160212/`（相对于项目根目录）。用户暂时无法提供现场计时配合，因此本次测量 **Jetson 解码接收一帧 → VM 的真实 Qt 绘制事件**，不包括相机曝光、内部编码、RTSP 到达解码器之前的时间，也不是屏幕物理显现时间。不能据此宣称物理端到端 500 ms 已降至 150 ms。

## 实际链路与问题

原厂广角 RTSP `rtsp://192.168.1.120:8554/test` → Jetson 解码为 1280×720 BGR → 原有 YOLO11n TensorRT → 原有类别感知 NMS → 绘制 → 640×360 JPEG → 回环 HTTP 8765 → SSH 转发 → VM JPEG 解码 → Qt。源 H.264 无 B 帧，标称 30 FPS，实际接收约 30 FPS。D435i 不用于此链路。

显示实际使用 SSH/HTTP；ROS 视觉输出只是辅助接口，其 keep-last-1 / best-effort / volatile 已保留。没有修改原厂 ROS QoS。

审计发现：旧进程请求上限 20 FPS；虽然 UI 只显示识别画面，后台仍重复编码原始和识别 JPEG；绘制加双路编码平均约 34.89 ms。ROS 发布、文件写入和日志曾在检测路径执行；统计计算持有锁会阻塞最新帧提交。VM 接收与 JPEG 解码未充分分离，时钟探测也曾阻塞视频接收。网络实测不是主要平均耗时来源。

原实现已有单帧缓存、独立编码线程、GPU 内存预分配和手动 CUDA 主上下文，因此在此基础上增量修改，没有重写整套系统。

## 已部署的改动

| 路径（项目内） | 作用 |
|---|---|
| `vision/config/detector.yaml`、`scripts/settings.py` | 30 FPS 请求上限；输入等待 100 ms、输出 300 ms；JPEG 70、宽度 640；关闭多余原始预览编码；验证配置 |
| `vision/scripts/camera_adapter.py` | 最新帧缓存 1；原始 PTS、接收单调时间及序号；覆盖/过期计数；可选择解码后端 |
| `vision/scripts/yolo_processing.py` | 重用 letterbox 缓冲和 RGB 张量；相同缩放和填充数学，不拉伸、不减少类别、不改阈值 |
| `vision/scripts/jpeg_worker.py` | 待编码缓存 1；绘制和编码分项计时；过期拒绝；统计计算移出提交锁 |
| `vision/scripts/publication_worker.py`（新增） | 独立发布、日志和快照写入，待发布缓存 1，不阻塞 GPU 主线程 |
| `vision/scripts/detector_node.py` | 分阶段诊断模式、启动源码指纹、5 秒指标日志、丢帧/耗时统计、稳定帧率节拍 |
| `vision/scripts/latest_http.py` | 回环端口不变；发送耗时；帧接收/发送时间戳和阶段头；限时、有界连接 |
| `vision/scripts/preview_client.py` | 接收缓存 1；时钟校准独立线程；过期帧拒绝；错误重连、有限错误样本 |
| `ui/video.py`、`ui/app.py` | 接收/JPEG 解码/Qt 绘制分离；解码缓存 1；过期清屏；显示真实识别与绘制 FPS；请求档位增加 25/30 |
| `vision/scripts/manage.py` | 增加 raw/infer/draw/http 模式；继续按 PID 出生时间及会话身份停止自身进程 |
| `vision/scripts/nvdec_capture.py`、`vision/config/detector_nvdec.yaml`（新增） | 已安装 GStreamer/NVDEC 的独立试验后端；同一相机、原分辨率；appsink 仅保留 1 帧，失败报告并重连 |
| `vision/tests/test_latency_pipeline.py`（新增） | letterbox 等价、慢发布覆盖、无需原始编码、统计锁和时钟线程回归测试 |
| `vision/tests/profile_viewer.py`、`sample_resources.py`、`analyze_latency.py`（新增） | 真实 Qt 绘制、资源采样和跨机软件延迟统计 |
| `ui/tests/test_video_latency.py`（新增） | 断开后清除画面、实时 FPS 为 0，避免将历史 FPS 当成当前状态 |
| `vision/tests/compare_decoder_threads.py`、`probe_hardware_decode.py`（新增） | 相同图像的解码线程对照及已安装硬件解码探测 |
| `vision/tests/run_console_endurance.py`、`vision/README.md` | 更新可重复测试入口和操作说明 |

Jetson 部署根为 `/home/ysc/lite3_vision`，对应本地 `vision/`。未改 `tensorrt_inference.py`、引擎、原厂建图、NDT、Nav2、TF、运动接口、RTK 客户端或隧道配置。没有 git commit/push/reset/分支切换。

## 真实软件显示测试

基线使用修改前备份的客户端和 UI 视频组件，实际读取旧进程真实画面；优化后也使用同一真实广角源和 Qt 窗口。测试窗口不连接导航控制；原厂导航由用户启动并保持运行。背景负载及采样时段不同，所以这些是观测对比，不是严格恒负载 A/B。

| 指标 | 基线 | 优化后 FFmpeg 完整链路 |
|---|---:|---:|
| 时长 | 42.58 s | 602.52 s |
| 实际绘制 | 619 帧 | 8903 帧 |
| 显示 FPS | 14.53 | 14.78 |
| 软件延迟均值 | 137.47 ms | 120.78 ms |
| P95 | 190.08 ms | 170.72 ms |
| P99 | 237.78 ms | 206.17 ms |
| 有效跨机匹配样本 | 601 | 8847 |

优化后只使用时钟检查通过的逐帧样本统计延迟；排除启动时尚未校准的 56 帧。NTP 两端报告同步，并用最小往返时延的中点探测估计时差；本次没有调整时钟或 NTP 配置。基线探测 RTT 5.23 ms；优化后时钟估计不确定度均值 9.94 ms、最大 25.16 ms，绝对延迟数值需考虑这个测量限制。

完整链路记录：相机接收 30.00 FPS、推理 16.01 FPS、编码输出 15.99 FPS、Qt 绘制 14.78 FPS。网络年龄均值 9.74 ms、P95 18.97 ms、P99 30.29 ms；VM 解码均值 1.19 ms、GUI 更新均值 1.04 ms。

| 阶段均值 | 基线 | 优化后完整长测 |
|---|---:|---:|
| 预处理 | 13.75 ms | 13.72 ms |
| GPU CUDA Event | 21.01 ms | 21.30 ms |
| H2D + 执行 + D2H | 未独立记录 | 32.24 ms |
| 后处理 | 5.99 ms | 8.87 ms |
| 绘制加编码 | 34.89 ms | 21.71 ms |
| 其中绘制 / 编码 | 未分开记录 | 6.72 / 14.99 ms |
| 接收至编码完成 | 107.69 ms | 98.44 ms |
| 开始推理时帧龄 | 未独立记录 | 18.30 ms |

上述阶段数据来自实际显示帧，不能简单全部相加，因为多个阶段异步重叠。推理、绘制、编码受同一 CPU 背景负载影响；并非每一项都改善。

十分钟过程中：CUDA 错误 0、推理错误 0；主动覆盖相机旧帧 8417、过期输入 1、覆盖待编码 3、过期结果 7、覆盖待发布 1。VM 丢弃过期帧 71、重复帧 0；发生 76 次超时/连接关闭后恢复，最大画面间隔 3.49 秒。过期画面被清空，不作为实时画面持续显示。**这不是无断连的稳定性通过，25 FPS / 导航并行 20 FPS 目标也没有达到。**

证据：`baseline_summary.json`、`baseline_viewer_2/viewer.json`、`accepted_async_viewer/viewer.json`、`accepted_async_viewer/paint_samples.jsonl`、`accepted_async_viewer/viewer.png`、`accepted_async_viewer_analysis.json`。

## 分阶段诊断与瓶颈

早期候选版本在原厂导航保持运行时完成以下真实相机诊断；各阶段约 30 秒、原图会话约 40 秒，不能冒充每种场景均完成十分钟测试。

| 场景 | 接收 FPS | 推理 FPS | 编码/输出 FPS | VM 显示 FPS |
|---|---:|---:|---:|---:|
| 原图、不加载 TensorRT | 30.02 | 不适用 | 25.26 | 23.29（实际有图约 18.6 s） |
| 只推理、不绘制传图 | 30.01 | 21.71 | 不适用 | 不适用 |
| 推理加绘制、不编码 | 30.03 | 19.10 | 19.10 绘制 | 不适用 |
| 完整 JPEG/HTTP 服务 | 30.02 | 17.62 | 17.62 | 不适用 |
| 完整视频至 Qt，原厂导航并行 | 30.00 | 16.01 | 15.99 | 14.78（602.5 s） |

不显示的阶段没有可定义的“显示端到端延迟”，结果用 null，而非填 0。原图阶段未完成跨机校准，其保守龄期不能当绝对延迟使用。资源和计数结果在 `phase_summary.json`；分阶段版本、采样窗口与最终长测不同，不用它们推断精确性能提升比例。

基线全机 CPU 均值 91.20%、RAM 3454 MiB；优化后长测 CPU 均值 86.98%、P95 95.63%，六核各自平均约 83.5%～88.9%；GPU 利用率均值 30.71%、P95 95.54%；RAM 均值 3495 MiB、峰值 3510 MiB。GPU 采样是离散利用率读数，不能代替逐帧 CUDA Event。两个资源窗口背景负载不同，不把 CPU 降幅全归因于优化。

独立 TensorRT 的 96.60 FPS 不包含真实图像预处理、数据传输、后处理及其他原厂进程的资源竞争。本次真实 GPU 均值约 21 ms，整个检测约 55 ms，足以解释为什么随机输入引擎吞吐不能直接作为 UI FPS。没有改变功耗或锁频，也没有为提升数字停止原厂节点。

已拒绝没有收益的试验：`blobFromImage` 在当前平台约 36.32 ms，而旧 numpy 约 12.57 ms；FFmpeg 强制单线程比原默认更慢。同图解码对照明确没有采用“线程越少延迟越低”的假设。重用预处理缓冲在真实 720p 帧基准从 8.54 ms 降至 5.96 ms，五种宽高逐元素与旧结果完全一致。FFmpeg 6/4/2 线程短测推理分别约 19.79/20.90/20.93 FPS，选用 2 线程。

## 原厂定位、模型和保护

原厂 hdl_localization、controller_server、planner_server、bt_navigator 始终保留原 PID，没有发送运动、导航目标、初始位姿或速度。基线 `/status` 约 10.06 Hz；后续 12 秒采样 9.93 Hz、117/120 收敛，3 次未收敛，不能宣称“导航异常为零”或完整运动导航验收通过。匹配误差均值约 0.0392、最大 0.0462，内点比例最低 0.9427。详见 `ndt_after.json`。

引擎 SHA256 始终为 `c6c2df905345e5f4e66bd5b7dc40b4f4d9a3b90528e76789e319e614dc2cf1b2`。Faster-LIO `laser_mapping.cc` 与 Nav2 `lite_nav2.yaml` 哈希与此前备份一致。原厂更广范围的完整性不作没有原始清单支持的推断。RTK client 和 tunnel 服务只检查 active，没有读取或输出认证配置。

## 备份

- 本机：`backups/vision_latency_20261210_160212/local/`，包含修改前视觉模块与 `ui/video.py`、`ui/app.py`。
- 本机：同一备份的 `jetson/` 保存最初机载视觉副本；`git_status.txt` 和 `prior_changes.patch` 保留本任务之前的修改状态。
- Jetson：`/home/ysc/lite3_vision/backups/vision_latency_20261210_160212/`。
- Jetson：`backups/vision_latency_20261210_160212_before_nvdec/` 保存已长测的 FFmpeg 优化版；本机同步在 `jetson_selected_before_nvdec/`。
- candidate1/candidate2/selected_decoder 是中途版本留档，不作为唯一原始备份。

## 操作命令

### 断线、重连及硬件解码试验状态

硬件解码首次探测因缺少 H.264 byte-stream/au 声明没有图像，已修正；同一路广角 RTSP 的独立探测获得 294 帧、约 29.30 FPS，1280×720，CPU 约一个核心的 31.7%，无错误。完整试验期间真实识别并绘制了室内电视、椅子等物体，实测有效显示约 259.49 秒、3847 帧，活动时显示约 14.82 FPS，软件延迟均值 127.94 ms、P95 179.00 ms、P99 222.04 ms。

之后 Jetson 断网并重启；原视觉与原厂导航 PID 均不再存在。该次窗口虽然打开约 602 秒，实际后半程没有视频，因此 `nvdec_viewer_analysis.json` 明确记录 `continuous_duration_meets_600_seconds=false`、`stability_passed=false`，不能标记为长测通过。硬件解码保留为可选试验，不切换为默认后端，也不把原厂导航并行目标描述为已达成。

用户随后确认“从 UI 上看现在的状态是可以的”；这补充了人工界面确认，不代表物理端到端延迟已经测量。

用户通知恢复连接后，SSH 已重新登录同一 `ysc@10.119.1.171`；`uptime` 显示新启动约 1 分钟，RTK 两个服务 active。重新部署当前独立视觉脚本，使用基础 **FFmpeg 2 线程配置**启动新会话 `vision_latency_20261210_160212_reconnect_ffmpeg`，PID 4810。旧状态文件不会被当成当前活进程。此次重启后原厂导航没有启动，初步相机接收/识别/编码均约 30 FPS；这不能作为有导航负载时的结果。重连后的完整测量另存 `reconnected_viewer/`。

断开时 UI 清空过期图像；同时修正了诊断报表，断开时实时显示 FPS 归零，十分钟判定检查实际绘制跨度、末尾断流时间及最大帧间隔，而不只检查窗口打开时长。

### VM 打开当前 UI

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_factory_console.sh --vision --vision-fps 30
```

只启动/复用独立识别和显示，不自动连接导航控制。已打开的旧窗口不会自动重新加载 Python 源码；正常关闭旧窗口后重新打开。不要强制结束带未保存任务的控制窗口。

### Jetson 启动、停止、状态与日志

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh ensure --fps 30
bash deployment/vision.sh status
bash deployment/vision.sh set-fps --fps 20
bash deployment/vision.sh set-fps --fps 30
bash deployment/vision.sh stop
```

`status` 包含当前实际 PID、会话 ID、配置与最近状态。只关闭 VM UI 不停止机载识别。下列命令读取当前运行身份，不能把旧会话的日志当成当前数据：

```bash
LITE3_VISION_RUN=$(python3 -c 'import json;print(json.load(open("results/runtime.json"))["run_dir"])')
LITE3_VISION_LOG=$(python3 -c 'import json;print(json.load(open("results/runtime.json"))["log"])')
cat "$LITE3_VISION_RUN/loaded_artifacts.json"
tail -n 2 "$LITE3_VISION_RUN/performance.jsonl"
tail -f "$LITE3_VISION_LOG"
# Ctrl+C 只结束 tail
```

回到 FFmpeg 软件解码，用基础配置启动（先停止当前独立视觉）：

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh stop
bash deployment/vision.sh start --config /home/ysc/lite3_vision/config/detector.yaml --fps 30
```

硬件解码是单独配置，同一相机；只在实际已安装、通过测试的这台 Jetson 使用：

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh stop
bash deployment/vision.sh start --config /home/ysc/lite3_vision/config/detector_nvdec.yaml --fps 30
```

### 可重复诊断

Jetson：停止当前视觉后一次选择一个场景。每次使用新会话名；不同时运行多个服务占用 8765。不加载新模型、不启动原厂导航、不触发运动。

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh stop
# 把 raw 换成 infer、draw、http 分别执行
bash deployment/vision.sh start --mode raw --duration 60 --name "raw_$(date +%Y%m%d_%H%M%S)"
```

VM：离线回归和真实显示测量。`profile_viewer` 只连接视频及只读电量，不连接导航控制；真实显示测试需要 Jetson 视觉已运行。输出目录必须是新目录。

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
python3 -m unittest discover -s vision/tests -v
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s ui/tests -v
DISPLAY=:0 QT_QPA_PLATFORM=xcb python3 vision/tests/profile_viewer.py \
  --seconds 600 --output "results/vision_manual_$(date +%Y%m%d_%H%M%S)"
```

本次 17 个视觉测试、62 个 UI 测试通过。Qt 窗口是实际视频和实际绘制，不是离线图片测试；测试截图、日志保留，但仍不能代替现场曝光至屏幕物理延迟验收。

## 回退

先正常停止 **独立视觉模块**，保留当前版本副本，再恢复初始视觉代码和配置。此过程只影响识别画面，不停止或回滚整个机器人项目。

Jetson：

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh stop
LITE3_ROLLBACK_SAVE="backups/before_rollback_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LITE3_ROLLBACK_SAVE"
cp -a scripts config deployment "$LITE3_ROLLBACK_SAVE/"
cp -a backups/vision_latency_20261210_160212/scripts/. scripts/
cp -a backups/vision_latency_20261210_160212/config/. config/
cp -a backups/vision_latency_20261210_160212/deployment/. deployment/
bash deployment/vision.sh ensure --fps 20
```

VM：正常关闭需要回退的 UI，保存当前 UI 文件后恢复本次任务前的两个视频相关文件；不回退电量、导航后端和其他用户改动。

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
LITE3_UI_SAVE="backups/ui_before_video_rollback_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LITE3_UI_SAVE"
cp -a ui/video.py ui/app.py "$LITE3_UI_SAVE/"
mkdir -p "$LITE3_UI_SAVE/vision"
cp -a vision/scripts vision/config vision/deployment vision/README.md "$LITE3_UI_SAVE/vision/"
cp -a backups/vision_latency_20261210_160212/local/ui/video.py ui/video.py
cp -a backups/vision_latency_20261210_160212/local/ui/app.py ui/app.py
cp -a backups/vision_latency_20261210_160212/local/vision/scripts/. vision/scripts/
cp -a backups/vision_latency_20261210_160212/local/vision/config/. vision/config/
cp -a backups/vision_latency_20261210_160212/local/vision/deployment/. vision/deployment/
cp -a backups/vision_latency_20261210_160212/local/vision/README.md vision/README.md
bash navigation/start_factory_console.sh --vision --vision-fps 20
```

没有删除新增文件；旧入口不引用它们。RTK 和原厂模式独立保留，不需要重新部署、重新编译或更改配置。
