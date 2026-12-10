# Lite3 广角 YOLO11n

2026-12-09 恢复更新：现有主 UI 已接回同时显示的广角原图和 YOLO 识别图，启动方式、备份及本次真实 5 分钟验收结果以 [主项目视觉恢复记录](../docs/视觉功能恢复.md) 为准。下文保留原部署说明作为历史依据，旧 UI 的单画面勾选切换描述不代表本次双画面组件。

独立机载视觉模块，已集成到原厂导航 UI 的广角相机区域。Jetson 使用已有 `models/yolo11n_fp16.engine` 推理 COCO 全部 80 类；默认目标频率 20 FPS。读取现有广角 RTSP 服务，不启动相机驱动，不发布运动、导航、TF 或避障信息。

## 在原厂 UI 中使用（推荐）

虚拟机执行：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_factory_console.sh --vision --vision-fps 20
```

此命令只连接广角识别，不连接或启动导航。也可正常打开原厂 UI，核对 SSH 地址、密钥后勾选相机区域的 **YOLO 目标识别**。下拉框支持 5/10/15/20 FPS，修改频率复用现有模型。取消勾选会正常停止机载识别并切回原始广角视频；关闭整个窗口只结束本窗口的显示连接，机载识别保持独立运行。导航连接断开也不会关闭独立的识别画面。

UI 显示“识别 FPS / 显示 FPS”、GPU 和完整检测耗时。原始图像与识别预览按所选模式切换，导航交互队列不承载图像。帧率优化和 UI 实测见 [更新报告](docs/ui_fps_report.md)。

## 已核实的输入

`rtsp://192.168.1.120:8554/test`，H.264、1280×720。项目硬件记录为运动主机上的 LRCP F1080P；2026-12-08 用户现场确认本次打开的就是指定广角相机，本次连续读取实测 25.31 FPS。依据见项目 `docs/2026-09-24_second_camera_connection.md:63`、`scripts/factory_console_camera.py` 及本模块实测报告。D435i 的 `/camera/color/image_raw` 不用于检测。

## 快速使用

虚拟机，使用当前实际可达地址（地址变化时替换 `ROBOT`）：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
ROBOT=ysc@10.119.1.171
bash vision/deployment/deploy.sh "$ROBOT"
ssh -o BatchMode=yes "$ROBOT" 'bash /home/ysc/lite3_vision/deployment/vision.sh start'
bash vision/deployment/view.sh --robot "$ROBOT"
```

显示窗口 `q`、Esc 或关闭按钮均正常退出；只关闭本窗口及它拥有的 SSH 隧道，机载检测继续运行。重新运行最后一条命令即可查看。

正常停止及查看状态（虚拟机）：

```bash
ssh -o BatchMode=yes "$ROBOT" 'bash /home/ysc/lite3_vision/deployment/vision.sh stop'
ssh -o BatchMode=yes "$ROBOT" 'bash /home/ysc/lite3_vision/deployment/vision.sh status'
```

机器狗本地：

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh start
bash deployment/vision.sh status
# 热切换为 10 FPS，不重新加载模型
bash deployment/vision.sh set-fps --fps 10
bash deployment/vision.sh set-fps --fps 20
bash deployment/vision.sh stop
# 以前台方式运行，Ctrl+C 正常释放 CUDA
bash deployment/run_detector.sh
```

配置在 `config/detector.yaml`；相对模型路径相对于部署根目录。`deploy.sh` 仅同步本模块源码、测试和配置，不传模型、不安装依赖；先停止检测再部署，部署会更新默认配置，自定义配置另存并用 `--config /absolute/path.yaml`。

## 日志和资源

`vision.sh status` 显示当前会话的 PID、日志路径、结果目录和最近状态。每次启动创建独立结果目录，保留 `summary.json`、`status.json`、`latest.jpg`、`latest_detections.json` 和有上限的 `events.jsonl`（5 MiB×3）。控制台日志在 `logs/<会话名>.log`，ROS 日志独立存于 `logs/ros`。

```bash
# 机器狗本地执行
cd /home/ysc/lite3_vision
LITE3_VISION_LOG=$(python3 -c 'import json; from pathlib import Path; print(json.loads(Path("results/runtime.json").read_text())["log"])')
LITE3_VISION_PID=$(python3 -c 'import json; from pathlib import Path; print(json.loads(Path("results/runtime.json").read_text())["pid"])')
tail -n 40 "$LITE3_VISION_LOG"
ps -p "$LITE3_VISION_PID" -o pid,etime,pcpu,pmem,rss,args
# 持续查看日志，Ctrl+C 只退出 tail
tail -f "$LITE3_VISION_LOG"
# 在另一终端查看全机资源，Ctrl+C 退出
tegrastats --interval 1000
```

## 单图和原始视频验证

机器狗本地：

```bash
cd /home/ysc/lite3_vision
python3 scripts/camera_adapter.py --seconds 30 --output results/wide_capture
python3 scripts/test_image.py results/wide_capture/wide_raw.jpg --output results/test_wide --save-output
# 检测停止时，独立预览原始广角视频；不运行 YOLO
python3 scripts/camera_adapter.py --serve --seconds 120 --output results/raw_preview
```

原始预览运行期间，虚拟机使用同一个 `view.sh --robot ...`。端口 8765 只监听 Jetson 回环地址，不额外暴露网络服务。

虚拟机已有导出虚拟环境可运行官方 PyTorch 对比（模型只用于离线验证）：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
scp -r -o ConnectTimeout=10 "$ROBOT:/home/ysc/lite3_vision/results/test_wide" /tmp/lite3_test_wide
scp -o ConnectTimeout=10 "$ROBOT:/home/ysc/lite3_vision/results/wide_capture/wide_raw.jpg" /tmp/lite3_wide_raw.jpg
/home/duyipei/lite3_yolo_export/.venv/bin/python vision/scripts/compare_pytorch.py \
  --weights /home/duyipei/lite3_yolo_export/yolo11n.pt \
  --image /tmp/lite3_wide_raw.jpg --trt-result /tmp/lite3_test_wide/detections.json \
  --output /tmp/lite3_pt_comparison
python3 -m unittest discover -s vision/tests -v
```

## 接口和行为

- `/patrol/vision/detections`：`std_msgs/String` JSON，原始图像接收时间戳、宽高、序号、全部类别检测和原图 `bbox_xyxy`。
- `/patrol/vision/image_annotated/compressed`：`sensor_msgs/CompressedImage`，有订阅者时发布 JPEG；默认显示宽度 640，原图检测坐标仍基于 1280×720，JSON 明确给出 `annotated_width/height`。640×640 模型输入不变。
- `/patrol/vision/status`：`std_msgs/String` JSON，1 Hz 心跳。三个发布者均为 best effort / volatile / keep last 1。
- HTTP `/frame.jpg?after=<序号>`、`/detections`、`/status` 仅供 SSH 隧道；最新帧过期或序号无更新时返回 204。

当前虚拟机与机器狗的默认 DDS 直连没有实际通信，显示采用现有 SSH 转发方式。原厂 UI 与独立窗口复用同一个最新 JPEG 客户端，采用持久 HTTP 连接、最多 100 ms 等待新帧、最多 4 个连接和 0.5 秒 socket 超时，没有视频发送队列。绘制、编码在独立 CPU 线程执行，待编码任务与显示输出各只保留一份最新数据；CUDA 始终在主线程。状态中的 `encoder` 单列编码帧率、跳帧和耗时。弱网、关闭窗口不会结束检测或导航。默认目标频率 20 FPS，最新输入覆盖未处理旧帧；断流后停止识别旧图、清空输出并重连。模型重启使用会话 ID 区分新序号，防止显示停在上一会话的序号。

CUDA 主上下文、TensorRT 创建/执行/销毁始终在检测主线程；相机及 HTTP 线程不调用 CUDA。不使用 `pycuda.autoinit`、PyTorch 或 ONNXRuntime 执行在线检测。不去畸变、不拉伸原始图像。所有时间戳为解码接收时间，不能当作曝光时间或完整端到端相机延迟。

详细验收、实测数值和未验证项见 `docs/validation_report.md`。

## 集成检查

检测停止后，在机器狗本地可重跑 CUDA 生命周期与断流测试。断流测试仅中断测试自己创建的回环转发，不停止相机服务，默认测试名已用过时须换一个新名称。

```bash
cd /home/ysc/lite3_vision
python3 tests/run_cuda_cycles.py --image results/wide_camera_audit/wide_raw.jpg --output results/cuda_cycles_repeat.json
python3 tests/run_fault_checks.py --name fault_repeat_01
```

上面的实拍图片由本次实机测试保存，首次在另一台设备部署时需先使用 `camera_adapter.py` 采集图片，再替换测试图片路径。虚拟机上可运行窗口关闭检查，它会启动本模块、关闭自己创建的窗口、确认检测继续、再用 SIGINT 停止本模块：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
python3 vision/tests/run_window_close_check.py --robot ysc@10.119.1.171 \
  --name window_check_repeat_01 --output /tmp/lite3_window_check_repeat_01
```
