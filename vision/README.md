# Lite3 广角 YOLO11n

生产入口只有一条。独立代理读取 RTSP，按 H.264 访问单元转发。Jetson 和开发端都解码，检测结果在 Qt 绘制。机载 AI 停止不关闭已有视频。机载程序不发送运动指令。

## 数据流

```text
摄像头 → Jetson GStreamer rtspsrc TCP / rtph264depay / h264parse
                   ↓ 单一上游，Annex B AU + 来源标识
                 relay.py (127.0.0.1:8766)
                   ├─ SSH 转发 → VM appsrc / avdec_h264 → Qt
                   └─ 本机 appsrc / NVDEC / VIC / BGR → 原 CUDA 预处理
                       → YOLO11n TensorRT → NMS → 单槽异步发布
                             ├─ /patrol/vision/detections 和 /patrol/vision/status
                             └─ 127.0.0.1:8765/events → SSH → Qt 同帧绘框
```

配置见 config/detector.yaml。camera_url 是 Jetson 能访问的摄像头 RTSP 地址。relay_port 和 http_port 是机载回环端口，VM 读取同一份配置建立两个本地临时转发端口。VM 无需直连摄像头。代理下游是自定义分帧 TCP，不能用 RTSP 播放器直连 8766。

识别保持原模型与 640×640 输入、全类别、0.25 置信度及 0.45 NMS 阈值。帧标识由代理生成，每次 RTSP 重建都会更换 UUID。序号、源单调时间、相机、流和尺寸必须全部吻合。两端通过 appsrc 注入标签并在输出 PTS 查表，绝不按两个解码器的本地计数猜测。视频缓冲 5 帧、固定播放偏移 80 ms，检测结果最多 16 条，框过期时间 300 ms。无匹配则显示原图。流量积压时跳至关键帧或重连。代理每个订阅者最多缓存 6 个访问单元，无订阅者时停止拉流，空闲约 90 秒后退出。

/events 持续发送 NDJSON，无图像数据。/status、/clock、/detections 保留只读元数据。ROS 检测及状态仍为 std_msgs/String。旧的压缩标注图话题、JPEG 路由和多模式参数已移除。帧龄从 Jetson 收到压缩帧开始估算，不代表曝光至屏幕的绝对延迟。

## 恢复连接后再部署

先确认目标主机、SSH 密钥与原有 vision 目录无其他任务。VM 需要 PyQt5、NumPy、PyYAML、Python GI、GStreamer 1.0 的 appsrc、appsink、videoconvert、avdec_h264。Ubuntu 上 avdec_h264 由 gstreamer1.0-libav 提供。Jetson 需要原 Foxy、TensorRT、PyCUDA、OpenCV、GStreamer GI 及 rtspsrc、rtph264depay、h264parse、appsrc、appsink、nvv4l2decoder、nvvidconv、videoconvert。电量沿用原有 SSH、sudo 和 tcpdump 权限，检查 tcpdump 是否支持 --immediate-mode。不必部署 RTSP 服务器。

在 VM 执行以下本地检查，缺插件先不要部署。

```bash
for plugin in appsrc appsink videoconvert avdec_h264; do gst-inspect-1.0 "$plugin" >/dev/null || echo "缺少 $plugin"; done
```

关闭旧 UI，在机载终端正常停止旧视觉服务。若升级已安装的新架构，等待代理无客户端自动退出。

```bash
cd ~/lite3_vision
bash deployment/vision.sh stop
```

在 VM 项目根目录执行以下命令。部署脚本要求已配置 SSH 密钥认证。部署时检查旧进程和锁，在机载自研 backups/pre_split_* 保留旧代码与配置，不搬运或重建模型。

```bash
bash vision/deployment/deploy.sh ysc@10.119.1.171
bash navigation/start_factory_console.sh --vision --vision-fps 30
```

连接视频会先启动或复用代理，再经独立控制线程请求识别。停止识别可保留画面。重新启动识别无需重新打开视频。关窗只释放窗口的通道。机载查看状态可执行 bash ~/lite3_vision/deployment/vision.sh status。日志见 ~/lite3_vision/logs/relay.log 和 results/runtime.json 指向的批次。核对上游仅一条 RTSP、NVDEC 在用、源标签保留、实际显示和识别 FPS、框匹配率及电量长时间更新情况。实机检查须另行安排。

机载回退时关闭 UI，停止识别，待代理退出，先另存当前自研目录，再从对应 pre_split_* 恢复 scripts、deployment、config、tests、docs、README.md 和原有 pipeline 选择文件（如有则放回 results/pipeline）。保留 models、logs 和实验数据。历史文档中的 JPEG 命令仅适用于旧版本。
