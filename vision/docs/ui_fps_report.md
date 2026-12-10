# 广角识别帧率优化与原厂 UI 集成

日期：2026-12-08。此更新承接首次 5 FPS 验收，复用同一广角相机、YOLO11n TensorRT 引擎和 640×640 模型输入。

## 交付结果

默认目标频率提高至 **20 FPS**。只运行视觉时，实际识别约 **19 FPS**；完整 UI 接通导航遥测后的实测显示平均 **15.01 FPS**。实际相机输入约 20.24 FPS，不能把目标设置值等同于任何负载下都能达到的帧率。

原厂导航控制台右侧广角相机区域新增 **YOLO 目标识别** 开关，以及 **5 / 10 / 15 / 20 FPS** 选择。画面绘制检测框、全部 COCO 类别名称和置信度，状态栏分别显示识别帧率、UI 显示帧率、GPU 与检测耗时。

视觉使用独立 SSH 连接。无需先连接或启动导航；导航连接断开时，视觉仍可继续显示。取消识别开关正常停止机载识别并恢复原始广角视频。关闭 UI 只结束它自己的图像连接，独立机载模型继续运行。

## 实测数据

| 项目 | 优化前 | 本次实测 |
|---|---|---|
| 默认目标频率 | 5 FPS | 20 FPS，可在 UI 热切换 |
| 仅视觉的识别频率 | 5.000 FPS | 首轮 120 秒平均 **19.28 FPS**；最终异步编码版本短测约 **19 FPS** |
| UI 实际显示 | 独立窗口 4.89 FPS | 集成 UI、导航未连接：**17.80 FPS**；完整导航遥测连接：**15.01 FPS** |
| 平均后处理 | 15.72 ms | 首轮 **5.93 ms** |
| 平均完整检测 | 48.35 ms | 首轮 **36.48 ms**；完整 UI 并行时随 CPU 负载升高 |
| 绘制/JPEG 后的处理 | 74.58 ms | 首轮 **46.52 ms**，最终编码独立于 GPU 主循环 |
| 推理输入 / 类别 | 640×640 / 全部 80 类 | 保持相同 |
| 传输画面 | 960×540 JPEG | **640×360 JPEG**，按 UI 预览尺寸绘制；原始检测坐标仍基于 1280×720 |

首轮优化测试在 Jetson 连续处理 2,315 帧、120.01 秒；GPU 平均 18.59 ms，完整检测 P95 42.09 ms，退出码 0、CUDA 错误 0。最终完整 UI 测试总计约 90 秒，扣除连接/首帧等待后实际显示 **896 帧、15.009 FPS**；测试结束时导航遥测连接仍正常，连接错误为空。

完整 UI 测试只发出 `select_map` 与 `ping` 等只读请求，未准备导航、发送初始位姿、目标或运动指令。真实行走中的 NDT/Nav2/避障并行性能仍未验证。

CPU 负载是当前主要限制之一：优化后的视觉进程通常接近一个 CPU 核的负载；连接完整控制台会增加机载遥测订阅和处理开销。不能把仅视觉测试的峰值作为完整 UI 的恒定帧率。全机温度、CPU、GPU 原始采样与最终状态保存在附带 artifacts 中，没有修改功耗模式、频率或原厂控制逻辑。

## 做了哪些优化

1. 在 `(1,84,8400)` 的原始通道布局上先筛选置信度，仅对候选目标求类别，避免逐帧转置、复制完整的 80 类分数矩阵。
2. 先缩放到预览尺寸再绘制，减少整幅 720p 图像的绘制和随后缩放开销。仅显示 JPEG 变小，模型输入、原图坐标及识别类别保持相同。
3. JPEG 绘制和编码移到 CPU 工作线程，与 GPU 推理重叠执行。输入待编码任务、已完成输出各只有一个最新槽；慢消费者不能形成无界队列。
4. 相机下一帧尚未到达时，保留当前推理时隙并短暂等待，避免整次时隙被跳过。
5. 原厂 UI 和独立窗口复用同一个 JPEG 客户端。使用 HTTP 持久连接、关闭连接级 Nagle 延迟、最多等待 100 ms 获取新帧；服务端仍最多 4 个连接、0.5 秒 socket 超时。
6. 用会话 ID 区分模型重启后的新序号，防止显示一直等待上一会话的大序号。频率修改写入本模块的会话配置请求，CUDA 模型不重载。

CUDA 主上下文、GPU 内存、TensorRT 执行和释放继续全部位于检测主线程。编码线程只接收原图与已经转换为普通 Python 数据的检测结果，不接收 CUDA 对象或可复用的输出张量。

`/patrol/vision/status` 的 `metrics` 记录推理统计，新增 `encoder` 单列编码帧数、输出帧率、待编码覆盖次数、过期数量和编码耗时。`pipeline_ms` 包含该帧的检测及编码等待，不能通过它的倒数推导并行流水线的实际吞吐量。

## 验证

- **62 项 UI 回归测试通过**，包括新增的独立视觉连接、切换回原图、导航断开保留画面、热切换频率及识别状态显示。
- **13 项原始相机测试通过**，保留原有预览行为。
- **11 项视觉测试通过**，开发端与 Jetson 都已执行。新增覆盖预览框缩放、模型会话重启、最新 JPEG 工作槽、过期任务丢弃及线程关闭。
- 对保存的真实广角与标准公交图原始输出重新运行优化前后处理，**检测结果逐项完全一致**。
- 真实 UI 切换测试验证 **20 → 15 → 20 FPS 使用同一模型会话**；关闭识别后显示了 20 帧原图，再开启产生新模型会话并恢复图像。
- 测试窗口关闭后，其持有的本地 SSH 隧道已结束，机载识别继续。异步编码版本正常停止的退出码、CUDA 清理及编码错误记录见 `async_jpeg_ui_validation/summary.json`。
- 最终完整 UI 遥测连接测试无连接错误，实际检测与编码均无 CUDA 错误。

早期可见测试窗口曾把用户点击连接时的只读 `select_map` 也拦截，造成测试连接中断；该拦截仅属于 artifacts 下的测试脚本。正常产品 UI 没有这个拦截。随后已完成后台切换检查及允许只读请求的完整 UI 检查，原始失败证据也保留。

## 使用

虚拟机执行，直接打开识别 UI：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash navigation/start_factory_console.sh --vision --vision-fps 20
```

它使用 UI 中保存的 SSH 地址和密钥，只开启视觉，不连接或启动导航。也可用原来的启动命令打开 UI 后，手动勾选 **YOLO 目标识别**。

机载程序可继续独立管理：

```bash
cd /home/ysc/lite3_vision
bash deployment/vision.sh ensure --fps 20
bash deployment/vision.sh set-fps --fps 15
bash deployment/vision.sh status
bash deployment/vision.sh stop
```

`ensure` 会复用正在运行的模型；`set-fps` 不需要停止模型。需要全部源码更新时，先正常停止，再从虚拟机运行：

```bash
cd /home/duyipei/Lite3_Projects/lite3_patrol_project
bash vision/deployment/deploy.sh ysc@10.119.1.171
```

## 修改范围与证据

新增 `scripts/factory_console_vision.py`、`vision/scripts/preview_client.py`、`vision/scripts/jpeg_worker.py` 以及本报告；更新 UI、视觉配置/调度/后处理/传输/管理入口、相应测试与操作文档。原有导航算法、运动控制、Velocity Gate、原厂相机驱动和模型引擎均未修改。任务开始时的 1,876 个 Git 跟踪文件内容保持一致；原有 UI 等未跟踪文件的修改已在开发前备份，差异保存在 `changes.diff`。

证据位于开发端 `vision/artifacts/ui_fps_20261208/`：

- `optimized_20fps_initial/`：首轮 120 秒实测。
- `postprocess_equivalence.json`：后处理等价检查。
- `live_ui_independent/`：仅视觉的真实窗口、1,068 帧显示统计。
- `ui_switch_offscreen/result.json`：热切换、原图与重新启动检查，`passed=true`。
- `final_full_ui/`：最终完整 UI 连接、截图及帧率，`connection_error` 为空。
- `async_jpeg_ui_validation/`：异步版本正常停止及 CUDA 清理。
- `final_detector_status.json`：最终运行状态；采样时刻与帧率保存在 JSON 内。
- `vision_tests_async.log`、`gui_tests_async_final.log`、`raw_tests_async_final.log`：测试日志。
- `tracked_preservation.json`、`changed_existing_files.json`、`changes.diff`：源码改动和原有内容保留检查。

开发中的图片、日志与大型张量继续由 `.gitignore` 排除，未执行 Git commit 或 push。
