# 图像观测与感知

| 模块/目录 | 分工 |
|---|---|
| `contracts.py` | 统一检测/分割/测量契约：`Detection`、`DetectionBatch`、`Measurement`、`ObjectDetector`、`ObjectSegmenter` 与 RLE 掩码编解码。 |
| `spec.py` | 模型规格 `ModelSpec` 与设备解析（支持本地权重校验与 HTTP `endpoint`）。 |
| `registry.py` | 检测/分割后端目录、部署模式（`local` / `http`）与缺依赖/缺服务提示。 |
| `async_worker.py` | `AsyncDetector` 单槽最新帧异步推理线程与健康统计。 |
| `client.py` | 重型模型（SAM 3/2、Grounding DINO、VLM）的薄 HTTP 推理微服务客户端，不污染根控制环境。 |
| `service.py` | 面向 `Robot` / Harness / CLI / MCP 的感知服务（`find`、`segment`、`measure`、`things`、`describe`）。 |
| `detection/` | 本地轻量 OpenCV 检测器：`color_blob.py`（HSV 颜色+轮廓基线）、`dark_blob.py`、`ball.py`、`aruco.py`。 |
| `geometry/` | `targets.py` 与 `scale.py`，纯 NumPy 目标几何与尺度换算。 |
| `tracking/` | `optical_flow.py`、`support_points.py`、`fused.py` 视觉伺服跟踪器。 |
| `capture/` | 相机设备枚举、方向旋转、诊断与旁观缓存。 |
| `features.py` | 检测/跟踪共享 `VisualFeatures` 契约。 |
| `targets/` | `black_ball.html` 展示/打印目标图案。 |

重型模型（SAM 3、Grounding DINO、VLM 等）运行在独立环境或远端 GPU 节点，通过 `client.py` 按 HTTP 协议调用，不加入根项目 `uv.lock`。
