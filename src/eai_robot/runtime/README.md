# 设备运行时

`arm_broker.py` 和 `camera_broker.py` 管理设备服务与请求。`service.py` 提供桌面机械臂会话，`camera.py` 和 `shared_camera.py` 保留各自的相机服务和预览适配。`execution/` 保存关节控制、反馈检查和演示动作执行。

HTTP 和前端在 [interfaces/desktop](../interfaces/desktop/)。策略执行仍由 [runner.py](../policies/execution/runner.py) 管理。见[源码导航](../../README.md)。
