# 5. 运动与安全（Minimal 档位）

- 仅使用 `robo.step(axis, mm)`（±1/5/10 mm）与 `robo.gripper(...)` 控制机械臂。
- 跨过物体或盒沿前先抬高 Z；优先用 10 mm 步长快速逼近，不要在 1–5 mm 精细微调上死磕重试——若小步卡住无进展，先加大步幅或反向退开再重新逼近。
- 若返回 `not_reached` 或错误，先 `robo.state()` 与 `robo.look(...)` 核对现场再决定下一步。
