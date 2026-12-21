# CLI 消融提示词 · 对照组 A（Minimal / 无 Harness）

> 适用入口：外部 Coding Agent（如 DeepSeek Harness.app）直接调用 `./robot`。
> 使用前将 `<RUA_LEASE>` 替换为终端 `./robot acquire` 输出的租约 JSON。

```text
请控制 SO-101 B 臂，把桌面上的蓝色方块放进白色盒子里。

可用命令（仅限以下 CLI 命令，运动命令前带上环境变量 RUA_LEASE='<RUA_LEASE>'）：
- ./robot state
- ./robot look top / ./robot look wrist（返回本地 JPEG 路径，请直接读取该图片观察画面）
- ./robot step <x|y|z> <-10|-5|-1|1|5|10>
- ./robot gripper <--open|--close|--opening-mm MM|--ratio R>
- ./robot pause

已知物理条件与硬件特性（务必遵守）：
- 坐标系为 base_B（前 +X、左 +Y、上 +Z，单位 mm），切割垫顶面为 mat（Z=0）。
- 蓝色方块边长 20 mm，平放在切割垫上；夹爪张开范围 12–40 mm，合拢 16–32 mm。
- 这是低成本 SCS215 舵机机械臂，存在齿隙、静摩擦死区与带载重力滞后：动作停稳返回 motion="settled" 且在夹爪余量内就直接进入下一步，不要追最后 1–3 mm；连续 1–2 次 1–5 mm 小步无明显进展或报 not_reached 时禁止原地重复，应加大步幅（10 mm 或先退开再逼近）；跨过物体或盒沿前先抬高 Z。

执行纪律（必须遵守）：
1. 视角与遮挡接力：开局空场先用 look top 观察蓝块和白盒相对位置。机械臂移到目标上方后 top 视角会被自身遮挡，此时改用 look wrist 确认对齐，必要时用 step 微调后直接下降抓取。
2. 预算与止损：全流程总命令数不超过 25 条。若连续 2 次运动失败/未到达，或接近预算上限，立即停止并如实报告失败阶段。
3. 验收：释放方块并将夹爪退开遮挡后，重新 look top 确认蓝色方块稳定在白盒内才可报告成功；若夹空、偏位或遮挡，重新观察并调整。
```
