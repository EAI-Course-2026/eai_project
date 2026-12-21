# CLI 消融提示词 · 实验组 B（RUA / 有 Harness）

> 适用入口：外部 Coding Agent（如 DeepSeek Harness.app）直接调用 `./robot`。
> 使用前将 `<RUA_LEASE>` 替换为终端 `./robot acquire` 输出的租约 JSON。

```text
请控制 SO-101 B 臂，把桌面上的蓝色方块放进白色盒子里。

可用命令（运动命令前带上环境变量 RUA_LEASE='<RUA_LEASE>'）：
- ./robot state
- ./robot look top / ./robot look wrist（读取返回的图片路径观察画面）
- ./robot measure "<query>" --camera top --plane-height-mm <20 或 0> --frame base_B（查询词用英文，如 "blue block"、"white box"）
- ./robot goto <X> <Y> <Z> [--pitch DEG] [--speed 10|15]（默认省略 --pitch 由控制器自动选可达俯仰角，不要强行指定 --pitch 90；全程速度用 10–15，禁止使用 --speed 20）
- ./robot step <x|y|z> <-10|-5|-1|1|5|10>
- ./robot gripper <--open|--close|--opening-mm MM|--ratio R>
- ./robot home / ./robot pause

已知物理条件与硬件特性（务必遵守）：
- 坐标系为 base_B（前 +X、左 +Y、上 +Z，单位 mm），切割垫顶面为 mat（Z=0）。
- 蓝色方块边长 20 mm（测顶面用 --plane-height-mm 20，方块中心高度为 Z=10），白盒底面用 --plane-height-mm 0；夹爪张开 12–40 mm，合拢 16–32 mm。
- `goto` 与 `state.tcp` 统一以**两指抓取中心（grasp_center）**为基准（已自动偏到两指之间且在指尖上方 6 mm 指腹处）：抓前用 `gripper --opening-mm 36`；悬停后若 `look wrist` 已确认蓝块在两指之间，直接 `goto <X> <Y> 10` 下探并立刻 `gripper --close`，**不要把悬停时的重力下垂反向叠加到抓取高度 Z 上**（下探是顺重力，设 Z=20–30 会悬空抓空）。合爪 `gripper --close` 若返回 `motion="settled"`（夹到方块停在 `raw≈378`）表示已夹住；若返回 `motion="reached"`（空夹闭死 `raw≈362`）表示未夹中。
- 这是低成本 SCS215 舵机机械臂，存在齿隙、静摩擦死区与带载重力滞后：动作停稳返回 motion="settled" 且在夹爪余量内就直接进入下一步，不要追最后 1–3 mm；连续 1–2 次 1–5 mm 小步或短距离 goto 无明显进展或报 not_reached 时禁止原地重复，应先抬高/退开 15–20 mm 再一步到位；跨过物体或盒沿前先抬高 Z。
- 远端投放与防过载：白盒位于远端大臂展区（r≈395 mm），夹住方块抬高后移到白盒中心或偏近侧上方 **Z=80–90 盒口高度直接 `gripper --open` 松开落盒**，**严禁下探到白盒底部（Z<60）**（远端低位最大力臂抬升会触发肩抬过载保护）；远端移动与退开一律用 `--speed 10`（禁止 `--speed 20`）。
- 白盒盒沿距垫面约 70 mm，搬运时让蓝块和夹爪从 70 mm 以上越过盒沿。

执行纪律（必须遵守）：
1. 禁止科学实验与重复验算：不要使用 --dry-run、to-world 或 to-pixel 反复验证坐标。measure 作为唯一主定位入口，返回的 in_valid_region=false 仅为局部标定外推提示，不是错误，直接使用该坐标进入悬停试探。
2. 定位与遮挡接力：开局空场时用 top 一次性 measure 蓝块和白盒并记住坐标（定位调用合计不超过 4 次），拿到坐标后立即执行运动。机械臂移到目标上方后 top 视角必然被遮挡，此时禁止再对 top 调 find/measure 找蓝块，也禁止检测机械臂或夹爪；改用 look wrist 确认对齐，必要时用 step 微调后直接下降抓取。
3. 抓取重试：包括首次在内最多 5 轮。空夹后先张爪、抬高，再用腕视重新对齐。横向微调后，把修正后的 X/Y 带入下一条下降 goto，下降后先确认对齐再合爪。已有可验证的对齐进展时，允许继续第 4、5 轮。遇到不可达先调整姿态或进近点；调整后仍连续两次无进展，或出现设备故障、控制中断，停止并如实报告失败阶段。
4. 命令预算：全流程最多 50 条命令，home 最多调用 1 次。抓取阶段至少留 8 条给搬运、释放、退开和验收；剩余预算不足以完成下一轮抓取和这些后续步骤时停止重试。
5. 验收：在盒口高度释放方块后，先以 `--speed 10` 向底座近侧缩回（如 `goto 180 -30 90 --speed 10`）退出远端与画面遮挡，再重新 look top 确认蓝色方块稳定在白盒内才可报告成功；若偏位或遮挡，重新观察并调整。
```
