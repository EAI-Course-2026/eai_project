# Robot SDK · 状态、视觉与运动租约

从根环境用 `uv run --locked python` 运行。状态和图像分别读取已启动的 Arm Broker 和 Camera Broker。允许单独使用其中一个。导入包、创建客户端和退出上下文均不打开设备，不改变扭矩。

```python
from eai_robot import Robot

robot = Robot.from_config("configs/workstation.local.toml")
robot.connect()  # 仅建立客户端，不打开串口或上扭矩
cam = robot.camera("top")
state = robot.state()
frame = cam.look()
point = robot.to_world(camera="top", pixel=(320, 240), height_mm=20, observation=frame)
```

`Robot.connect("so101")` 保留兼容，未显式传 profile 时按需懒加载默认 `load_workstation()`。`state.arm` 标识当前服务持有的机械臂。`so101` 是本体型号。关节比例是标定行程，电压用伏。服务未提供的目标寄存器和负载读数返回 None。SDK 不把命令缓存当作硬件回读。普通状态查询不为控制端续期。

## 坐标和图像

投影使用[工作台配置](workstation.md)。工作台内部变换用米，SDK 的默认目标系为 base_B，位置用毫米。默认相交平面为切割垫表面 mat。高度是相对该平面的距离，与基座 Z 分开。

```python
with Robot.connect() as robo:
    frame = robo.look("top")
    point = robo.to_world((320, 240), observation=frame, plane_height_mm=20)
    print(point.xyz_mm, point.frame, point.source)
    print(robo.to_pixel(point, observation=frame))
```

示例假设选中的像素位于切割垫上的 20 mm 高平面。普通像素省略高度得到垫面投影。当前还没有自动推断物体高度。可单独传入光轴深度 `depth_mm`。传 observation 时使用显示帧坐标，并核对分辨率和旋转。不传时使用相机原图坐标。仅在对应标定和安装版本匹配时使用。

`to_world()` 默认返回全垫面投影。`Point.in_valid_region` 标记是否落在已实测的局部 4 × 4 cm 区域。局部区域之外的结果由同一模型外推。`allow_outside_valid_region=False` 可用于要求局部精度的检查。基座配准缺失时使用 `frame="mat"` 获取垫面坐标。腕视手眼标定为 `provisional`，目前只用于观察。切换标定后重新创建客户端。

## 控制会话

操作者运行 `./robot serve --arm arm_02`（默认租期 300 秒，可用 `--lease-ttl <秒>` 调整）。连接默认只读，服务启动无需运动开关。首次上电用 `enable()`，接管已上电的机械臂可直接使用已有 HOLD。下面的例子只演示租约。

```python
with Robot.connect() as robot:
    lease_id = robot.acquire("experiment")
    robot.heartbeat()
    print(robot.state())
```

默认租期 300 秒，长驻控制端定期调用 `heartbeat` 续租。只读查询（`state`）、相机观察（`look`）、设备轮询与轨迹执行中的串口写包均不续租；持租者发起新的控制命令并在 Broker 入口通过租约校验时会刷新租期。退出上下文或 `release` 撤销租约，保持最后目标。`pause` 中断轨迹并保留租约。CLI 的 `stop` 在托稳后显式释放扭矩。

CLI 默认面向 Agent 输出单行 JSON（失败时含机器可读错误码 `code`）；`-H`/`--human` 输出人读摘要与恢复提示；人机交互测试优先使用 `./robot console`（自动获取租约并后台定期 `heartbeat`，退出时自动 `release` 且不卸力）。旧低层调试命令收敛在 `./robot raw <jog|joint|plan|execute>`。

单次 CLI 命令使用 `./robot acquire <holder>` 返回的 `lease` 子对象作为环境变量 `RUA_LEASE` 的 JSON 值。不要共享或提交该值。服务终端支持 `status`、`unlock`（核验 HOLD 后解除过期锁定，允许重新 `acquire`）、`takeover [holder]`（直接签发新租约）和 `x`（托稳后释放扭矩）。普通请求通道不接受 `unlock` 和 `takeover`。服务重启后所有旧租约失效。过期后需要操作者 `unlock` 或 `takeover`。硬故障锁定时托稳机械臂，在服务终端输入 `x` 释放，确认扭矩关闭后退出。

撤销与最终串口写操作互斥。设备线程保存原始租约，核读六轴原目标、扭矩、状态、位置和肩肘供电后才允许移交。未启用时核对扭矩关闭。保持期间不把实测位置写成目标。负载与供电事件、待发命令记录在 Broker 目录的 motion.jsonl 中。该记录不能证明设备已执行命令。

Broker 发包前单帧欠压会暂停推进，连续三帧回到恢复区后继续。已恢复的单纯欠压不累计锁定次数。持续欠压或纯欠压暂停未能稳定恢复时，返回 `ResetSupplyError`，保持最后目标和租约。过载、过压和其它硬故障沿用原有保护。固定 Ready 的回位供电规则见[回位规则](policy/pnp_ready.md)。

## B 臂运动

- `robot.goto(x, y, z, pitch=90, roll=0)` 使用基座毫米和角度。Python SDK 默认使用标定固定指尖，CLI 的 `./robot goto` 默认使用 `grasp_center`。可显式选择 `tcp="fixed_finger_tip"`、`"grasp_center"` 或 `"gripper_frame_link"`。有抓取中心标定时，状态和 `step` 使用该中心。speed 单位 mm/s，取值 2–30。
- pitch 为 90° 时工具向下。roll 绕工具正 Z 轴，符号与 URDF wrist_roll 相反。垂直抓取可用 grasp_yaw 替代 roll，其方向从 table 平面 +X 朝 +Y 为正。省略 pitch 和 grasp_yaw 时会预检多个俯角。默认优先预检直线，自动俯角在直线候选用尽后也会尝试关节插值。显式指定 pitch 和 `path="line"` 可要求直线。抓取中心、自动俯角和关节插值回退仅完成离线回归。
- `robot.gripper("open")`、`robot.gripper("close")` 或 `ratio=0.5` 使用留出端点余量后的行程。毫米模式 `opening_mm=20` 从标定文件旁的同名 .gap.json 读取分方向查表数据。本机张开 12–40 mm，合拢 16–32 mm，超出对应范围拒绝外推。
- 夹爪终段要求连续 6 帧峰峰值 ≤1 刻度。各帧距目标 ≤4 刻度时返回 `reached`。有效合爪在目标前停稳，或有效开爪在距目标 12 刻度内停稳，返回 `settled`。合爪提前停稳时收回多余下压量，回执同时记录保持目标。两者均返回 `last_gripper`，包含目标和实测刻度、实测行程比例，以及在方向标定范围内插值得到的毫米开度。超时返回 `not_reached`，保留租约、扭矩和最后目标。新判定已覆盖离线回归，真机待验收。
- `robot.home()` 复用固定 Ready 和有界端点补偿。调用流程安排空爪和净空，无二次确认。供电规则见[回位规则](policy/pnp_ready.md)。终点精度偏差（`ReadyPrecisionError` / `ResetIncomplete` / `ResetDeadline`）按可恢复暂停处理，保持当前姿态不锁会话，可直接重试。
- `step` / `goto` 的端点补偿复用 `pair_ready.ENDPOINT_CAPS`（分轴有界上限）。为配合在线估计与视觉伺服闭环，终段停稳（连续 4 帧峰峰值 ≤1 刻度）后：进入紧容差（≤4 刻度且 ≤3 mm）记 `motion="reached"`；超出紧容差但在粗容差内（≤15 刻度且 ≤10 mm）记 `motion="settled"` 并返回 `ok=true` 与实测 `last_endpoint` 误差，由上层决定下一步修正；仅在未停稳或超出粗容差时返回可恢复的 `not_reached`。途中跟随超过 16° 或 35 刻度连续两帧时暂停。新的途中跟随与停稳逻辑待带电验收。

桌面检查覆盖工具框架原点和固定指尖，使用工作台安装变换，尚无整臂碰撞模型。独立 Keyboard、Reset 和策略执行器仍各有独立设备入口。上述租约只覆盖 Broker 设备链路。

## 验证记录

2026-12-19，B 臂服务通过身份检查。只读状态六轴 Status 均为 0，电压均为 4.9 V，SDK 退出前六轴扭矩均关闭。未发运动命令。使用本机标定和模拟总线，从 Ready 执行 X 增加 1 mm、roll 增加 1°、夹爪 16 mm、回 Ready，最终六轴计数与起点一致。

2026-12-20，真机验收 `Robot.from_config("configs/workstation.local.toml")` 只读链路（`arm_02` 零扭矩、顶视 180° 旋转换算 E 点显示像素 `(202.68, 266.06)` 与 `E+20mm -> base_B = (210.07, -7.06, 16.84) mm` 一致）及带电悬停到点（`goto` 悬停目标 E `(20.0, 15.0) cm`，目测固定指尖落点 `(20.8, 15.25) cm`，开环误差长 `+2.5 mm`、宽 `8.0 mm`，合距约 `8.4 mm`）。
