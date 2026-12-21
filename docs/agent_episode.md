# SO-101 通用 Agent 的任务与视觉反馈

## 离线演练

在项目根目录运行以下命令。第一条显示两个标准工具，第二条执行脚本化回放。

```bash
uv run --locked eai-course agent --harness --list-tools
uv run --locked eai-course agent --harness --visual-demo
```

演练从合成顶视图开始，模拟检测 ArUco 0、启动跟随、查询、停止，再取合成腕视图并调用 finish。三次 Python 调用共享一个子进程，最后一行任务答复应含「离线回放完成」。CLI 关闭会话时还会发出 cancel 清理事件。演练不连接 API、摄像头或串口。模拟检测使用既有固定数据，与图片内容独立。

## 连接 API

保留现有 provider TOML 和凭据配置。默认 CLI 和桌面沿用原具名工具。CLI 添加 --harness 后使用 python 和 finish。每条输入是新任务，变量、图片和对话历史只保留至任务结束。模型直接回复文本也会结束当前任务。

```bash
uv run --locked eai-course agent --harness --provider-config "$PROVIDER_TOML" \
  --text '读取 robo.state()，报告当前模式和连接状态。'
```

上面的命令会使用所选 API，设备使用 dry_run。若已有两个进程分别发布带时间戳的共享预览文件，先根据实际画面确认角色，再选择要发送的流。

```bash
uv run --locked eai-course agent --harness --provider-config "$PROVIDER_TOML" \
  --share-top-frame "$TOP_STREAM" --share-wrist-frame "$WRIST_STREAM" \
  --text '调用 robo.look("top") 和 robo.look("wrist")，描述两个视角中可见的物体。'
```

- 共享流格式与 interfaces/cli/visual_servo/aruco_preview.py 的 stream_file 一致。每帧是网络字节序双精度单调时间戳和 JPEG。普通 PNG、单张 JPEG 和摄像头编号不适用。SharedPreviewCamera 首次连接读取一帧，随后等下一张新帧。源必须持续发布，帧龄上限 250 ms。
- 两个分享开关分别授权向配置的 API 发送对应相机画面。仅在模型调用 look 时发送，历史中的图像可随同一任务的后续请求再次发送。每个视角只保留最近一幅，单张 JPEG 上限 350000 字节。没有配置来源时不提供 look。只读共享文件不会抢占摄像头。
- 运动仍受原有硬件模式约束。--shared-frame 是原跟随后端的输入，独立于发给模型的分享开关。不要在遥操采集时同时启动真机跟随。此版本未做真机验收。

## 模块职责

|模块|负责的事情|
|---|---|
|harness/agents/loop.py|串行工具调用、超时、取消、事件和可选的每轮任务工厂|
|harness/robot/episode.py|为每个任务创建工具表，按现有能力和参数 schema 分派，处理视觉反馈与结束报告|
|harness/robot/kernel.py|按需启动独立 Python 进程，经本地 socket 交换有大小限制的 JSON，结束时回收进程|
|harness/robot/robot.py|提供 robo.state、look、detect、start_tracking、task、stop_tracking、stop_motion 和类型化结果|
|harness/robot/harness.py、sandbox.py|从真实方法生成 API 文档、限制导入和输出、执行 Python cell|

CLI 的 max_calls 同时限定外层工具调用和任务内机器人请求，各自独立计数。stop_motion 立即走会话取消通路。finish 须单独调用，summary 作为最终回复。completed 表示交互结束，success、failure、stuck 是模型自报。遇到超时或 Worker 退出，当前任务结束，不自动重放动作。

子进程支持超时回收和故障隔离。Python 导入限制与语法检查不能提供系统级文件、网络或内存隔离。仅在信任执行环境和模型来源时启用。不要向程序提供来自不可信来源的指令或图像。

## 后续验收

1. 用真实 API 先读状态，再用共享预览验证同一任务两次观察的图片变化、延迟和画面角色。
2. 在没有遥操占用的时段独立验收 ArUco 跟随、停止、扭矩状态和完整录像。
3. 加入按帧找物和顶视平面定位。等待基座标定、TCP 和独立检验点结果后再开放运动。
4. 通过已登记技能接入 ACT，复用采集线的 Ready 条件和本地控制器。finish 不触发自动回位。

## 无需模型 API 的双相机服务

在已获得相机权限的宿主里，从项目根目录启动一次，保持该终端运行。按 Ctrl+C 退出。锁覆盖 `./robot camera serve` 和 `./robot preview`。Arm Desk、采集、标定及其他直接打开相机的程序不共享此锁，切换工作流前先停止 Broker。

```bash
./robot camera serve
```

在另一个终端或能执行命令的 Agent 里按需取图。

```bash
./robot camera status
./robot camera look top
./robot camera look wrist
```

look 输出 JPEG 路径、帧号、方向、尺寸和帧龄。命令返回的路径指向可更新的最新帧，若要保留同一帧的元数据和字节，在进程内复用一个 eai_robot.runtime.camera_broker.Observer 并调用 read(role)。它返回 (jpeg, meta)，拒绝旧帧、跨启动实例的残留帧及 JPEG 摘要不匹配的读数。帧龄依据采集线程完成 JPEG 发布时的单调时钟计算，不包含传感器和驱动缓冲延迟。两路独立采样，不保证同步。

默认采集线程持续运行，收到请求才更新图片文件。客户端需要在 local_artifacts/tmp/camera-broker 下更新请求标志。若消费端只有读权限，服务端加 --continuous，以每路约 10 Hz 持续写入，CLI 读端可加 --read-only。两种模式都只在本机交换文件。启动时按本机 teleop.cameras 的设备名和方向匹配，方向已应用，不能二次旋转。图片不直接提供三维位置。

### 通过 MCP 调用

给支持本地 stdio 的客户端配置以下服务，替换项目绝对路径和 uv 可执行文件路径。移除不希望共享的 --view 参数对。外部客户端可能把收到的图像发给它使用的模型。只在同意共享该视角的客户端启用。

```json
{
  "mcpServers": {
    "eai-camera": {
      "command": "<uv 的绝对路径>",
      "args": ["--directory", "<项目绝对路径>", "run", "--locked", "python",
               "-m", "eai_robot.interfaces.cli.robot_tools", "--view", "top", "--view", "wrist"]
    }
  }
}
```

实现 [MCP 2025-06-18 stdio](https://modelcontextprotocol.io/specification/2025-06-18/basic/transports) 的初始化和工具调用子集。camera_status 返回允许视角的统计，get_observation 接收 {"camera":"top"} 或 {"camera":"wrist"}，返回元数据和 JPEG 图像。没有串口、运动或任意 Python 入口。MCP 客户端自行管理模型和登录，服务无需模型密钥。

### 通过项目 Agent 调用

使用项目自己的模型循环时，可以直接订阅 Broker。此模式使用配置的 API，不能和现有独占腕视相机的硬件跟随模式一起启动。

```bash
uv run --locked eai-course agent --harness --provider-config "$PROVIDER_TOML" \
  --broker-view top --broker-view wrist --text '调用 robo.look 分别观察 top 和 wrist，只描述画面。'
```

## WorkBuddy 控制入口

已有 Shell 执行能力的外部 Agent 用 `./robot --help` 查看命令，用 `./robot state` 查询已启动的设备服务。手臂控制走本机常驻服务，MCP 仍只提供视觉观察。

## 双路实时旁观

在 Finder 双击 `scripts/launchers/双路旁观.command` 或运行 `./robot watch`。按 Esc、Q 或关闭窗口退出。旁观进程不连接机械臂，不打开相机，不调用 state，不续期运动看门狗，也不启动或停止设备服务。无帧时显示等待，数据恢复后自动继续。`./robot preview` 仍用于单独占用设备的预览，不要在运行控制时启动它。

- 默认优先显示 Policy，其次显示 Agent 的 Camera Broker。指定 `./robot watch --source policy` 或 `./robot watch --source broker` 可固定来源。
- `./robot watch --check` 无窗口统计三秒内成功解码的双路帧数。窗口帧率是旁观刷新率，不代表 Policy 推理或采集频率。
- 新启动的 Camera Broker 和项目 HardwareOwner 使用独立后台线程，检测到旁观需求才向 local_artifacts/tmp/camera-watch 写入固定大小的内存映射缓冲区。每个视角只留最新帧，读写冲突时跳帧。旁观退出后约两秒停止发布。旁观只显示发布者已就绪的画面，不改训练、标定或控制图像。
- 旧版正在运行的 Camera Broker 使用原有按需发布接口。已经启动且不发布缓存的旧 Policy 无法被旁观，等它自然结束后下次启动新版即可。外部自建 Policy 需要自行发布画面。

### 展示用顶视录像

已有 Camera Broker 出图时，在项目根目录运行 `./robot record start --minutes 10`，保留这个终端。另一个终端用 `./robot record status` 查看目录与大小，用 `./robot record stop` 提前结束。默认上限 60 分钟。录制需要本机 FFmpeg 支持 libx264。

录像进程只向 Broker 请求顶视帧，不打开相机或机械臂，可与 `./robot watch` 同时运行。仅有 Policy 旁观缓存时无法使用这条录制命令。输出在 `outputs/top-recordings/年月日-时分秒/`，包含无声 H.264 分片 MP4 和逐帧时间表 frames.csv。按 12 fps 保存，短时缺帧沿用上一帧，重复 seq 可在时间表中识别。顶视中断超过两秒、Broker 换会话或剩余空间不足 2 GiB 时提前结束。

若剪辑软件无法读取分片 MP4，录制结束后在录像目录运行 `ffmpeg -i top.mp4 -c copy -movflags +faststart edit.mp4` 即可无损重新封装。

## 任务决策与技能执行

沿用统一 Harness 的两层分工。System 2 在同一 Episode 中观察、调用 `python`、根据结果调整下一步，最后单独调用 `finish`。每个任务有独立的 Kernel，同一任务内的多个单元共享变量。提示词从 Robot 公开方法、设备能力和实际预算生成。dry-run 继续用于离线回放。

System 1 在本机执行技能，负责设备所有权、反馈、取消和停止。模型调用的是已注册的技能。策略部署脚本不会自动成为 Robot 方法。接入新策略时需要分别验证输入视角、动作单位、起姿、取消与停止。

语音入口把识别结果交给会话，播报消费会话事件。打断播报与停止运动是两个操作，后者需要设备执行层确认。实时双工和语音抢占仍待验收。
