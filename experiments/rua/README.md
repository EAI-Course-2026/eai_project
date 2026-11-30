# RUA 离线执行验证

2026-11-28 在 macOS arm64、Python 3.12.13 上运行。主项目基线 `6af9148`，RUA 源码固定为 [5e171f7](https://github.com/Open-RUA/uni-robot-agent/tree/5e171f7adb95ecd8057c0faae3ded7feee36c9b5)（包版本 0.2.0）。在隔离的 uv 锁定环境安装 RUA。探针调用上游的 Toolkit、ReplanningToolExecutor、EventJsonlSubscriber、ArtifactStore 和 RunRecord，任务后端使用内存夹具。

| 路径 | 已验证行为 |
|---|---|
| 设备确认停止 | 运行中的转运不会被队列取消中断。夹具收到独立停止信号并确认部分执行后，旧计划中已排队的放置收到 `cancelled_before_dispatch`。新快照到来前，放置请求被拒绝。新快照到来后，旧观测 ID 仍被本地夹具拒绝，新请求可以执行 |
| 执行状态未知 | 旧放置被取消。读取结果和新快照后仍保持 `operator_required`，放置调用次数为零 |
| 回放 | 在两条路径都重新打开结果、JSONL 和所引用的固化 RGB 图像，逐字节验证初始与结束图像 |

探针通过脚本提交工具调用，停机回执来自夹具。验证范围是执行器、适配字段和制品读写。完整 RUA Agent Session、原生 HTTP 环境、网页入口、视觉模型和设备中断尚待接入。探针显式允许动作排队，以覆盖故障后取消排队动作的路径。实际适配应保持 RUA 默认的结果读取约束，并由本地执行器判断停止是否获设备反馈确认。

## 复现

在主 checkout 的 `local_artifacts/tmp/rua-offline-spike/` 内准备固定 revision 的 RUA checkout 与独立 uv 项目。项目设定 Python 3.12，将 `uni-robot-agent==0.2.0` 解析到该 checkout，生成实验锁。每次用同一锁同步和运行。在本实验 worktree 根目录运行：

```sh
experiment="$(git rev-parse --path-format=absolute --git-common-dir)/../local_artifacts/tmp/rua-offline-spike"
UV_CACHE_DIR="$experiment/cache" uv run --locked --offline --project "$experiment" \
  python experiments/rua/replanning_probe.py "$experiment/results-02"
```

输出目录须为新目录。验证输出保留在本机 `local_artifacts/tmp/rua-offline-spike/results-verified/`。接入 M0 时，适配器应传递 `task_id`、`snapshot_id`、执行程度、停止确认和人工恢复要求。
