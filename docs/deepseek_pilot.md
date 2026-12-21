# DeepSeek 蓝块入盒预实验

主基线使用官方 Chat Completions 的 `deepseek-flash`，关闭 thinking，每次响应最多 4096 个输出 Token。该名称随官方版本更新，记录返回的实际模型名和请求 ID。每局使用新消息历史、工作目录、检测缓存和授权标识。两组都能用 Shell、Python、OpenCV 和读图，每次 Shell 独立，文件在局内保留。

## 运行

在 macOS 项目根目录运行。优先使用环境变量 `DEEPSEEK_API_KEY`，否则读取本机 dsh 的同名凭据。不要把密钥写入任务或提交到仓库。

```sh
./robot eval deepseek
./robot eval deepseek --smoke api
```

第一条预览六局。第二条调用付费 API，在临时工作目录中用合成图和模拟相机验证 Shell、图像与用量，不接触设备。正式运行会把请求的现场图像与工具反馈发给 DeepSeek。仅在限定工作区和取景范围内使用。

保持现有设备服务在线。没有运行时，在独立的操作者终端启动一次。

```sh
./robot serve --arm arm_02 --cameras
```

另一终端运行预检，确认服务空闲、无故障、双路图像可取、顶视支持投影、Python 隔离生效。预检查找及分割蓝色物体，无目标时允许返回 not_found。默认 OpenCV 支持颜色查询。开放词汇分割需另配 `RUA_PERCEPTION_ENDPOINT`，预检可能把顶视帧发送到该服务。

```sh
./robot eval deepseek --check
./robot eval deepseek --suite blue-cube-pilot --live
```

**启动 live 前确保空爪、人员离开机械臂运动范围、回位路径净空。** 首次在顶视图确认底座在下、前方在上，依次点击三个不同的蓝块中心，R 重选。按回车保存后，程序按需使能并执行首次回位。恢复批次会沿用原起点，可能直接回位。回位没有自动避障。

1. 等待 Ready 和摆放窗口。按十字标记摆好 20 mm 蓝块，手离开后按回车开始。标记仅显示给操作者。
2. 按 P01 AB、P02 BA、P03 AB 配对。A 和 B 分别读取 [基础 CLI](../src/eai_robot/harness/prompts/tasks/cli_ablation_minimal.md) 与 [RUA CLI](../src/eai_robot/harness/prompts/tasks/cli_ablation_rua.md) 代码块。只替换租约占位符。控制器保管真实租约、定时续租并按组限制命令。
3. 每局最多 15 分钟（900 秒），包含模型与动作。超时关停命令入口并请求暂停。正常结束后保存复位前顶视图，核对状态并回位。Q 在操作窗口暂停批次，执行中可在评测终端按 Ctrl-C 请求停止。通信、供电或硬件故障应检查现场，禁止盲目继续。
4. 对照最终顶视图判分。蓝块释放后稳定在白盒内且无遮挡按 S，失败按 F，无效按 I。无效与未判定不算失败，缺失配对不纳入配对成功率。模型报告单列。结束后核对扭矩，归还租约保持扭矩，操作者托稳后在服务终端按 x 释放。

## 恢复与结果

```sh
./robot eval deepseek --live --resume outputs/eval/BATCH_ID
```

用启动时打印的实际批次目录替换示例路径。恢复会跳过已判的局，完成回位但未判的局先补判。中断局在现场恢复后可输入 retry 重新执行，旧记录保留。每个起点和组取最后一次尝试，正式规模另定。

每局目录保存 initial.jpg、final.jpg、脱敏提示词、events.jsonl 和 summary.json。report.json 包含逐次尝试、按起点配对的人工判定、双组配对成功率、耗时、命令数、Token 和模型报告。usage_complete 为 false 时仅有已返回的计量，不用于精确成本比较。日志及图像均保留在本机。

每局从模型开始执行到本轮结束，通过现有 Camera Broker 录制 12 fps 顶视与腕视，直接写入该局的 `top.mp4` 和 `wrist.mp4`，需要本机安装 FFmpeg。录像关闭后在评测终端输入 `k` 保留，或输入 `d` 删除两个 MP4，再按回车。删除录像保留判分、动作日志和照片。未作选择的录像留在该局，恢复批次时可补选。

## dsh 独立对照

本机验证版本为 `@deepseek-ai/dsh@0.3.0-rc.4`（Node `v24.21.0`，低于包声明的 `engines.node`，仍已在本机完成离线、读图与真机验收）。安装到忽略的 `local/` 目录后，可用独立 `--engine dsh` 入口运行：

```sh
npm install --prefix local/dsh-pilot --no-audit --no-fund @deepseek-ai/dsh@0.3.0-rc.4
./robot eval deepseek --engine dsh --check
./robot eval deepseek --engine dsh --smoke dsh
./robot eval deepseek --engine dsh --suite blue-cube-pilot --live
./robot eval deepseek --engine dsh --live --resume outputs/eval/BATCH_ID
```

[配置](../configs/eval/dsh-minimal.yml) 为 headless 保留 `bash` 和 `read_image`，关闭自动标题请求。macOS 禁止嵌套 `sandbox_apply`，因此适配器在外层用单个 deny-default `sandbox-exec` 约束整个 `dsh` 及其子进程（仅放行系统路径、Node、`dsh` 包、Python 运行时与当局限额工作目录；仅放行当局限域 `gate.sock` 与私有模型中继端口；`file-read-data` 仅放行工作目录祖先目录以支持路径解析），内层传入 `--permission-mode danger-full-access --approval-policy never`。真实 `DEEPSEEK_API_KEY` 仅保存在宿主私有中继进程中。

标准离线回归用测试数据验证用量汇总。两项真实 CLI 集成用例使用本地假模型和假 Broker，要求安装上面的固定版本以及 Node，并在支持启动 `sandbox-exec` 的 macOS 环境运行：

```sh
uv run --locked --offline python -m unittest discover -s tests -p test_deepseek_pilot.py -v
```

`api` 与 `dsh` 结果分开保存与统计：`batch.json` 记录批次引擎，`report.json` 拒绝混合引擎，跨引擎 `--resume` 会中止。`dsh` 用 `step_end.usage.totalTokens` 统计总用量并单独记录 `inputTokens`、`outputTokens`、`cacheReadTokens`、`cacheWriteTokens`（不重复累加缓存）；任一步缺失用量即标记 `usage_complete=false`。回位无自动避障，每局结束后由操作者确认空爪与路径净空再回车回位，输入 `stop` 停批。
