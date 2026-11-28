# 团队协作与仓库维护

应用、插件、文档和验证证据统一维护在 `EAI-Course-2026/eai_project`。**macOS 是唯一支持平台**：Windows 与 Conda 路径已于 2026-11-28 停用，仅保留 uv + Python 3.12 的 macOS 工作流。共享源码通过两个锁文件区分控制与训练环境。当前固定 LeRobot 依赖不变；协作者框架仓库的长期安排不在本次仓库维护范围内。

## 分支与版本

| 分支 / 标签 | 生命周期 | 用途 |
|---|---|---|
| main | 永久，默认分支 | 可复现的集成基线；每项能力的验收状态须明确 |
| develop | 永久 | 日常集成，可以包含已注明的待实物验收功能 |
| codex/*、feat/*、fix/*、docs/* | 临时 | 从 develop 开发单个任务，PR 目标为 develop |
| hotfix/* | 临时 | 从 main 修复阻断问题，PR 目标为 main，随后同步 develop |
| release/* | 按需长期 | 仅在需要同时维护多个版本时建立，说明负责人和终止条件 |
| vX.Y.Z | 不可改写 | 发布已核验的固定提交，注明软件、GPU、实物各自范围 |

无需预建 release/* 或 Mac 长期分支。每个分支都是完整项目快照。训练环境配置保存在 `environments/training/` 及其锁文件，不因临时分支被删而丢失；删除前必须核对提交已进入目标历史。

默认克隆得到 main，日常开发切到 develop。开发者从最新 develop 建任务分支，提交后推送并创建 PR。阶段完成后创建 develop → main PR，使用合并提交保留两条长期分支的祖先关系。main 紧急修复后创建 main → develop PR，避免修复在后续集成中遗失。PR 中出现冲突时在任务分支解决；不重置、强推长期分支。

不维护无用途的空发布分支，也不把“当前 main”解释为所有实物能力已验收。软件版本 0.1.0 是包元数据，当前尚无完成整机验收的版本标签。

## 两条研发主线

模型与规则控制、学习感知与决策是研发方向，共享 main/develop，不建立长期路线分叉。
新任务建议命名为 `codex/control-*`、`codex/learning-*`，共用会话与执行契约的任务使用
`codex/integration-*`。既有分支不强制改名；每个任务仍独立 PR 到 develop。
范围、顺序及本轮分支核对见[开发主线](docs/development_workstreams.md)，
外部依赖和推理接口见[推理边界](docs/inference_boundaries.md)。

## 责任与合并要求

仓库管理员 `abraxas914`、`youzhaozhao`、`LiHuaZhenRen` 共同作为全仓库 CODEOWNERS，**仅用于按需审查与责任导航，不构成审批门禁**。尚未确定固定 GPU 或实物验收人；每个涉及该能力的 PR 写出实际操作者、设备、日期、证据与未完成项。

作者负责范围、测试与文档。代码审查按需进行，不强制 CODEOWNER 或另一人批准；维护者可在检查通过后自行合并。main/develop 保护规则同样约束管理员：

- 必须经过 PR；不要求 CODEOWNER 批准、最少审批人数或最后推送由另一人批准。
- **只需一项**指定 GitHub Actions 检查通过（`Offline tests (macos-latest)`）；不要求分支先追上目标分支，落后的 PR 可直接合并，避免了每次合并后的连锁更新。
- 禁止强推与删除 main/develop；使用合并提交，禁用 squash/rebase 合并以保持长期分支历史关系。
- 不启用自动删除 PR 来源分支，避免 develop 作为 main PR 来源时被误删。

不要用取消检查、修改检查名称、扩大限位或提高输入租期来消除真实问题。托管测试需区分正常执行、输入过期和求解超时，使用明确的时间/同步条件；保留超时前禁止运动的回归。

本次迁移启动时仓库尚无保护：仓库治理 PR 经用户授权完成检查并合并，创建 develop 并验证分支推送检查后，再启用保护。后续变更遵守以上 PR 与 CI 规则。2026-10-24 按用户要求将强制审批改为可选审查。2026-11-28 按用户要求退出 Windows 与 Conda 维护、CI 收敛为单一 macOS 任务，并取消“分支必须最新”的要求以加快迭代；这些变更通过 PR 记录，可由后续 PR 恢复。

## 提交前验证

```sh
uv sync --locked
uv run --locked python scripts/check_env.py
uv run --locked python -m unittest discover -s tests -q
uv run --locked python scripts/check_repository.py
```

上述四项就是托管检查的全部内容。CI 已不再运行前端语法检查和 wheel 构建，因此**改动前端或打包配置时请自行补跑**：

```sh
node --check src/eai_robot/applications/desktop/assets/app.js
uv build --wheel --all-packages
```

涉及训练依赖时另运行训练项目环境核验（`uv run --locked --project environments/training python scripts/check_training_env.py`）；有真实 NVIDIA 主机时增加 `--require-cuda`。依赖 PR 同时评审源码固定提交、两个项目及相关锁文件，不能编辑已安装的 site-packages。

UI/文档的小改动按影响范围验证；提交合并前完整 CI 仍必须通过。标定、动作单位、方向、扭矩、停止或频率变化附上对应离线回归与实物验收记录。未做实物验收可以明确挂起该能力，不能写为已验证。

## 合并后的验证与清理

PR 绿色仅证明 PR 检查的提交。合并后核对目标分支实际 SHA 对应的 push 工作流是否成功。日志必须区分本地、PR 与合并后结果；失败时保留运行链接并修复，不能以之前成功的一次运行宣布收尾。

远程设置以 [repository-policy.json](.github/repository-policy.json) 为准，运行 `python scripts/check_remote.py` 只读检查默认分支、永久分支、合并方式、CODEOWNERS 与保护。设置变更先作为仓库文件评审，再由管理员应用并核对。

临时分支删除条件同时满足：关联 PR 已合并、无独有提交、任务结束、目标分支 CI 成功；多人共用分支还需确认无人继续工作。保留 main/develop、活跃 release 和未合并分支。使用 squash 的历史旧分支需逐项核对最终内容，不能仅凭祖先检查判断。

远程整理与本地清理是独立阶段。未经本地清理授权，不删除环境、缓存、视频、作业、输出数据、配置或工作区。检查回执可保存在被忽略的本地目录；报告引用可提交的证据，个人文件和大体积视频不直接进入 Git。

当前文档入口见[文档导航](docs/README.md)。本地目录、作业版本命名、成品/运行输出/证据的区别和临时工作区生命周期见[工作区规则](docs/workspace.md)。作业 payload 统一放 deliverables，文档与临时验证不得外溢到系统临时目录。清理先做内容与哈希核对，保留唯一材料及回执；固定版本的提交包不随源码更新而重打。

已公开合并的错误使用 revert PR 修复，禁止改写共享历史。同步到另一个长期分支并重新运行 CI；回退标定或控制逻辑仍需明确设备状态和验证范围。

## 硬件与数据边界

仓库整理和软件 CI 不连接或驱动机械臂。同一串口只允许一个硬件控制进程。实物操作按操作指南显式启用，停止/释放前支撑机械臂；不以测试名义写 EEPROM 或扩展共享标定范围。

共享标定按机械臂资产维护；个人串口、摄像头、绝对路径写忽略的本机配置。训练与录制输出不提交，未经明确授权不上传数据集、模型或视频到外部服务。来源资料保留许可声明，项目发布许可证另行确定。
