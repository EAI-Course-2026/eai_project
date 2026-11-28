# Agent contract

先读 README.md、CONTRIBUTING.md 与 docs/README.md，再改代码。

## 写作规则

在开发对齐的文档或人机交互中，如果某句话的作用只是防止被质疑，而不是推进进度，请删除。

典型形态：为尚未发生的事预置免责声明、把结论"再强调一次"、用"仅供参考/不构成承诺"包裹可验证的事实、为每条规则补一段"为什么这不会被滥用"。写事实、写下一步、写边界，不写辩护。

## 环境

- macOS 是唯一支持平台。Windows、Conda 与 CUDA-on-Windows 已于 2026-11-28 停用；没有新决定不要重新引入。
- Python 3.12 + uv 0.11.7，一律 `--locked`。根项目控制环境与 `environments/training` 训练环境各用各的锁。

## 分支与门禁

- 永久分支只有 main、develop：不删除、不重置、不强推。任务分支 `codex/*` 从最新 develop 建，PR 目标 develop；main 的修复必须回流 develop。
- 必需 CI 只有 `Offline tests (macos-latest)`；不要求分支先追上目标分支。审查可选，不需要 CODEOWNER 或他人批准。门禁以 .github/repository-policy.json 为准。
- 报告结果时分列本地、PR 与合并后推送三类检查。绿色 PR 不代表 develop 的 push 检查通过。

## 交付纪律

- LeRobot 是固定依赖：不改已安装的框架文件，不动上游仓库。
- 软件、模拟、GPU、真机四类结论分开写。改标定、动作单位、方向、扭矩、停止或频率时附离线回归与实物记录；未验收的能力就标未验收。不要为绕过入口检查而扩大标定或运动限位。
- 不提交本机串口、相机、路径、凭据、数据集、模型与视频。`outputs/` 放运行输出，`docs/` 放共享知识，`local_artifacts/` 放本机证据。
- 仓库维护不打开串口、不上扭矩、不动机械臂。硬件任务需要显式授权、每串口单进程、明确开启运动。
- 临时分支在合并、无独有提交、任务结束且目标分支 CI 通过后删除；main、develop 与仍在使用的分支保留。

## 工作区

从本 checkout 工作，产物位置见 docs/workspace.md。临时文件放 `local_artifacts/tmp/<task>/`，需要额外 checkout 时放 `local_artifacts/worktrees/<task>/`，不散落到 /private/tmp 或父目录。作业成品放 `deliverables/assignment-NN/YYYY-MM-DD-rNN/`；修订就开新版本，不从当前 main 重生成历史成品。
