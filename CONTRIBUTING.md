# 协作规则

macOS + uv 一条路径。Windows 与 Conda 已于 2026-11-28 停用。门禁配置以
[repository-policy.json](.github/repository-policy.json) 为准。

## 分支

| 分支 | 用途 |
|---|---|
| main | 集成基线，默认分支 |
| develop | 日常集成，PR 目标 |
| codex/* | 单项任务，从最新 develop 建，合并后删 |

阶段完成用 `develop → main` PR（合并提交，保留祖系）；main 的修复用 `main → develop` PR 回流。
冲突在任务分支解决，不重置、不强推长期分支。

## 合并

- 必需检查一项：`Offline tests (macos-latest)`。不要求分支先追上目标分支。
- 审查可选，不需要 CODEOWNER 或他人批准。作者负责范围、证据与文档。
- 合并后核对目标分支该 SHA 的 push 检查，再删除无独有提交的任务分支。

## 提交前验证

```sh
uv sync --locked
uv run --locked python scripts/check_env.py
uv run --locked python -m unittest discover -s tests -q
uv run --locked python scripts/check_repository.py
```

CI 不覆盖前端语法与打包，改这两处时本地补跑：

```sh
node --check src/eai_robot/interfaces/desktop/assets/app.js
uv run --locked -- uv build --wheel --all-packages
```

涉及训练依赖时另跑
`uv run --locked --project environments/training python scripts/check_training_env.py`，
有 NVIDIA 主机加 `--require-cuda`。

## 硬件与数据

仓库维护和 CI 不连接、不驱动机械臂；同一串口只跑一个控制进程。共享标定按实体机械臂维护，
个人串口、相机与路径写忽略的本机配置。数据集、模型、视频和验收原始日志不入库。
已公开合并的错误用 revert PR 修复，不改写共享历史。
