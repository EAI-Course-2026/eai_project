# RUA-101 展示版式与素材交接

当前迭代以版式、技术栈和文献为准，正文仍是工作稿。英文首页在 [site/index.html](../site/index.html)，中文报告在 [site/story/index.html](../site/story/index.html)。直接打开即可，目录结构保持不变。页面不接设备服务。中文页按左右方向键跳章，焦点在滑块上时方向键调值。桌面投影模式收起图文混排章节的长段落，点图右上角可放大，Esc 先关图再退出投影。

## 视觉与取证分工

| 位置 | 要回答的问题 | 画面与交互 | 素材与状态 |
|---|---|---|---|
| Hero | 这是什么项目？ | 深绿底，左侧标题，右侧 SO-101 点云风格图。底部刻度切换三个姿态 | 已有 CAD 插图。参考网格包含 STS3215 外形，不用于说明 SCS215 实物、角度或实测轨迹 |
| 主 Demo | 这次任务具体做到了哪一步？ | 首屏后整宽播放器，保留 4:3 画幅，事件栏随时间点亮，可反向点选跳帧 | 等待同回合连续 PnP 录像与脱敏事件。先放物体、指令、初态，后放接近、夹持、提升、释放和稳定结果。结果按原片填写，失败保留 |
| 主图 · 系统架构 | 控制权和数据分别怎么流？ | 上排从 Agent 到工具、控制、再观察，下排从遥操到数据、训练、策略。点节点看职责 | 已有可交互结构图。虚线节点的联合接管待验收。后续只有同回合事件能驱动实际调用顺序 |
| 图 1 · 关节映射 | 为什么同款从臂不能抄读数？ | 拖肘关节看相对位移、行程比、反向和限幅 | 已有合成示意。可配两臂同框手操短片，输入和执行角色按原日志核对 |
| 图 2 · 示教数据 | 哪个量进入训练？ | 六步滑块联动示教输入、发送值、反馈和两路图像时间差 | 已用 r01 导出编号 46 的第 68–73 帧。追加顶视和腕视需这六帧的同源公开许可，其他拍摄不能替代 |
| 图 3 · 相机几何 | 高度为何改变落点？ | 固定像素射线，调高度看交点变化 | 已有无量纲示意。实测版需相机内外参、板到基座配准、TCP 和独立检验点 |
| 图 4 · 回放 | 哪些窗口能看出策略价值？ | Hold、ACT、SmolVLA 逐步 MAE 与变化窗口表 | 已有离线回放。两列统计分别使用 158 个全窗口与 46 个夹爪变化窗口，不能解释为真机胜率 |
| 图 5 · 实物评测 | 时间花在哪里，何时需要人？ | 同一墙钟上分轨标模型、取图、规划、运动和复核。另画全部尝试的结果点 | 等完整事件及逐次清单，再展示 x/n。只有精选片段时只显示案例 |
| 可选收尾 | 画笑脸能证明什么？ | 两点一弧，虚线提笔 | 现有规划图。实拍须注明 scripted、agent-selected 或 agent-generated |

主视频与遥操视频分开标注。操作者手动示教不能剪进一次自主运行。演示优先一段能看清结果的连续录像，画外遮挡用同回合侧拍补证。若启用多路对齐，用首次可见开爪校准起点，并复查结尾漂移。技术栈与文献共用 [catalog.js](../site/catalog.js)，分别维护本地实现和外部资料。

## 素材索引

成片母版与未公开记录放本机。站点只接收已脱敏且获准公开的内容。在 [media.js](../site/media.js) 的 clips 数组中每条只描述一次连续导出，空数组隐藏媒体区。不要把未公开的条目放入站点，浏览器可读全部源码。下例用于说明字段，禁止直接发布。

```js
{
  clip_id: "REPLACE", public: false, source: "匿名来源编号",
  role: { en: "Overhead view", zh: "顶视" },
  mode: { en: "Teleoperation", zh: "人工遥操" },
  result: { en: "Unresolved", zh: "无法判定" },
  start_ms: 0, end_ms: 1000, speed: 1,
  src: "media/REPLACE.mp4",
  captions: { en: "media/REPLACE.en.vtt", zh: "media/REPLACE.zh.vtt" },
  events: [
    { clip_id: "REPLACE", ms: 0, frame: 0, type: "look", input: "top",
      output: { en: "REPLACE", zh: "替换为可见返回摘要" } }
  ]
}
```

- start_ms 和 end_ms 是母版区间。src 是已经裁好的成片。speed 为成片相对原时间的恒定倍率。事件 ms 从片段原始起点计，按非递减顺序排列。播放器按倍率换算。可变倍率拆开登记。字幕用成片时间。
- 有视频无事件可省略 events，只有事件可省略 src 与 captions。公开版用批准的 HTTPS 链接，字幕与视频需支持跨域。离线媒体放复制出的本机站点目录下，使用相对路径，通过本机 HTTP 预览外置字幕。视频不进 Git。
- 验收先查授权、回合归属、时间、字幕、声音、路径和画面隐私，再查暂停、跳转、网络失败。网页不主动播放视频。

### Session C · ACT 真机抓放

两页第 02 节的 `#policy-demo` 共用 `site/media.js` 中的 `act-r09`。保留 `target` 字段，让这段自主策略录像与首页主 Demo、手动遥操分开。时间点按成片画面选取。四轮完成情况和推理时序来自 Session C 交接记录，录像展示 r09。

本机从仓库根目录按以下方式准备成片。Git 忽略目标 MP4。

```sh
mkdir -p site/media
cp outputs/policy/b-act-10k-demo-30fps.mp4 site/media/
echo '661b7f33f5e673426b1f3fc0e3f2a2bfdc9d8cd94c4dad4a9aac61c43c670077  site/media/b-act-10k-demo-30fps.mp4' | shasum -a 256 -c -
```

Pages 工作流从 [act-demo-v1](https://github.com/EAI-Course-2026/eai_project/releases/tag/act-demo-v1) 下载成片并校验 SHA256，随站点同源提供播放。替换成片时同步更新工作流中的版本和摘要。验收时打开两页的 `#policy-demo`，检查时长 16 秒，点 12 秒查看落盒。

真机评测与演示录像分开计数。13 轮的依据为本地 `outputs/policy/eval-20261220/` 下的 analysis.json、summary-id.json、summary-ood.json 和 report.md。偏移距离按现场记录，指令统计取逐轮遥测。图中保留原回合名。

### Robot-Use Agent 五类配置加速双视角实录

英文首页 `#demo` 与中文报告 `#rollout-gallery` 共用 `site/media.js` 中的 5 条加速双视角（1280×520，左顶视 + 右腕视 + 底部原始物理时钟 HUD）连续成片，恒定加速至 37–45 秒。MP4 文件按仓库策略不入 Git，本机置于 `site/media/`，线上 GitHub Pages 工作流从 [rua-demos-v2](https://github.com/EAI-Course-2026/eai_project/releases/tag/rua-demos-v2) 下载并核对以下 SHA-256：

| 文件名 | 配置 | 原长 → 成片（倍率） | SHA-256 |
|---|---|---:|---|
| `rua-ds-block-clean-12x.mp4` | DeepSeek-V4.1-Flash · RUA Full · 绿块干净 (P01) | 503.6 s → 42.0 s (12×) | `550631f51c64ec548640d38bccdb4fa86805eaedce658a9c770bdb0ab9b51232` |
| `rua-ds-block-recovery-20x.mp4` | DeepSeek-V4.1-Flash · RUA Full · 弹转 90° 长边自恢复 | 884.3 s → 44.2 s (20×) | `0b79f80f457a820bf9c30c678537c593267907d798ef4bb0bd76dac548907f39` |
| `rua-astra-block-clean-10x.mp4` | GPT Astra (Codex CLI) · RUA Harness · 绿块 | 384.1 s → 38.4 s (10×) | `7fb8ea791de02c08380597543fa245c60bdda6c6245d44e3115247de5341de53` |
| `rua-astra-tape-clean-8x.mp4` | GPT Astra (Codex CLI) · RUA Harness · 薄壁黑胶带卷 | 297.9 s → 37.2 s (8×) | `71ce3fe2719085fb4d933e970967fc872e0747926aae68e8fe361f84f0faa9e9` |
| `rua-ds-block-bare-20x.mp4` | DeepSeek-V4.1-Flash · Bare Raw I/O · 绿块 (0/3) | 900.3 s → 45.0 s (20×) | `8e70df3a726d4b7e1da31237eb3d3cc46a5909f125a3f269dfd33f9a6af420bc` |

## 数据与交付

在仓库根目录执行 `node scripts/showcase/evidence.mjs` 可按两份逐窗预测重算，并对照网页数据。显式附加 `--write` 才覆盖 site/evidence.js。原始依据为 outputs/policy 下 act-a-r01-b4-night-eval/step-010000/replay 与 smolvla-a-r01-eval 的 report.json、predictions.jsonl，及 outputs/demos 下 so101-pnp-v1 数据。更新检查点时同步核对正文、表格、划分和输入输出处理器。

站点可整体复制到 GitHub Pages 项目根目录。发布包只含 site/ 内文件，保留 .nojekyll、字体和许可。不要部署仓库根目录。三个 WebP 为本机 robotstudio_so101 参考网格的点采样渲染，许可见 site/SO101-LICENSE.txt；每张另提供 960 与 1440 宽度响应式变体并在两页预加载字体。英文字体及其 OFL 文件随站分发。首次发布另行开启 Pages，预览路径为 /eai_project/ 和 /eai_project/story/。

## 发布与回退

- 线上入口：英文 `https://eai-course-2026.github.io/eai_project/`，中文 `https://eai-course-2026.github.io/eai_project/story/`。英文首页与中文报告共用 `site/catalog.js`、`site/style.css`、`site/app.js`；中文页另用 `site/story/` 下的文件。
- 发布由 `.github/workflows/pages.yml` 负责，仅监听 `main` 上 `site/**` 或该 workflow 自身的提交，也支持手动 `workflow_dispatch`。artifact 路径是 `./site`，不执行 npm 构建或设备脚本。
- 改文案或版式时，从最新 `develop` 建 `codex/*` 分支，只改 `site/`（文献内容在 `site/catalog.js`；按序号取文献的中文正文须同步复核链接），本地跑 `node --check` 检查站点脚本并按 `/eai_project/` 子路径预览，开 PR 到 `develop`，再按仓库流程从 `develop` 开 PR 到 `main`。`main` 合并后的 push 触发 Pages 部署。
- 回退到已验证版本时，在 `main` 上通过 revert PR 撤销问题提交并把修复回流 `develop`；紧急情况下可在 Actions 中重跑此前成功部署的工作流运行。`site/` 源码与 `scripts/showcase/evidence.mjs`、本文件保存在仓库中，交接原稿、原始日志和母版媒体不进入发布包。
