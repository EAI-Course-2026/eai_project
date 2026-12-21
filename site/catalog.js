// One catalog for both languages. Distinguish local implementations from related work.
const layers = [
  [
    '01',
    'Task layer',
    '任务与交互',
    'OpenAI SDK 2.54 · JSON Schema · Python / finish',
    'The built-in loop manages tool calls and observations. External agents can instead use the CLI with their own model.',
    '内置会话管理工具调用、图像反馈和结束报告。外部 Agent 可用宿主模型调用 CLI，无需启动内置模型循环。',
  ],
  [
    '02',
    'Device services',
    '设备服务',
    'Arm Broker · Camera Broker · CLI / JSON · MCP',
    'One process owns the arm. The camera service shares timestamped RGB frames. MCP exposes observation only.',
    '串口由一个服务持有。双路 RGB 帧带时间戳发布。CLI 可请求动作，MCP 只提供观察。',
  ],
  [
    '03',
    'Geometry',
    '视觉与运动学',
    'OpenCV · ArUco · NumPy · URDF · FK / IK',
    'Marker tracking, position IK and path previews. Precise pixel-to-grasp calibration is still under evaluation.',
    '实现标记跟踪、正运动学、位置逆解和路径预览。顶视像素到实际抓取点的整链精度待验收。',
  ],
  [
    '04',
    'Teleoperation',
    '硬件与遥操',
    'SO-101 · SCS215 · pySerial · LeRobot 0.7.0',
    'A custom bus plugin supports two separately calibrated arms. The recorder pairs two views with commands and feedback.',
    '自研总线插件连接两台分别标定的从臂，跟随器映射相对关节变化。录制器保存双视角、发送值和反馈。',
  ],
  [
    '05',
    'Imitation learning',
    '训练与推理',
    'PyTorch 2.11 · MPS · ACT · SmolVLA',
    'Training and replay use a separate environment. Agent-to-policy handoff remains unverified on hardware.',
    '训练项目独立锁定依赖。本页引用的两次离线回放使用 MPS。策略由独立执行器运行，Agent 自动交接仍待同回合验证。',
  ],
  [
    '06',
    'Runtime',
    '运行环境',
    'macOS · Python 3.12 · uv 0.11.7',
    'The control and training projects each have a lockfile. This static site runs offline without the robot runtime.',
    '控制和训练各有一份锁文件。展示页由 HTML、CSS、JavaScript 和 SVG 组成，可脱离设备服务离线运行。',
  ],
];
$('#stack').innerHTML =
  `<div class="micro">Implementation</div><h2>${t('The <em>technical stack.</em>', '技术栈与模块分工')}</h2>
<div class="layers">${layers.map(([id, en, cn, tools, desc, detail]) => `<div><small>${id}</small><strong>${t(en, cn)}</strong><div><b>${tools}</b><p>${t(desc, detail)}</p></div></div>`).join('')}</div>`;
const topics = [
  t('All', '全部'),
  t('Demonstrations', '示教与学习'),
  t('Harness', '任务与推理'),
  t('Evaluation', '评测'),
  t('Software & design', '软件与设计'),
  t('Foundations', '研究脉络'),
  t('Commentary', '观点'),
];
const works = [
  [
    1,
    'ALOHA / ACT',
    'Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware',
    'Zhao et al. · arXiv 2304.13705',
    'https://arxiv.org/abs/2304.13705',
  ],
  [
    1,
    'EgoMimic',
    'Scaling Imitation Learning through Egocentric Video',
    'Kareer et al. · arXiv 2410.24221',
    'https://arxiv.org/abs/2410.24221',
  ],
  [
    1,
    'SmolVLA',
    'A Vision-Language-Action Model for Affordable and Efficient Robotics',
    'Shukor et al. · arXiv 2506.01844',
    'https://arxiv.org/abs/2506.01844',
  ],
  [
    2,
    'Fast-RUA',
    'Post-Training a Real-Time Robot-Use Agent',
    'Guo et al. · arXiv 2612.06021',
    'https://arxiv.org/abs/2612.06021',
  ],
  [
    2,
    'Guava',
    'Distilling Frontier VLMs into a Compact Agent through a Robotic Manipulation Harness',
    'Liu et al. · arXiv 2606.18363',
    'https://arxiv.org/abs/2606.18363',
  ],
  [
    2,
    'PEAR',
    'Training Reasoning Models in Simulation to Natively Use Real Robots',
    'Tang et al. · arXiv 2611.18562',
    'https://arxiv.org/abs/2611.18562',
  ],
  [
    2,
    'Perspective',
    'Generalization by Construction',
    'Yilun Du · Essay',
    'https://yilundu.github.io/perspective/generalization_by_construction.html',
  ],
  [
    2,
    'π0.7',
    'A Steerable Model with Emergent Capabilities',
    'Physical Intelligence · arXiv 2604.15483',
    'https://arxiv.org/abs/2604.15483',
  ],
  [
    3,
    'Astranomy',
    'An Empirical Study of GPT-6 Astra as a Native Robot Policy',
    'Yang et al. · NVIDIA Research',
    'https://research.nvidia.com/labs/srl/projects/astranomy/',
  ],
  [3, 'RUABench', 'Robot-use agent benchmark', 'RUABench Team · arXiv 2612.25287', 'https://arxiv.org/abs/2612.25287'],
  [
    4,
    'LeRobot',
    'Policy training, datasets and hardware interfaces',
    'Hugging Face · Repository',
    'https://github.com/huggingface/lerobot',
  ],
  [
    4,
    'WBench-Long',
    'Visual reference for the project page',
    'Meituan LongCat × Fudan University · arXiv 2612.05396',
    'https://arxiv.org/abs/2612.05396',
  ],
  [
    4,
    'MiniMax M4',
    'Long-form report design reference',
    'MiniMax · arXiv 2612.11484',
    'https://arxiv.org/abs/2612.11484',
  ],
  [
    5,
    'Robot-Use Agents',
    'Robot-use agents',
    'Phillip Isola · MIT · Essay',
    'https://web.mit.edu/phillipi/www/writing/robot-use-agents.html',
  ],
  [
    5,
    'SayCan',
    'Do As I Can, Not As I Say: Grounding Language in Robotic Affordances',
    'Ahn et al. · arXiv 2204.01691',
    'https://arxiv.org/abs/2204.01691',
  ],
  [
    5,
    'Code as Policies',
    'Language Model Programs for Embodied Control',
    'Liang et al. · arXiv 2209.07753',
    'https://arxiv.org/abs/2209.07753',
  ],
  [
    5,
    'LangNav',
    'Language as a Perceptual Representation for Navigation',
    'Pan et al. · 2024',
    'https://arxiv.org/abs/2310.07889',
  ],
  [
    5,
    'Latency',
    'Reducing Latency in LLM-Based Natural Language Commands Processing for Robot Navigation',
    'Pollini et al. · 2025',
    'https://arxiv.org/abs/2506.00075',
  ],
  [
    6,
    'Fei-Fei Li',
    'Commentary on language models and robotics',
    'a16z · LinkedIn',
    'https://www.linkedin.com/posts/a16z_dr-fei-fei-li-on-why-llms-will-struggle-activity-7370936594012430336-Bv5t',
  ],
  [6, 'Yann LeCun', 'Commentary', 'X', 'https://x.com/ylecun/status/2047636569767419951?s=20'],
  [
    3,
    'Anthropic',
    'How Claude performs on robotics tasks',
    'Research · 2026',
    'https://www.anthropic.com/research/claude-plays-robotics',
  ],
  [
    2,
    'Waddle Labs',
    'Introducing Waddle: agents that control robots',
    'Research · 2026',
    'https://www.waddlelabs.ai/research/introducing-waddle',
  ],
  [
    3,
    'Robocurve',
    'GPT-6 Astra on robot arms',
    'Research · 2026',
    'https://openai.robocurve.org/gpt-6-astra/',
  ],
  [
    3,
    'CaP-Bench',
    'CaP-X: A Framework for Benchmarking and Improving Coding Agents for Robot Manipulation',
    'Fu et al. · 2026 · arXiv 2603.22435',
    'https://arxiv.org/abs/2603.22435',
  ],
  [
    4,
    'Fast-RUA',
    'Robot-use harness and post-training code',
    'roboterax · Repository',
    'https://github.com/roboterax/Fast-RUA',
  ],
  [
    4,
    'uni-robot-agent',
    'A unified harness for robot use',
    'Yuan et al. · arXiv 2611.01560',
    'https://arxiv.org/abs/2611.01560',
  ],
  [
    4,
    'PyRUA-Lean',
    'Fewer Tokens, Better Action',
    'Si et al. · arXiv 2610.01939',
    'https://arxiv.org/abs/2610.01939',
  ],
  [
    2,
    'π1',
    'Native Multimodal Embodied Model with Hierarchical Reasoning',
    'Physical Intelligence · 2026',
    'https://www.pi.website/',
  ],
  [
    2,
    'OpenAI Skydive',
    'Real-Time Video-Native Computer-Use Agent',
    'OpenAI · Dec 2026',
    'https://openai.com/',
  ],
  [
    2,
    'DeepSeek-V4.1-Flash-1214',
    'Native Multimodal Computer-Use & Parallel Tool Calling Checkpoint',
    'DeepSeek · Dec 2026',
    'https://api-docs.deepseek.com/quick_start/pricing',
  ],
  [
    5,
    'Decade of Interaction',
    'Robot learning: From the decade of action to the decade of interaction',
    'Danfei Xu et al. · Science Robotics · Dec 2026',
    'https://www.science.org/doi/10.1126/scirobotics.aej9312',
  ],
];
const refs = $('#references');
refs.innerHTML = `<div class="micro">Reading list</div><h2>${t('References <em>&amp; credits.</em>', '参考文献与致谢')}</h2>
<div class="filters">${topics.map((n, i) => `<button aria-pressed="${!i}">${n}</button>`).join('')}</div>
<div class="works">${works.map(([, key, name, by, url], i) => `<a href="${url}" lang="en" target="_blank" rel="noopener"><small>[${String(i + 1).padStart(2, '0')}]</small><div><strong>${key}</strong>　${name}<small>${by}</small></div><span>↗</span></a>`).join('')}</div>
<p class="license">${t('Hero illustrations rendered from the robotstudio_so101 reference meshes. Poses are illustrative.', '首屏插图由 robotstudio_so101 参考网格渲染，姿态为示意。')} <a href="${zh ? '../' : ''}SO101-LICENSE.txt">Apache 2.0</a> · ${['Instrument Serif', 'Hanken Grotesk', 'JetBrains Mono'].map((name) => `<a href="${zh ? '../' : ''}fonts/${name.toLowerCase().replace(' ', '-')}-LICENSE.txt">${name}</a>`).join(' · ')}</p>`;
all('button', refs).forEach(
  (button, i) =>
    (button.onclick = () => {
      all('button', refs).forEach((b) => b.setAttribute('aria-pressed', b === button));
      all('.works a', refs).forEach((a, j) => (a.hidden = !!i && works[j][0] !== i));
    }),
);

if (!zh) {
  const grid = document.createElement('div');
  grid.className = 'scores';
  grid.innerHTML =
    '<div class="micro">Held-out replay　 /　 MAE ↓</div><table><thead><tr><th>Predictor</th><th>Step 1</th><th>Step 6</th><th>Mean</th><th>Gripper*</th></tr></thead><tbody></tbody></table><small>* Gripper only, across 46 windows with a command change of at least two calibrated percentage points. Other columns cover all six axes across 158 windows.</small>';
  const labels = ['Hold', 'ACT · 10k', 'SmolVLA · 300'];
  const rows = ['Hold', 'ACT', 'SmolVLA']
    .map((k) => evidence.series[k])
    .map((r) => [r.steps[0], r.steps[5], r.mean, r.grip]);
  $('tbody', grid).innerHTML = rows
    .map(
      (row, j) =>
        `<tr><th>${labels[j]}</th>${row.map((v, i) => `<td class="${v === Math.min(...rows.map((r) => r[i])) ? 'best' : ''}">${v.toFixed(2)}</td>`).join('')}</tr>`,
    )
    .join('');
  $('.chart').after(grid);
}
