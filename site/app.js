'use strict';
const zh = document.documentElement.lang.startsWith('zh');
const t = (en, cn) => (zh ? cn : en);
const $ = (s, root = document) => root.querySelector(s);
const all = (s, root = document) => [...root.querySelectorAll(s)];
const svg = (w, h, content, label) =>
  `<svg role="img" aria-label="${label}" viewBox="0 0 ${w} ${h}">${content}</svg>`;
const range = (label, min, max, value) =>
  `<input type="range" aria-label="${label}" min="${min}" max="${max}" value="${value}">`;
const title = (name, tag) => `<figcaption><strong>${name}</strong><small>${tag}</small></figcaption>`;

// Side elevation. Each nested rotation acts about the previous joint.
function motor(x, y, r) {
  return `<g transform="translate(${x} ${y}) scale(${r / 24})">
    <circle r="25" fill="var(--face)"/><circle r="21" fill="var(--ink)"/><circle r="15" fill="white"/>
    <circle r="10" fill="var(--side)"/><path d="M-4 0H4M0-4V4"/>
    ${Array.from({ length: 8 }, (_, i) => `<circle cy="-18" r=".9" stroke="white" transform="rotate(${45 * i})"/>`).join('')}</g>`;
}
function arm(offset) {
  return `<g class="mechanism" transform="translate(${offset} 244)" stroke="var(--ink)" stroke-width="1.6" stroke-linejoin="round" fill="var(--face)">
  <ellipse cy="48" rx="96" ry="10" fill="var(--side)" stroke="none"/>
  <path d="M-68 38L-53 27H46L65 38V47H-68Z"/><path fill="var(--ink)" d="M-68 40H65V47H-68Z"/>
  <path d="M-48 34V5H-35V-26H20L38 5V34Z"/><path fill="var(--side)" d="M-48 5H38V27H-48Z"/>
  <path fill="none" d="M-36 12H-25V20H-36ZM-21 12H-10V20H-21ZM-43 30H34"/>
  <path fill="var(--ink)" d="M-30 1V-23L-18-30H19L30-16V19H-30Z"/>
  <g class="elbow">
    <path d="M-21 11L-38-14L-59-127L-49-152L-21-161L-3-153L16-24L23-6L12 11Z" fill="var(--side)"/>
    <path d="M-23 0L-47-135L-32-158L-8-150L11-36L21-10Z"/>
    <path d="M-17-34L-33-121L-17-126L-3-40Z" fill="url(#hatch)"/>
    <path fill="none" d="M-42-18Q-79-52-65-108Q-63-143-42-144M-46-19Q-82-55-69-108Q-67-148-42-148"/>
    <path d="M-48-88L2-97L5-83L-46-75Z" fill="var(--ink)"/>
    <g transform="translate(-31 -139)">
    <g class="forearm">
    <path d="M-7-23L153-9L180 8L175 41L145 46L-10 19Z" fill="var(--ink)"/>
    <path d="M-11-17L140-3L166 8L163 38L137 39L5 18Z"/>
    <path d="M19 9L47-8L120 0L135 25Z" fill="var(--side)"/>
    <path d="M50-6L67 15L93-1L112 21M38-11L137 0M21 15L133 32" fill="none"/>
    <path d="M4-28Q48-50 92-23T161 5M4-32Q48-54 94-26T164 2" fill="none"/>
    <path d="M79-20L86-19L85-9H78Z" fill="var(--ink)"/>
    <g transform="translate(159 17) rotate(-27)">
      <path d="M-18-13L20-19L32-2V52H-20Z" fill="var(--side)"/>
      <rect x="-16" y="6" width="41" height="43" rx="5"/><path d="M-19 30H29V40H-19ZM-16 51H24V60H-16Z" fill="var(--ink)"/>
      ${motor(0, 0, 18)}
      <g transform="translate(5 60) rotate(27)">
      <path d="M-17-8H19L23 18L15 40H-26V6Z"/>
      <path d="M-24 25H-34V74H-21V55L-16 35ZM14 25L32 44V74H20V53L0 37Z" fill="var(--side)"/>
      <path d="M-30 58H-21V74H-30ZM20 58H28V74H20Z" fill="var(--ink)"/>
      ${motor(0, 22, 14)}
      </g>
    </g></g>${motor(0, 0, 24)}</g></g>${motor(0, 0, 24)}</g>`;
}
function setupPair(box) {
  const label = t('Elbow · input Δ → target', '肘关节相对位移');
  box.innerHTML =
    title(t('Dual-follower teleoperation', '双从臂遥操作'), t('Schematic', '原理示意')) +
    `<div class="drawing">${svg(
      1060,
      332,
      `
      <defs><pattern id="hatch" width="5" height="5" patternUnits="userSpaceOnUse"><path d="M0 5L5 0" stroke="#618478" stroke-width="1"/></pattern></defs>
      <path d="M29 292H1031M60 288V296M1000 288V296" stroke="#8997ae"/>
      <path d="M20 20h16m-8-8v16M1024 20h16m-8-8v16M530 25v275" stroke="#b3bdd1" stroke-dasharray="3 3"/>
      ${arm(158)}${arm(687)}
      <g fill="#164dff" stroke="white" stroke-width="1"><path d="M833 254H869V291H833Z"/><path d="M833 254L841 248H877L869 254Z" fill="#7899ff"/><path d="M869 254L877 248V285L869 291Z" fill="#0833a9"/></g>
      <g stroke="#07824d" fill="none"><path d="M429 165H594" stroke-dasharray="4 4"/><path d="M584 160L595 165L584 170" stroke-width="2"/></g>
      <g class="annotations" font-size="13"><text x="530" y="150" text-anchor="middle" fill="#07824d">Δq → q*</text>
      <text x="158" y="316" text-anchor="middle">01 / ${t('INPUT', '示教臂')}</text><text x="687" y="316" text-anchor="middle">02 / ${t('EXECUTION', '执行臂')}</text></g>`,
      label,
    )}</div>
    <div class="controls"><label>${label}</label>${range(label, -60, 60, 12)}<output></output></div>` +
    (zh
      ? `<div class="adjust"><label><input type="checkbox"> 反转配对方向</label><span>执行臂参考 +50 · 行程比 1.2</span></div>`
      : '');
  const slider = $('input', box);
  function refresh() {
    const d = +slider.value;
    const target = 50 + ($('[type=checkbox]', box)?.checked ? -1 : 1) * 1.2 * d;
    const clipped = Math.min(100, Math.max(-100, target));
    all('.forearm', box).forEach((g, i) =>
      g.setAttribute('transform', `rotate(${((i ? (clipped - 50) / 1.2 : d) - 24) * 0.21})`),
    );
    $('output', box).textContent = zh
      ? `${d} → ${clipped.toFixed(1)}${target !== clipped ? ' 限幅' : ''}`
      : `${d > 0 ? '+' : ''}${d} → ${clipped.toFixed(1)}`;
  }
  box.oninput = refresh;
  refresh();
}
all('.pair').forEach(setupPair);

function trace(series, min, max, step, labels, visible) {
  const colors = ['#07824d', '#202c27', '#bd531d'];
  const x = (i) => 55 + 101 * i,
    y = (v) => 211 - (174 * (v - min)) / (max - min);
  return svg(
    600,
    255,
    `
    ${Array.from({ length: 5 }, (_, i) => min + ((max - min) * i) / 4)
      .map(
        (v) => `
    <path d="M55 ${y(v)}H560" stroke="#dbe3db"/>
    <text x="42" y="${y(v) + 5}" text-anchor="end">${v}</text>`,
      )
      .join('')}
    <path d="M${x(step)} 18V211" stroke="#8493a6" stroke-dasharray="4 4"/>
    ${labels.map((n, i) => `<text x="${x(i)}" y="239" text-anchor="middle">${n}</text>`).join('')}
    ${series
      .map((row, j) =>
        visible[j]
          ? `<g stroke="${colors[j]}" stroke-width="3" fill="white">
    <polyline points="${row.map((v, i) => x(i) + ',' + y(v)).join(' ')}" fill="none" stroke-dasharray="${j === 1 ? '7 5' : 'none'}"/>
    ${row.map((v, i) => `<circle cx="${x(i)}" cy="${y(v)}" r="${i === step ? 6 : 3.5}" />`).join('')}</g>`
          : '',
      )
      .join('')}`,
    t('Six steps', '六步曲线'),
  );
}
function setupPlot(box) {
  const sample = box.classList.contains('sample');
  const names = sample
    ? zh
      ? ['示教输入', '执行目标', '写后反馈']
      : ['Input', 'Sent', 'Feedback']
    : ['ACT', 'Hold', 'SmolVLA'];
  const labels = [1, 2, 3, 4, 5, 6].map((n) => (sample ? n + 67 : n));
  const rows = names.map((n, j) => (sample ? evidence.example.map((r) => r[j]) : evidence.series[n].steps));
  const key = sample ? t('Frame', '帧号') : t('Prediction step', '预测步');
  box.innerHTML =
    title(
      sample
        ? t('Gripper opening · %', '夹爪开度 · %')
        : t('Mean absolute error · pp', '平均绝对误差 · 标定百分点'),
      sample ? 'EP 46' : t('Offline · 158 windows', '离线 · 158 窗口'),
    ) +
    `<div class="legend">${names.map((n, j) => `<label><input type="checkbox" ${sample || j < 2 ? 'checked' : ''}>${n} <b></b></label>`).join('')}</div>
    <div class="plot"></div>
    <div class="controls">${key}${range(key, 0, 5, sample ? 2 : 5)}<output></output></div><div class="note"></div>`;
  const toggles = all('[type=checkbox]', box);
  function refresh() {
    const step = +$('[type=range]', box).value;
    const enabled = toggles.map((el) => el.checked);
    const count = enabled.filter(Boolean).length;
    toggles.forEach((el, i) => {
      el.disabled = el.checked && count === 1;
      $('b', el.parentNode).textContent = el.checked ? rows[i][step].toFixed(2) : '—';
    });
    $('.plot', box).innerHTML = trace(
      rows,
      sample ? 8 : 1,
      sample ? 24 : enabled[2] ? 5 : 3,
      step,
      labels,
      enabled,
    );
    $('output', box).textContent = labels[step];
    $('.note', box).textContent = sample
      ? t('Top / wrist timestamp gap', '顶视与腕视时间戳差') +
        ' · ' +
        evidence.example[step][3].toFixed(2) +
        ' ms'
      : t('All six steps', '六步均值') +
        ' · ' +
        names
          .filter((_, j) => enabled[j])
          .map((n) => n + ' ' + evidence.series[n].mean.toFixed(2))
          .join('  /  ');
  }
  box.oninput = refresh;
  refresh();
}
all('.sample,.chart').forEach(setupPlot);

const stages = [
  [
    'S2',
    'Agent',
    'Agent',
    'Select an observation or propose an action. A new goal can change the next decision.',
    '外部 Agent 选择要看的视角和下一步动作。用户改口时，先判断上一条指令是否已执行。',
  ],
  [
    'CLI',
    'Tools',
    '工具接口',
    'Read state or request a fresh image. A path preview has its own ID. Execution requires a separate request.',
    'state 读关节与状态，look 取新画面。plan 生成预览和编号，execute 单独引用有效编号。',
  ],
  [
    'S0',
    'Controller',
    '本地控制',
    'The arm service owns the serial port. It checks the preview, sends bounded commands and reads joint feedback.',
    'Arm Broker 独占串口。控制器核对起点与限位，分步发送目标，读取编码器，再用正运动学估计偏差。',
  ],
  [
    'RGB',
    'Observe',
    '再观察',
    'Inspect another frame. A matching encoder value alone cannot tell us if the cube stayed in the box.',
    '再看一帧。关节到位以后，仍须确认蓝块是否随夹爪提起、释放后是否留在盒内。',
  ],
  [
    'S1',
    'Learned skill',
    '学习策略',
    'Proposed handoff. Check start pose and camera configuration, run one policy writer, clear pending actions before returning control.',
    '待验证的交接。检查 Ready 姿态、空爪与相机配置，交由唯一的策略执行器写动作。退出时清空旧动作，回读后归还控制权。',
  ],
  [
    'A / B',
    'Teleoperate',
    '双从臂示教',
    'Read the passive arm, map the displacement and record the commands sent to the active arm.',
    '读取被动臂的编码器，映射关节变化，再把执行臂的实际发送值和前后反馈分开保存。',
  ],
  [
    'RGB + q',
    'Dataset',
    '示教数据',
    'Each training example joins a top view, a wrist view and the measured joint state with the command for that step.',
    '顶视、腕视、动作前的关节状态和任务文字，与当拍的发送目标配对。以整条示教为单位划分训练集和留出集。',
  ],
  [
    'ACT / VLA',
    'Train & replay',
    '训练与回放',
    'Train local policies and compare action chunks with held-out commands before evaluating them on hardware.',
    '训练 ACT、微调 SmolVLA，再预测留出示教中的动作片段。离线误差衡量与记录的接近程度。',
  ],
];
all('.flow').forEach((box) => {
  const node = (i) => {
    const [id, en, cn] = stages[i];
    return `<button data-index="${i}" aria-pressed="false"><small>${id}</small>${t(en, cn)}</button>`;
  };
  box.innerHTML =
    title(t('System architecture', '系统架构'), t('Select a node', '点选节点查看职责')) +
    `<div class="routes">
    <div class="micro">01 / ${t('Online control', '在线控制')}</div>
    <div class="lane">${[0, 1, 2, 3].map(node).join('')}</div>
    <div class="return">←　${t('New observation', '再次观察')}</div>
    <div class="handoff">${t('Proposed policy handoff', '待验证的策略交接')} ↑</div>
    <div class="micro">02 / ${t('Offline learning', '离线学习')}</div>
    <div class="lane">${[5, 6, 7, 4].map(node).join('')}</div>
    </div><p aria-live="polite"></p>`;
  const buttons = all('button', box);
  buttons.forEach(
    (btn, i) =>
      (btn.onclick = () => {
        buttons.forEach((el) => el.setAttribute('aria-pressed', el === btn));
        $('p', box).textContent = stages[btn.dataset.index][zh ? 4 : 3];
      }),
  );
  buttons[1].click();
});

function archDefs(id) {
  return `<defs>
    <marker id="${id}-arr" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M1 1.5L8.5 5L1 8.5Z" fill="#7c8880"/>
    </marker>
    <marker id="${id}-arr-g" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M1 1.5L8.5 5L1 8.5Z" fill="#087847"/>
    </marker>
  </defs>`;
}
function archBox(x, y, w, h, line1, line2, tone = 'peach') {
  const styles = {
    peach: 'fill="#fce8d9" stroke="#ecc7ab" stroke-width="1.2"',
    sage: 'fill="#e7f3eb" stroke="#b3d6bf" stroke-width="1.2"',
    hub: 'fill="#f8dcc7" stroke="#dfae89" stroke-width="1.4"',
    dashed: 'fill="#f3f5f7" stroke="#aeb9c7" stroke-width="1.2" stroke-dasharray="5 3"',
    ink: 'fill="#1d2f25" stroke="#1d2f25" stroke-width="1.2"',
  };
  const cx = x + w / 2;
  const textHtml = line2
    ? `<text class="t-title" x="${cx}" y="${y + h / 2 - 5}" text-anchor="middle">${line1}</text>
       <text class="t-sub" x="${cx}" y="${y + h / 2 + 13}" text-anchor="middle">${line2}</text>`
    : `<text class="t-title" x="${cx}" y="${y + h / 2 + 5}" text-anchor="middle">${line1}</text>`;
  return `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="10" ${styles[tone]}/>${textHtml}`;
}
function archGroupFrame(x, y, w, h) {
  return `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="10" fill="#ffffffcc" stroke="#dde3d9" stroke-width="1.15"/>`;
}
function archGroupTab(x, y, w, label) {
  return `<rect x="${x}" y="${y - 11}" width="${w}" height="22" rx="6" fill="#fafbf8" stroke="#d8dfd4" stroke-width="1"/>
    <text class="t-layer" x="${x + w / 2}" y="${y + 4}" text-anchor="middle">${label}</text>`;
}
function archGroup(x, y, w, h, label) {
  return `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="10" fill="#ffffffcc" stroke="#dde3d9" stroke-width="1.1"/>
    <text class="t-layer" x="${x + w / 2}" y="${y + 21}" text-anchor="middle">${label}</text>`;
}
function archPill(cx, cy, w, text, tone = 'peach') {
  const fill = tone === 'sage' ? '#e7f3eb' : '#fce8d9';
  const stroke = tone === 'sage' ? '#b3d6bf' : '#ecc7ab';
  return `<rect x="${cx - w / 2}" y="${cy - 12}" width="${w}" height="24" rx="12" fill="${fill}" stroke="${stroke}" stroke-width="1"/>
    <text class="t-edge" x="${cx}" y="${cy + 4}" text-anchor="middle">${text}</text>`;
}

all('.s012-arch').forEach((box) => {
  const arr = 'url(#s012-arr)';
  const arrG = 'url(#s012-arr-g)';
  const content = `
    ${archDefs('s012')}
    <line x1="70" y1="142" x2="70" y2="506" stroke="#c8d3c2" stroke-width="1.4" stroke-dasharray="4 4"/>

    <rect x="16" y="56" width="108" height="88" rx="10" fill="#fce8d9" stroke="#ecc7ab" stroke-width="1.2"/>
    <text class="t-tier" x="70" y="85" text-anchor="middle">S2</text>
    <text class="t-hz" x="70" y="105" text-anchor="middle">~0.1 Hz</text>
    <text class="t-sub" x="70" y="126" text-anchor="middle">${t('Helmholtzian', '亥姆霍兹推演')}</text>

    <rect x="16" y="262" width="108" height="98" rx="10" fill="#f3f5f7" stroke="#aeb9c7" stroke-width="1.2" stroke-dasharray="5 3"/>
    <text class="t-tier" x="70" y="292" text-anchor="middle">S1 / Tool</text>
    <text class="t-hz" x="70" y="312" text-anchor="middle">1–15 Hz</text>
    <text class="t-sub" x="70" y="332" text-anchor="middle">${t('Amortized · Skill', '摊销 · 肌肉记忆')}</text>
    <text class="t-sub" x="70" y="348" text-anchor="middle">${t('Gibsonian loop', '吉布森式耦合')}</text>

    <rect x="16" y="506" width="108" height="98" rx="10" fill="#e7f3eb" stroke="#b3d6bf" stroke-width="1.2"/>
    <text class="t-tier" x="70" y="538" text-anchor="middle">S0</text>
    <text class="t-hz" x="70" y="558" text-anchor="middle">15 Hz+</text>
    <text class="t-sub" x="70" y="578" text-anchor="middle">${t('Deterministic', '确定性闭环')}</text>
    <text class="t-sub" x="70" y="594" text-anchor="middle">${t('Serial & Guard', '串口与保护')}</text>

    ${archGroupFrame(142, 28, 918, 142)}
    ${archGroupTab(160, 28, 356, t('S2 · General Multimodal Decision & Interaction', 'S2 · 通用多模态决策与交互层（Task & Recovery）'))}
    ${archBox(160, 60, 224, 90, t('Language & Multimodal Task', '自然语言与多模态任务'), t('Open goals · Re-steering', '开放指令 · 改口 · Steerability'), 'hub')}
    ${archBox(412, 60, 340, 90, t('Frontier VLM / External Agent', '通用 VLM / 外部 Agent'), 'DeepSeek-V4.1-Flash-1214 · Codex · Antigravity', 'peach')}
    ${archBox(780, 60, 262, 90, t('Runtime Planning & Recovery', '运行时规划与失败恢复'), t('Tool orchestration · Re-measure', '工具编排 · 遮挡重测 · 状态复核'), 'peach')}
    <g fill="none" stroke="#7c8880" stroke-width="1.3">
      <path d="M384 105H412" marker-end="${arr}"/>
      <path d="M752 105H780" marker-end="${arr}"/>
    </g>

    ${archGroupFrame(142, 228, 438, 168)}
    ${archGroupTab(160, 228, 268, t('Harness · Amortized Tools (Active)', 'Harness · 确定性摊销工具（主路径）'))}
    ${archBox(160, 260, 194, 66, t('Perception & Geometry', '视觉感知与几何投影'), t('SAM3 (MPS) · Ray-plane IK', 'SAM3 (MPS) · 顶视射线求交'), 'peach')}
    ${archBox(368, 260, 194, 66, t('Guarded Motion & Fan-Out', '受控运动与接口扇出'), t('./robot CLI · MCP · Preview', './robot CLI · MCP · 路径预览'), 'peach')}
    <rect x="160" y="340" width="402" height="38" rx="8" fill="#eef5e8" stroke="#c3d8b4" stroke-width="1"/>
    <text class="t-edge-g" x="361" y="363" text-anchor="middle">${t('DeepSeek Bare 0/3 → RUA 2/3 · GPT Astra 100% SR (block & tape)', 'DeepSeek Bare 0/3 → RUA 2/3 · GPT Astra 有效局 SR 100%（绿块+胶带）')}</text>

    <rect x="602" y="228" width="458" height="168" rx="10" fill="#ffffffcc" stroke="#b3bec9" stroke-width="1.2" stroke-dasharray="5 3"/>
    <rect x="620" y="217" width="286" height="22" rx="6" fill="#fafbf8" stroke="#cfd7df" stroke-width="1"/>
    <text class="t-layer" x="763" y="232" text-anchor="middle">${t('S1 · Local Learned Policy (15 Hz)', 'S1 · 端到端局部策略（肌肉记忆 · 15 Hz）')}</text>
    ${archBox(620, 260, 198, 66, t('Dual-Follower Teleop', '双从臂遥操示教管线'), t('Delta mapping · 14/50 demos', '无主臂增量映射 · 14/50 示范'), 'dashed')}
    ${archBox(834, 260, 208, 66, t('ACT / VLA Action Chunks', 'ACT / VLA 动作块推理'), t('MPS prefetch 71.5ms · 11.5s', 'MPS 预取 71.5ms · 11.5s 入盒'), 'dashed')}
    <path d="M818 293H834" fill="none" stroke="#85929f" stroke-width="1.3" marker-end="${arr}"/>
    <rect x="620" y="340" width="422" height="38" rx="8" fill="#f3f5f7" stroke="#c7d0da" stroke-width="1" stroke-dasharray="4 3"/>
    <text class="t-edge-d" x="831" y="363" text-anchor="middle">${t('In-dist 9/9 · 3 cm shift 0/3 → Escalate to S2 (handoff pending)', '示教位 9/9 高速复现 · 3 cm 偏移 0/3 → 越界交回 S2（动态交接待联调）')}</text>

    ${archGroupFrame(142, 456, 918, 206)}
    ${archGroupTab(688, 456, 354, t('S0 · Deterministic Control & Low-Precision Hardware', 'S0 · 确定性底层控制与低精度硬件（15 Hz 闭环）'))}
    ${archBox(160, 488, 282, 66, 'Arm & Camera Broker', t('Exclusive lease · Queue clear · Stream', '唯一写入租约 · 清队中断 · 共享帧流'), 'hub')}
    ${archBox(460, 488, 282, 66, t('S0 Control & Supply Guard', '保高微调、限流夹爪与供电守卫'), t('nudge · contact-stop · 5V5A guard', 'nudge · 闭环接触停稳 · 5V5A 守卫'), 'sage')}
    ${archBox(760, 488, 282, 66, 'Workstation Profile & PoseIK', t('Calib hash · 180° rot · Finger TCP', '标定摘要 · 180° 换算 · 指垫 TCP'), 'sage')}
    ${archBox(160, 578, 432, 66, t('SO-101 Follower Arm B (SCS215)', 'SO-101 执行臂 B（SCS215 串行舵机）'), t('Low stiffness · No F/T · Goal / Present split', '低刚度 · 无力矩传感 · Goal / Present 严格分离'), 'sage')}
    ${archBox(610, 578, 432, 66, t('Fixed Overhead + Wrist RGB (640×480)', '固定顶视 + 腕视双目 RGB（640 × 480）'), t('Global localization + close-range grasp check', '全局去遮挡定位 + 近场夹持视觉复核'), 'sage')}
    <g fill="none" stroke="#7c8880" stroke-width="1.3">
      <path d="M442 521H460" marker-start="${arr}" marker-end="${arr}"/>
      <path d="M742 521H760" marker-start="${arr}" marker-end="${arr}"/>
      <path d="M301 554V578" stroke="#087847" marker-end="${arrG}"/>
      <path d="M826 578V554" marker-end="${arr}"/>
    </g>

    <path d="M494 170V228" fill="none" stroke="#087847" stroke-width="1.5" marker-end="${arrG}"/>
    <rect x="419" y="187" width="150" height="24" rx="12" fill="#fce8d9" stroke="#ecc7ab" stroke-width="1"/>
    <text class="t-edge" x="494" y="203" text-anchor="middle">${t('Tool calls · JSON / Code', '工具调用 · JSON / 代码')}</text>

    <path d="M970 170V228" fill="none" stroke="#7c8880" stroke-width="1.35" stroke-dasharray="5 3" marker-start="${arr}" marker-end="${arr}"/>
    <rect x="894" y="187" width="152" height="24" rx="12" fill="#f3f5f7" stroke="#aeb9c7" stroke-width="1"/>
    <text class="t-edge-d" x="970" y="203" text-anchor="middle">${t('Planned handoff / Escalate', '计划中交接 / 异常收回')}</text>

    <path d="M276 396V488" fill="none" stroke="#087847" stroke-width="1.5" marker-end="${arrG}"/>
    <rect x="204" y="414" width="144" height="24" rx="12" fill="#e7f3eb" stroke="#b3d6bf" stroke-width="1"/>
    <text class="t-edge-g" x="276" y="430" text-anchor="middle">${t('Guarded primitives', '受控原语 · 预览核对')}</text>

    <path d="M831 396V426H398V488" fill="none" stroke="#7c8880" stroke-width="1.35" stroke-dasharray="5 3" stroke-linejoin="round" marker-end="${arr}"/>
    <rect x="542" y="414" width="174" height="24" rx="12" fill="#f3f5f7" stroke="#aeb9c7" stroke-width="1"/>
    <text class="t-edge-d" x="629" y="430" text-anchor="middle">${t('15 Hz chunks (sole lease)', '15 Hz 动作块（独占租约）')}</text>

    <g fill="none" stroke="#087847" stroke-width="1.45" stroke-linejoin="round">
      <path d="M1042 611H1130V105H1042" marker-end="${arrG}"/>
      <path d="M1130 293H1042" stroke="#7c8880" stroke-width="1.3" stroke-dasharray="5 3" marker-end="${arr}"/>
    </g>
    <rect x="1076" y="388" width="108" height="40" rx="12" fill="#e7f3eb" stroke="#b3d6bf" stroke-width="1"/>
    <text class="t-edge-g" x="1130" y="405" text-anchor="middle">${t('RGB + Encoders', 'RGB + 编码器')}</text>
    <text class="t-edge-g" x="1130" y="421" text-anchor="middle">${t('Closed feedback', '闭环实测反馈')}</text>
  `;
  box.innerHTML =
    title(
      t('RUA-101 Hierarchical Control Architecture (S2 / S1 / S0)', 'RUA-101 分层具身控制架构（S2 / S1 / S0）'),
      t('Multi-timescale roles · Exclusive lease', '多时间尺度分工 · 唯一硬件租约'),
    ) +
    `<div class="arch-canvas">${svg(1210, 688, content, t('RUA-101 S2, S1, and S0 hierarchical control architecture', 'RUA-101 S2、S1、S0 分层具身控制架构图'))}</div>` +
    `<div class="arch-foot"><span>${t(
      'S2 plans and recovers across positions, Harness amortizes geometry and perception, S1 executes fast in-distribution skills, and S0 guards low-precision hardware under a single lease.',
      'S2 负责规划与恢复，Harness 摊销几何感知，S1 承担高速肌肉记忆，S0 以唯一租约守护执行。',
    )}</span><div class="arch-legend"><span><i style="background:#fce8d9;border:1px solid #ecc7ab"></i>${t('S2 / Harness', 'S2 / 确定性 Harness')}</span><span><i style="background:#e7f3eb;border:1px solid #b3d6bf"></i>${t('S0 Hardware Loop', 'S0 硬件与底层闭环')}</span><span><i style="background:#f3f5f7;border:1px dashed #aeb9c7"></i>${t('S1 Policy (handoff pending)', 'S1 策略（交接待联调）')}</span></div></div>`;
});

all('.harness-arch').forEach((box) => {
  const arr = 'url(#ha-arr)';
  const arrG = 'url(#ha-arr-g)';
  const content = `
    ${archDefs('ha')}
    ${archGroupFrame(46, 72, 368, 114)}
    ${archGroupFrame(444, 42, 578, 198)}
    ${archGroupFrame(140, 286, 562, 192)}
    ${archGroupFrame(688, 444, 364, 148)}
    ${archGroupFrame(576, 622, 224, 130)}
    ${archGroupFrame(832, 622, 220, 114)}

    ${archBox(62, 104, 162, 64, t('SO-101 Arm B', 'SO-101 B 臂'), 'SCS215 · 5V + Gripper', 'sage')}
    ${archBox(238, 104, 160, 64, t('Top + Wrist RGB', '顶视 + 腕视 RGB'), t('640×480 · no depth', '640×480 · 无深度'), 'sage')}

    ${archBox(534, 72, 276, 54, t('Robot SDK / Fan-Out Hub', 'Robot SDK / 统一扇出入口'), './robot CLI · MCP · Python API', 'hub')}
    ${archBox(462, 154, 166, 66, t('Spatial Geometry', '空间几何'), 'to_world / to_pixel', 'peach')}
    ${archBox(644, 154, 174, 66, t('Visual Perception', '视觉感知'), 'look / find / measure', 'peach')}
    ${archBox(834, 154, 170, 66, t('Motion Primitives', '操作原语'), 'goto / nudge / gripper', 'peach')}

    ${archBox(158, 318, 164, 62, 'Camera Broker', t('Shared JPEG · 180° rot', '共享帧 · 180° 换算'), 'sage')}
    ${archBox(338, 318, 178, 62, 'Perception Service', t('OpenCV · SAM 3 HTTP', 'OpenCV · SAM 3 微服务'), 'peach')}
    ${archBox(532, 318, 154, 62, 'Arm Broker', t('PoseIK · Serial owner', 'PoseIK · 独占串口'), 'sage')}
    ${archBox(158, 400, 248, 58, 'Workstation Profile', t('Calibration hashes · TCP', '标定摘要 · 外参 · TCP'), 'sage')}
    ${archBox(424, 400, 262, 58, t('Supply Guard & S1 Policy', '供电保护与 S1 策略服务'), t('Sliding window · ACT / VLA', '滑动窗保护 · ACT / SmolVLA'), 'dashed')}

    ${archBox(780, 344, 242, 58, t('User Task', '用户任务'), 'Put the green block / tape in the box', 'hub')}

    ${archBox(794, 474, 200, 42, 'Conversation Loop', '', 'peach')}
    ${archBox(704, 534, 158, 42, 'Episode Session', '', 'peach')}
    ${archBox(878, 534, 158, 42, t('Context & Image Window', '上下文与图像窗口'), '', 'peach')}

    ${archBox(592, 650, 192, 36, 'Persistent Python Kernel', '', 'peach')}
    ${archBox(616, 702, 144, 34, 'Robot Proxy', '', 'peach')}

    ${archBox(848, 656, 188, 60, t('Multimodal VLM', '多模态大模型'), 'DeepSeek · Codex · Claude', 'peach')}

    <g fill="none" stroke="#7c8880" stroke-width="1.3" stroke-linejoin="round">
      <!-- L2 Hub to 3 capability cards -->
      <path d="M672 126V140H545V154" marker-end="${arr}"/>
      <path d="M672 126V154" marker-end="${arr}"/>
      <path d="M672 126V140H919V154" marker-end="${arr}"/>

      <!-- L0 Sensors -> L1 Brokers -->
      <path d="M318 168V248H304V318" marker-end="${arr}"/>
      <path d="M143 168V268H574V318" marker-end="${arr}"/>

      <!-- L2 Capabilities -> L1 Adapters -->
      <path d="M500 220V256H330V390H282V400" marker-end="${arr}"/>
      <path d="M718 220V256H427V318" marker-end="${arr}"/>
      <path d="M902 220V272H632V318" marker-end="${arr}"/>

      <!-- L1 internal links -->
      <path d="M322 349H338" marker-end="${arr}"/>
      <path d="M609 380V400" marker-end="${arr}"/>

      <!-- L1 Arm Broker / Supply -> L0 SO-101 control loop (left outer bus) -->
      <path d="M555 458V504H22V18H143V104" stroke="#087847" marker-end="${arrG}"/>

      <!-- L2 -> L4 Execution feedback -->
      <path d="M744 240V534" marker-end="${arr}"/>

      <!-- User Task -> L4 Conversation Loop -->
      <path d="M894 402V474" marker-end="${arr}"/>

      <!-- L4 internal bidirectional -->
      <path d="M894 516V525H783V534" marker-start="${arr}" marker-end="${arr}"/>
      <path d="M894 516V525H957V534" marker-start="${arr}" marker-end="${arr}"/>

      <!-- L4 Episode Session <-> L3 Kernel <-> Robot Proxy (straight drop at x=760, clear of L3 tab) -->
      <path d="M760 576V650" marker-start="${arr}" marker-end="${arr}"/>
      <path d="M688 686V702" marker-start="${arr}" marker-end="${arr}"/>

      <!-- L5 VLM <-> L4 Conversation Loop (rises on right at x=1018, clear of L5 tab) -->
      <path d="M1018 656V606H1068V495H994" marker-start="${arr}" marker-end="${arr}"/>

      <!-- Right outer IPC bus: L3 Robot Proxy <-> L2 Robot SDK -->
      <path d="M688 736V768H1096V18H672V72" marker-start="${arr}" marker-end="${arr}"/>
    </g>

    <!-- Layer title tabs placed on clear sections of each frame border -->
    ${archGroupTab(224, 72, 176, t('L0 · Physical World', 'L0 · 物理世界'))}
    ${archGroupTab(796, 42, 212, t('L2 · Robot Capabilities', 'L2 · 统一能力层'))}
    ${archGroupTab(154, 286, 138, t('L1 · Adapters', 'L1 · 硬件适配'))}
    ${archGroupTab(914, 444, 126, t('L4 · Runtime', 'L4 · 运行时'))}
    ${archGroupTab(588, 622, 154, t('L3 · Code Exec', 'L3 · 代码执行'))}
    ${archGroupTab(844, 622, 160, t('L5 · Intelligence', 'L5 · 智能决策'))}

    ${archPill(280, 504, 114, t('Motor Commands', '控制指令 (5V)'), 'sage')}
    ${archPill(744, 372, 82, t('Feedback', '执行反馈'), 'peach')}
    ${archPill(1096, 392, 68, 'IPC', 'peach')}
  `;
  box.innerHTML =
    title(
      t('RUA-101 Layered Harness Architecture', 'RUA-101 分层系统与 Harness 架构'),
      t('L0 Physical → L5 Intelligence', 'L0 物理世界 → L5 智能决策'),
    ) +
    `<div class="arch-canvas">${svg(1140, 786, content, t('RUA-101 layered harness architecture L0 to L5', 'RUA-101 从 L0 到 L5 的分层 Harness 架构图'))}</div>` +
    `<div class="arch-foot"><span>${t(
      'Hardware control, calibration, perception microservices, persistent Python execution, and multimodal VLM loops are decoupled across six layers.',
      '硬件串口、工位标定、感知微服务、持久化 Python 内核与多模态 VLM 决策分六层解耦，统一通过 L2 能力层交换结构化状态与图像。',
    )}</span><div class="arch-legend"><span><i style="background:#e7f3eb;border:1px solid #b3d6bf"></i>${t('Hardware / Runtime', '硬件与运行时')}</span><span><i style="background:#fce8d9;border:1px solid #ecc7ab"></i>${t('Capabilities / Harness', '能力与智能体层')}</span><span><i style="background:#f3f5f7;border:1px dashed #aeb9c7"></i>${t('Guarded / S1 Policy', '保护与 S1 策略')}</span></div></div>`;
});

all('.api-tree').forEach((box) => {
  const arr = 'url(#at-arr)';
  const groups = [
    {
      label: t('Observe', '观测'),
      x: 42,
      w: 100,
      leaves: [
        { name: 'look', x: 20, w: 64 },
        { name: 'camera', x: 92, w: 76 },
      ],
    },
    {
      label: t('Perceive', '感知'),
      x: 280,
      w: 112,
      leaves: [
        { name: 'find', x: 186, w: 60 },
        { name: 'segment', x: 254, w: 78 },
        { name: 'measure', x: 340, w: 78 },
        { name: 'things', x: 426, w: 70 },
      ],
    },
    {
      label: t('Geometry', '几何'),
      x: 546,
      w: 108,
      leaves: [
        { name: 'to_world', x: 514, w: 84 },
        { name: 'to_pixel', x: 606, w: 80 },
      ],
    },
    {
      label: t('Action', '操作'),
      x: 836,
      w: 110,
      leaves: [
        { name: 'goto', x: 704, w: 60 },
        { name: 'nudge', x: 772, w: 60 },
        { name: 'gripper', x: 840, w: 74 },
        { name: 'home', x: 922, w: 64 },
        { name: 'pause/stop', x: 994, w: 92 },
      ],
    },
    {
      label: t('State & Lease', '任务与状态'),
      x: 1144,
      w: 120,
      leaves: [
        { name: 'state', x: 1104, w: 62 },
        { name: 'receipt', x: 1174, w: 68 },
        { name: 'lease', x: 1250, w: 62 },
      ],
    },
  ];
  const rootX = 20,
    rootW = 122,
    rootY = 18,
    rootH = 42;
  const catY = 126,
    catH = 42;
  const leafY = 236,
    leafH = 38;
  const rootPaths = groups
    .map((g, idx) => {
      const startX = rootX + 22 + idx * 18;
      const busY = 74 + idx * 8;
      const targetX = g.x + g.w / 2;
      return `<path d="M${startX} ${rootY + rootH}V${busY}H${targetX}V${catY}" marker-end="${arr}"/>`;
    })
    .join('');
  const leafPaths = groups
    .map((g) => {
      const n = g.leaves.length;
      return g.leaves
        .map((leaf, j) => {
          const offset = (j - (n - 1) / 2) * 14;
          const startX = g.x + g.w / 2 + offset;
          const busY = 186 + j * 8;
          const targetX = leaf.x + leaf.w / 2;
          return `<path d="M${startX} ${catY + catH}V${busY}H${targetX}V${leafY}" marker-end="${arr}"/>`;
        })
        .join('');
    })
    .join('');
  const groupBoxes = groups
    .map((g) => archBox(g.x, catY, g.w, catH, g.label, '', 'peach'))
    .join('');
  const leafBoxes = groups
    .flatMap((g) =>
      g.leaves.map(
        (leaf) =>
          `<rect x="${leaf.x}" y="${leafY}" width="${leaf.w}" height="${leafH}" rx="9" fill="#fce8d9" stroke="#ecc7ab" stroke-width="1.15"/>
           <text class="t-leaf" x="${leaf.x + leaf.w / 2}" y="${leafY + 24}" text-anchor="middle">${leaf.name}</text>`,
      ),
    )
    .join('');
  const content = `
    ${archDefs('at')}
    <g fill="none" stroke="#859189" stroke-width="1.2" stroke-linejoin="round">${rootPaths}${leafPaths}</g>
    ${archBox(rootX, rootY, rootW, rootH, 'robot', '', 'hub')}
    ${groupBoxes}
    ${leafBoxes}
  `;
  box.innerHTML =
    title(
      t('Unified Robot Primitive Tree', '统一 Robot 能力原语树'),
      t('5 Categories · 16 Primitives', '五大类 · 16 个核心原语'),
    ) +
    `<div class="arch-canvas">${svg(1332, 294, content, t('Robot capability tree across observe, perceive, geometry, action, and state primitives', '覆盖观测、感知、几何、操作与状态租约的统一机器人原语树'))}</div>` +
    `<div class="arch-foot"><span>${t(
      'Shared across ./robot CLI, Python Robot.from_config() SDK, and MCP tools. Monocular RGB only — planar height intersection replaces depth.',
      '同一套原语树向下共享 Broker 与 Workstation Profile，向上覆盖 ./robot CLI、Python SDK 与 MCP。无深度相机，几何投影通过已知高度平面求交完成。',
    )}</span></div>`;
});

all('.fanout-arch').forEach((box) => {
  const arr = 'url(#fo-arr)';
  const arrG = 'url(#fo-arr-g)';
  const content = `
    ${archDefs('fo')}
    ${archGroup(22, 16, 306, 404, t('Single-Source Core & Services', '单一事实来源与底层服务'))}
    ${archBox(38, 48, 274, 56, 'Workstation Profile', 'workstation.local.toml · SHA-256', 'sage')}
    ${archBox(38, 120, 274, 56, 'Arm Broker', t('Exclusive serial · Lease · PoseIK', '独占串口 · 租约 · PoseIK'), 'sage')}
    ${archBox(38, 192, 274, 56, 'Camera Broker', t('Top + Wrist shared JPEG stream', '顶视 + 腕视共享帧流'), 'sage')}
    ${archBox(38, 264, 274, 56, 'Perception Service', t('OpenCV local · SAM 3 / DINO HTTP', 'OpenCV 本地 · SAM 3 / DINO 微服务'), 'peach')}
    ${archBox(38, 336, 274, 56, 'Policy Service (S1)', t('ACT · SmolVLA (isolated env)', 'ACT · SmolVLA（独立训练环境）'), 'dashed')}

    ${archGroup(408, 92, 278, 242, t('Unified Abstraction Hub', '统一抽象枢纽'))}
    ${archBox(426, 128, 242, 62, 'Unified Robot API', 'Robot.from_config()', 'hub')}
    ${archBox(426, 206, 242, 46, t('Read-Only Default', '默认只读 + 显式租约'), 'state · look · to_world · find', 'peach')}
    ${archBox(426, 264, 242, 46, t('Guarded Execution', '受控执行 + 方向回执'), 'goto · nudge · gripper · receipt', 'sage')}

    ${archGroup(766, 34, 332, 368, t('Multi-Entry Fan-Out', '多入口扇出消费端'))}
    ${archBox(784, 68, 296, 62, './robot CLI', t('22 commands · JSON / -H / console', '22 个命令 · JSON / 人读 / console'), 'peach')}
    ${archBox(784, 150, 296, 62, 'MCP Server', t('robot_tools.py · 12 structured tools', 'robot_tools.py · 12 个结构化工具'), 'peach')}
    ${archBox(784, 232, 296, 62, 'Python Harness & Eval', t('Episode · Persistent Kernel · LIBERO', 'Episode · 持久化内核 · 自动化评测'), 'peach')}
    ${archBox(784, 314, 296, 62, t('External Agents', '外部通用智能体'), 'DeepSeek Harness · Codex · Claude', 'hub')}

    <g fill="none" stroke="#7c8880" stroke-width="1.35" stroke-linejoin="round">
      <!-- Core -> Hub -->
      <path d="M312 76H362V159H426" marker-end="${arr}"/>
      <path d="M312 148H362V159" />
      <path d="M312 220H362V229H426" marker-end="${arr}"/>
      <path d="M312 292H362V229" />
      <path d="M312 364H378V287H426" stroke-dasharray="5 3" marker-end="${arr}"/>

      <!-- Hub -> Fan-Out -->
      <path d="M668 159H724V99H784" stroke="#087847" marker-end="${arrG}"/>
      <path d="M724 159V181H784" stroke="#087847" marker-end="${arrG}"/>
      <path d="M668 229H724V263H784" stroke="#087847" marker-end="${arrG}"/>
      <path d="M724 263V345H784" stroke="#087847" marker-end="${arrG}"/>
    </g>
  `;
  box.innerHTML =
    title(
      t('Service Decoupling & Fan-Out Pipeline', '服务解耦与多入口扇出管线'),
      t('One Core → Four Interfaces', '一套底层服务 → 四类上层入口'),
    ) +
    `<div class="arch-canvas">${svg(1120, 436, content, t('Fan-out architecture from brokers and perception services to CLI, MCP, harness, and external agents', '从底层 Broker、标定配置和感知微服务向 CLI、MCP、Harness 与外部 Agent 扇出的架构图'))}</div>` +
    `<div class="arch-foot"><span>${t(
      'Lightweight OpenCV runs locally; heavy vision models (SAM 3 / Grounding DINO) and learned policies run in isolated environments over HTTP without polluting the control lock.',
      '轻量 OpenCV 本地运行；重型视觉模型（SAM 3 / Grounding DINO）与学习策略运行在独立环境或远端 GPU，通过 HTTP 接入，不污染根控制环境。',
    )}</span></div>`;
});
all('.geometry').forEach((box) => {
  const label = t('Object height', '物体高度');
  box.innerHTML =
    title(t('Ray–plane intersection', '射线与平面求交'), t('Illustration', '几何示意')) +
    '<div class="scene"></div><div class="controls">' +
    label +
    range(label, 0, 100, 48) +
    '<output></output></div>';
  const slider = $('input', box);
  box.oninput = () => {
    const h = +slider.value,
      x = 444 - 1.5 * h;
    $('.scene', box).innerHTML = svg(
      560,
      267,
      `
      <g fill="none" stroke="#8592a7" stroke-dasharray="5 5"><path d="M144 25V225M144 25L444 225M50 ${225 - h}H523"/></g>
      <path d="M35 225H525" stroke="#182338" stroke-width="2"/>
      <path d="M${x - 31} 225v-${h}h62v${h}Z" fill="#b1e3ca" stroke="#07824d"/>
      <path d="M144 25L${x} ${225 - h}" stroke="#07824d" stroke-width="3"/>
      <path d="M125 9h31v23h-31zM159 16l12-6v22l-12-6z" fill="#202c27" transform="rotate(34 144 25)"/>
      <circle cx="${x}" cy="${225 - h}" r="6" fill="#07824d"/>
      <text x="24" y="28">${t('Camera', '顶视相机')}</text>
      <text x="${x}" y="${208 - h}" text-anchor="middle" fill="#07824d">${t('Surface', '顶面')}</text>
      <text x="444" y="250" text-anchor="middle">${t('Desk projection', '桌面投影')}</text>
      <path d="M438 219l12 12m0-12l-12 12" stroke="#202c27" stroke-width="2"/>`,
      label,
    );
    $('output', box).textContent = h + '% H';
  };
  box.oninput();
});

const chapters = all('main section[id]');
const toc = $('.toc');
if (toc) {
  const links = all('a', toc);
  const sections = links.map((a) => document.getElementById(a.hash.slice(1)));
  function highlight() {
    const current = sections.findLast((s) => s.getBoundingClientRect().top <= 135) || chapters[0];
    links.forEach((a) => a.toggleAttribute('data-active', a.hash === '#' + current.id));
  }
  addEventListener('scroll', highlight, { passive: true });
  highlight();
  const menu = $('#menu');
  menu.onclick = () => menu.setAttribute('aria-expanded', toc.classList.toggle('open'));
  function closeMenu() {
    toc.classList.remove('open');
    menu.setAttribute('aria-expanded', 'false');
  }
  toc.onclick = closeMenu;
  const project = $('#project');
  project.onclick = () => {
    closeMenu();
    const chapter = chapters.findLast((s) => s.getBoundingClientRect().top <= 135) || chapters[0];
    const on = document.body.classList.toggle('projecting');
    project.textContent = on ? '退出投影' : '投影模式';
    project.setAttribute('aria-pressed', on);
    chapter.scrollIntoView();
  };
  addEventListener('keydown', (e) => {
    if (document.querySelector('dialog[open]')) return;
    if (e.key === 'Escape') {
      closeMenu();
      if (document.body.classList.contains('projecting')) project.click();
    }
    if (e.target.closest('input[type=range],video,select,textarea') || e.metaKey || e.ctrlKey || e.altKey)
      return;
    const i = chapters.findLastIndex((s) => s.getBoundingClientRect().top <= 135);
    const next = i + ({ ArrowLeft: -1, ArrowRight: 1 }[e.key] || 0);
    if (next !== i && chapters[next]) {
      e.preventDefault();
      location.hash = chapters[next].id;
    }
  });
  all('figure', $('article')).forEach((fig) => {
    const toggle = document.createElement('button');
    toggle.className = 'zoom';
    toggle.textContent = '⤢';
    toggle.setAttribute('aria-label', '放大图表');
    const dialog = document.createElement('dialog');
    fig.after(dialog);
    $('figcaption', fig).append(toggle);
    const spacer = document.createElement('div');
    function restore() {
      if (!dialog.contains(fig)) return;
      spacer.replaceWith(fig);
      toggle.textContent = '⤢';
      toggle.setAttribute('aria-label', '放大图表');
      toggle.focus({ preventScroll: true });
    }
    dialog.oncancel = (e) => {
      e.preventDefault();
      dialog.close();
      restore();
    };
    toggle.onclick = () => {
      if (dialog.open) {
        dialog.close();
        return restore();
      }
      Object.assign(spacer.style, { height: fig.offsetHeight + 'px', margin: getComputedStyle(fig).margin });
      fig.before(spacer);
      dialog.append(fig);
      dialog.showModal();
      toggle.textContent = '×';
      toggle.setAttribute('aria-label', '关闭大图');
    };
    dialog.onclose = () => {
      if (!dialog.open) restore();
    };
  });
}

const poses = all('.poses button');
poses.forEach(
  (btn, i) =>
    (btn.onclick = () => {
      poses.forEach((b) => b.setAttribute('aria-pressed', b === btn));
      all('.art img').forEach((image, j) => image.classList.toggle('show', i === j));
    }),
);
function shadeHeader() {
  $('header').classList.toggle('scrolled', scrollY > 35);
}
addEventListener('scroll', shadeHeader, { passive: true });
shadeHeader();

// A clip is a single continuous export. Event times are relative to its
// original first frame, before a constant playback speedup was applied.
const mediaRoot = new URL(zh ? '../' : './', location.href);
const localize = (value) => (typeof value === 'string' ? value : value?.[zh ? 'zh' : 'en']);
const fmtClock = (sec) => {
  const s = Math.max(0, sec);
  if (s < 60) return s.toFixed(1) + ' s';
  const m = Math.floor(s / 60);
  const r = (s - m * 60).toFixed(0).padStart(2, '0');
  return m + ':' + r;
};
const galleryGroups = new Map();

function buildReel(clip) {
  const { clip_id, src, start_ms, end_ms, speed, events = [] } = clip;
  const frame = document.createElement('div');
  frame.className = 'reel';
  const side = document.createElement('div');
  function append(tag, text) {
    const el = document.createElement(tag);
    el.textContent = text;
    side.append(el);
    return el;
  }
  const modeText = localize(clip.mode);
  append('small', modeText.includes('×') ? modeText : modeText + ' · ' + speed + '×');
  append('h3', localize(clip.role));
  append('p', localize(clip.result));
  const clock = append('small', t('Original time ', '原始物理用时 ') + fmtClock((end_ms - start_ms) / 1000));
  const list = append('ol', '');
  const video = src ? document.createElement('video') : null;
  if (video) {
    video.controls = true;
    video.playsInline = true;
    video.muted = true;
    video.preload = 'metadata';
    video.setAttribute('aria-label', localize(clip.role));
    video.onerror = () => {
      video.hidden = true;
      frame.classList.add('text-only');
      clock.textContent = t('Video unavailable locally', '视频文件未就绪（本地请置于 site/media/）');
      all('button', list).forEach((b) => (b.disabled = true));
    };
    if (clip.captions) {
      video.crossOrigin = 'anonymous';
      const track = document.createElement('track');
      track.kind = 'captions';
      track.srclang = zh ? 'zh' : 'en';
      track.src = new URL(localize(clip.captions), mediaRoot);
      track.default = true;
      video.append(track);
    }
    video.src = new URL(src, mediaRoot);
    frame.append(video);
  } else frame.classList.add('text-only');
  const items = events.map((e) => {
    const row = document.createElement('li');
    const jump = document.createElement(video ? 'button' : 'span');
    jump.textContent = fmtClock(e.ms / 1000);
    if (video)
      jump.onclick = () => {
        video.currentTime = e.ms / 1000 / speed;
        video.play().catch(() => {});
      };
    const parts = [e.type, e.output || e.input].map(localize).filter(Boolean);
    row.append(jump, ' ', parts.join(' · '));
    list.append(row);
    return row;
  });
  if (video)
    video.ontimeupdate = () => {
      if (video.error) return;
      const wall = video.currentTime * speed;
      clock.textContent =
        t('Physical time ', '原始物理用时 ') + fmtClock(wall) + ' / ' + fmtClock((end_ms - start_ms) / 1000);
      const index = events.findLastIndex((e) => e.ms <= wall * 1000);
      items.forEach((r, i) => r.classList.toggle('current', i === index));
    };
  frame.append(side);
  return { frame, video };
}

function addClip(clip) {
  const { clip_id, src, start_ms, end_ms, speed, events = [] } = clip;
  if (
    clip.public !== true ||
    !clip_id ||
    !clip.source ||
    !(speed > 0) ||
    !(end_ms > start_ms && start_ms >= 0) ||
    ![clip.role, clip.mode, clip.result].every(localize)
  )
    return;
  if (!src && !events.length) return;
  if (
    events.some(
      (e, i) =>
        e.clip_id !== clip_id ||
        !Number.isFinite(e.ms) ||
        e.ms < 0 ||
        e.ms > end_ms - start_ms ||
        (i && e.ms < events[i - 1].ms),
    )
  )
    return;
  const root =
    (clip.target && document.getElementById(clip.target)) ||
    (clip.target === 'rollout-gallery' && document.getElementById('demo')) ||
    $('.reels');
  if (!root) return;
  if (!galleryGroups.has(root)) galleryGroups.set(root, []);
  galleryGroups.get(root).push(clip);
}

clips.forEach(addClip);

galleryGroups.forEach((groupClips, root) => {
  if (groupClips.length === 1) {
    const { frame, video } = buildReel(groupClips[0]);
    root.append(frame);
    root.hidden = false;
    if (!zh && video && root.id === 'demo' && !$('#watch')) {
      const link = document.createElement('a');
      link.id = 'watch';
      link.href = '#demo';
      link.textContent = 'Watch demos ↓';
      $('.buttons a:nth-child(2)').replaceWith(link);
    }
    return;
  }
  const tabBar = document.createElement('div');
  tabBar.className = 'reel-tabs';
  tabBar.setAttribute('role', 'tablist');
  const panels = groupClips.map((clip, i) => {
    const built = buildReel(clip);
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.setAttribute('role', 'tab');
    btn.textContent = localize(clip.tab || clip.role);
    btn.onclick = () => selectTab(i);
    tabBar.append(btn);
    return { ...built, btn };
  });
  function selectTab(active) {
    panels.forEach(({ frame, video, btn }, i) => {
      const on = i === active;
      btn.setAttribute('aria-pressed', String(on));
      btn.setAttribute('aria-selected', String(on));
      frame.hidden = !on;
      if (!on && video && !video.paused) video.pause();
    });
  }
  root.append(tabBar);
  panels.forEach(({ frame }) => root.append(frame));
  selectTab(0);
  root.hidden = false;
  if (!zh && root.id === 'demo' && !$('#watch')) {
    const link = document.createElement('a');
    link.id = 'watch';
    link.href = '#demo';
    link.textContent = 'Watch demos ↓';
    $('.buttons a:nth-child(2)').replaceWith(link);
  }
});
