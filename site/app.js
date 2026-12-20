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
  const root = clip.target ? document.getElementById(clip.target) : $('.reels');
  const frame = document.createElement('div');
  frame.className = 'reel';
  const side = document.createElement('div');
  function append(tag, text) {
    const el = document.createElement(tag);
    el.textContent = text;
    side.append(el);
    return el;
  }
  append('small', localize(clip.mode) + ' · ' + speed + '×');
  append('h3', localize(clip.role));
  append('p', localize(clip.result));
  const clock = append('small', '');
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
      clock.textContent = t('Video unavailable', '视频暂不可用');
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
    jump.textContent = (e.ms / 1000).toFixed(2) + ' s';
    if (video)
      jump.onclick = () => {
        video.currentTime = e.ms / 1000 / speed;
      };
    row.append(jump, ' ', [e.type, e.input, e.output].map(localize).filter(Boolean).join(' · '));
    list.append(row);
    return row;
  });
  if (video)
    video.ontimeupdate = () => {
      if (video.error) return;
      const wall = video.currentTime * speed;
      clock.textContent = t('Elapsed ', '原始用时 ') + wall.toFixed(2) + ' s';
      const index = events.findLastIndex((e) => e.ms <= wall * 1000);
      items.forEach((r, i) => r.classList.toggle('current', i === index));
    };
  frame.append(side);
  root.append(frame);
  root.hidden = false;
  if (!zh && video && !clip.target && !$('#watch')) {
    const link = document.createElement('a');
    link.id = 'watch';
    link.href = '#demo';
    link.textContent = 'Watch demo ↓';
    $('.buttons a:nth-child(2)').replaceWith(link);
  }
}
clips.forEach(addClip);
