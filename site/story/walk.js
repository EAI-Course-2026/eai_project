'use strict';
for (const link of all('[data-ref]')) {
  const n = Number(link.dataset.ref);
  link.href = works[n - 1][4];
  link.title = works[n - 1][2];
  link.target = '_blank';
  link.rel = 'noopener';
  const index = document.createElement('sup');
  index.textContent = '[' + n + ']';
  link.append(index);
}

const rounds = [
  [
    '观察',
    '先确认任务和初态',
    `print(robot.task)
print(robot.state())
robot.look()`,
    '任务、关节与相机画面',
    '第一张图用来辨认目标和容器。这里的 arm 代表已选定的执行臂。',
  ],
  [
    '定位',
    '从像素区域得到三维位置',
    `cubes = robot.find(text="red cube")
boxes = robot.find(text="box")
cube = robot.measure(cubes[0])
box = robot.measure(boxes[0])`,
    '假设坐标 · 米',
    '红块 (0.32, 0.08, 0.025)\n盒子 (0.38, −0.12, 0.060)\n假设两次查找都得到唯一候选。',
  ],
  [
    '接近',
    '先检查预抓取位姿',
    `def above(point, dz):
    x, y, z = point
    return [x, y, z + dz]

pre = above(cube.center, 0.10)
if robot.goto(arm, xyz=pre, pitch=90, dry_run=True).reached:
    robot.gripper(arm, "open")
    robot.goto(arm, xyz=pre, pitch=90)
robot.look()`,
    '预抓取点 · 米',
    '(0.32, 0.08, 0.125)\n本轮假设预览可达。否则要重选位姿，不能直接下探。',
  ],
  [
    '抓取',
    '用新观察修正抓取点',
    `cube = robot.measure(cube)
pose = compute_grasp(cube)
robot.goto(arm, xyz=pose, pitch=90)
grip = robot.gripper(arm, "close")
print(robot.state())`,
    '新变量 · grip',
    'compute_grasp 是示例里由 Agent 定义的辅助函数。新测量替换了第二轮记录的旧位置。',
  ],
  [
    '判断',
    '闭爪后，能抬升吗？',
    `if grip.holding is True:
    robot.goto(arm, by=[0, 0, 0.10])
else:
    robot.look()`,
    '设定夹持反馈',
    '选择下方的假设反馈，决定下一步。',
  ],
  [
    '验证',
    '释放后重新看盒子',
    `robot.goto(arm, xyz=above(box.center, 0.12))
robot.gripper(arm, "open")
robot.look()`,
    '放置参考点 · 米',
    '(0.38, −0.12, 0.180)\n即使开爪指令已发出，仍要从新观察确认红块留在盒内。',
  ],
];
const program = $('#program');
program.innerHTML = `<div class="steps">${rounds.map(([label], i) => `<button>0${i + 1}　${label}</button>`).join('')}</div>
<div class="run"><h3></h3><div class="snippet"><pre tabindex="0"></pre><div><b></b><p></p></div></div>
<div class="branch"><span>假设反馈</span><button>已夹持</button><button>未夹持或未知</button></div></div>
<div class="pager"><button>← 上一轮</button><small>教学推演 · 不执行代码</small><button></button></div>`;
const steps = all('.steps button', program),
  options = all('.branch button', program);
const [back, next] = all('.pager button', program);
let at = 0,
  held = true;
function renderRound(index) {
  at = index;
  const [, name, code, key, note] = rounds[at];
  steps.forEach((b, i) => b.setAttribute('aria-pressed', i === at));
  steps[5].disabled = !held;
  $('h3', program).textContent = name;
  $('pre', program).textContent = code;
  $('.snippet b', program).textContent = key;
  $('.snippet p', program).textContent =
    at === 4
      ? held
        ? '反馈为 True，允许抬升，再进入放置。'
        : '不抬升。请求新画面，返回第二轮重新定位。'
      : note;
  $('.branch', program).hidden = at !== 4;
  options.forEach((b, i) => b.setAttribute('aria-pressed', held === (i === 0)));
  back.disabled = !at;
  next.textContent = at === 5 ? '重新推演 ↺' : at === 4 && !held ? '回到定位 ↺' : '下一轮 →';
}
steps.forEach((b, i) => (b.onclick = () => renderRound(i)));
options.forEach(
  (b, i) =>
    (b.onclick = () => {
      held = i === 0;
      renderRound(4);
    }),
);
back.onclick = () => renderRound(at - 1);
next.onclick = () => renderRound(at === 4 && !held ? 1 : (at + 1) % 6);
renderRound(0);
