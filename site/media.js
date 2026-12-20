// Public clips only. See docs/showcase-site.md for the schema.
const clips = [{
  clip_id: 'act-r09',
  target: 'policy-demo',
  source: 'Session C · B · r09',
  public: true,
  src: 'media/b-act-10k-demo-30fps.mp4',
  start_ms: 0, end_ms: 16000, speed: 1,
  mode: { en: 'ACT · 10k / Arm B · 16 s', zh: 'ACT · 10k / B 臂真机 · 16 秒' },
  role: { en: 'Put the blue cube in the box.', zh: '把蓝色方块放进盒子' },
  result: {
    en: 'After 14 demonstrations, ACT controls arm B on its own. Watch the approach from above (left) and the release from the wrist (right).',
    zh: '左侧看顶视，右侧看腕视。先看夹爪如何对准蓝块，再看松爪后蓝块留在哪里。'
  },
  events: [
    [1500, 'Approach', '接近蓝块'],
    [5500, 'Grasp', '夹取'],
    [9000, 'Carry', '提起右移'],
    [12000, 'Release', '松爪落盒']
  ].map(([ms, en, zh]) => ({ clip_id: 'act-r09', ms, type: { en, zh } }))
}];
