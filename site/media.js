// Public clips only. See docs/showcase-site.md for the schema.
const clips = [
  {
    clip_id: 'ds-block-clean',
    target: 'rollout-gallery',
    tab: { en: 'DeepSeek · Block (12×)', zh: 'DeepSeek · 绿块干净 (12×)' },
    source: 'DeepSeek-V4.1-Flash · RUA Full · P01',
    public: true,
    src: 'media/rua-ds-block-clean-12x.mp4',
    start_ms: 0,
    end_ms: 503580,
    speed: 12,
    mode: { en: 'DeepSeek-V4.1-Flash · RUA Full · 501.5 s (12×)', zh: 'DeepSeek-V4.1-Flash · RUA Full · 原长 501.5 秒（12× 加速）' },
    role: { en: 'Asymmetric green block — clean single-grasp placement', zh: '非对称绿块：单次闭爪干净入盒（P01）' },
    result: {
      en: 'Single closed-loop grasp (load 142, 4.8 V), high-clearance transfer (Z = 120→112 mm), and clean retreat without disturbing the adjacent tape roll.',
      zh: '85 条命令完成闭环：单次闭爪稳夹（raw 377、负载 142、总线 4.8 V），高位越沿落盒并空爪撤离，邻近黑胶带与白盒零碰移。'
    },
    events: [
      [6600, 'Measure', '顶视测量', 'green block & box', '定位绿块与白盒'],
      [22000, 'Approach', '悬停逼近', 'pitch 90° · grasp-yaw', '对齐短边抓取角'],
      [239700, 'Descend', '低位对准', 'wrist close-up', '腕视确认两指包围'],
      [281000, 'Grasp', '单次闭爪', 'raw 377 · load 142', '限流接触停稳'],
      [347100, 'Lift', '高位抬升', 'Z = 120 mm', '短力矩臂抬足净空'],
      [416300, 'Transfer', '越沿移盒', 'Z = 112 mm', '高位送至盒口上方'],
      [460600, 'Release', '松爪落盒', 'gripper --open', '高位自然落入白盒'],
      [470600, 'Retreat', '空爪撤离', 'Z = 134 mm', '退开遮挡并顶视验收']
    ].map(([ms, en, zh, input, output]) => ({
      clip_id: 'ds-block-clean',
      ms,
      type: { en, zh },
      input,
      output: { en: input, zh: output }
    }))
  },
  {
    clip_id: 'ds-block-recovery',
    target: 'rollout-gallery',
    tab: { en: 'DeepSeek · 90° Recovery (20×)', zh: 'DeepSeek · 弹转 90° 自恢复 (20×)' },
    source: 'DeepSeek-V4.1-Flash · RUA Full · Recovery',
    public: true,
    src: 'media/rua-ds-block-recovery-20x.mp4',
    start_ms: 0,
    end_ms: 884330,
    speed: 20,
    mode: { en: 'DeepSeek-V4.1-Flash · RUA Full · 882.3 s (20×)', zh: 'DeepSeek-V4.1-Flash · RUA Full · 原长 882.3 秒（20× 加速）' },
    role: { en: 'Zero-shot long-edge recovery after 90° knock', zh: '绿块弹转 90° 后：零样本长边抓取与降载自恢复' },
    result: {
      en: 'After knocking the block 90° during early attempts, DeepSeek retreats to re-measure, switches zero-shot to a 40 mm long-edge grasp, computes --ratio 0.185 to clear a 5 V supply pause, and completes placement. (At 733 s the operator briefly nudges the side tape roll for cable clearance without touching the block.)',
      zh: '前期试探将积木意外碰弹旋转 90° 后，模型主动退开重测、零样本改夹 40 mm 长边；短提遇 5 V 欠压暂停后读懂日志自算 --ratio 0.185 减载保压，最终高位入盒。注：733 s 处操作者短时挪动旁侧黑胶带防线缆剐蹭，全程未触碰绿块。'
    },
    events: [
      [7900, 'Measure', '开局定位', 'top view', '顶视定位初始短边朝向'],
      [356700, 'Knock 90°', '碰弹偏转 90°', 'grasp miss', '闭合擦碰将绿块弹转 90°'],
      [434100, 'Re-measure', '退开重测', 'clear occlusion', '撤出遮挡重新测量新朝向'],
      [662700, 'Adapt', '切换长边', '40 mm long edge', '放弃原短边方案改夹长边'],
      [791800, 'Grasp', '低位稳夹', 'long-edge grip', '跨 40 mm 长边稳夹'],
      [807000, 'Recover', '降载解欠压', 'gripper --ratio 0.185', '自算比例将负载 478 压回 174'],
      [841800, 'Transfer', '高位越沿', 'Z ≥ 110 mm', '抬升越过盒壁送至盒口'],
      [858300, 'Release', '落盒验收', 'gripper --open', '松爪落盒并撤出顶视确认']
    ].map(([ms, en, zh, input, output]) => ({
      clip_id: 'ds-block-recovery',
      ms,
      type: { en, zh },
      input,
      output: { en: input, zh: output }
    }))
  },
  {
    clip_id: 'astra-block-clean',
    target: 'rollout-gallery',
    tab: { en: 'GPT Astra · Block (10×)', zh: 'GPT Astra · 绿块 (10×)' },
    source: 'GPT Astra (Codex CLI) · Independent Green Block',
    public: true,
    src: 'media/rua-astra-block-clean-10x.mp4',
    start_ms: 0,
    end_ms: 384080,
    speed: 10,
    mode: { en: 'GPT Astra (Codex CLI) · 396 s wall / 384 s video (10×)', zh: 'GPT Astra (Codex CLI) · 墙钟 396 秒 / 录像 384 秒（10× 加速）' },
    role: { en: 'Cross-model zero-retry green-block placement', zh: '跨模型独立绿块：1 次闭爪零重试干净入盒' },
    result: {
      en: '21 motion segments, 81.6 s cumulative motion, 1 grasp closure and 0 retries. Trusts wrist-camera physical enclosure over initial top-view projection (45.3 mm FK offset at closure) and uses staged pre-closing (ratio 0.60→0.15) to bring the moving finger into view.',
      zh: '零人工引导、无历史坐标：21 段动作、累计运动 81.6 秒、1 次闭爪零重试。闭爪时允许 FK 坐标偏离初测 45.3 mm，坚持以腕视两指物理包围为准，并分段预收拢（ratio 0.60→0.15）拉回活动指视野。'
    },
    events: [
      [30200, 'Enable', '空爪使能', '21 segments', '建立租约并确认净空'],
      [64100, 'Hover', '首次悬停', 'pitch 90°', '移至目标上方进入腕视'],
      [146000, 'Re-orient', '校正夹轴', 'grasp-yaw 139°', '识别长短边并转至短边'],
      [186300, 'Pre-close', '分段预收拢', 'ratio 0.34→0.15', '拉回活动指确认右缘'],
      [244800, 'Grasp', '单次闭爪', 'raw 377 · 0 retries', '两指完全包围一次稳夹'],
      [300900, 'Lift', '高位越沿', 'Z = 139 mm', '抬升越过白盒壁'],
      [343500, 'Release', '盒口松爪', 'Z = 124 mm', '投影核对落入盒内后释放'],
      [367300, 'Retreat', '空爪撤离', 'top verified', '撤出遮挡并顶视确认稳定']
    ].map(([ms, en, zh, input, output]) => ({
      clip_id: 'astra-block-clean',
      ms,
      type: { en, zh },
      input,
      output: { en: input, zh: output }
    }))
  },
  {
    clip_id: 'astra-tape-clean',
    target: 'rollout-gallery',
    tab: { en: 'GPT Astra · Tape Roll (8×)', zh: 'GPT Astra · 黑胶带卷 (8×)' },
    source: 'GPT Astra (Codex CLI) · Thin-Wall Black Tape Roll',
    public: true,
    src: 'media/rua-astra-tape-clean-8x.mp4',
    start_ms: 0,
    end_ms: 297920,
    speed: 8,
    mode: { en: 'GPT Astra (Codex CLI) · 293.1 s wall / 297.9 s video (8×)', zh: 'GPT Astra (Codex CLI) · 墙钟 293.1 秒 / 录像 297.9 秒（8× 加速）' },
    role: { en: 'Cross-object thin-walled tape roll via inner-hole pinch', zh: '跨物体泛化：薄壁黑胶带卷内孔对夹入盒' },
    result: {
      en: 'Outer diameter (~57 mm) exceeds the 40 mm gripper span, so GPT Astra inserts the fixed finger inside the hollow core and pinches the 6 mm rim against the moving finger—completing a single-grasp transfer in 16 commands (62.2 s motion).',
      zh: '胶带外径约 57 mm 超过夹爪 40 mm 标定上限：模型自主规划固定指伸入内孔、活动指卡住外壁对夹 6 mm 薄壁；途中碰移后抬高重定位，16 段动作单次闭合入盒撤离。'
    },
    events: [
      [29500, 'Enable', '空爪使能', '16 segments', '确认胶带内孔与右弧净空'],
      [68800, 'Approach', '右壁悬停', 'opening 28 mm', '张开匹配薄壁与孔径'],
      [103500, 'Re-align', '碰卷重定位', 'lift & re-project', '擦碰移位后主动抬高重测'],
      [151800, 'Insert', '固定指入孔', 'Z = 5.2 mm', '左指深入内孔、右指在外'],
      [161800, 'Pinch', '单次闭爪', 'raw 350 · 6 mm rim', '夹紧胶带卷薄壁'],
      [215900, 'Lift', '高位抬升', 'Z = 148→173 mm', '整卷离垫高位越沿'],
      [265300, 'Release', '盒口释放', 'opening 32 mm', '对准盒心张爪脱离内孔'],
      [283800, 'Retreat', '空爪撤出', 'top verified', '撤离遮挡并确认平放盒内']
    ].map(([ms, en, zh, input, output]) => ({
      clip_id: 'astra-tape-clean',
      ms,
      type: { en, zh },
      input,
      output: { en: input, zh: output }
    }))
  },
  {
    clip_id: 'ds-block-bare',
    target: 'rollout-gallery',
    tab: { en: 'DeepSeek · Bare I/O (20×)', zh: 'DeepSeek · Bare 裸基线 (20×)' },
    source: 'DeepSeek-V4.1-Flash · Bare Raw Joint I/O · 900 s',
    public: true,
    src: 'media/rua-ds-block-bare-20x.mp4',
    start_ms: 0,
    end_ms: 900250,
    speed: 20,
    mode: { en: 'DeepSeek-V4.1-Flash · Bare Raw I/O · 900.7 s (20×)', zh: 'DeepSeek-V4.1-Flash · Bare 纯关节裸基线 · 900.7 秒（20× 加速）' },
    role: { en: 'Ablation baseline: raw joint I/O without Harness (0/3)', zh: '消融对照：剥离 Harness 仅给原始关节 I/O（超时零接触）' },
    result: {
      en: 'Given only raw RGB frames and single-joint percent/jog commands (no IK, TCP, or visual geometry), the exact same model burns 177 commands and 8.55M tokens across 15 minutes without ever touching the block.',
      zh: '冻结同一 DeepSeek-V4.1-Flash 模型，剥离逆解、TCP 与视觉几何工具，仅开放原始相机帧与单关节百分比/点动：15 分钟消耗 177 条命令、855 万 Token，绿块纹丝未动并在盒侧超时。'
    },
    events: [
      [2500, 'Start', '初始状态', 'raw joint only', '仅暴露 6 关节读数与点动'],
      [300000, 'Explore', '盲目试探', 'no IK / TCP', '反复单轴微调估算运动方向'],
      [600000, 'Drift', '姿态偏移', 'model wait 68%', '缺乏几何映射偏离目标区'],
      [741100, 'Open', '尝试张爪', 'gripper 65%', '悬空张爪但末端未对准绿块'],
      [841000, 'Miss', '空夹未触', 'gripper 3%', '在盒侧空间反复空合'],
      [892700, 'Timeout', '900 s 超时', '0 contact', '耗尽 15 分钟预算绿块未动']
    ].map(([ms, en, zh, input, output]) => ({
      clip_id: 'ds-block-bare',
      ms,
      type: { en, zh },
      input,
      output: { en: input, zh: output }
    }))
  },
  {
    clip_id: 'act-r09',
    target: 'policy-demo',
    source: 'Session C · B · r09',
    public: true,
    src: 'media/b-act-10k-demo-30fps.mp4',
    start_ms: 0,
    end_ms: 16000,
    speed: 1,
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
  }
];
