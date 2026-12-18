"""Feedback-paced execution of prevalidated joint-space stages."""
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

from eai_robot.control.planning.demo import PROFILES, stage, build_plan
from eai_robot.calibration.servo.results import JOINTS


def check_status(backend):
    for sid in range(1, 7):
        status = backend.read(sid, 'Status')
        if status:
            raise RuntimeError(f'ID {sid} 状态寄存器报警：0x{status:02x}')


def run_stage(arm, item, max_step=20, on_progress=None):
    """Bound intermediate lag to 25 counts; enforce final arrival separately."""
    current = arm.positions()
    arm._check_pose(current)
    origin = {cal.id: max(cal.range_min, min(cal.range_max, current[cal.id]))
              for cal in arm.calibration.values()}
    goal = item['targets']
    steps = max(1, math.ceil(max(abs(goal[s] - origin[s]) for s in goal) / max_step))
    item['substeps'] = []
    for index in range(1, steps + 1):
        check_status(arm.backend)
        target = {sid: round(origin[sid] + (goal[sid] - origin[sid]) * index / steps) for sid in goal}
        ratios = [arm.calibration[name].ratio(target[arm.calibration[name].id]) for name in JOINTS]
        entry = {'targets': target, 'reached': False}
        item['substeps'].append(entry)
        started = time.monotonic()
        arrival_tolerance = arm.tolerance
        arm.tolerance = arrival_tolerance if index == steps else max(arrival_tolerance, 25)
        entry['tolerance_counts'] = arm.tolerance
        try:
            _, feedback = arm.move(ratios)
        except Exception as failure:
            # Retain exact feedback and per-joint error for a failed substep.
            try:
                feedback = getattr(failure, 'feedback', None)
                entry['feedback_source'] = 'at_failure_before_release' if feedback is not None else 'after_release'
                if feedback is None:
                    feedback = arm.positions()
                entry['feedback'] = feedback
                entry['errors'] = {sid: feedback[sid] - target[sid] for sid in target}
            except Exception as exc:
                entry['read_error'] = str(exc)
            raise
        finally:
            arm.tolerance = arrival_tolerance
        entry.update(feedback=feedback, reached=True, duration_seconds=round(time.monotonic() - started, 3))
        check_status(arm.backend)
        if on_progress is not None:
            on_progress()
        time.sleep(.08)
    return feedback


def teach_home(path, arm, calibration, margin):
    if Path(path).exists():
        raise ValueError('示教文件已存在，请使用新路径保存')
    pose = arm.inspect()
    if any(arm.backend.read(sid, 'Torque_Enable') for sid in range(1, 7)):
        raise ValueError('请先支撑机械臂并关闭六关节扭矩，再手动摆好起点并示教')
    stage(calibration, '示教起点', pose, margin)
    data = {'schema_version': 1, 'description': '用户手动摆放后只读采集的固定起点；未认证避碰',
            'home_raw': [pose[s] for s in range(1, 7)],
            'start_radius_counts': [200, 110, 110, 100, 220, 200],
            'calibration': {n: asdict(calibration[n]) for n in JOINTS}}
    # Check all profiles before saving a home that cannot execute their offsets.
    home, radius = pose, dict(enumerate(data['start_radius_counts'], 1))
    for profile in PROFILES:
        build_plan(calibration, pose, home, radius, profile, margin)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with Path(path).open('x', encoding='utf-8') as output:
        output.write(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    print(f'已只读采集固定起点：{path}，没有启用扭矩。', flush=True)
