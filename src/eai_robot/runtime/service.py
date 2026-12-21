"""Single-owner hardware service for the local six-axis control desk.

All serial operations happen on one worker. HTTP threads only enqueue jobs and
read snapshots; stop is an event observed by the worker between servo reads.
"""
from __future__ import annotations

from collections import deque
from dataclasses import asdict
from datetime import datetime
import json
import math
from pathlib import Path
from queue import Empty, Queue
from threading import Event, Lock, Thread, current_thread
import time
import secrets

import numpy as np

from eai_robot.runtime.ownership import Preempted
from eai_robot.runtime.execution import power
from eai_robot.config import ROOT
from eai_robot.calibration.servo.results import JOINTS, feedback_in_range, load
from eai_robot.calibration.servo.workflow import save_manual_candidate
from eai_robot.runtime.execution.arm import ArmController, MotionPaused, inspect_hardware
from eai_robot.control.planning.demo import DEFAULT_HOME, PROFILES, build_plan, check_start, load_home
from eai_robot.geometry.joint_mapping import load_sidecar
from eai_robot.runtime.execution.demo import run_stage
from eai_robot.runtime.execution.demo import teach_home

from eai_robot.control.planning.cartesian import DeskCartesian, OffsetFK, PERIOD, LEASE_SECONDS, vector, speed
from eai_robot.control.reset.pair_ready import ReadyPrecisionError, ResetDeadline, ResetIncomplete

BAUDRATES = (1_000_000, 500_000, 250_000, 128_000, 115_200, 57_600, 38_400, 19_200)
MARGIN = 20
GRIPPER_TOLERANCE = 4
GRIPPER_SETTLE_TOLERANCE = 12
GRIPPER_HOLD_OVERDRIVE = 6
GRIPPER_STABLE_SAMPLES = 6
GRIPPER_STABLE_SPAN = 1
TRACKING_MAX_DEG = 16.0
TRACKING_MAX_COUNTS = 35
TRACKING_CONFIRM_FRAMES = 2
SETTLE_MAX_COUNTS = 15
SETTLE_MAX_MM = 10.0
GRASP_XY_TOLERANCE_MM = 3.0
GRASP_PAN_TRIM_ATTEMPTS = 3


class MotionCancelled(Exception):
    pass


class InterruptibleBackend:
    def __init__(self, backend, stop_event, packet=None):
        self.packet = packet or (lambda label, send: send())
        self.backend, self.stop_event = backend, stop_event
        self.last_goals = None

    def read(self, sid, register):
        if register == 'Present_Position' and self.stop_event.is_set():
            raise MotionCancelled('已请求停止运动')
        return self.backend.read(sid, register)

    def write(self, sid, register, value):
        if self.stop_event.is_set() and not (register == 'Torque_Enable' and value == 0):
            raise MotionCancelled('已请求停止运动')
        return self.packet((sid, register, value), lambda: self.backend.write(sid, register, value))

    def sync_positions(self, targets):
        if self.stop_event.is_set():
            raise MotionCancelled('已请求停止运动')
        result = self.packet(targets, lambda: self.backend.sync_positions(targets))
        self.last_goals = dict(targets)
        return result

    def close(self):
        return self.backend.close()


class ArmDeskService:
    def __init__(self, calibration_path, home_path=DEFAULT_HOME, backend_factory=None,
                 idle_poll_seconds=1.5, watchdog_seconds=8.0, endpoint_trim=None,
                 workstation=None, enforce_table_collision=False):
        self.endpoint_trim = endpoint_trim
        self.workstation = workstation
        self.enforce_table_collision = enforce_table_collision
        if calibration_path is None and workstation is not None and workstation.robot is not None:
            calibration_path = workstation.robot.joints_calibration
        if calibration_path is None:
            raise ValueError("calibration_path is required when workstation profile has no robot.calibration.joints")
        self.calibration_path, self.home_path = Path(calibration_path), Path(home_path)
        self.calibration = load(self.calibration_path)
        try:
            self.home, self.radius = load_home(self.home_path, self.calibration, MARGIN)
            home_required = False
        except (FileNotFoundError, ValueError):
            # A newly captured calibration intentionally invalidates an older
            # home. Manual control remains independent of the optional home.
            self.home = self.radius = None
            home_required = True
        self.backend_factory = backend_factory or self._backend_factory
        self.idle_poll_seconds = idle_poll_seconds
        self.ownership = self._lease = None
        self._operator_release = self._serial_fenced = False
        self._hard_supply_pauses = 0
        self._lag_streak = 0
        self.trace = self.table = self.tip = self.grasp_center = self.attitude = None
        self.grasp_approach = None
        self.watchdog_seconds = watchdog_seconds
        self.lock = Lock()
        self.queue = Queue()
        self.stop_event = Event()
        self.pause_event = Event()
        self.stream = None
        self.cancelled_owners = {}
        self.preview = None
        self.last_policy_result = None
        self.cartesian = DeskCartesian(
            self.calibration, MARGIN, **load_sidecar(self.calibration_path)
        )
        self.shutdown_event = Event()
        self.backend = None
        self.arm = None
        self.homed = False
        self.last_client_seen = time.monotonic()
        self.captures = {name: [None, None] for name in JOINTS}
        self.state = {'connected': False, 'busy': False, 'stopping': False, 'faulted': False,
                      'homed': False, 'torque_on': False, 'control_enabled': False,
                      'motion_state': 'idle', 'targets': None,
                      'cartesian': {'frame': 'URDF base', 'tcp': 'gripper_frame_link',
                                    'actual': None, 'command_mm': None, 'requested_mm': None,
                                    'tracking_error_mm': None, 'joint_error_deg': None,
                                    'preview': None, 'stream_active': False, 'feedback_at': None,
                                    'notice': '只控制 XYZ；末端朝向可能变化。'},
                      'home_required': home_required,
                      'status': '等待连接',
                      'error': None, 'positions': None, 'joints': [], 'events': [],
                      'captures': self.captures, 'profile': None,
                      'port': '', 'backend': 'lerobot'}
        self.worker = Thread(target=self._loop, name='arm-desk-hardware', daemon=True)
        self.worker.start()
        self.watchdog = Thread(target=self._watchdog_loop, name='arm-desk-watchdog', daemon=True)
        self.watchdog.start()

    @staticmethod
    def _backend_factory(kind, port, baudrate):
        from eai_robot.hardware.drivers.backends import SerialBackend, LeRobotBackend
        return (SerialBackend if kind == 'serial' else LeRobotBackend)(port, baudrate)

    def _event(self, message):
        with self.lock:
            events = self.state['events']
            events.append({'time': datetime.now().strftime('%H:%M:%S'), 'message': str(message)})
            del events[:-80]
            self.state['status'] = str(message)

    def _set(self, **values):
        with self.lock:
            self.state.update(values)

    def snapshot(self, *, observer=False):
        with self.lock:
            if not observer:
                self.last_client_seen = time.monotonic()
            result = json.loads(json.dumps(self.state, ensure_ascii=False))
        result['calibration'] = [
            {'id': self.calibration[name].id, 'name': name,
             'allowed_min': min(self.calibration[name].ratio(self._manual_limits(name)[0]), self.calibration[name].ratio(self._manual_limits(name)[1])),
             'allowed_max': max(self.calibration[name].ratio(self._manual_limits(name)[0]), self.calibration[name].ratio(self._manual_limits(name)[1])),
             'min': self.calibration[name].range_min, 'max': self.calibration[name].range_max,
             'reverse': bool(self.calibration[name].drive_mode),
             'safe_min': self.calibration[name].position(0, MARGIN),
             'safe_max': self.calibration[name].position(1, MARGIN)}
            for name in JOINTS]
        result['home'] = [self.home[s] for s in range(1, 7)] if self.home else None
        result['profiles'] = list(PROFILES)
        return result

    def _cart_set(self, **values):
        with self.lock:
            self.state['cartesian'].update(values)

    def _motion_guard(self):
        if self.stop_event.is_set():
            raise MotionCancelled('已请求释放扭矩')
        if self.pause_event.is_set():
            raise MotionPaused('已暂停运动；保持扭矩')

    def _manual_limits(self, name):
        return self.calibration[name].bounds(MARGIN)

    def _targets(self, values, joints=None):
        if not isinstance(values, list) or len(values) != 6 or any(
                type(v) not in (float, int) or not math.isfinite(v) or not 0 <= v <= 1 for v in values):
            raise ValueError('必须输入六个 0..1 的有限数值')
        selected = list(JOINTS) if joints is None else joints
        if (not isinstance(selected, list) or not selected or
                any(not isinstance(name, str) or name not in JOINTS for name in selected) or
                len(set(selected)) != len(selected)):
            raise ValueError('请选择至少一个要调整的关节')
        targets = {}
        for name, value in zip(JOINTS, values, strict=True):
            if name not in selected:
                continue
            cal = self.calibration[name]
            low, high = cal.bounds(MARGIN)
            raw = cal.position(value)
            if not low <= raw <= high:
                raise ValueError(f'{name} 目标 {raw} 超出普通控制范围 {low}..{high}；标定范围 {cal.range_min}..{cal.range_max}')
            targets[cal.id] = raw
        return targets

    def _jog_target(self, name, current, delta):
        cal = self.calibration[name]
        low, high = cal.bounds(MARGIN)
        if not feedback_in_range(current, cal.range_min, cal.range_max):
            raise ValueError(f'{name} 反馈 {current} 超出标定反馈容差')
        current = max(cal.range_min, min(cal.range_max, current))
        target = current + delta
        inward = (cal.range_min <= current < low and delta > 0 and target <= high or
                  high < current <= cal.range_max and delta < 0 and target >= low)
        if not (low <= target <= high or inward):
            raise ValueError(f'{name} 当前 {current}，点动目标 {target}；下发范围 {low}..{high}。端点余量区仅允许向区间内部点动')
        return target

    def _check_home_start(self, positions):
        try:
            check_start(self.calibration, positions, self.home, self.radius)
        except ValueError as exc:
            raise ValueError(str(exc).replace('本演示入口', '归位入口（仅用于归位/演示）')) from exc

    def _supply(self):
        return {sid: dict(load=self.backend.read(sid, "Present_Load"),
                          voltage=self.backend.read(sid, "Present_Voltage")) for sid in (2, 3)}

    def _healthy_supply(self, label):
        started = time.monotonic()
        bad = good = 0
        hard_streak = hard_seen = paused = False
        while True:
            snap = self._supply()
            if self.trace:
                self.trace(self._lease, label, snap)
            hard_sample = any(abs(v["load"]) > power.LOAD_TRIP or v["voltage"] > power.VOLTAGE_HIGH_TRIP
                              for v in snap.values())
            undervoltage = any(v["voltage"] < power.VOLTAGE_LOW_TRIP for v in snap.values())
            if hard_sample or undervoltage:
                if hard_sample and not hard_seen:
                    hard_seen = True
                    self._hard_supply_pauses += 1
                    if self._hard_supply_pauses > power.SUPPLY_PAUSE_EVENTS:
                        raise power.ResetPowerFault(f"overload/overvoltage pause limit exceeded: {snap}")
                paused = True
                bad += 1
                good = 0
                hard_streak |= hard_sample
                if bad >= power.SUPPLY_CONFIRM_SAMPLES:
                    raise (power.ResetPowerFault if hard_streak else power.ResetSupplyError)(str(snap))
            elif not paused:
                return
            else:
                bad = 0
                hard_streak = False
                recovered = all(abs(v["load"]) <= power.LOAD_CLEAR and v["voltage"] >= power.VOLTAGE_LOW_CLEAR
                                for v in snap.values())
                good = good + 1 if recovered else 0
                if good >= power.SUPPLY_RECOVER_SAMPLES:
                    return
            if time.monotonic() - started > power.SUPPLY_RECOVERY_WINDOW:
                fault = power.ResetPowerFault if hard_seen else power.ResetSupplyError
                raise fault(f"supply paused without stable recovery: {snap}")
            time.sleep(power.SUPPLY_PAUSE_BACKOFF)

    def check_table(self, q):
        if not self.enforce_table_collision or self.table is None:
            return
        t = self.table @ self.cartesian.fk.forward_kinematics(q)
        if self.tip is None:
            raise ValueError("missing fixed finger calibration")
        if min(t[2, 3]*1000, t[2, 3]*1000 + t[2, :3] @ self.tip) <= 0:
            raise ValueError("TCP intersects tabletop")

    def _wire_send(self, packet, transmit):
        if current_thread() is not self.worker:
            raise RuntimeError("serial write outside device worker")
        # The only lease-free write is terminal x, exactly Torque_Enable=0.
        if self._operator_release and packet[4:-1] == bytes((3, 40, 0)):
            return transmit()
        return self.ownership.send(self._lease, transmit)

    def _packet(self, label, send):
        if self.ownership is None:
            return send()
        if self._operator_release and isinstance(label, tuple) and label[1:] == ("Torque_Enable", 0):
            try:
                self.trace(None, label, self._supply())
            except Exception as exc:
                self._event(f"释放时遥测不可用：{exc}")
            return send()
        self.ownership.check(self._lease)
        if isinstance(label, dict):
            try:
                self.check_table(self.cartesian.angles(label))
            except ValueError as exc:
                raise MotionPaused(str(exc)) from exc
        self._healthy_supply(label)
        if isinstance(label, dict) and self.arm.enabled:
            for sid in range(1, 7):
                if self.backend.read(sid, "Status") or self.backend.read(sid, "Torque_Enable") != 1:
                    raise RuntimeError(f"ID {sid} status alarm or torque lost")
        if not (isinstance(label, tuple) and label[1:] == ("Torque_Enable", 0)):
            self._motion_guard()
        return send() if self._serial_fenced else self.ownership.send(self._lease, send)

    def confirm_hold(self):
        done, confirmed = Event(), Event()
        self.queue.put(("confirm_hold", (done, confirmed), None))
        return done.wait(5) and confirmed.is_set()

    def operator_release(self):
        self.ownership.fault()
        self.stop_event.set()
        self._set(busy=True, stopping=True)
        self.queue.put(("operator_release", {}, None))

    def submit(self, action, payload=None, *, lease=None):
        if self.ownership and action not in ("connect", "cartesian_preview", "robot_goto_preview"):
            self.ownership.check(lease)

        payload = {} if payload is None else payload
        if action not in {'robot_goto', 'robot_goto_preview', 'robot_home', 'robot_gripper', 'robot_policy', 'connect', 'disconnect', 'enable_control', 'jog', 'home', 'move', 'demo', 'stop',
                          'capture', 'save_calibration', 'teach_home', 'pause', 'cartesian_preview',
                          'cartesian_execute', 'cartesian_step', 'cartesian_start', 'cartesian_intent'}:
            raise ValueError('未知操作')
        if not isinstance(payload, dict):
            raise ValueError('操作参数必须为对象')
        if action == 'cartesian_intent':
            direction = vector(payload.get('direction'), '方向', 1)
            velocity = speed(payload.get('speed'))
            sequence = payload.get('sequence')
            if type(sequence) is not int or sequence < 0:
                raise ValueError('连续控制序号无效')
            with self.lock:
                stream = self.stream
                if (stream is None or stream['owner'] != payload.get('owner') or
                        time.monotonic() >= stream['expires'] or self.pause_event.is_set() or
                        self.stop_event.is_set()):
                    raise RuntimeError('连续控制已停止；请松开并重新按下')
                if sequence <= stream['sequence']:
                    raise RuntimeError('已丢弃过期方向输入')
                stream.update(direction=direction, speed=velocity, sequence=sequence,
                              expires=time.monotonic() + LEASE_SECONDS)
            return
        if action == 'pause':
            with self.lock:
                if self.state['stopping']:
                    return
                if not self.state['connected'] or not self.state['control_enabled']:
                    return
                owner = payload.get('owner') or (self.stream or {}).get('owner')
                if isinstance(owner, str) and 1 <= len(owner) <= 80:
                    self.cancelled_owners[owner] = time.monotonic() + 30
                if not self.state['faulted']:
                    self.state['error'] = None
                self.pause_event.set()
                self.stream = None
                if self.state['busy']:
                    return
                self.state['busy'] = True
            self.queue.put((action, payload, lease))
            return
        if action == 'stop':
            with self.lock:
                self.stream = None
                self.preview = None
                self.state['stopping'] = True
                self.state['busy'] = True
                self.state['status'] = '正在停止并关闭扭矩…'
            self.stop_event.set()
            self.pause_event.set()
            self.queue.put((action, payload, lease))
            return
        # Validate untrusted input before it reaches the hardware worker.
        if action == 'connect':
            kind, port, baudrate = payload.get('backend'), payload.get('port'), payload.get('baudrate')
            if kind not in ('serial', 'lerobot') or not isinstance(port, str) or not port.strip() or len(port) > 256:
                raise ValueError('请选择后端并填写串口')
            if type(baudrate) is not int or baudrate not in BAUDRATES:
                raise ValueError('波特率无效')
        elif action in ('cartesian_preview', 'cartesian_step', 'cartesian_start'):
            payload = dict(payload)
            payload['speed'] = speed(payload.get('speed', 15))
            if action == 'cartesian_preview':
                payload['xyz'] = vector(payload.get('xyz'), 'XYZ', 1000).tolist()
            else:
                direction = vector(payload.get('direction'), '方向', 1)
                if not np.linalg.norm(direction):
                    raise ValueError('请选择移动方向')
                payload['direction'] = (direction / np.linalg.norm(direction)).tolist()
                if action == 'cartesian_step':
                    if payload.get('distance') not in (1, 5, 10) or type(payload.get('distance')) not in (int, float):
                        raise ValueError('单步距离仅支持 1、5、10 mm')
                elif (not isinstance(payload.get('owner'), str) or not 1 <= len(payload['owner']) <= 80 or
                      type(payload.get('sequence')) is not int or payload['sequence'] < 0):
                    raise ValueError('连续控制会话无效')
        elif action == 'cartesian_execute':
            if not isinstance(payload.get('preview_id'), str):
                raise ValueError('请先预览整条路径')
        elif action == 'move':
            self._targets(payload.get('values'), payload.get('joints'))
        elif action == 'jog':
            if payload.get('joint') not in JOINTS or type(payload.get('delta')) is not int or payload['delta'] not in (-5, 5):
                raise ValueError('点动仅支持指定关节 ±5 刻度')
        elif action == 'demo' and (payload.get('profile') not in PROFILES or payload.get('profile') == 'home'):
            raise ValueError('请选择演示版本')
        elif action == 'capture':
            if payload.get('joint') not in JOINTS or type(payload.get('endpoint')) is not int or payload['endpoint'] not in (0, 1):
                raise ValueError('请选择关节与 0/1 端点')
        with self.lock:
            if self.state['busy'] or self.state['stopping']:
                raise RuntimeError('当前任务正在执行，请先等待或停止')
            if self.state['faulted'] and action != 'disconnect':
                raise RuntimeError('设备会话已锁定，托稳后显式释放并断开连接')
            if action == 'disconnect' and self.state['torque_on']:
                raise RuntimeError('请先托稳并显式释放扭矩')
            if action == 'connect' and self.state['connected']:
                raise RuntimeError('已经连接，请先断开')
            if action != 'connect' and not self.state['connected']:
                raise RuntimeError('请先连接机械臂')
            if action in ('home', 'demo') and self.home is None:
                raise RuntimeError('当前校准尚无匹配起点，请先示教')
            if ((action.startswith("robot_") and action != "robot_goto_preview") or action in ('move', 'jog', 'cartesian_start', 'cartesian_step',
                                                         'cartesian_execute')) and not self.state['control_enabled']:
                raise RuntimeError('请先从当前姿态启用控制；停止后需重新启用')
            if action == 'jog':
                cal = self.calibration[payload['joint']]
                self._jog_target(payload['joint'], self.state['positions'][cal.id], payload['delta'])
            if action == 'enable_control' and self.state['control_enabled']:
                raise RuntimeError('控制已经启用')
            if action in ('home', 'demo') and self.state['positions'] is not None:
                self._check_home_start(self.state['positions'])
            if action in ('capture', 'save_calibration', 'teach_home') and self.state['torque_on']:
                raise RuntimeError('先停止并关闭扭矩，再采集校准')
            self.pause_event.clear()
            if action in ('enable_control', 'home', 'demo', 'move', 'jog', 'cartesian_start',
                          'cartesian_step', 'cartesian_execute'):
                self.last_client_seen = time.monotonic()
            if action == 'cartesian_start':
                now = time.monotonic()
                self.cancelled_owners = {o: t for o, t in self.cancelled_owners.items() if t > now}
                if payload['owner'] in self.cancelled_owners:
                    raise RuntimeError('此连续控制会话已取消；请重新按下')
                if len(self.cancelled_owners) > 128:
                    self.cancelled_owners.pop(next(iter(self.cancelled_owners)))
                self.stream = dict(owner=payload['owner'], sequence=payload['sequence'],
                                   direction=np.array(payload['direction']), speed=payload['speed'],
                                   expires=time.monotonic() + LEASE_SECONDS)
            if action not in ('cartesian_preview', 'cartesian_execute'):
                self.preview = None
                self.state['cartesian']['preview'] = None
            self.state['busy'] = True
            self.state['error'] = None
            self.state['status'] = '正在执行…'
            if action in ('robot_goto', 'robot_home', 'robot_gripper', 'robot_policy', 'move', 'jog', 'home', 'demo', 'cartesian_start', 'cartesian_step', 'cartesian_execute'):
                self.state['motion_state'] = 'moving'
            if action == 'robot_gripper':
                self.state['last_gripper'] = None
        self.queue.put((action, payload, lease))

    def _loop(self):
        while not self.shutdown_event.is_set():
            try:
                action, payload, self._lease = self.queue.get(timeout=self.idle_poll_seconds)
            except Empty:
                self._idle()
                continue
            if action == "shutdown":
                self.queue.task_done()
                return
            self._hard_supply_pauses = 0
            self._operator_release = action == "operator_release"
            if self._operator_release:
                action = "stop"
            try:
                if action == "confirm_hold":
                    if not self.arm or self.state["faulted"]:
                        raise RuntimeError("device unavailable")
                    self.preview = None
                    self._cart_set(preview=None)
                    self._refresh()
                    self._healthy_supply("HOLD")
                    if not self.arm.enabled and self.state["torque_on"]:
                        raise RuntimeError("partial torque")
                    self._hold("已确认保持")
                    payload[1].set()
                    continue
                if self.ownership and not self._operator_release and action not in ("connect", "cartesian_preview", "robot_goto_preview"):
                    self.ownership.check(self._lease)
                if action == 'stop':
                    self._stop()
                    self.stop_event.clear()
                    self.pause_event.clear()
                    self._set(motion_state='stopped')
                    self._event('已停止，六关节扭矩已释放')
                else:
                    if self.stop_event.is_set():
                        raise MotionCancelled('已请求停止运动')
                    self._dispatch(action, payload)
            except (Preempted, power.ResetSupplyError, ReadyPrecisionError, ResetIncomplete, ResetDeadline) as exc:
                if self.arm and self.arm.torque_touched and not self.arm.enabled:
                    self._fault(exc)
                else:
                    self._set(error=f"{type(exc).__name__}: {exc}")
                    self._pause_or_fault(str(exc))
            except MotionPaused as exc:
                if self.arm and self.arm.torque_touched and not self.arm.enabled:
                    self._fault(exc)
                else:
                    self._pause_or_fault(str(exc))
            except Exception as exc:
                if not isinstance(exc, MotionCancelled) or not self.stop_event.is_set():
                    self._fault(exc)
            finally:
                # Explicit release has a dedicated queued stop, never retry it here.
                if self.pause_event.is_set() and not self.stop_event.is_set():
                    self._pause_or_fault("已暂停运动，保持最后目标")
                if action in ('cartesian_start', 'cartesian_step', 'cartesian_execute'):
                    with self.lock:
                        self.stream = None
                    self._cart_set(stream_active=False)
                with self.lock:
                    if action == 'stop':
                        self.state['busy'] = False
                        self.state['stopping'] = False
                    elif self.state['stopping']:
                        self.state['busy'] = True
                    else:
                        self.state['busy'] = False
                if action == "confirm_hold":
                    payload[0].set()
                self._lease = None
                self._operator_release = False
                self.queue.task_done()

    def _dispatch(self, action, payload):
        if self.endpoint_trim and action in ('cartesian_step', 'cartesian_execute'):
            self._cart_set(last_endpoint=None)
        if action == 'connect':
            kind, port, baudrate = payload['backend'], payload['port'].strip(), payload['baudrate']
            backend = self.backend_factory(kind, port, baudrate)
            try:
                if self.ownership and hasattr(type(backend), "bind_fence"):
                    backend.bind_fence(self._wire_send)
                    self._serial_fenced = True
                arm = ArmController(InterruptibleBackend(backend, self.stop_event, self._packet), self.calibration,
                                    tolerance=15, timeout=8, motion='direct', allow_wide_range=True, retain_on_fault=True)
                arm.motion_guard = self._motion_guard
                arm.inspect()
                self.backend, self.arm = backend, arm
                self._set(connected=True, port=port, backend=kind)
                self._refresh()
                if self.state['torque_on']:
                    raise RuntimeError('连接时发现扭矩已开启；先停止并释放')
                self._event('六台 SCS215 已验证连接；当前仅只读')
            except BaseException:
                if self.backend is None:
                    backend.close()
                raise
        elif action == 'disconnect':
            self._stop()
            if self.backend is not None:
                self.backend.close()
            self.backend = self.arm = None
            self._set(connected=False, faulted=False, positions=None, joints=[], torque_on=False, homed=False, control_enabled=False, targets=None)
            self._cart_set(actual=None, command_mm=None, requested_mm=None, feedback_at=None)
            self._event('已断开串口，扭矩关闭')
        elif action == 'pause':
            self._hold('已暂停运动；保持扭矩')
        elif action == 'robot_policy':
            from eai_robot.policies.execution.broker_owner import run_broker_policy
            self.last_policy_result = None
            self._refresh()
            run_broker_policy(self, payload)
        elif action == "robot_goto_preview":
            from . import primitives
            self._refresh()
            start = self.arm.positions()
            self.arm._check_pose(start)
            try:
                plan, velocity, _ik, attitude = primitives.plan_goto(self, payload, start)
            except (ValueError, OSError, KeyError, TypeError, OverflowError) as exc:
                self.preview = None
                self._cart_set(preview=None, notice=str(exc))
                self._event(f'预览未通过：{exc}；未启动运动')
                return
            summary = self.cartesian.summary(plan, start, velocity)
            summary["attitude"] = {
                "pitch": attitude.pitch,
                "rotation": attitude.rotation,
                "yaw": attitude.yaw,
            }
            summary["path"] = payload.get("path", "line")
            summary["tcp"] = payload.get("tcp", "grasp_center")
            self.preview = None
            self._cart_set(preview=summary, notice=summary["message"])
            self._event(summary["message"])
        elif action.startswith("robot_"):
            from . import primitives
            self._refresh()
            start = self.arm.positions()
            self.arm._check_pose(start)
            try:
                if action == "robot_goto":
                    plan, velocity, ik, attitude = primitives.plan_goto(self, payload, start)
                elif action == "robot_home":
                    anchor = primitives.ready_anchor(self)
                else:
                    goals, raw, curve = primitives.gripper(self, payload, start[6])
            except (ValueError, OSError, KeyError, TypeError, OverflowError) as exc:
                self._set(error=str(exc))
                raise MotionPaused(str(exc)) from exc
            if action == "robot_goto":
                target = plan.requested_target * 1000
                cal_g = self.calibration["gripper"]
                grasp_approach = (
                    self.grasp_center is not None and payload.get("tcp", "grasp_center") == "grasp_center"
                    and 5 <= target[2] <= 15 and cal_g.ratio(start[6]) >= .12
                )
                if grasp_approach:
                    self.grasp_approach = (target[:2], False)
                start[6] = self.arm.backend.last_goals[6]
                self._execute_cartesian(plan, start, velocity, ik=ik, grasp_approach=grasp_approach)
                self.grasp_approach = (target[:2], True) if grasp_approach else None
                self.attitude = (self._lease, attitude)
            elif action == "robot_home":
                primitives.home(self, anchor)
                self.grasp_approach = None
            else:
                cal_g = self.calibration["gripper"]
                closing = cal_g.ratio(raw) < cal_g.ratio(start[6])
                if closing and self.grasp_approach is not None:
                    xy, approach_complete = self.grasp_approach
                    measured_xy = self._tcp_pose(start)["xyz_mm"][:2]
                    error_xy = float(np.linalg.norm(xy - measured_xy))
                    if not approach_complete or error_xy > GRASP_XY_TOLERANCE_MM:
                        raise MotionPaused(
                            f"抓取对齐未确认：XY 残差 {error_xy:.1f} mm（限 {GRASP_XY_TOLERANCE_MM:g} mm）；保持张爪"
                        )
                while goals[6] != raw:
                    self._motion_guard()
                    self.arm._check_pose(self.arm.positions())
                    goals[6] += max(-5, min(5, raw-goals[6]))
                    self.arm.backend.sync_positions(dict(goals))
                    self.arm._verify_goals(goals)
                    self._set(targets=dict(goals))
                    self.pause_event.wait(PERIOD)
                outcome, measured = self._wait_gripper(start[6], raw)
                # When closing settles against a rigid object, relax Goal_Position
                # to a bounded pinch overdrive so ID 6 does not draw heavy stall
                # current on the 5V bus during subsequent cantilever lifts.
                if outcome == "settled" and closing and abs(raw - measured) > GRIPPER_HOLD_OVERDRIVE:
                    direction = 1 if raw > start[6] else -1
                    low_g, high_g = cal_g.bounds(self.cartesian.margin)
                    relaxed = max(low_g, min(high_g, measured + direction * GRIPPER_HOLD_OVERDRIVE))
                    if relaxed != goals[6]:
                        goals[6] = relaxed
                        self._motion_guard()
                        self.arm.backend.sync_positions(dict(goals))
                        self.arm._verify_goals(goals)
                        self._set(targets=dict(goals))
                self._set(motion_state=outcome, last_gripper=dict(
                    outcome=outcome, target_raw=raw, goal_raw=goals[6], raw=measured,
                    ratio=cal_g.ratio(measured),
                    opening_mm=primitives.measured_opening(measured, curve)))
                if closing:
                    self.grasp_approach = None
        elif action == 'cartesian_preview':
            self._refresh()
            start = self.arm.positions()
            try:
                plan = self.cartesian.plan(start, payload['xyz'], payload['speed'], self._motion_guard)
            except ValueError as exc:
                self.preview = None
                self._cart_set(preview=None, notice=str(exc))
                self._event(f'预览未通过：{exc}；未启动运动')
                return
            summary = self.cartesian.summary(plan, start, payload['speed'])
            identifier = secrets.token_hex(16)
            self.preview = dict(id=identifier, lease=self._lease, plan=plan, start=start, speed=payload['speed'],
                                expires=time.monotonic() + 30)
            self._cart_set(preview=dict(summary, id=identifier, expires_at=time.time() + 30))
            self._event(summary['message'])
        elif action == 'cartesian_execute':
            preview = self.preview
            if not preview or preview['lease'] != self._lease or preview['id'] != payload['preview_id'] or time.monotonic() >= preview['expires']:
                raise MotionPaused('预览已过期，请重新预览')
            self._refresh()
            start = self.arm.positions()
            if max(abs(start[s] - preview['start'][s]) for s in start) > 2:
                raise MotionPaused('姿态已变化，请重新预览路径')
            if not preview['plan'].reached_target:
                raise MotionPaused('整条路径不可达，未启动运动')
            self.preview = None
            self._cart_set(preview=None)
            if self.arm.backend.last_goals and 6 in self.arm.backend.last_goals:
                start[6] = self.arm.backend.last_goals[6]
            self._execute_cartesian(preview['plan'], start, preview['speed'])
        elif action == 'cartesian_step':
            self._refresh()
            start = self.arm.positions()
            if self.arm.backend.last_goals and 6 in self.arm.backend.last_goals:
                start[6] = self.arm.backend.last_goals[6]
            step_fk = None if self.grasp_center is None else OffsetFK(self.cartesian.fk, self.grasp_center)
            target = np.array(self._tcp_pose(start)['xyz_mm']) + np.array(payload['direction']) * payload['distance']
            try:
                plan = self.cartesian.plan(start, target, payload['speed'], self._motion_guard, fk=step_fk)
            except ValueError as exc:
                raise MotionPaused(str(exc)) from exc
            if not plan.reached_target:
                raise MotionPaused('此方向路径不可达；请反向移动或调整关节姿态')
            self._execute_cartesian(plan, start, payload['speed'], step_fk=step_fk)
        elif action == 'cartesian_start':
            self._continuous_cartesian()
        elif action == 'home':
            self._home()
            self._refresh()
        elif action == 'enable_control':
            self._refresh()
            self.arm.enable()
            self._refresh()
            self._set(control_enabled=True, torque_on=True,
                      targets={sid:self.backend.read(sid, 'Goal_Position') for sid in range(1, 7)},
                      motion_state='holding')
            self._cart_set(command_mm=self._tcp_pose(self.state['targets'])['xyz_mm'],
                           tracking_error_mm=0., joint_error_deg=0., notice='已接管：按住方向按钮，或开启键盘控制；只控制 XYZ')
            self._event('已从当前姿态接管；普通控制无需归位')
        elif action in ('move', 'jog'):
            if not self.arm.enabled:
                raise RuntimeError('请重新启用控制')
            positions = self.arm.positions()
            targets = {cal.id: max(cal.range_min, min(cal.range_max, positions[cal.id]))
                       for cal in self.calibration.values()}
            if action == 'move':
                targets.update(self._targets(payload['values'], payload.get('joints')))
            else:
                # Point jogging starts from measured feedback, never unsent UI targets.
                cal = self.calibration[payload['joint']]
                targets[cal.id] = self._jog_target(payload['joint'], positions[cal.id], payload['delta'])
            self._set(targets=targets, homed=False)
            self.homed = False
            self._event('正在分段执行关节目标…')
            run_stage(self.arm, {'name': '关节控制', 'targets': targets}, on_progress=self._motion_refresh)
            if action == 'jog':
                self._wait_jog(cal.id, targets[cal.id])
            self._refresh()
            self._set(motion_state='reached')
            self._event('目标已到位；扭矩保持，停止按钮可释放')
        elif action == 'demo':
            profile = payload['profile']
            self._home()
            start = self.arm.positions()
            plan = build_plan(self.calibration, start, self.home, self.radius, profile, MARGIN)
            self._set(profile=profile)
            for index, item in enumerate(plan[2:], 1):
                if self.stop_event.is_set():
                    raise MotionCancelled('已请求停止')
                self._event(f'{profile} · {index}/{len(plan)-2} · {item["name"]}')
                self._set(targets=item['targets'], motion_state='moving')
                run_stage(self.arm, item, on_progress=self._motion_refresh)
                self._refresh()
                self._wait_hold(1.2)
            self._set(motion_state='reached', targets=dict(self.home), homed=True)
            self.homed = True
            self._event(f'{profile} 演示完成，已返回统一起点')
        elif action == 'capture':
            if self.arm.enabled:
                raise RuntimeError('先停止并关闭扭矩')
            sid = JOINTS.index(payload['joint']) + 1
            if self.backend.read(sid, 'Torque_Enable') != 0:
                raise RuntimeError(f'ID {sid} 扭矩仍开启，不采集端点')
            value = self.backend.read(sid, 'Present_Position')
            low = self.backend.read(sid, 'Min_Position_Limit')
            high = self.backend.read(sid, 'Max_Position_Limit')
            if not low <= value <= high:
                raise ValueError(f'ID {sid} 反馈 {value} 超出硬件限位')
            self.captures[payload['joint']][payload['endpoint']] = value
            self._set(captures=self.captures)
            self._event(f'ID {sid} {payload["joint"]} · 端点 {payload["endpoint"]} = {value}')
        elif action == 'save_calibration':
            self._save_calibration()
        elif action == 'teach_home':
            if self.arm.enabled:
                raise RuntimeError('先停止并关闭扭矩')
            path = ROOT / 'configs' / f'demo_home_{datetime.now().strftime("%Y%m%d_%H%M%S")}.local.json'
            teach_home(path, self.arm, self.calibration, MARGIN)
            self.home, self.radius = load_home(path, self.calibration, MARGIN)
            self.home_path = path
            self._set(home_required=False)
            self._refresh()
            self._event(f'已保存新起点：{path}；重新启动时用 --home-file 指定')
        else:
            raise ValueError('未知操作')

    def _tcp_pose(self, raw):
        pose = self.cartesian.pose(raw)
        offset = getattr(self, "grasp_center", None)
        if offset is None:
            return pose
        rot = np.asarray(pose["rotation"], dtype=float)
        xyz = np.asarray(pose["xyz_mm"], dtype=float) + rot @ np.asarray(offset, dtype=float)
        return {"xyz_mm": xyz.tolist(), "rotation": pose["rotation"], "tcp": "grasp_center"}

    def _motion_refresh(self):
        self._motion_guard()
        self._refresh()

    def _hold(self, message):
        if not self.arm or not self.arm.enabled:
            self.pause_event.clear()
            self._set(motion_state='stopped')
            self._cart_set(notice='运动已取消；尚未接管')
            return
        with self.lock:
            self.stream = None
            self.preview = None
        self._refresh()
        raw = self.arm.positions()
        self.arm._check_pose(raw)
        # A moving servo may lag behind the last compensated command.
        # HOLD verifies that command without issuing another packet.
        goals = self.arm.backend.last_goals
        if goals is None or set(goals) != set(range(1, 7)):
            raise RuntimeError("缺少六轴目标记录，无法确认保持")
        self.arm._verify_goals(goals)
        self._set(targets=goals, motion_state='paused', homed=False)
        self._cart_set(command_mm=self._tcp_pose(goals)['xyz_mm'], requested_mm=None,
                       preview=None, stream_active=False, notice=message)
        self.pause_event.clear()
        self._refresh()
        self._event(message)

    def _cart_feedback(self, command_q):
        self._motion_guard()
        raw = self.arm.positions()
        self.arm._check_pose(raw)
        q = self.cartesian.angles(raw)
        # Check torque/faults for every tick; a partial enable never counts as control.
        for sid in range(1, 7):
            if self.backend.read(sid, 'Torque_Enable') != 1 or self.backend.read(sid, 'Status'):
                raise RuntimeError(f'ID {sid} 扭矩丢失或状态报警')
        error = float(np.max(np.abs(q - command_q)))
        self._cart_set(actual=self._tcp_pose(raw), feedback_at=time.monotonic(), joint_error_deg=error)
        goal_counts = {self.calibration[n].id: self.calibration[n].position(
            (self.cartesian.mapper.urdf_degrees_to_normalized(n, float(a), clip=False) + 100) / 200)
            for n, a in zip(JOINTS[:5], command_q, strict=True)}
        lag = max(abs(raw[s] - goal_counts[s]) for s in goal_counts)
        if error > TRACKING_MAX_DEG or lag > TRACKING_MAX_COUNTS:
            self._lag_streak += 1
            if self._lag_streak >= TRACKING_CONFIRM_FRAMES:
                raise MotionPaused(
                    f'关节跟随误差连续超限（>{TRACKING_MAX_DEG:g}° 或 >{TRACKING_MAX_COUNTS} 刻度）；已暂停，目标不再累积'
                )
        else:
            self._lag_streak = 0
        return raw

    def _send_cartesian(self, q, previous, lease=False, *, fk=None):
        self._motion_guard()
        if lease:
            self._stream_intent()
        goals = self.cartesian.raw_targets(q, previous)
        self.arm.backend.sync_positions(goals)
        self.arm._verify_goals(goals)
        fk = self.cartesian.fk if fk is None else fk
        command = (fk.forward_kinematics(q)[:3, 3] * 1000).tolist()
        self._set(targets=goals, homed=False, motion_state='moving')
        actual = self.state['cartesian']['actual']
        self._cart_set(command_mm=command, tracking_error_mm=float(np.linalg.norm(np.array(actual['xyz_mm']) - command)))
        return goals

    def _stream_intent(self):
        self._motion_guard()
        with self.lock:
            intent = self.stream
            if intent is None or time.monotonic() >= intent['expires']:
                raise MotionPaused('方向输入已结束或超过 300 ms 未续期；保持当前位置')
            return dict(intent)

    def _continuous_cartesian(self):
        self._lag_streak = 0
        self._stream_intent()
        self._refresh()
        raw = self.arm.positions()
        q = self.cartesian.angles(raw)
        command = self.cartesian.fk.forward_kinematics(q)[:3, 3]
        planner = self.cartesian.planner(raw, 30)
        velocity = np.zeros(3)
        previous = dict(raw)
        if self.arm.backend.last_goals and 6 in self.arm.backend.last_goals:
            previous[6] = self.arm.backend.last_goals[6]
        self._cart_set(stream_active=True, requested_mm=None, notice='按住移动，松开暂停；只控制 XYZ')
        self._event('末端连续控制已开始')
        last_telemetry = time.monotonic()
        while True:
            tick = time.monotonic()
            intent = self._stream_intent()
            self._cart_feedback(q)
            direction = intent['direction']
            norm = float(np.linalg.norm(direction))
            desired = direction / norm * intent['speed'] if norm else np.zeros(3)
            delta = desired - velocity
            velocity += delta * min(1., 60 * PERIOD / max(float(np.linalg.norm(delta)), 1e-9))
            result = planner.plan(q, command + velocity * PERIOD / 1000, on_step=self._motion_guard)
            if not result.reached_target:
                raise MotionPaused('此方向接近关节边界或直线不可达；可反向移动或调整关节姿态')
            if time.monotonic() - tick > LEASE_SECONDS:
                raise MotionPaused('求解或反馈耗时过长；已暂停，请降低速度或调整姿态')
            if result.waypoints:
                q_next = result.waypoints[-1].joint_degrees
                try:
                    previous = self._send_cartesian(q_next, previous, lease=True)
                except ValueError as exc:
                    raise MotionPaused(str(exc)) from exc
                q = q_next
                command = result.waypoints[-1].achieved_position
            if time.monotonic() - last_telemetry >= .5:
                self._refresh()
                last_telemetry = time.monotonic()
            self.pause_event.wait(max(0, PERIOD - (time.monotonic() - tick)))

    def _execute_cartesian(self, plan, start, velocity, *, ik=None, step_fk=None, grasp_approach=False):
        self._lag_streak = 0
        self._motion_guard()
        q = self.cartesian.angles(start)
        previous = dict(start)
        if self.arm.backend.last_goals and 6 in self.arm.backend.last_goals:
            previous[6] = self.arm.backend.last_goals[6]
        self._cart_set(requested_mm=(plan.requested_target * 1000).tolist(),
                       notice='执行五轴位姿轨迹' if ik else '正在执行直线；末端朝向可能变化')
        self._event('完整路径预检通过，正在执行末端轨迹')
        for index, waypoint in enumerate(plan.waypoints):
            tick = time.monotonic()
            self._cart_feedback(q)
            if time.monotonic() - tick > LEASE_SECONDS:
                raise MotionPaused('反馈耗时过长；已暂停运动')
            try:
                previous = self._send_cartesian(waypoint.joint_degrees, previous, fk=step_fk)
            except ValueError as exc:
                raise MotionPaused(str(exc)) from exc
            q = waypoint.joint_degrees
            ramp = min(1., (index + 1) / 4, (len(plan.waypoints) - index) / 4)
            self.pause_event.wait(max(0, PERIOD / ramp - (time.monotonic() - tick)))
        deadline = time.monotonic() + self.arm.timeout
        last_trim = time.monotonic()
        sent, stable, trims = previous, 0, 0
        recent_raw = []
        # Keep the multi-joint trim for Cartesian moves only. A low grasp
        # approach may separately trim shoulder pan without changing the wrist pose.
        use_trim = bool(self.endpoint_trim) and ik is None
        trims_exhausted = not use_trim
        outcome = "reached"
        endpoint_fk = self.cartesian.fk if step_fk is None else step_fk
        while True:
            raw = self._cart_feedback(q)
            actual_mm = (ik.pose(self.cartesian.angles(raw))[:3] if ik else
                         endpoint_fk.forward_kinematics(self.cartesian.angles(raw))[:3, 3] * 1000)
            error_mm = float(np.linalg.norm(actual_mm - plan.requested_target * 1000))
            max_joint_err = max(abs(raw[s] - previous[s]) for s in range(1, 6))
            recent_raw.append([raw[s] for s in range(1, 6)])
            if len(recent_raw) > 4:
                recent_raw.pop(0)
            settled = (len(recent_raw) >= 4
                       and max(max(col) - min(col) for col in zip(*recent_raw)) <= 1)
            coarse_ok = max_joint_err <= SETTLE_MAX_COUNTS and error_mm <= SETTLE_MAX_MM
            self._cart_set(tracking_error_mm=error_mm)
            if self.endpoint_trim or ik is not None:
                self._cart_set(last_endpoint=dict(
                    target_mm=(plan.requested_target * 1000).tolist(), measured_mm=actual_mm.tolist(),
                    error_mm=error_mm, max_joint_err_counts=max_joint_err,
                    nominal_counts=previous, sent_counts=sent, trims=trims, outcome="not_reached"))
            arrived = max_joint_err <= 4 and error_mm <= 3
            stable = stable + 1 if arrived else 0
            if arrived and (not use_trim or stable >= 3):
                outcome = "reached"
                break
            if (self.endpoint_trim or ik is not None) and trims_exhausted and settled and coarse_ok:
                if (grasp_approach and self.endpoint_trim and trims < GRASP_PAN_TRIM_ATTEMPTS
                        and time.monotonic() < deadline):
                    target_xy = plan.requested_target[:2] * 1000
                    xy_error = np.linalg.norm(actual_mm[:2] - target_xy)
                    pan_goal = self.endpoint_trim(self.calibration, previous, sent, raw)[1]
                    delta = pan_goal - sent[1]
                    if xy_error > GRASP_XY_TOLERANCE_MM and delta:
                        predicted = dict(raw)
                        pan = self.calibration["shoulder_pan"]
                        predicted[1] = min(pan.range_max, max(pan.range_min, raw[1] + delta))
                        corrected_xy = ik.pose(self.cartesian.angles(predicted))[:2]
                        if np.linalg.norm(corrected_xy - target_xy) < xy_error:
                            self._motion_guard()
                            sent = {**sent, 1: pan_goal}
                            self.arm.backend.sync_positions(sent)
                            self.arm._verify_goals(sent)
                            self._set(targets=sent)
                            trims += 1
                            recent_raw.clear()
                            self.pause_event.wait(PERIOD)
                            continue
                outcome = "settled"
                break
            if time.monotonic() >= deadline:
                if (self.endpoint_trim or ik is not None) and settled and coarse_ok:
                    outcome = "settled"
                    break
                raise MotionPaused('末端未在时限内到位；已暂停并保持，目标不再累积')
            if use_trim and not arrived and trims < 8 and time.monotonic() - last_trim >= .35:
                corrected = self.endpoint_trim(self.calibration, previous, sent, raw)
                if corrected != sent:
                    self._motion_guard()
                    self.arm.backend.sync_positions(corrected)
                    self.arm._verify_goals(corrected)
                    self._set(targets=corrected)
                    sent = corrected
                    trims += 1
                    if trims >= 8:
                        trims_exhausted = True
                else:
                    trims_exhausted = True
                last_trim = time.monotonic()
            self.pause_event.wait(PERIOD)
        self._refresh()
        if self.endpoint_trim or ik is not None:
            self._cart_set(command_mm=(plan.requested_target * 1000).tolist(),
                           tracking_error_mm=error_mm, endpoint_trims=trims,
                           last_endpoint=dict(
                               target_mm=(plan.requested_target * 1000).tolist(),
                               measured_mm=actual_mm.tolist(), error_mm=error_mm,
                               max_joint_err_counts=max_joint_err,
                               nominal_counts=previous, sent_counts=sent,
                               trims=trims, outcome=outcome))
        self._set(motion_state=outcome)
        notice = '末端已到位；扭矩保持' if outcome == 'reached' else f'末端已停稳（残差 {error_mm:.1f} mm）；扭矩保持'
        self._cart_set(notice=notice)
        self._event(notice)

    def _wait_gripper(self, start, target):
        cal = self.calibration["gripper"]
        closing = cal.ratio(target) < cal.ratio(start)
        direction = 1 if target > start else -1
        recent = deque(maxlen=GRIPPER_STABLE_SAMPLES)
        deadline = time.monotonic() + self.arm.timeout
        while True:
            self._motion_refresh()
            self._motion_guard()
            with self.lock:
                measured = self.state["positions"][6]
            recent.append(measured)
            if len(recent) == recent.maxlen and max(recent) - min(recent) <= GRIPPER_STABLE_SPAN:
                if all(abs(raw - target) <= GRIPPER_TOLERANCE for raw in recent):
                    return "reached", measured
                # A closing jaw can stop against an object after moving toward
                # the goal. Require progress beyond encoder jitter and no overshoot.
                if closing and all(direction * (raw - start) > GRIPPER_STABLE_SPAN
                                   and direction * (target - raw) > 0 for raw in recent):
                    return "settled", measured
                # An opening jaw on SCS215 can also stop slightly short in static friction
                # after making clear progress; accept as settled within GRIPPER_SETTLE_TOLERANCE.
                if (not closing
                        and all(direction * (raw - start) > GRIPPER_STABLE_SPAN
                                and abs(raw - target) <= GRIPPER_SETTLE_TOLERANCE
                                for raw in recent)):
                    return "settled", measured
            if time.monotonic() >= deadline:
                raise MotionPaused(f"夹爪未在时限内到位或停稳：目标 {target}，反馈 {measured}；保持最后目标")
            self.pause_event.wait(self.arm.interval)

    def _wait_jog(self, sid, target):
        # A 5-count jog needs tighter arrival confirmation for the moved axis;
        # stationary axes keep their ordinary tolerance for gravity/encoder drift.
        deadline = time.monotonic() + self.arm.timeout
        while True:
            if self.stop_event.is_set():
                raise MotionCancelled('已请求停止运动')
            self._motion_refresh()
            with self.lock:
                positions = dict(self.state['positions'])
            self.arm._check_pose(positions)
            if abs(positions[sid] - target) <= 2:
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(f'ID {sid} 点动未到位：目标 {target}，反馈 {positions[sid]}，容差 2 刻度')
            self.stop_event.wait(self.arm.interval)

    def _home(self):
        current = self.arm.inspect()
        self._check_home_start(current)
        if not self.arm.enabled:
            self.arm.enable()
            self._set(torque_on=True, control_enabled=True)
        current = self.arm.positions()
        self._check_home_start(current)
        plan = build_plan(self.calibration, current, self.home, self.radius, 'home', MARGIN)
        self.homed = False
        self._set(homed=False)
        for item in plan:
            if self.stop_event.is_set():
                raise MotionCancelled('已请求停止')
            self._event(item['name'])
            self._set(targets=item['targets'])
            run_stage(self.arm, item, on_progress=self._motion_refresh)
            self._refresh()
        self.homed = True
        self._set(homed=True, torque_on=True, control_enabled=True, targets=dict(self.home), motion_state='reached')
        self._event('已到达统一起点；普通控制保持启用')

    def _wait_hold(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self._motion_guard()
            if self.pause_event.wait(min(.1, deadline-time.monotonic())):
                self._motion_guard()
            if self.stop_event.is_set():
                raise MotionCancelled('已请求停止')

    def _save_calibration(self):
        if self.arm.enabled:
            raise RuntimeError('先停止并关闭扭矩')
        limits = inspect_hardware(self.backend)
        path = save_manual_candidate(self.captures, limits, ROOT)
        self._event(f'已另存候选校准：{path}；审核后显式选用，并示教匹配的新起点')

    def _refresh(self):
        if self.backend is None:
            return
        joints = []
        positions = {}
        for sid, name in enumerate(JOINTS, 1):
            raw = self.backend.read(sid, 'Present_Position')
            if type(raw) is not int or not 0 <= raw <= 1023:
                raise RuntimeError(f'ID {sid} 反馈无效：{raw}')
            positions[sid] = raw
            joints.append({'id': sid, 'name': name, 'raw': raw,
                           'ratio': self.calibration[name].ratio(raw),
                           'goal_raw': self.backend.read(sid, 'Goal_Position'),
                           'load': self.backend.read(sid, 'Present_Load') if self.ownership else None,
                           'voltage': self.backend.read(sid, 'Present_Voltage')/10,
                           'temperature': self.backend.read(sid, 'Present_Temperature'),
                           'status': self.backend.read(sid, 'Status'),
                           'torque': self.backend.read(sid, 'Torque_Enable')})
        if self.ownership and self.arm and self.arm.enabled:
            self.arm._check_pose(positions)
        self._set(positions=positions, joints=joints,
                  torque_on=any(j['torque'] for j in joints))
        try:
            actual = self._tcp_pose(positions)
            self._cart_set(actual=actual, feedback_at=time.monotonic())
            targets = self.state['targets']
            if targets and self.state['control_enabled']:
                command = self._tcp_pose(targets)['xyz_mm']
                self._cart_set(command_mm=command,
                    tracking_error_mm=float(np.linalg.norm(np.array(actual['xyz_mm']) - command)),
                    joint_error_deg=float(np.max(np.abs(self.cartesian.angles(positions) - self.cartesian.angles(targets)))))
        except ValueError as exc:
            self._cart_set(actual=None, notice=f'模型反馈不可用：{exc}')
        faults = [f'ID {j["id"]}: 0x{j["status"]:02x}' for j in joints if j['status']]
        if faults:
            raise RuntimeError('舵机状态报警：'+', '.join(faults))
        if self.arm is not None and self.arm.enabled and any(j['torque'] != 1 for j in joints):
            raise RuntimeError('控制中发现部分关节扭矩关闭，请重新接管')

    def _stop(self):
        self.grasp_approach = None
        with self.lock:
            self.stream = None
            self.preview = None
        self._cart_set(stream_active=False, preview=None, requested_mm=None, command_mm=None,
                       tracking_error_mm=None, joint_error_deg=None, notice='扭矩已释放；开始控制后才能移动')
        failures = []
        if self.arm is not None and self.arm.torque_touched or self.arm is not None and self.arm.enabled:
            failures = self.arm.disable()
        elif self.backend is not None:
            for sid in range(1, 7):
                try:
                    if self.backend.read(sid, 'Torque_Enable'):
                        self.arm.backend.write(sid, 'Torque_Enable', 0)
                except Exception as exc:
                    failures.append(f'ID {sid}: {exc}')
        self.homed = False
        self._set(homed=False, torque_on=bool(failures), control_enabled=False)
        if failures:
            raise RuntimeError('; '.join(failures))
        if self.backend is not None:
            self._refresh()
            if self.state['torque_on']:
                raise RuntimeError('扭矩回读仍开启')

    def _fault(self, exc):
        """Latch a fault without further device writes or automatic retries."""
        if self.ownership:
            self.ownership.fault()
        self.homed = False
        self.pause_event.clear()
        with self.lock:
            self.stream = self.preview = None
            self.state.update(faulted=True, control_enabled=False, homed=False,
                              motion_state="failed", error=f"{type(exc).__name__}: {exc}")
            if self.arm and self.arm.torque_touched:
                # Until explicit release is verified, assume torque may be on.
                self.state["torque_on"] = True
        self._cart_set(stream_active=False, preview=None)
        self._event(f"会话已锁定，停止发令，托稳后显式释放：{exc}")

    def _pause_or_fault(self, message):
        try:
            self._hold(message)
        except Exception as exc:
            self._fault(exc)

    def _watchdog_loop(self):
        while not self.shutdown_event.wait(.1):
            if self.ownership:
                self.ownership.expire()
                continue
            with self.lock:
                stale = time.monotonic() - self.last_client_seen > self.watchdog_seconds
                pause = (stale and self.state["control_enabled"]
                         and self.state["motion_state"] != "paused"
                         and not self.state["stopping"])
            if pause:
                self.submit("pause")

    def _idle(self):
        if self.backend is None or self.state["faulted"]:
            return
        try:
            if self.ownership and self.pause_event.is_set() and not self.stop_event.is_set():
                self._hold("控制租约已中止，保持最后目标")
            else:
                self._refresh()
        except Exception as exc:
            self._fault(exc)

    def close(self):
        self.stop_event.set()
        self.shutdown_event.set()
        self.queue.put(('shutdown' if self.ownership else 'stop', {}, None))
        self.worker.join(timeout=10)
        self.watchdog.join(timeout=2)
        # If a backend call is unresponsive, never race a second serial owner.
        if not self.worker.is_alive() and self.backend is not None:
            self.backend.close()
            self.backend = None
