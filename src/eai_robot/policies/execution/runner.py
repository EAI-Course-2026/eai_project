"""Explicit headless device ownership and read-only timestamped observation capture."""
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time

import numpy as np

from eai_robot.core.contracts import JOINTS, KEYS, vector
from eai_robot.core.observations import Observation


class PortLease:
    """Policy-runner process exclusion; existing GUI ownership is checked separately."""
    def __init__(self, port):
        key = hashlib.sha256(os.path.realpath(port).encode()).hexdigest()
        self.path = Path(tempfile.gettempdir()) / f"eai-policy-port-{key}.lock"
        self.stream = None

    def acquire(self):
        self.stream = self.path.open("a+b")
        try:
            if os.name == "nt":
                import msvcrt
                self.stream.seek(0)
                if self.path.stat().st_size == 0:
                    self.stream.write(b"0")
                    self.stream.flush()
                self.stream.seek(0)
                msvcrt.locking(self.stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (OSError, IOError):
            self.stream.close()
            self.stream = None
            raise RuntimeError("Another policy runner owns this serial port")

    def release(self):
        if self.stream:
            self.stream.close()
            self.stream = None


class HardwareOwner:
    def __init__(self, manifest, hardware_config):
        self.manifest = manifest
        if isinstance(hardware_config, dict):
            self.config = dict(hardware_config)
        else:
            self.config = json.loads(Path(hardware_config).read_text())
        self.robot = None
        self.thread_id = None
        self.lease = PortLease(self.config["port"])
        self._display_stop = None

    def _thread(self):
        if self.thread_id != threading.get_ident():
            raise RuntimeError("All device access must use the owning hardware thread")

    def connect(self, *, motion=False, operator_collection=False):
        if self.robot is not None:
            raise RuntimeError("Already connected")
        calibration = Path(self.config["calibration"])
        if self.manifest is None:
            if motion:
                raise ValueError("A read-only leader cannot enable motion")
            required = set()
        else:
            self.manifest.require_robot_semantics(calibration, motion=motion and not operator_collection)
            required = {s["source"] for s in self.manifest.data["cameras"].values()}
        camera_configs = self.config.get("cameras", {})
        if set(camera_configs) != required:
            raise ValueError("Hardware config must supply each distinct required real camera")
        devices = [str(c["index_or_path"]) for c in camera_configs.values()]
        if len(set(devices)) != len(devices):
            raise ValueError("Duplicate physical camera device")
        self.lease.acquire()
        try:
            if os.name != "nt":
                # Fail closed if process ownership cannot be inspected on Unix.
                check = subprocess.run(["lsof", "-t", "--", self.config["port"]], capture_output=True, text=True)
                if check.stdout.strip():
                    raise RuntimeError("Serial port is already open; disconnect GUI/other controllers first")
                if check.returncode not in (0, 1):
                    raise RuntimeError("Cannot inspect existing serial ownership")
            from lerobot.cameras.opencv import OpenCVCameraConfig
            from lerobot_robot_scs215 import SCS215SO101Follower, SCS215SO101FollowerConfig
            cameras = {name: OpenCVCameraConfig(**camera) for name, camera in camera_configs.items()}
            robot = SCS215SO101Follower(SCS215SO101FollowerConfig(port=self.config["port"], baudrate=self.config.get("baudrate", 1_000_000), calibration_path=calibration, cameras=cameras, enable_motion=False))
            self.robot = robot
            self.thread_id = threading.get_ident()
            robot.connect()
            # Enforce exclusive mode on supported serial implementations, after SDK opens.
            if os.name != "nt":
                import fcntl
                import termios
                if not hasattr(termios, "TIOCEXCL"):
                    raise RuntimeError("OS does not provide exclusive terminal device ownership")
                fcntl.ioctl(robot.bus.port_handler.ser.fileno(), termios.TIOCEXCL)
                robot.bus.port_handler.ser.exclusive = True
            if camera_configs:
                from eai_robot.perception.capture.watch import watch_policy
                self._display_stop = watch_policy(robot.cameras, camera_configs)
            if motion:
                robot.enable_motion()
        except BaseException:
            self.close()
            raise

    def feedback(self):
        self._thread()
        bus = self.robot.bus
        values = [float(bus.read("Present_Position", name, num_retry=0)) for name in JOINTS]
        return vector(values)

    def enable_motion(self):
        self._thread()
        self.robot.enable_motion()

    def gripper_diagnostics(self):
        self._thread()
        bus = self.robot.bus
        return {
            "load_raw": bus.read("Present_Load", "gripper", normalize=False, num_retry=0),
            "voltage_v": bus.read("Present_Voltage", "gripper", normalize=False, num_retry=0) / 10,
        }

    def health(self):
        self._thread()
        bus = self.robot.bus
        torques = [bus.read("Torque_Enable", n, normalize=False, num_retry=0) for n in JOINTS]
        alarms = [bus.read("Status", n, normalize=False, num_retry=0) for n in JOINTS]
        return {"torque_ok": all(value == 1 for value in torques), "alarm": any(value != 0 for value in alarms)}

    def observe(self, task):
        self._thread()
        started = time.perf_counter()
        state = self.feedback()
        images, camera_times = {}, {}
        for name, camera in self.robot.cameras.items():
            # Take the newest frame already captured; never wait for the next one. async_read() blocks until
            # a new frame arrives, and with the camera at the control rate that wait can be a whole frame
            # period, which busts the per-tick cadence. read_latest() still refuses a dead capture thread
            # and a frame older than its limit; the gate applies its own, tighter observation-age budget.
            camera.read_latest()
            with camera.frame_lock:
                frame, stamp = camera.latest_frame, camera.latest_timestamp
                if frame is None or stamp is None:
                    raise RuntimeError(f"{name}: no timestamped camera frame")
                images[name] = frame.copy()
                camera_times[name] = stamp
        obs = Observation(state, images, task, started, time.perf_counter(), camera_times)
        obs.validate(self.manifest)
        return obs

    def send(self, action, *, before_write):
        self._thread()
        vector(action)
        sent = self.robot.send_action(dict(zip(KEYS, map(float, action))), before_write=before_write)
        # Verify the target register separately from encoder tracking.
        for name, value in zip(JOINTS, action):
            goal = self.robot.bus.read("Goal_Position", name, num_retry=0)
            # One encoder tick plus rounding tolerance in normalized units.
            c = self.robot.calibration[name]
            tolerance = (100 if name == "gripper" else 200) / (c.range_max - c.range_min) + 1e-6
            if abs(goal - value) > tolerance:
                raise RuntimeError(f"{name}: goal register verification failed")
        return sent

    def close(self):
        try:
            if self.robot is not None:
                self._thread()
                if self._display_stop is not None:
                    self._display_stop.set()
                    self._display_stop = None
                self.robot.disconnect()
        finally:
            self.robot = None
            self.lease.release()


def execute_chunk(owner, gate, observation, runtime, journal=None, *, stop_at=None):
    """One synchronous chunk: caller owns connection, operator stop and finite duration."""
    from eai_robot.policies.inference.transport import RemoteRuntime
    ticket = gate.request(observation)
    try:
        actions, elapsed = runtime.predict(observation, ticket) if isinstance(runtime, RemoteRuntime) else runtime.predict(observation)
        bounded = bounded_policy_chunk(actions, gate.manifest.data["max_chunk_steps"])
        gate.accept(ticket, bounded)
        while gate.queue:
            state = owner.feedback()
            action = gate.next_action(state, **owner.health())
            if action is None:
                time.sleep(min(0.005, 1 / gate.manifest.data["action_hz"]))
                continue

            def before_write():
                if not gate.active or gate.clock() >= ticket.expires_at or (stop_at is not None and time.perf_counter() >= stop_at):
                    gate._reject("Lease expired during hardware validation")

            sent = owner.send(action, before_write=before_write)
            feedback = owner.feedback()
            if journal:
                # The originating observation labels this prediction, not a newly acquired frame.
                # Rollout journals cannot be exported as operator demonstrations.
                journal.append(observation, requested=actions[gate.index - 1], sent=sent, feedback=feedback, feedback_at=time.perf_counter())
        return elapsed
    except BaseException as exc:
        gate.stop(f"Execution stopped: {type(exc).__name__}: {exc}")
        if journal:
            journal.append(observation, rejection=gate.reason)
        raise


def bounded_policy_chunk(actions, max_steps):
    raw = np.asarray(actions)
    if (raw.dtype.kind not in "fiu" or raw.ndim != 2 or raw.shape[1] != len(JOINTS)
            or not 1 <= len(raw) <= max_steps or not np.isfinite(raw).all()):
        raise ValueError("Expected a finite policy action chunk with six joint targets")
    return np.clip(raw, [-100, -100, -100, -100, -100, 0], 100)


def load_policy_pilot_caps(path, manifest):
    limits = json.loads(Path(path).read_text())
    caps = np.asarray(limits["max_step_per_joint"], dtype=float)
    if (limits["calibration_sha256"] != manifest.data["calibration_sha256"]
            or limits["action_hz"] != manifest.data["action_hz"]
            or limits["action_order"] != manifest.data["action_order"]
            or caps.shape != (len(JOINTS),) or not np.isfinite(caps).all() or np.any(caps <= 0)):
        raise ValueError("Pilot step limits must match the calibration, joint order and action rate")
    return caps


def execute_policy_pilot(owner, runtime, manifest, task, duration_s, caps, journal, *, chunk_steps=1, prefetch_steps=0):
    """Play a bounded prefix with optional single-worker ACT inference overlap."""
    interval = 1 / manifest.data["action_hz"]
    max_steps = manifest.data["max_chunk_steps"]
    if not 1 <= chunk_steps <= max_steps:
        raise ValueError(f"Chunk playback length must be in [1, {max_steps}]")
    if not 0 <= prefetch_steps < chunk_steps or (prefetch_steps and manifest.data["policy_type"] != "act"):
        raise ValueError("ACT prefetch must be smaller than the playback chunk")
    stop_at = time.perf_counter() + duration_s
    armed = False
    chunk_index = 0
    executor = ThreadPoolExecutor(max_workers=1) if prefetch_steps else None
    pending = None

    def before_write():
        if time.perf_counter() >= stop_at:
            raise TimeoutError("Pilot ended before target write")

    try:
        while time.perf_counter() < stop_at:
            observation_started = time.perf_counter()
            offset = 0
            plan_source = "sync"
            if pending is not None:
                observation, future = pending
                pending = None
                if future.done() and observation_started - observation.completed_at <= (prefetch_steps + 1) * interval:
                    actions, inference_s = future.result()
                    offset = prefetch_steps
                    plan_source = "prefetch"
                else:
                    # Drain the existing request before using this runtime again. Its actions are stale.
                    print(f"ACT prefetch missed chunk {chunk_index}; requesting a fresh observation.", flush=True)
                    try:
                        future.result(timeout=max(0, stop_at - time.perf_counter()))
                    except FutureTimeout:
                        return
                    plan_source = "prefetch_missed"
            if not offset:
                if time.perf_counter() >= stop_at:
                    break
                observation = owner.observe(task)
                actions, inference_s = runtime.predict(observation)
            bounded = bounded_policy_chunk(actions, max_steps + offset)[offset:offset + chunk_steps]
            if len(bounded) < chunk_steps:
                raise ValueError(f"Requested {chunk_steps} playback steps, received {len(bounded)}")
            if time.perf_counter() >= stop_at:
                break
            if not armed:
                owner.enable_motion()
                armed = True
            for chunk_step, action in enumerate(bounded):
                started = time.perf_counter()
                if started >= stop_at:
                    return
                if executor is not None and chunk_step == chunk_steps - prefetch_steps:
                    upcoming = owner.observe(task)
                    pending = (upcoming, executor.submit(
                        runtime.predict, upcoming, action_steps=chunk_steps + prefetch_steps))
                feedback = owner.feedback()
                target = np.clip(action, feedback - caps, feedback + caps)
                sent = owner.send(target, before_write=before_write)
                feedback = owner.feedback()
                journal.append(observation, requested=actions[offset + chunk_step], sent=sent, feedback=feedback,
                               feedback_at=time.perf_counter(), chunk_index=chunk_index, chunk_step=chunk_step,
                               inference_s=inference_s, plan_source=plan_source, prediction_offset=offset)
                paced_from = observation_started if chunk_steps == 1 else started
                time.sleep(max(0, min(paced_from + interval, stop_at) - time.perf_counter()))
            chunk_index += 1
    finally:
        if executor is not None:
            executor.shutdown(wait=False, cancel_futures=True)
    if not armed:
        raise TimeoutError("Pilot ended before the first action could be issued")
