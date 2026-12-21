"""Single arm owner and short-lived local file requests for sandboxed clients."""
from contextlib import contextmanager
import fcntl
import select
import sys
from dataclasses import asdict
from math import isfinite
from .ownership import HoldUnconfirmed, Lease, MotionOwnership, Preempted
import json
import os
from pathlib import Path
import re
import subprocess
import termios
import time
import uuid

from eai_robot.config import ROOT, load_config
from eai_robot.calibration.servo.results import JOINTS

DIRECTORY = ROOT / "local_artifacts/tmp/arm-broker"
INTERRUPTS = {"stop", "pause"}
LEASE = 2.0
DEFAULT_LEASE_TTL = 300


class BrokerError(RuntimeError):
    pass


def classify_error(exc):
    message = str(exc)
    if isinstance(exc, BrokerError):
        if "offline" in message:
            return "broker_offline"
        if "timeout" in message:
            return "timeout"
        return "broker_error"
    if isinstance(exc, HoldUnconfirmed):
        return "device_fault" if "device fault" in message else "motion_blocked"
    if isinstance(exc, Preempted):
        if "missing motion lease" in message:
            return "lease_missing"
        if "motion blocked" in message:
            return "motion_blocked"
        return "lease_revoked"
    if isinstance(exc, RuntimeError):
        if "motion held by" in message:
            return "lease_held"
        if "启用控制" in message or "not enabled" in message:
            return "not_enabled"
        if "已经启用" in message:
            return "already_enabled"
        return "runtime_error"
    if isinstance(exc, ValueError):
        if "stale request" in message:
            return "stale_request"
        if "busy or superseded" in message or "stop in progress" in message:
            return "busy"
        if "motion primitives require" in message:
            return "arm_mismatch"
        return "invalid_args"
    return "error"


def write(path, data):
    tmp = path.with_suffix("." + uuid.uuid4().hex + ".tmp")
    try:
        with tmp.open("x") as f:
            json.dump(data, f, allow_nan=False)
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


def read(path):
    if not path.is_file() or path.is_symlink() or path.stat().st_size > 65536:
        raise BrokerError("missing or invalid local message")
    return json.loads(path.read_bytes())


def request(action, args, directory=DIRECTORY, timeout=45, *, lease=None):
    """Use the broker's current generation only. Never retry an uncertain write."""
    try:
        info = read(directory / "server.json")
    except (OSError, BrokerError, ValueError) as exc:
        raise BrokerError("arm broker offline; start ./robot serve in the operator terminal") from exc
    now = time.monotonic()
    if not 0 <= now - info["heartbeat"] < LEASE or not info["running"]:
        raise BrokerError("arm broker offline")
    token = uuid.uuid4().hex
    path = directory / (token + ".req")
    response = directory / (token + ".out")
    write(path, dict(run=info["run"], action=action, args=args, sent=now, lease=lease))
    try:
        while time.monotonic()-now < timeout:
            if response.exists():
                return read(response)
            time.sleep(.02)
        raise BrokerError("response timeout, outcome unknown; check state, do not retry motion")
    finally:
        path.unlink(missing_ok=True)
        response.unlink(missing_ok=True)


def translate(action, args):
    """Restrict the wire protocol independently of argparse and the desktop UI."""
    if not isinstance(args, dict):
        raise ValueError("expected arguments object")
    if action in {"state", "stop", "pause", "enable"} and not args:
        return ("enable_control" if action == "enable" else action), {}
    if action in ("goto", "gripper") or (action == "home" and not args):
        return "robot_" + action, args
    if action == "goto_preview":
        return "robot_goto_preview", args
    if action == "run_policy":
        from eai_robot.policies.execution.broker_owner import validate_policy_payload
        return "robot_policy", validate_policy_payload(args)
    if action == "jog" and set(args) == {"joint", "delta"}:
        if args["joint"] in JOINTS and type(args["delta"]) is int and abs(args["delta"]) == 5:
            return "jog", args
    if action == "grip" and set(args) == {"percent"}:
        return translate("joint", dict(joint="gripper", **args))
    if action == "joint" and set(args) == {"percent", "joint"} and args["joint"] in JOINTS:
        value = args["percent"]
        if type(value) in (int, float) and 0 <= value <= 100:
            values = [0.5]*6
            values[JOINTS.index(args["joint"])] = value/100
            return "move", dict(values=values, joints=[args["joint"]])
    if action == "step" and set(args) == {"axis", "mm"}:
        axis, mm = args["axis"], args["mm"]
        if axis in ("x","y","z") and type(mm) is int and abs(mm) in (1,5,10):
            direction = [(1 if mm > 0 else -1) if letter == axis else 0 for letter in "xyz"]
            return "cartesian_step", dict(direction=direction, distance=abs(mm), speed=10)
    if action == "plan" and set(args) == {"xyz", "speed"}:
        return "cartesian_preview", args
    if action == "execute" and set(args) == {"preview_id"} and isinstance(args["preview_id"], str):
        return "cartesian_execute", args
    raise ValueError("unknown action or invalid parameters")


def report(state):
    cart = state["cartesian"]
    feedback = cart.get("feedback_at")
    return dict(connected=state["connected"], busy=state["busy"], torque=state["torque_on"],
                enabled=state["control_enabled"], motion=state["motion_state"], error=state["error"],
                joints=state["joints"], targets=state["targets"], tcp=cart["actual"],
                feedback_age_ms=None if feedback is None else round((time.monotonic()-feedback)*1000),
                preview=cart.get("preview"), notice=cart.get("notice"),
                current_hold_or_command_error_mm=cart.get("tracking_error_mm"),
                last_endpoint=cart.get("last_endpoint"), joint_error_deg=cart.get("joint_error_deg"),
                last_gripper=state.get("last_gripper"))


def endpoint_trim(calibration, nominal, sent, raw):
    """Limit corrections to two counts per update and pair_ready.ENDPOINT_CAPS per axis."""
    from eai_robot.control.reset.pair_ready import ENDPOINT_CAPS
    from eai_robot.runtime.service import MARGIN
    result = dict(sent)
    for idx, name in enumerate(JOINTS[:5]):
        cap = ENDPOINT_CAPS[idx]
        if cap <= 0:
            continue
        joint = calibration[name]
        sid = joint.id
        error = nominal[sid] - raw[sid]
        if abs(error) <= 1 or abs(error) > max(10, cap):
            continue
        low, high = joint.bounds(MARGIN)
        # Do not command farther into the endpoint margin even during inward recovery.
        low = max(min(low, nominal[sid]), nominal[sid] - cap)
        high = min(max(high, nominal[sid]), nominal[sid] + cap)
        result[sid] = min(high, max(low, sent[sid] + max(-2, min(2, error))))
    return result


class Broker:
    def __init__(self, service, arm, directory=DIRECTORY):
        self.service, self.directory = service, directory
        self.run = uuid.uuid4().hex
        self.arm = arm
        self.owner = MotionOwnership(self.run, service.watchdog_seconds,
                                     cancel=service.pause_event.set, confirm_hold=service.confirm_hold)
        service.trace_dir = self.directory
        if arm == "arm_02":
            from .primitives import configure_geometry
            configure_geometry(service)
        service.trace = self.trace
        service.ownership = self.owner
        self.active = None
        self.barrier = 0
        self.seen = set()
        self.last_beat = 0

    def trace(self, lease, command, supply):
        with (self.directory / "motion.jsonl").open("a") as stream:
            print(json.dumps(dict(run=self.run, lease_id=lease.lease_id if lease else None,
                                  at=time.monotonic(), command=command, supply=supply)), file=stream)

    def takeover(self, holder):
        lease = self.owner.takeover(holder)
        self.interrupt()
        return asdict(lease)

    def unlock(self):
        self.owner.unlock()
        self.interrupt()
        return self.owner.status()

    def interrupt(self):
        self.barrier = time.monotonic()
        if self.active:
            self.answer(self.active[0], "Preempted: motion lease revoked", code="lease_revoked")
            self.active = None

    def heartbeat(self, running=True):
        self.last_beat = time.monotonic()
        write(self.directory/"server.json", dict(run=self.run, pid=os.getpid(), running=running,
              arm=self.arm, heartbeat=self.last_beat, lease_ttl=self.owner._ttl))

    def answer(self, token, error=None, state=None, lease=None, code=None, policy=None):
        data = dict(ok=error is None, arm=self.arm, run=self.run, id=token)
        if lease:
            data["lease"] = asdict(lease)
        if error is not None:
            data["code"] = code or "error"
            data["error"] = error
        if state:
            payload = report(state)
            payload["ownership"] = self.owner.status()
            data["state"] = payload
        if policy is not None:
            data["policy"] = policy
        write(self.directory/(token+".out"), data)

    def handle(self, token, message):
        if token in self.seen:
            return
        self.seen.add(token)
        try:
            sent, action = message["sent"], message["action"]
            if (message["run"] != self.run or type(sent) not in (float,int)
                    or not 0 <= time.monotonic()-sent <= LEASE):
                raise ValueError("stale request")
            args = message["args"]
            if action == "acquire" and isinstance(args, dict) and set(args) == {"holder"}:
                self.answer(token, lease=self.owner.acquire(args["holder"]))
                return
            wire = message.get("lease")
            lease = Lease(**wire) if wire is not None else None
            if action in ("heartbeat", "release") and args == {}:
                if action == "heartbeat":
                    self.owner.heartbeat(lease)
                else:
                    self.owner.release(lease)
                    self.interrupt()
                self.answer(token)
                return
            command, payload = translate(action, args)
            if command.startswith("robot_") and self.arm != "arm_02":
                raise ValueError("motion primitives require arm B")
            if action == "state":
                self.answer(token, state=self.service.snapshot(observer=True))
                return
            if action not in ("plan", "goto_preview") or lease is not None:
                self.owner.check(lease)
            if action in INTERRUPTS:
                if self.active and self.active[1] == "stop":
                    raise ValueError("stop in progress")
                self.barrier = time.monotonic()
                if lease is not None:
                    self.owner.heartbeat(lease)
                self.service.submit(command, payload, lease=lease)
                if self.active:
                    self.answer(self.active[0], "interrupted", code="interrupted")
            else:
                if sent <= self.barrier or self.active:
                    raise ValueError("busy or superseded; no command queued")
                if lease is not None:
                    self.owner.heartbeat(lease)
                self.service.submit(command, payload, lease=lease)
            self.active_lease = lease
            if action == "run_policy":
                timeout_s = max(35.0, float(payload.get("duration_s", 0)) + 20.0)
            elif action in ("goto", "home"):
                timeout_s = 60.0
            else:
                timeout_s = 35.0
            self.active = (token, action, time.monotonic(), timeout_s)
        except (RuntimeError, KeyError, TypeError, ValueError, OverflowError) as exc:
            self.answer(token, f"{type(exc).__name__}: {exc}", code=classify_error(exc))

    def tick(self):
        self.owner.expire()
        if self.active and self.active_lease:
            try:
                self.owner.check(self.active_lease)
            except Preempted:
                state = self.service.snapshot(observer=True)
                if state["faulted"]:
                    self.answer(self.active[0], state["error"] or "device fault", state, code="device_fault")
                    self.active = None
                else:
                    self.interrupt()
        now = time.monotonic()
        if now-self.last_beat > .4:
            self.heartbeat()
        inbox = []
        for path in self.directory.glob("*.req"):
            if not re.fullmatch("[0-9a-f]{32}", path.stem):
                continue
            try:
                obj = read(path)
                path.unlink()
                if isinstance(obj, dict):
                    inbox.append((path.stem, obj))
            except (OSError, BrokerError, ValueError):
                path.unlink(missing_ok=True)
        for token, obj in sorted(inbox, key=lambda pair: {"stop":0,"pause":1}.get(str(pair[1].get("action")),2)):
            self.handle(token, obj)
        if self.active:
            token, action, start, timeout_s = self.active
            state = self.service.snapshot(observer=True)
            if not state["busy"]:
                error = state["error"]
                code = "device_fault" if state["faulted"] else None
                if action == "stop":
                    error = "torque release unconfirmed" if state["torque_on"] or any(
                        j["torque"] for j in state["joints"]) or len(state["joints"]) != 6 else None
                    if error:
                        code = "stop_unconfirmed"
                elif action == "pause":
                    if not state["faulted"]:
                        error = None
                elif action in ("plan", "goto_preview"):
                    preview = state["cartesian"]["preview"]
                    if not preview or not preview["reachable"]:
                        error = error or (preview or {}).get("message") or state["cartesian"]["notice"] or "unreachable"
                        code = code or "unreachable"
                elif action in {"execute","step","jog","grip","joint","goto","home","gripper","run_policy"} and state["motion_state"] not in ("reached", "settled"):
                    error = error or state["cartesian"]["notice"] or "not reached"
                    code = code or "not_reached"
                elif action == "enable" and not state["control_enabled"]:
                    error = error or "not enabled"
                    code = code or "not_enabled"
                policy_result = getattr(self.service, "last_policy_result", None) if action == "run_policy" else None
                self.active = None
                self.barrier = time.monotonic()
                self.answer(token, error, state, code=code, policy=policy_result)
            elif now-start > timeout_s:
                self.service.pause_event.set()
                self.answer(token, "operation timeout; hold requested, verify state", code="timeout")
                self.active = None
                self.barrier = time.monotonic()


@contextmanager
def exclusive(arm, workstation=None):
    """Refuse an occupied serial port and any pre-existing powered hold."""
    from eai_robot.hardware.drivers.backends import SerialBackend
    from eai_robot.hardware.drivers.inspection import check_identity
    config = load_config()
    entry = config["arms"][arm]
    port, baud = entry["port"], config["serial"]["baudrate"]
    if not port.startswith("/dev/cu.usb") or not Path(port).exists():
        raise BrokerError("registered USB port unavailable")
    if subprocess.run(["/usr/sbin/lsof", port], capture_output=True, timeout=3).returncode != 1:
        raise BrokerError("serial port busy")
    calibration = ROOT / entry["calibration"]
    if (workstation is not None and workstation.robot is not None
            and workstation.robot.joints_calibration is not None
            and workstation.robot.arm in (None, arm)):
        calibration = workstation.robot.joints_calibration
    backend = SerialBackend(port, baud)
    try:
        fcntl.ioctl(backend.ser.fileno(), termios.TIOCEXCL)
        check_identity(backend)
        if any(backend.read(i, "Torque_Enable") for i in range(1,7)):
            raise BrokerError("pre-existing torque; cannot take ownership")
        yield backend, calibration, dict(backend="serial", port=port, baudrate=baud)
    finally:
        backend.close()


def serve(arm, stop, watchdog=DEFAULT_LEASE_TTL, profile_path=None):
    if not isfinite(watchdog) or watchdog <= 0:
        raise ValueError("lease_ttl must be positive")
    from eai_robot.calibration.workstation import load_workstation
    from eai_robot.runtime.service import ArmDeskService
    workstation = load_workstation(profile_path)
    DIRECTORY.mkdir(parents=True, exist_ok=True, mode=0o700)
    with (DIRECTORY/"owner.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with exclusive(arm, workstation=workstation) as (backend, calibration, connection):
            service = ArmDeskService(calibration, backend_factory=lambda *_: backend,
                                     idle_poll_seconds=.35, watchdog_seconds=watchdog,
                                     endpoint_trim=endpoint_trim, workstation=workstation)
            broker = Broker(service, arm)
            try:
                service.submit("connect", connection)
                deadline = time.monotonic()+8
                while service.snapshot()["busy"]:
                    if time.monotonic() >= deadline:
                        raise BrokerError("connection timeout")
                    time.sleep(.02)
                state = service.snapshot()
                if state["error"] or not state["connected"]:
                    raise BrokerError(state["error"] or "not connected")
                broker.heartbeat()
                print(json.dumps(dict(ready=True, arm=arm, watchdog=watchdog, lease_ttl=watchdog)), flush=True)
                if sys.stdin.isatty():
                    print("[serve] operator commands: status | unlock | takeover [holder] | x (release torque)",
                          file=sys.stderr, flush=True)
                while True:
                    if stop.is_set():
                        state = service.snapshot(observer=True)
                        if not state["busy"] and not state["torque_on"]:
                            break
                        stop.clear()
                        broker.owner.suspend()
                        service.pause_event.set()
                        print("托稳后在服务终端输入 x 释放扭矩，再退出", flush=True)
                    if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                        line = sys.stdin.readline().strip()
                        if line == "x":
                            service.operator_release()
                        elif line == "status":
                            print(json.dumps(broker.owner.status()), flush=True)
                        elif line == "unlock":
                            try:
                                print(json.dumps(dict(ok=True, ownership=broker.unlock())), flush=True)
                            except (RuntimeError, ValueError) as exc:
                                print(json.dumps(dict(ok=False, code=classify_error(exc), error=str(exc))), flush=True)
                        elif line == "takeover" or line.startswith("takeover "):
                            holder = line.split(maxsplit=1)[1] if " " in line else "operator"
                            try:
                                print(json.dumps(broker.takeover(holder)), flush=True)
                            except (RuntimeError, ValueError) as exc:
                                print(json.dumps(dict(ok=False, code=classify_error(exc), error=str(exc))), flush=True)
                        elif line in ("help", "?"):
                            print("commands: status | unlock | takeover [holder] | x", file=sys.stderr, flush=True)
                    broker.tick()
                    stop.wait(.015)
            finally:
                try:
                    broker.heartbeat(False)
                finally:
                    service.close()
