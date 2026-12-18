"""Single arm owner and short-lived local file requests for sandboxed clients."""
from contextlib import contextmanager
import fcntl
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


class BrokerError(RuntimeError):
    pass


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


def request(action, args, directory=DIRECTORY, timeout=45):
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
    write(path, dict(run=info["run"], action=action, args=args, sent=now))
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
                last_endpoint=cart.get("last_endpoint"), joint_error_deg=cart.get("joint_error_deg"))


def endpoint_trim(calibration, nominal, sent, raw):
    """Limit corrections to two counts per update and five from the planned endpoint."""
    from eai_robot.applications.desktop.service import MARGIN
    result = dict(sent)
    for name in JOINTS[:5]:
        joint = calibration[name]
        sid = joint.id
        error = nominal[sid] - raw[sid]
        if abs(error) <= 1 or abs(error) > 10:
            continue
        low, high = joint.bounds(MARGIN)
        # Do not command farther into the endpoint margin even during inward recovery.
        low = max(min(low, nominal[sid]), nominal[sid]-5)
        high = min(max(high, nominal[sid]), nominal[sid]+5)
        result[sid] = min(high, max(low, sent[sid] + max(-2, min(2, error))))
    return result


class Broker:
    def __init__(self, service, arm, motion, directory=DIRECTORY):
        self.service, self.directory = service, directory
        self.run = uuid.uuid4().hex
        self.arm, self.motion = arm, motion
        self.active = None
        self.barrier = 0
        self.seen = set()
        self.last_beat = 0

    def heartbeat(self, running=True):
        self.last_beat = time.monotonic()
        write(self.directory/"server.json", dict(run=self.run, pid=os.getpid(), running=running,
              arm=self.arm, motion=self.motion, heartbeat=self.last_beat))

    def answer(self, token, error=None, state=None):
        data = dict(ok=error is None, arm=self.arm, run=self.run, id=token, motion_allowed=self.motion)
        if error is not None:
            data["error"] = error
        if state:
            data["state"] = report(state)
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
            command, payload = translate(action, message["args"])
            if action == "state":
                self.answer(token, state=self.service.snapshot())
                return
            if not self.motion and action not in {"plan", "stop"}:
                raise ValueError("start the owner with --allow-motion")
            if action in INTERRUPTS:
                if self.active and self.active[1] == "stop":
                    raise ValueError("stop in progress")
                self.barrier = time.monotonic()
                self.service.submit(command, payload)
                if self.active:
                    self.answer(self.active[0], "interrupted")
            else:
                if sent <= self.barrier or self.active:
                    raise ValueError("busy or superseded; no command queued")
                self.service.submit(command, payload)
            self.active = (token, action, time.monotonic())
        except (RuntimeError, KeyError, TypeError, ValueError, OverflowError) as exc:
            self.answer(token, str(exc))

    def tick(self):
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
            token, action, start = self.active
            state = self.service.snapshot()
            if not state["busy"]:
                error = state["error"]
                if action == "stop":
                    error = "torque release unconfirmed" if state["torque_on"] or any(
                        j["torque"] for j in state["joints"]) or len(state["joints"]) != 6 else None
                elif action == "plan":
                    preview = state["cartesian"]["preview"]
                    if not preview or not preview["reachable"]:
                        error = error or (preview or {}).get("message") or state["cartesian"]["notice"] or "unreachable"
                elif action in {"execute","step","jog","grip","joint"} and state["motion_state"] != "reached":
                    error = error or state["cartesian"]["notice"] or "not reached"
                elif action == "enable" and not state["control_enabled"]:
                    error = error or "not enabled"
                self.active = None
                self.barrier = time.monotonic()
                self.answer(token, error, state)
            elif now-start > 35:
                self.service.submit("stop")
                self.answer(token, "operation timeout; stop requested, verify torque")
                self.active = None
                self.barrier = time.monotonic()


@contextmanager
def exclusive(arm):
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
    backend = SerialBackend(port, baud)
    try:
        fcntl.ioctl(backend.ser.fileno(), termios.TIOCEXCL)
        check_identity(backend)
        if any(backend.read(i, "Torque_Enable") for i in range(1,7)):
            raise BrokerError("pre-existing torque; cannot take ownership")
        yield backend, ROOT/entry["calibration"], dict(backend="serial", port=port, baudrate=baud)
    finally:
        backend.close()


def serve(arm, motion, stop, watchdog=60):
    from eai_robot.applications.desktop.service import ArmDeskService
    DIRECTORY.mkdir(parents=True, exist_ok=True, mode=0o700)
    with (DIRECTORY/"owner.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with exclusive(arm) as (backend, calibration, connection):
            service = ArmDeskService(calibration, backend_factory=lambda *_: backend,
                                     idle_poll_seconds=.35, watchdog_seconds=watchdog,
                                     endpoint_trim=endpoint_trim)
            broker = Broker(service, arm, motion)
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
                print(json.dumps(dict(ready=True, arm=arm, motion=motion, watchdog=watchdog)), flush=True)
                while not stop.wait(.015):
                    broker.tick()
            finally:
                try:
                    broker.heartbeat(False)
                finally:
                    service.close()
