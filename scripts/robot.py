"""One CLI for WorkBuddy, Codex and a human operator. No model or MCP dependency."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
from threading import Event, Thread
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from eai_robot.applications import arm_broker as arm
from eai_robot.applications import camera_broker as cameras


def parser():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest="command", required=True)
    owner = commands.add_parser("serve", help="Local operator starts this once")
    owner.add_argument("--arm", required=True, choices=("arm_01", "arm_02"))
    owner.add_argument("--allow-motion", action="store_true", help="Permit local requests to enable and move")
    owner.add_argument("--cameras", action="store_true", help="Also own the two external cameras")
    commands.add_parser("state", help="Read connection, joint telemetry, torque, FK and current preview")
    commands.add_parser("enable", help="Hold measured pose with torque")
    jog = commands.add_parser("jog", help="Relative joint motion in encoder counts")
    jog.add_argument("joint", choices=arm.JOINTS)
    jog.add_argument("delta", type=int, choices=(-5,5))
    joint = commands.add_parser("joint", help="Set one joint to a calibrated travel percentage")
    joint.add_argument("joint", choices=arm.JOINTS)
    joint.add_argument("percent", type=float)
    grip = commands.add_parser("grip", help="Gripper target as calibrated travel percentage")
    grip.add_argument("percent", type=float)
    step = commands.add_parser("step", help="Relative TCP step in base frame (mm)")
    step.add_argument("axis", choices=("x", "y", "z"))
    step.add_argument("mm", type=int, choices=(-10,-5,-1,1,5,10))
    plan = commands.add_parser("plan", help="Preview absolute TCP path in base mm; no collision check")
    plan.add_argument("xyz", type=float, nargs=3)
    plan.add_argument("--speed", type=float, default=10)
    commands.add_parser("execute", help="Execute a fresh reachable preview").add_argument("preview_id")
    commands.add_parser("pause", help="Interrupt and hold position with torque")
    commands.add_parser("stop", help="Interrupt and release torque (support the arm)")
    commands.add_parser("cameras", help="Check camera broker")
    commands.add_parser("look", help="Save fresh JPEG and return its path").add_argument("role", choices=cameras.ROLES)
    return cli


def run_owner(options):
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    camera_thread = None
    failed = []

    def capture():
        try:
            cameras.serve(stop)
        except Exception as exc:
            failed.append(str(exc))
            print(f"camera broker: {exc}", file=sys.stderr, flush=True)

    try:
        if options["cameras"]:
            camera_thread = Thread(target=capture, name="camera-owner", daemon=True)
            camera_thread.start()
            deadline = time.monotonic()+18
            while not stop.wait(.05):
                if failed or time.monotonic() > deadline:
                    raise RuntimeError("camera startup failed")
                try:
                    if cameras.status()["pid"] == os.getpid():
                        break
                except cameras.Unavailable:
                    continue
            if stop.is_set():
                return
        arm.serve(options["arm"], options["allow_motion"], stop)
    finally:
        stop.set()
        if camera_thread:
            camera_thread.join(8)


def main():
    options = vars(parser().parse_args())
    command = options.pop("command")
    try:
        if command == "serve":
            run_owner(options)
            return 0
        if command == "cameras":
            result = dict(ok=True, **cameras.status())
        elif command == "look":
            role = options["role"]
            data, meta = cameras.Observer().read(role)
            path = cameras.DIRECTORY / f"{role}-{meta['run']}-{meta['seq']}.jpg"
            if not path.exists():
                cameras.atomic(path, data)
            result = dict(ok=True, path=str(path), age_ms=round((time.monotonic()-meta["monotonic"])*1000), **meta)
        else:
            result = arm.request(command, options)
    except KeyboardInterrupt:
        if command in {"enable","step","execute","jog","grip","joint"}:
            try:
                print(json.dumps(arm.request("pause", {}), ensure_ascii=False))
            except (OSError, RuntimeError, ValueError) as exc:
                print(f"pause unconfirmed: {exc}", file=sys.stderr)
        return 130
    except (OSError, KeyError, RuntimeError, ValueError) as exc:
        result = dict(ok=False, error=str(exc))
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
