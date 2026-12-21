"""Shared operator-controlled policy deployment commands."""

import argparse
from contextlib import contextmanager, redirect_stderr, redirect_stdout
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from eai_robot.interfaces.cli.tools.policy import main as policy_main
from eai_robot.core.contracts import Manifest
from eai_robot.policies import PILOT_ACKNOWLEDGE, PolicyRunner, PolicySpec
from eai_robot.policies.execution.runner import PortLease, load_hardware_config, load_policy_pilot_caps, resolve_camera_configs

HARDWARE = ROOT / "configs/policy/b.hardware.local.json"
LIMITS = ROOT / "configs/policy/b-pilot-limits.local.json"
READY_ANCHOR = ROOT / "local/ready/ready-v2.json"
SAMPLE = ROOT / "outputs/policy/b-act-10k-ep14-sample.npz"
TASKS = {
    **{color: f"Put the {color} cube in the box." for color in ("blue", "red")},
    "pen": "Put the pen in the rectangular box.",
}


@dataclass(frozen=True)
class Profile:
    policy_type: str
    manifest: Path
    chunk_steps: int
    training_server: bool = False


ACT = Profile(
    "act",
    ROOT / "local_artifacts/tmp/act-autodl/fetched/act-pnp-ready-a-r02-10k/checkpoints/010000/manifest.json",
    chunk_steps=30,
)
SMOLVLA = Profile(
    "smolvla",
    ROOT / "outputs/policy/smolvla-a-r03-b4-night-curve/step-015000/recheck-bundle/manifest.json",
    chunk_steps=6,
    training_server=True,
)


class Tee:
    def __init__(self, terminal, log):
        self.terminal = terminal
        self.log = log

    def write(self, text):
        self.log.write(text)
        return self.terminal.write(text)

    def flush(self):
        self.log.flush()
        self.terminal.flush()

    def __getattr__(self, name):
        return getattr(self.terminal, name)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def port_status(port):
    if not Path(port).exists():
        return "missing"
    process = subprocess.run(["lsof", "-t", "--", port], capture_output=True, text=True)
    if process.stdout.strip():
        return "occupied"
    return "free" if process.returncode in (0, 1) else "unknown"


@contextmanager
def inference_backend(args, log_path):
    if not args.profile.training_server:
        yield []
        return
    token = secrets.token_urlsafe(32)
    env = dict(os.environ, EAI_POLICY_TOKEN=token, PYTHONUNBUFFERED="1")
    command = [
        "uv", "run", "--locked", "--project", str(ROOT / "environments/training"), "python",
        str(ROOT / "scripts/policy.py"), "serve", "--manifest", str(args.manifest.resolve()),
        "--device", args.device, "--port", "0",
    ]
    with log_path.open("x", encoding="utf-8") as log:
        server = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        previous_token = os.environ.get("EAI_POLICY_TOKEN")
        try:
            deadline = time.monotonic() + 120
            while server.poll() is None and time.monotonic() < deadline:
                for line in log_path.read_text().splitlines():
                    if line.startswith('{"binding":'):
                        endpoint = json.loads(line)
                        if endpoint["binding"] != "127.0.0.1":
                            raise RuntimeError("Expected the policy server to bind to loopback")
                        os.environ["EAI_POLICY_TOKEN"] = token
                        yield ["--remote", f"http://127.0.0.1:{endpoint['port']}"]
                        return
                time.sleep(0.2)
            raise RuntimeError(f"Policy server did not start. See {log_path}")
        finally:
            if previous_token is None:
                os.environ.pop("EAI_POLICY_TOKEN", None)
            else:
                os.environ["EAI_POLICY_TOKEN"] = previous_token
            try:
                os.killpg(server.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                server.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                server.wait()


def check(args):
    manifest = Manifest.load(args.manifest)
    if manifest.data["policy_type"] != args.profile.policy_type:
        raise ValueError(f"Expected a {args.profile.policy_type} policy bundle")
    config = load_hardware_config(args.hardware_config)
    manifest.require_robot_semantics(config["calibration"])
    caps = load_policy_pilot_caps(args.limits, manifest)
    cameras = config["cameras"]
    if set(cameras) != {camera["source"] for camera in manifest.data["cameras"].values()}:
        raise ValueError("Configured camera roles differ from the policy bundle")
    camera_keys = [str(camera.get("device", camera.get("index_or_path"))) for camera in cameras.values()]
    if len(set(camera_keys)) != len(cameras):
        raise ValueError("Camera devices/indices must be distinct")
    print(json.dumps({"camera_roles": sorted(cameras), "serial": port_status(config["port"]),
                      "max_step_per_joint": caps.tolist(), "hardware_opened": False}, indent=2))
    base = ROOT / "local_artifacts/tmp/policy-deploy"
    base.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=base) as temporary:
        server_log = Path(temporary) / "server.log"
        try:
            with inference_backend(args, server_log) as backend:
                return policy_main(["dry-run", "--manifest", str(args.manifest), "--device", args.device,
                                    "--observation", str(args.observation), "--task", TASKS[args.task],
                                    "--warmup", "1", "--repeats", "3", *backend])
        except RuntimeError:
            if server_log.is_file():
                print(server_log.read_text(), file=sys.stderr)
            raise


def hardware_status(args):
    from lerobot_robot_scs215.bus import SCS215MotorsBus

    config = load_hardware_config(args.hardware_config)
    port = config["port"]
    lease = PortLease(port)
    lease.acquire()
    try:
        status = port_status(port)
        if status != "free":
            raise RuntimeError(f"Serial port is {status}")
        bus = SCS215MotorsBus(port, baudrate=config.get("baudrate", 1_000_000))
        try:
            bus.connect(validate_calibration=False)
            motors = {
                name: {
                    "voltage_v": bus.read("Present_Voltage", name, normalize=False) / 10,
                    "torque": bus.read("Torque_Enable", name, normalize=False),
                    "status": bus.read("Status", name, normalize=False),
                }
                for name in bus.motors
            }
        finally:
            bus.disconnect(disable_torque=False)
    finally:
        lease.release()
    print(json.dumps({"motors": motors, "writes": 0}, indent=2))
    return 0


def run(args):
    if not args.enable_motion:
        raise ValueError("Pass --enable-motion to start the hardware rollout")
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
        raise ValueError("--seconds must be in (0, 60]")
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    output = args.output or ROOT / "outputs/policy" / f"{args.profile.policy_type}-deploy-{stamp}"
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    log_path = output.with_name(output.name + ".log")
    server_log = output.with_name(output.name + ".server.log")
    with log_path.open("x", encoding="utf-8", buffering=1) as log:
        with redirect_stdout(Tee(sys.stdout, log)), redirect_stderr(Tee(sys.stderr, log)):
            print(f"{args.profile.policy_type} run: {output}", flush=True)
            print(f"{datetime.now().astimezone().isoformat()} | {TASKS[args.task]} | "
                  f"{args.seconds:g} s | {args.chunk_steps} step(s) per prediction | "
                  f"prefetch {args.prefetch_steps}", flush=True)
            print("Ctrl+C stops the rollout. Support the arm as torque is released.", flush=True)
            try:
                manifest = Manifest.load(args.manifest)
                if manifest.data["policy_type"] != args.profile.policy_type:
                    raise ValueError(f"Expected a {args.profile.policy_type} policy bundle")
                if not 1 <= args.chunk_steps <= manifest.data["max_chunk_steps"]:
                    raise ValueError(f"--chunk-steps must be in [1, {manifest.data['max_chunk_steps']}]")
                if not args.profile.training_server and args.ready_anchor is not None:
                    spec = PolicySpec(
                        name=f"{args.profile.policy_type}-deploy",
                        manifest_path=args.manifest,
                        device=args.device,
                        hardware_config_path=args.hardware_config,
                        pilot_limits_path=args.limits,
                        chunk_steps=args.chunk_steps,
                        prefetch_steps=args.prefetch_steps,
                        ready_anchor_path=args.ready_anchor,
                        compensate_home=args.compensate_home,
                    )
                    runner = PolicyRunner(spec)
                    try:
                        summary = runner.run_pilot(
                            task=TASKS[args.task],
                            duration_s=args.seconds,
                            output_dir=output,
                            enable_motion=True,
                            acknowledge=PILOT_ACKNOWLEDGE,
                            record_video=args.record_video,
                        )
                    finally:
                        runner.close()
                    print(json.dumps(summary.to_dict(), indent=2, ensure_ascii=False), flush=True)
                    result = 0 if summary.ok else 1
                else:
                    with inference_backend(args, server_log) as backend:
                        result = policy_main([
                            "run", "--manifest", str(args.manifest), "--hardware-config", str(args.hardware_config),
                            "--policy-pilot-limits", str(args.limits), "--device", args.device, "--task", TASKS[args.task],
                            "--pilot-chunk-steps", str(args.chunk_steps),
                            "--pilot-prefetch-steps", str(args.prefetch_steps),
                            "--duration-s", str(args.seconds), "--output", str(output),
                            "--enable-motion", "--acknowledge", "MATCHED_CHECKPOINT_WITH_OPERATOR_STOP", *backend,
                        ])
            except KeyboardInterrupt:
                print("Operator interrupted the rollout.", flush=True)
                result = 130
            except (OSError, RuntimeError, ValueError) as exc:
                print(f"{type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
                result = 1
            print(f"Exit: {result}. Console log: {log_path}", flush=True)
            return result


def inspect_log(args):
    directory = args.directory.resolve()
    console = directory.with_name(directory.name + ".log")
    server_log = directory.with_name(directory.name + ".server.log")
    header = read_json(directory / "episode.json")
    rows = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
    commands = [row for row in rows if row.get("sent") is not None]
    print(json.dumps({
        "episode": header,
        "confirmed_commands": len(commands),
        "limited_commands": sum(row.get("requested") != row["sent"] for row in commands),
        "last_feedback": commands[-1].get("feedback") if commands else None,
        "frames": str(directory / "frames.jsonl"),
        "console": str(console) if console.is_file() else None,
        "server_log": str(server_log) if server_log.is_file() else None,
    }, indent=2))
    return 0


def main(profile):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    preflight = commands.add_parser("check", help="Check local files and infer on a saved frame")
    preflight.add_argument("--observation", type=Path, default=SAMPLE)
    preflight.add_argument("--task", "--color", dest="task", choices=TASKS, default="red",
                           help="Task prompt used for the dry run (default: red)")
    trial = commands.add_parser("run", help="Start a foreground closed-loop rollout")
    trial.add_argument("--task", "--color", dest="task", choices=TASKS, required=True)
    trial.add_argument("--seconds", type=float, required=True)
    trial.add_argument("--chunk-steps", type=int, default=profile.chunk_steps,
                       help="Play this many predicted actions before replanning (default: %(default)s)")
    trial.set_defaults(prefetch_steps=0)
    if profile.policy_type == "act":
        trial.add_argument("--prefetch-steps", type=int, default=2,
                           help="Start a fresh prediction with this many actions left in the current chunk (default: %(default)s)")
    trial.add_argument("--ready-anchor", type=Path, default=READY_ANCHOR if READY_ANCHOR.is_file() else None,
                       help="Reset B arm to this fixed ready anchor before rollout without dropping torque")
    trial.add_argument("--no-reset", dest="ready_anchor", action="store_const", const=None,
                       help="Skip pre-rollout reset to ready anchor")
    trial.add_argument("--no-compensate-home", dest="compensate_home", action="store_false", default=True,
                       help="Disable bounded endpoint gravity compensation during pre-rollout reset")
    trial.add_argument("--record-video", type=Path, default=None,
                       help="Record a smooth 30 fps live dual-view MP4 during the rollout")
    trial.add_argument("--enable-motion", action="store_true")
    trial.add_argument("--output", type=Path)
    status = commands.add_parser("status", help="Read servo voltage, torque and status without motion")
    inspection = commands.add_parser("inspect", help="Summarize an existing rollout directory")
    inspection.add_argument("directory", type=Path)
    for command in (preflight, trial, status):
        command.add_argument("--hardware-config", type=Path, default=HARDWARE)
    for command in (preflight, trial):
        command.add_argument("--manifest", type=Path, default=profile.manifest)
        command.add_argument("--limits", type=Path, default=LIMITS)
        command.add_argument("--device", choices=("mps", "cpu"), default="mps")
    args = parser.parse_args()
    args.profile = profile
    dispatch = {"check": check, "run": run, "status": hardware_status, "inspect": inspect_log}
    try:
        result = dispatch[args.command](args)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"{type(exc).__name__}: {exc}\n")
    return result


if __name__ == "__main__":
    selector = argparse.ArgumentParser()
    selector.add_argument("profile", choices=("act", "smolvla"))
    profile = selector.parse_args(sys.argv[1:2]).profile
    del sys.argv[1]
    raise SystemExit(main({"act": ACT, "smolvla": SMOLVLA}[profile]))
