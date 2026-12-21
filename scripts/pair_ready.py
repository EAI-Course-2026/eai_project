"""Read-only paired pose capture, audit and comparison. No torque or motion."""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from eai_robot.runtime.pair_config import configured_pair, require_serial_pair
from eai_robot.config import load_config, ROOT
from eai_robot.policies.execution.runner import HardwareOwner
from eai_robot.calibration.servo.anchors import capture, inspect, reference, offset, JOINTS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--capture", action="store_true", help="只读采样两臂，要求零扭矩")
    source.add_argument("--file", type=Path, help="离线检查保存的快照")
    parser.add_argument("--against", type=Path, help="和固定参考位比较")
    args = parser.parse_args()
    cfg = load_config()
    settings = cfg["teleop"]
    follower, leader = configured_pair(cfg, settings)
    arms = (leader, follower)
    path = args.file
    if args.capture:
        require_serial_pair(follower, leader)
        path = capture(settings, arms, ROOT/"local/ready/captures", owner_factory=HardwareOwner)
    r = inspect(path, settings, arms)
    print(*JOINTS)
    for k, v in r.items():
        print(k, v.round(3) if hasattr(v, "round") else v)
    if args.against:
        ref = reference(inspect(args.against, settings, arms))
        err = offset(ref, *r["centers"])
        print("A ±8、B ±1、旧映射偏差（仅供比较，百分点）", err.round(3))
        if abs(err[0]).max() > 8 or abs(err[1]).max() > 1:
            return 1
    return 0 if r["eligible"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
