"""Operator controls for a B-only reset in the current serial session."""
from contextlib import contextmanager
import os
import select
import sys
import termios
import time
import tty

from eai_robot.config import ROOT, load_config
from eai_robot.calibration.servo import anchors
from eai_robot.runtime.execution import power
from eai_robot.control.reset import pair_ready
from eai_robot.control.reset.reset import ResetSkill


def configure_b(args):
    config = load_config()
    settings = config.get("teleop", {})
    roles = settings.get("leader", "arm_01"), settings.get("follower", "arm_02")
    if roles != ("arm_01", "arm_02"):
        raise ValueError("回位只支持登记的 B 执行臂")
    arms = [dict(config["arms"][role]) for role in roles]
    for arm in arms:
        arm["calibration"] = ROOT / arm["calibration"]
    args.port, args.calibration = arms[1]["port"], arms[1]["calibration"]
    if not args.port or args.port == arms[0].get("port"):
        raise ValueError("请核对 B 独立串口")
    args.anchor = anchors.reference(anchors.inspect(args.ready, settings, arms))


@contextmanager
def terminal():
    fd = sys.stdin.fileno()
    previous = termios.tcgetattr(fd)

    def key(delay=None):
        if not select.select([fd], [], [], delay)[0]:
            return None
        value = os.read(fd, 1)
        if not value:
            raise EOFError("终端断开，未释放扭矩")
        return value.lower()

    try:
        tty.setcbreak(fd)
        termios.tcflush(fd, termios.TCIFLUSH)
        yield key
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, previous)


def reset_menu(owner, args, state):
    skill = ResetSkill(owner, args.anchor, compensate=args.compensate_home)
    with terminal() as key:
        while not state.quit_requested.is_set():
            print("B 空爪回位，途中任意键停止。", flush=True)
            trace = args.trace.with_name(f"reset-{time.time_ns()}.jsonl")
            print(f"回位记录 {trace}", flush=True)
            try:
                skill.reset(read_key=key, trace=trace)
                print("B 已稳定到位。", flush=True)
                return True
            except power.ResetSupplyError as exc:
                print(f"{exc}。保持目标，检查供电，按 h 重试或其他键停止。", flush=True)
                if key() != b"h":
                    return False
    return False


def release_supported(robot, names):
    with terminal() as key:
        print("\n停止发令。托稳机械臂后按 x 释放扭矩。", flush=True)
        while True:
            try:
                if key() == b"x":
                    break
            except KeyboardInterrupt:
                print("仍保持目标，托稳后按 x。", flush=True)
    robot.bus.disable_torque(list(names), num_retry=0)
    torque = {j: robot.bus.read("Torque_Enable", j, normalize=False, num_retry=0) for j in names}
    if any(torque.values()):
        raise RuntimeError(f"扭矩未全部释放 {torque}")
    robot.torque_touched = False
    print("六轴扭矩回读均为 0。")
    return torque
