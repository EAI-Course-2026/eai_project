"""Portable command dispatcher for the EAI robot application."""
import importlib
import sys

COMMANDS = {
    "demos": "interfaces.cli.demos",
    "policy": "interfaces.cli.tools.policy",
    "desk": "interfaces.desktop.server",
    "arm-serial": "interfaces.cli.tools.arm",
    "arm-lerobot": "interfaces.cli.tools.arm",
    "mapping": "interfaces.cli.tools.check_mapping",
    "fk": "interfaces.cli.tools.check_fk",
    "plan": "interfaces.cli.tools.cartesian_plan",
    "reset": "interfaces.input.keyboard",
    "keyboard": "interfaces.input.keyboard",
    "vision": "interfaces.cli.visual_servo.ball",
    "aruco-preview": "interfaces.cli.visual_servo.aruco_preview",
    "visual-servo": "interfaces.cli.visual_servo.cli",
    "aruco-experiment": "interfaces.cli.visual_servo.experiment",
    "voice": "interfaces.cli.voice",
    "agent": "interfaces.cli.agent.cli",
    "agent-config": "interfaces.cli.agent.configure",
    "speech": "interfaces.cli.agent.speech_cli",
    "poses": "interfaces.cli.poses",
    "record-pose": "interfaces.cli.record_pose",
    "reindex": "interfaces.cli.tools.reindex"
}


def main():
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"):
        print("Usage: eai-robot COMMAND [options]\nCommands: " + ", ".join(COMMANDS))
        return 0
    command = sys.argv.pop(1)
    if command not in COMMANDS:
        print(f"Unknown command: {command}", file=sys.stderr)
        return 2
    try:
        args = [command[4:]] if command.startswith("arm-") else []
        entry = importlib.import_module("eai_robot." + COMMANDS[command]).main
        if command == "reset":
            return entry(reset_only=True) or 0
        return entry(*args) or 0
    except KeyboardInterrupt:
        print("Interrupted.", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
