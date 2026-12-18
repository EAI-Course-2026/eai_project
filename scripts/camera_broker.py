"""Local camera owner and model-free observation CLI."""
import argparse
import json
from pathlib import Path
from threading import Event
import signal
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from eai_robot.applications.camera_broker import DIRECTORY, ROLES, Observer, Unavailable, serve, status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    start = sub.add_parser("serve")
    start.add_argument("--duration", type=int, default=0, help="Seconds, 0 until Ctrl+C")
    start.add_argument("--continuous", action="store_true", help="Publish files continuously for read-only clients")
    sub.add_parser("status")
    look = sub.add_parser("look")
    look.add_argument("role", choices=ROLES)
    look.add_argument("--read-only", action="store_true")
    args = parser.parse_args()
    try:
        if args.command == "serve":
            stop = Event()
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, lambda *_: stop.set())
            serve(stop, args.duration, args.continuous)
        elif args.command == "status":
            print(json.dumps(status()))
        else:
            _, meta = Observer().read(args.role, request=not args.read_only)
            print(json.dumps(dict(meta, path=str(DIRECTORY / f"{args.role}.jpg"),
                                  age_ms=round((time.monotonic()-meta["monotonic"])*1000, 1))))
    except (Unavailable, OSError, ValueError, KeyError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
