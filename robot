#!/bin/sh
set -eu
cd "$(dirname "$0")"
if [ "${1:-}" = record ]; then
    shift
    exec .venv/bin/python -B scripts/record_top.py "$@"
fi
if [ "${1:-}" = watch ]; then
    shift
    exec .venv/bin/python -B scripts/camera_watch.py "$@"
fi
exec .venv/bin/python -B scripts/robot.py "$@"
