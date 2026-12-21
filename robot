#!/bin/sh
set -eu
cd "$(dirname "$0")"
case "${1:-}" in
    eval) shift; exec uv run --locked python -B -m eai_robot.interfaces.cli.deepseek_pilot "$@" ;;
    ui) shift; exec uv run --locked python -B -m eai_robot.interfaces.workbench.server "$@" ;;
    record) shift; exec uv run --locked python -B scripts/datasets/record_top.py "$@" ;;
    watch) module=camera_watch ;;
    preview) module=camera_preview ;;
    camera) module=camera_broker ;;
    tools) module=robot_tools ;;
    keyboard) shift; exec uv run --locked eai-robot keyboard --arm arm_02 "$@" ;;
    reset) exec uv run --locked eai-robot "$@" ;;
    *) exec uv run --locked python -B -m eai_robot.interfaces.cli.robot "$@" ;;
esac
shift
exec uv run --locked python -B -m "eai_robot.interfaces.cli.$module" "$@"
