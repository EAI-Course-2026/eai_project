# 脚本导航与迁移表

从仓库根运行。Python 文件用 `uv run --locked python 路径`，eai-robot 用 `uv run --locked eai-robot`。保留 eai-course 别名。环境检查、demos、pair_ready、policy 仍在顶层。macOS Finder 双击启动器放在 [`scripts/launchers/`](launchers/README.md)，其中 `双路旁观.command` 等同 `./robot watch`。新增控制响应检查 `scripts/control_check.py`，用法见[控制响应快测](../docs/control_check.md)。

| 原脚本 | 新入口 |
|---|---|
| `scripts/act_deploy.py` | `scripts/deployment/policy_deploy.py act` |
| `scripts/arm_desk.py` | `eai-robot desk` |
| `scripts/arm_lerobot.py` | `eai-robot arm-lerobot` |
| `scripts/arm_serial.py` | `eai-robot arm-serial` |
| `scripts/calibrate_kinematics.py` | `scripts/calibration/calibrate_kinematics.py` |
| `scripts/calibrate_pair.py` | `scripts/calibration/calibrate_pair.py` |
| `scripts/camera_broker.py` | `./robot camera` |
| `scripts/camera_preview.py` | `./robot preview` |
| `scripts/camera_probe.py` | `scripts/diagnostics/camera_probe.py` |
| `scripts/camera_watch.py` | `./robot watch` |
| `scripts/check_remote.py` | `scripts/diagnostics/check_remote.py` |
| `scripts/configure_agent.py` | `eai-robot agent-config` |
| `scripts/course.py` | `eai-robot` |
| `scripts/eai_cli.py` | `eai-robot` |
| `scripts/grasp_preview.py` | `scripts/experiments/grasp_preview.py` |
| `scripts/gripper_gap.py` | `scripts/calibration/gripper_gap.py` |
| `scripts/inspect_dataset.py` | `scripts/datasets/inspect_dataset.py` |
| `scripts/mat_compensation.py` | `scripts/experiments/mat_compensation.py` |
| `scripts/mat_scan.py` | `scripts/experiments/mat_scan.py` |
| `scripts/phone_tcp.py` | `scripts/calibration/phone_tcp.py` |
| `scripts/policy_deploy.py` | `scripts/deployment/policy_deploy.py` |
| `scripts/policy_starts.py` | `scripts/deployment/policy_starts.py` |
| `scripts/policy_timing.py` | `scripts/evaluation/policy_timing.py` |
| `scripts/record_top.py` | `scripts/datasets/record_top.py` |
| `scripts/robot.py` | `./robot` |
| `scripts/robot_tools.py` | `./robot tools` |
| `scripts/smolvla_deploy.py` | `scripts/deployment/policy_deploy.py smolvla` |
| `scripts/smolvla_pnp.py` | `scripts/deployment/smolvla_pnp.py` |
| `scripts/smolvla_pnp_curve.py` | `scripts/evaluation/smolvla_pnp_curve.py` |
| `scripts/smolvla_pnp_eval.py` | `scripts/evaluation/smolvla_pnp_eval.py` |
| `scripts/smolvla_rtc_queue.py` | `scripts/deployment/smolvla_rtc_queue.py` |
| `scripts/summarize_visual_servo.py` | `scripts/evaluation/summarize_visual_servo.py` |
| `scripts/tip_grid.py` | `scripts/experiments/tip_grid.py` |
| `scripts/verify_checkpoint.py` | `scripts/evaluation/verify_checkpoint.py` |
| `scripts/zero_check.py` | `scripts/calibration/zero_check.py` |

已移除旧课程和诊断入口 arm_demo、arm_set_id3_limit、arm_verify_candidate、joint_response、servo_setup 及 experiments/servos。
