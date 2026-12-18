"""Turn a capture report into the one thing to do next.

A failed camera has four shapes and they are indistinguishable from the image
alone: no device, no permission, device busy, wrong index. The verdict decides
the order of the checks so a run does not end in "相机打不开" with no lead.
"""

from __future__ import annotations

from typing import Iterable

from eai_robot.perception.capture.devices import out_of_range, permission_denied

SETTINGS_PANE = "x-apple.systempreferences:com.apple.preference.security?Privacy_Camera"
SETTINGS_PATH = "系统设置 → 隐私与安全性 → 相机"

# Occupants seen on this project's Macs, most likely first.
OCCUPANTS = (
    "上位机服务 scripts/arm_desk.py（按 Ctrl+C 结束）",
    "另一个 camera_probe.py 或 OpenCV 预览窗口",
    "相机 / Photo Booth / QuickTime / Zoom / 浏览器会议页",
    "真机 Agent 进程（`eai-course agent`）",
)


def diagnose(report: dict, log: str = "", devices: Iterable[dict] | None = None,
             target: str = "") -> dict:
    """Return {'verdict', 'summary', 'actions'} for one probe report."""
    label = target or f"序号 {report.get('index')}"
    if report.get("read"):
        actions = []
        if report.get("fps", 0) < 5:
            actions.append("帧率偏低：降低分辨率，或关掉同时在跑的其他相机消费者")
        if report.get("width") and report.get("width") < 320:
            actions.append("分辨率异常低：确认选中的不是虚拟相机或屏幕采集设备")
        return {
            "verdict": "ok",
            "summary": f"{label} 正常：{report['width']}×{report['height']}，"
                       f"读 {report['read']} 帧，{report['fps']} fps",
            "actions": actions,
        }

    if devices is not None and not list(devices):
        return {
            "verdict": "empty",
            "summary": "没有枚举到任何相机。枚举不需要相机权限，所以这不是权限问题。",
            "actions": [
                "确认腕部相机 USB 线插在机械臂一端和电脑一端，重插一次",
                "换一个 USB 口或换一根线，再运行 --list",
                "`system_profiler SPCameraDataType` 看系统层面是否认到设备",
                "重插后运行 `camera_probe.py --list`，核对 AVFoundation 设备列表",
            ],
        }

    if permission_denied(log):
        return {
            "verdict": "permission",
            "summary": f"macOS 没有把相机权限给运行这条命令的宿主进程（{label} 打不开）。",
            "actions": [
                f"打开 {SETTINGS_PATH}，勾选你运行命令的终端（Terminal / iTerm / VS Code）",
                "完全退出并重开该终端进程；权限只在进程启动时读取",
                "重开后运行同一个命令验证；从 Finder 双击或 IDE 内嵌终端可能命中不同的宿主 App",
                "仍然失败时运行 `--open-settings` 直接跳到该面板核对",
            ],
        }

    if range_info := out_of_range(log):
        highest, requested = range_info
        return {
            "verdict": "out_of_range",
            "summary": (f"{label} 的序号 {requested} 超出 OpenCV 的设备表（最大 {highest}）："
                        f"设备表来自另一套枚举或已经过期，不是相机故障。"),
            "actions": [
                "重新枚举，按名字而不是序号选择相机",
                "插拔过相机后刷新设备表；序号会随插拔变化",
            ],
        }

    if report.get("opened"):
        return {
            "verdict": "no_frames",
            "summary": f"{label} 打开了但没有帧：几乎一定是被另一个进程占用。",
            "actions": [f"结束占用：{item}" for item in OCCUPANTS] + [
                "占用解除后重跑同一条命令，不需要改参数",
            ],
        }

    return {
        "verdict": "open_failed",
        "summary": f"{label} 打不开，且 OpenCV 没有报权限拒绝。",
        "actions": [
            "重跑 --list，确认这个序号/名字此刻仍在设备表里（插拔会改变序号）",
            f"结束可能的占用者：{OCCUPANTS[0]}",
            f"仍打不开时核一次权限：{SETTINGS_PATH} 里是否勾选了当前终端",
            "外接相机：换 USB 口或线缆，避免经 USB hub；再不行重插后立刻 --list",
        ],
    }
