"""Resolve paired hardware settings without opening robot sessions."""
from pathlib import Path

from eai_robot.calibration.servo.results import load as load_calibration
from eai_robot.config import ROOT
from eai_robot.perception.capture.orientation import normalize_rotation


def arm_config(config, arm):
    settings = config.get("arms", {}).get(arm, {})
    if not settings.get("calibration"):
        raise ValueError(f"请在本机配置为 {arm} 登记专属标定")
    calibration = ROOT / settings["calibration"]
    if not calibration.is_file():
        raise ValueError(f"{arm} 的标定文件不存在：{calibration}")
    load_calibration(calibration)
    return {
        "port": settings.get("port") or "",
        "baudrate": settings.get("baudrate", 1_000_000),
        "calibration": str(calibration),
    }


def follower_cameras(settings, *, require_dual=False):
    from eai_robot.perception.capture.devices import list_devices

    specs = settings.get("cameras") or {"top": {"width": 640, "height": 480, "fps": 60}}
    if require_dual and not {"top", "wrist"} <= specs.keys():
        raise ValueError("双视角采集要求本机同时配置 [teleop.cameras.top] 和 [teleop.cameras.wrist]")
    devices = None
    result = {}
    for name, spec in specs.items():
        numbers = {key: spec.get(key, default) for key, default in (("width", 640), ("height", 480), ("fps", 60))}
        if any(type(value) is not int or value <= 0 for value in numbers.values()):
            raise ValueError(f"B 侧相机 {name} 的分辨率和帧率必须为正整数")
        rotation = normalize_rotation(spec.get("rotation", 0))
        if rotation in (90, 270):
            # LeRobot's width and height describe the image after rotation.
            numbers["width"], numbers["height"] = numbers["height"], numbers["width"]
        if rotation:
            numbers["rotation"] = -90 if rotation == 270 else rotation
        index = spec.get("index_or_path")
        if index is None:
            if devices is None:
                devices = list_devices()
            if not devices:
                raise ValueError("找不到相机。请接上 B 工位相机并检查相机权限。")
            wanted = spec.get("device")
            matches = [device for device in devices if wanted and device["name"] == wanted]
            if len(matches) == 1:
                index = matches[0]["index"]
                print(f"B 侧 {name}：{matches[0]['name']}（{index}），"
                      f"写盘 {numbers['width']}×{numbers['height']}，顺时针 {rotation}°")
            else:
                print(f"请选择 B 工位的 {name} 相机")
                for device in devices:
                    print(f"  {device['index']}: {device['name']}")
                index = int(input("相机序号："))
                if index not in {device["index"] for device in devices}:
                    raise ValueError("该相机序号不在设备列表内")
        if type(index) is not int or index < 0:
            raise ValueError(f"B 侧相机 {name} 的序号必须是非负整数")
        result[name] = {"index_or_path": index, **numbers}
    return result


def configured_pair(config, settings):
    return (
        arm_config(config, settings.get("follower", "arm_02")),
        arm_config(config, settings.get("leader", "arm_01")),
    )


def serial_present(arm):
    return bool(arm["port"] and Path(arm["port"]).is_char_device())


def require_serial_pair(follower_arm, leader_arm):
    for role, arm in (("B", follower_arm), ("A", leader_arm)):
        if not serial_present(arm):
            raise ValueError(f"未找到 {role} 臂串口，请接线并更新本机设备登记")
    ports = [Path(arm["port"]).resolve() for arm in (follower_arm, leader_arm)]
    # macOS exposes the same serial adapter as both a callout and a tty device.
    device_names = {path.name.removeprefix("cu.").removeprefix("tty.") for path in ports}
    if len(device_names) != 2 or ports[0].samefile(ports[1]):
        raise ValueError("A 和 B 必须使用不同的串口")
