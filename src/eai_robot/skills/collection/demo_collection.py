"""Frozen SO-101 collection quotas and episode annotations."""

import json

PLAN_ID = "so101-pnp-v1"
SCHEMA_VERSION = 1
FPS = 15
CAMERA_SHAPE = (3, 480, 640)
CAMERA_SOURCES = {
    "observation.images.top": "top",
    "observation.images.wrist": "wrist",
}
GROUPS = {
    "A": "单块入长方盒",
    "B": "干扰中按颜色选一块",
    "C": "桌面积木全部入长方盒",
    "D-box": "笔放进长方盒",
    "D-cup": "笔转竖后插入纸杯",
}
ALL_CUBES = "Put all the cubes on the table into the box."
PEN_BOX = "Put the pen in the rectangular box."
PEN_CUP = "Insert the pen into the paper cup."
ARM_RETURN = "Return the arm to its resting position."
CUP_STEPS = (
    "Pick up the pen.",
    "Turn the pen upright and align one end over the cup opening.",
    "Insert the pen and release it.",
)
CUBE_SUBTASKS = {f"Put the {color} cube in the box." for color in ("red", "blue", "green")}
ZONES = ("中间", "近左")
EVALUATION_ROWS = {
    "A": (0, 1, 2, 3, 4, 5, 26, 27, 28, 29),
    "B": (0, 1, 2, 3, 20, 21, 22, 23, 40, 41),
    "C": (0, 2, 4, 6, 20, 21, 24, 26, 40, 44),
    "D-box": (0, 1, 2, 9, 10, 11),
    "D-cup": (0, 1, 2, 3, 4, 20, 21, 22, 30, 31),
}


def cards(group, split):
    """Yield recording cards in order, with scene IDs shared by paired clips."""
    rows = []
    if group == "A":
        # Keep red/blue card numbers paired even though collection is batched by color.
        for index in range(25):
            zone = ZONES[0] if index < 13 else ZONES[1]
            for color in ("red", "blue"):
                rows.append({"target_color": color, "target_zone": zone})
    elif group == "B":
        for pair in range(25):
            difficulty = "spaced" if pair < 10 else "green_distractor" if pair < 20 else "near_distractor"
            colors = ("red", "blue") if pair % 2 == 0 else ("blue", "red")
            for color in colors:
                rows.append({
                    "pair": pair + 1, "target_color": color, "difficulty": difficulty,
                    "distractor_count": 2 if difficulty == "green_distractor" else 1,
                })
    elif group == "C":
        for count, trials in ((2, 20), (3, 20), (4, 10)):
            for i in range(trials):
                rows.append({"cubes_on_table_at_start": count, "cubes_in_box_at_start": int(i % 5 == 4)})
    elif group == "D-box":
        for i in range(15):
            rows.append({"target_zone": ZONES[i % len(ZONES)], "pen_angle_band": "easy" if i < 9 else "oblique"})
    elif group == "D-cup":
        for tier, trials in (("baseline", 20), ("pen_angle", 10), ("cup_position", 5)):
            for i in range(trials):
                rows.append({
                    "variation": tier, "target_zone": ZONES[i % len(ZONES)],
                    "pen_angle_band": ("oblique_left", "oblique_right")[i % 2] if tier == "pen_angle" else "easy",
                    "container_pose_id": "adjacent" if tier == "cup_position" else "primary",
                })
    if split == "evaluation":
        rows = [rows[i] for i in EVALUATION_ROWS[group]]
    indexed_rows = list(enumerate(rows, start=1))
    if group == "A" and split == "train":
        # Assign card numbers before sorting so previously recorded cards keep their identity.
        indexed_rows.sort(key=lambda item: item[1]["target_color"] == "blue")
    for index, scene in indexed_rows:
        slot = f"{group}-{index:02d}"
        layout = f"{group}-{scene['pair']:02d}" if group == "B" else slot
        scene_id = f"{PLAN_ID}-{split}-{layout}"
        if group in {"A", "B"}:
            family = "cube_target_to_box"
            task = f"Put the {scene['target_color']} cube in the box."
            steps = [task]
        elif group == "C":
            family, task = "all_cubes_to_box", ALL_CUBES
            steps = [f"Put the {ordinal} cube in the box."
                     for ordinal in ("first", "second", "third", "fourth")[:scene["cubes_on_table_at_start"]]]
        elif group == "D-box":
            family, task, steps = "pen_to_box", PEN_BOX, [PEN_BOX]
        else:
            family, task, steps = "pen_into_cup", PEN_CUP, list(CUP_STEPS)
        scene.update(
            container_id="paper_cup" if group == "D-cup" else "rectangular_box",
            container_pose_id=scene.get("container_pose_id", "primary"),
        )
        if group == "B":
            scene["layout_pair_id"] = scene_id
        if group.startswith("D-"):
            scene["pen_id"] = "pen-01"
        yield {
            "schema_version": SCHEMA_VERSION, "plan_id": PLAN_ID, "slot": slot,
            "collection_group": group, "task_family": family,
            "split": split, "scene_id": scene_id, "task": task, "scene": scene, "instructions": steps,
        }


def validate_capture_schema(manifest):
    expected_cameras = {
        key: {"source": source, "shape": list(CAMERA_SHAPE)}
        for key, source in CAMERA_SOURCES.items()
    }
    if manifest.data["action_hz"] != FPS or manifest.data["cameras"] != expected_cameras:
        raise ValueError(f"{PLAN_ID} 数据契约要求 15 Hz、top 与 wrist 双 RGB 视角、输出 640×480")


def validate_card(metadata, split):
    group = metadata["collection_group"]
    expected = next((card for card in cards(group, split) if card["slot"] == metadata["slot"]), None)
    if expected is None:
        raise ValueError("采集卡不在当前组和划分的配额里")
    stored = {key: metadata[key] for key in expected}
    scene = stored["scene"] = dict(stored["scene"])
    if "pen_start_angle_deg" in scene:
        angle = scene.pop("pen_start_angle_deg")
        if group not in {"D-box", "D-cup"} or type(angle) not in {int, float} or not -180 <= angle <= 180:
            raise ValueError("笔的朝向角须用于笔组，且在 -180 到 180 度之间")
    if stored != expected:
        raise ValueError("采集卡 metadata 不符合 v1 固定字段和取值")


def validate_annotation(card, annotation, frames):
    end = annotation["task_end_frame_exclusive"]
    starts = annotation["stage_starts"]
    instructions = annotation["instructions"]
    if card.get("task_only") is True and card["collection_group"] in ("A", "B"):
        if type(end) is not int or end != frames or frames < 2:
            raise ValueError("纯任务示范应包含全部录制帧")
    elif type(end) is not int or not 2 <= end < frames:
        raise ValueError("任务结束帧须在录制中，并保留至少一帧机械臂归位")
    default_steps = card["instructions"]
    if (len(starts) != len(instructions) or len(starts) != len(default_steps)
            or not starts or starts[0] != 0
            or any(type(frame) is not int or not 0 <= frame < end for frame in starts)
            or starts != sorted(set(starts))):
        raise ValueError("抓放阶段必须从第 0 帧开始，起始帧严格递增且早于任务结束")
    for actual, default in zip(instructions, default_steps, strict=True):
        if actual != default and not (card["collection_group"] == "C" and actual in CUBE_SUBTASKS):
            raise ValueError("子任务指令须符合当前采集组词表")
    for recovery in annotation.get("recoveries", []):
        start, stop = recovery["frames"]
        if not 0 <= start < stop <= end or not recovery["reason"].strip():
            raise ValueError("纠错区间须落在任务阶段，并填写原因")
    return annotation


def print_card(card, total, *, direct=False):
    scene = card["scene"]
    zone = scene.get("target_zone")
    if zone == "中间":
        zone = "机械臂正前方"
    hints = {
        "A": f"{zone}，区域内微调摆位，只摆目标积木。",
        "B": {
            "spaced": "红蓝分开摆放。",
            "green_distractor": "红蓝之外再摆一个绿块。",
            "near_distractor": "红蓝摆近，保留两块各自的直接抓取空间。",
        }.get(scene.get("difficulty"), "") + " 抓完后复位同一布局再录另一颜色。",
        "C": f"盒外 {scene.get('cubes_on_table_at_start')} 块，盒内预放 {scene.get('cubes_in_box_at_start')} 块。每次切换到下一块时按 n。",
        "D-box": f"{zone}，用与纸杯组相同的笔。朝向档 {scene.get('pen_angle_band')}。",
        "D-cup": f"{zone}，杯位 {scene['container_pose_id']}，朝向档 {scene.get('pen_angle_band')}。"
                 "笔离桌抓稳、对准杯口准备下插时各按一次 n。",
    }
    label = f"{card['slot']} / {total}"
    if card["collection_group"] == "A" and card["split"] == "train":
        color = {"red": "红块", "blue": "蓝块"}[scene["target_color"]]
        label = f"{card['slot']} · {color}批次"
    print(f"{label} · {GROUPS[card['collection_group']]} · {card['scene_id']}", flush=True)
    print(f"{card['task']}  {hints[card['collection_group']]}", flush=True)
    if card["split"] == "evaluation":
        print("使用未录过的实际摆位。", flush=True)
    if direct:
        print("放稳并撤出空爪后按 s，确认路径净空再按 k 保留并回位。")
        return
    print("物体放稳、夹爪脱离后按 m，再遥操归位。臂停稳按 s；场景复位留到下一条开始前。", flush=True)


def read_collection(path):
    return json.loads((path / "collection.json").read_text(encoding="utf-8"))
