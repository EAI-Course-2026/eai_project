"""Replay the A-group checkpoints and plot training loss and held-out action metrics."""

import argparse
import math
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.deployment.smolvla_pnp import ROOT, read_json, write_json
from smolvla_pnp_eval import DATASET, MANIFEST


WORK = ROOT / "local_artifacts/tmp/smolvla-pnp-curve"
REPLAY_SEED = 42


def wait_for_training(log_path):
    deadline = time.monotonic() + 6 * 3600
    with log_path.open() as log:
        while time.monotonic() < deadline:
            for line in log:
                if "End of training" in line:
                    return
                if line.startswith(("Traceback (most recent call last):", "KeyboardInterrupt")):
                    raise RuntimeError(f"Training stopped. See {log_path}")
            time.sleep(10)
    raise TimeoutError(f"Training completion was not recorded in {log_path}")


def training_curve(path, start_step, final_step):
    pattern = re.compile(r"\bstep:(\S+)\s+smpl:.*?\bloss:([\deE.+-]+)")
    progress = re.compile(r"\|\s*(\d+)/\d+\s+\[")
    loss = {}
    with path.open() as stream:
        for line in stream:
            match = pattern.search(line)
            if not match:
                continue
            # LeRobot rounds large logged steps (e.g. 9400 to 9K).
            exact = progress.search(line[:match.start()])
            if exact is None and not match[1].isdigit():
                continue
            step = start_step + int(exact[1] if exact else match[1])
            value = float(match[2])
            if start_step < step <= final_step and math.isfinite(value):
                loss[step] = value
    return [{"step": step, "loss": value} for step, value in sorted(loss.items())]


def render(output, loss, checkpoints):
    image = Image.new("RGB", (1400, 920), "#f1f4f8")
    draw = ImageDraw.Draw(image)
    fonts = Path("/System/Library/Fonts/Supplemental")
    title = ImageFont.truetype(str(fonts / "Arial Bold.ttf"), 36)
    label = ImageFont.truetype(str(fonts / "Arial Bold.ttf"), 21)
    tick = ImageFont.truetype(str(fonts / "Arial.ttf"), 15)
    ink, accent, baseline = "#14243b", "#225ed4", "#68798d"
    draw.text((28, 20), "SmolVLA A-group checkpoint evaluation", fill=ink, font=title)
    draw.text((30, 73), "Cumulative optimizer updates  /  fixed held-out replay  /  joint units in calibrated percentage points",
              fill=baseline, font=tick)
    first, last = checkpoints[0]["step"], checkpoints[-1]["step"]
    span = max(last - first, 1)
    panels = (
        ("Training flow-matching loss", (([(row["step"], row["loss"]) for row in loss], accent, "Logged loss"),)),
        ("6-step mean absolute error", (("model_mae", accent, "SmolVLA"), ("hold_mae", baseline, "Hold position"))),
        ("Gripper error during command changes", (("gripper_model_mae_on_change", accent, "SmolVLA"),
                                                  ("gripper_hold_mae_on_change", baseline, "Hold position"))),
        ("Moving-target direction agreement (%)", (("moving_target_direction_match", accent, "SmolVLA"),)),
    )
    for index, (name, lines) in enumerate(panels):
        x0, y0 = 28 + (index % 2) * 682, 110 + (index // 2) * 401
        draw.rounded_rectangle((x0, y0, x0 + 662, y0 + 378), 14, fill="white")
        draw.text((x0 + 18, y0 + 16), name, fill=ink, font=label)
        left, right, top, bottom = x0 + 75, x0 + 630, y0 + 94, y0 + 314
        series = []
        for line, color, legend in lines:
            if isinstance(line, str):
                scale = 100 if index == 3 else 1
                line = [(row["step"], row["overall"][line] * scale) for row in checkpoints
                        if row["overall"][line] is not None]
            series.append((line, color, legend))
        ymax = 100 if index == 3 else max((value for line, _, _ in series for _, value in line), default=1) * 1.1
        ymax = max(ymax, 0.001)
        for grid in range(5):
            y = bottom - (bottom - top) * grid / 4
            draw.line((left, y, right, y), fill="#dce4ee")
            draw.text((left - 10, y), f"{ymax * grid / 4:.3g}", anchor="rm", font=tick, fill=baseline)
        for grid in range(5):
            x = left + (right - left) * grid / 4
            draw.text((x, bottom + 19), f"{round(first + span * grid / 4):,}", anchor="mt", font=tick, fill=baseline)
        for line_index, (line, color, legend) in enumerate(series):
            legend_x = left + 150 * line_index
            draw.line((legend_x, top - 24, legend_x + 18, top - 24), fill=color, width=3)
            draw.text((legend_x + 25, top - 24), legend, anchor="lm", font=tick, fill=ink)
            points = [(left + (right - left) * (step - first) / span,
                       bottom - (bottom - top) * value / ymax) for step, value in line]
            if len(points) >= 2:
                draw.line(points, fill=color, width=3)
            if index:
                for x, y in points:
                    draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=color)
    image.save(output)


def run_script(name, *arguments):
    subprocess.run([sys.executable, ROOT / "scripts" / name, *arguments], check=True)


def evaluate(args, step, checkpoint):
    destination = args.output / f"step-{step:06d}"
    report = destination / "replay" / "report.json"
    if not report.is_file():
        # Use a workspace staging directory so an interrupted replay can be retried.
        with TemporaryDirectory(dir=WORK) as temporary:
            stage = Path(temporary)
            manifest = args.baseline
            if checkpoint is not None:
                bundle = stage / "bundle"
                run_script("smolvla_pnp.py", "prepare-inference", "--dataset", args.dataset,
                           "--checkpoint", checkpoint, "--output", bundle)
                manifest = bundle / "manifest.json"
            run_script("smolvla_pnp_eval.py", "replay", "--dataset", args.dataset, "--manifest", manifest,
                       "--stride", str(args.stride), "--device", args.device, "--seed", str(REPLAY_SEED),
                       "--output", stage / "replay")
            destination.mkdir()
            (stage / "replay").rename(destination / "replay")
    result = read_json(report)
    if result["stride"] != args.stride or result["device"] != args.device or result["seed"] != REPLAY_SEED:
        raise ValueError(f"Replay settings changed. Choose a new output directory: {report}")
    return {"step": step, "report": report.relative_to(args.output).as_posix(),
            "manifest": result["manifest"], "overall": result["overall"], "by_color_and_zone": result["by_color_and_zone"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--train-log", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--dataset", type=Path, default=DATASET)
    parser.add_argument("--baseline", type=Path, default=MANIFEST)
    parser.add_argument("--start-step", type=int, default=300)
    parser.add_argument("--total-steps", type=int, required=True)
    parser.add_argument("--stride", type=int, default=10)
    parser.add_argument("--device", choices=("cpu", "mps"), default="mps")
    parser.add_argument("--wait", action="store_true", help="Wait for the active run before replaying")
    args = parser.parse_args()
    additional = args.total_steps - args.start_step
    if additional <= 0 or args.stride <= 0:
        parser.error("Expected a positive stride and a total greater than the start step")
    if args.wait:
        wait_for_training(args.train_log)
    checkpoints = args.run / "checkpoints"
    config = read_json(checkpoints / "last/pretrained_model/train_config.json")
    state = read_json(checkpoints / "last/training_state/training_step.json")
    if state["step"] != additional or config["steps"] != additional:
        raise ValueError(f"Expected a completed {additional}-step training run")
    save_every = config["save_freq"]
    expected = [*range(save_every, additional, save_every), additional]
    models = [checkpoints / f"{step:06d}" / "pretrained_model" for step in expected]
    for model in models:
        if not (model / "model.safetensors").is_file():
            raise FileNotFoundError(model / "model.safetensors")
    args.output.mkdir(parents=True, exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    points = []
    checkpoints_to_replay = [(args.start_step, None), *zip((args.start_step + step for step in expected), models)]
    loss = training_curve(args.train_log, args.start_step, args.total_steps)
    for step, model in checkpoints_to_replay:
        points.append(evaluate(args, step, model))
        write_json(args.output / "curve.json", {
            "start_step": args.start_step, "requested_total_steps": args.total_steps,
            "batch_size": state["batch_size"], "device": args.device, "stride": args.stride,
            "replay_seed": REPLAY_SEED, "training_loss": loss, "checkpoints": points,
        })
        if len(points) > 1:
            render(args.output / "curve.png", [row for row in loss if row["step"] <= step], points)
    print(args.output / "curve.png")


if __name__ == "__main__":
    main()
