"""Benchmark & smoke-test a SAM 3 HTTP perception service on local images and Camera Broker.

Examples:
  # 1. Offline mock self-test (no model weights needed):
  uv run --locked python scripts/diagnostics/check_sam3_service.py --mock

  # 2. Spawn local SAM 3 HF server using the training venv & local cached snapshot:
  uv run --locked python scripts/diagnostics/check_sam3_service.py \\
    --spawn-local \\
    --server-python environments/training/.venv/bin/python \\
    --backend sam3-hf \\
    --checkpoint /path/to/models--facebook--sam3/snapshots/<rev> \\
    --device mps --dtype float16 \\
    --images outputs/so101-mujoco/alignment-samples/*.png \\
    --camera top --camera wrist

  # 3. Test an already-running SAM 3 server (local or AutoDL via SSH port forward):
  uv run --locked python scripts/diagnostics/check_sam3_service.py \\
    --endpoint http://127.0.0.1:8100 \\
    --images outputs/so101-mujoco/alignment-samples/*.png \\
    --camera top --prompt "blue cube" --prompt "white cup"
"""
from __future__ import annotations

import argparse
from datetime import datetime
import glob
import json
import os
from pathlib import Path
import resource
import signal
import subprocess
import sys
import threading
import time
from typing import Any

import cv2
import numpy as np

from eai_robot.perception.client import HttpPerceptionClient
from eai_robot.perception.contracts import PerceptionUnavailable
from eai_robot.perception.service import annotate_detections, decode_observation_rgb

DEFAULT_IMAGE_GLOBS = (
    "outputs/so101-mujoco/alignment-samples/*.png",
    "local_artifacts/tmp/pyrua-sam/frame.png",
)
DEFAULT_PROMPTS = ("blue cube", "cup", "robot arm")


def _rss_mb_of_pid(pid: int) -> float | None:
    try:
        out = subprocess.check_output(["ps", "-o", "rss=", "-p", str(pid)], text=True).strip()
        return round(int(out) / 1024.0, 1) if out else None
    except Exception:
        return None


def _self_memory_mb() -> dict[str, float]:
    ru = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    divisor = (1024 * 1024) if sys.platform == "darwin" else 1024
    out = {"peak_rss_mb": round(float(ru) / divisor, 1)}
    rss = _rss_mb_of_pid(os.getpid())
    if rss is not None:
        out["rss_mb"] = rss
    return out


def _percentile(values: list[float], p: float) -> float | None:
    if not values:
        return None
    arr = np.asarray(values, dtype=float)
    return round(float(np.percentile(arr, p)), 4)


def _expand_images(specs: list[str], max_images: int) -> list[Path]:
    paths: list[Path] = []
    seen: set[Path] = set()
    sources = specs or list(DEFAULT_IMAGE_GLOBS)
    for spec in sources:
        candidate = Path(spec)
        matched: list[Path]
        if candidate.is_dir():
            matched = sorted(
                p for p in candidate.iterdir()
                if p.suffix.lower() in (".png", ".jpg", ".jpeg")
            )
        elif candidate.is_file():
            matched = [candidate]
        else:
            matched = sorted(Path(p) for p in glob.glob(spec))
        for p in matched:
            resolved = p.resolve()
            if resolved not in seen and resolved.is_file():
                seen.add(resolved)
                paths.append(p)
                if len(paths) >= max_images:
                    return paths
    return paths


def _load_rgb(path: Path) -> np.ndarray:
    bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError(f"failed to read image: {path}")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def _spawn_server(args: argparse.Namespace) -> tuple[subprocess.Popen[str], str]:
    repo_root = Path(__file__).resolve().parents[2]
    env = os.environ.copy()
    existing_pp = env.get("PYTHONPATH", "")
    src_dir = str(repo_root / "src")
    env["PYTHONPATH"] = f"{src_dir}:{existing_pp}" if existing_pp else src_dir
    cmd = [
        args.server_python,
        "-m", "eai_robot.perception.server",
        "--host", "127.0.0.1",
        "--port", str(args.port),
        "--backend", args.backend,
        "--device", args.device,
        "--dtype", args.dtype,
        "--threshold", str(args.threshold),
    ]
    if args.checkpoint:
        cmd.extend(["--checkpoint", args.checkpoint])
    if args.allow_download:
        cmd.append("--allow-download")
    if args.empty_cache is True:
        cmd.append("--empty-cache")
    elif args.empty_cache is False:
        cmd.append("--no-empty-cache")
    if args.tracker_points is False:
        cmd.append("--no-tracker-points")
    print(f"[spawn] {' '.join(cmd)}", flush=True)
    proc = subprocess.Popen(
        cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    url = f"http://127.0.0.1:{args.port}"
    deadline = time.monotonic() + args.startup_timeout_s
    client = HttpPerceptionClient(url, name="sam3", timeout_s=2.0)
    last_err = ""
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            output = proc.stdout.read() if proc.stdout else ""
            raise RuntimeError(f"server exited early (code={proc.returncode}):\n{output}")
        try:
            health = client.health()
            if health.get("status") == "ok":
                return proc, url
        except PerceptionUnavailable as exc:
            last_err = str(exc)
        time.sleep(0.5)
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
    raise TimeoutError(f"server did not become healthy within {args.startup_timeout_s}s: {last_err}")


def _run_mock_server() -> tuple[Any, str, threading.Thread]:
    from eai_robot.perception.detection.color_blob import ColorBlobDetector
    from eai_robot.perception.server import make_perception_server

    server = make_perception_server(ColorBlobDetector(), host="127.0.0.1", port=0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, f"http://127.0.0.1:{server.server_port}", thread


def _read_camera_broker(role: str) -> tuple[np.ndarray | None, dict[str, Any]]:
    from eai_robot.runtime import camera_broker

    try:
        jpeg, meta = camera_broker.Observer().read(role, max_age_ms=500, timeout=1.5)
    except Exception as exc:
        return None, {"role": role, "ok": False, "error": str(exc)}
    frame_rgb = decode_observation_rgb(type("Obs", (), {"jpeg": jpeg})())
    info = {
        "role": role,
        "ok": True,
        "seq": meta.get("seq"),
        "run": meta.get("run"),
        "width": meta.get("width"),
        "height": meta.get("height"),
        "rotation": meta.get("rotation"),
        "age_ms": round((time.monotonic() - meta["monotonic"]) * 1000, 1),
    }
    return frame_rgb, info


def _write_jpeg(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--endpoint", help="URL of an already-running perception server")
    mode.add_argument("--spawn-local", action="store_true", help="Spawn local perception server for this run")
    mode.add_argument("--mock", action="store_true", help="Start in-process color-blob HTTP mock server")

    parser.add_argument("--server-python", default=sys.executable,
                        help="Python binary for --spawn-local (e.g. environments/training/.venv/bin/python)")
    parser.add_argument("--backend", default="sam3-hf",
                        help="Backend for --spawn-local (sam3, sam3-hf, sam3-native, color-blob)")
    parser.add_argument("--checkpoint", default=None, help="Local SAM 3 HF snapshot dir or .pt path")
    parser.add_argument("--device", default="auto", choices=("auto", "cpu", "mps", "cuda"))
    parser.add_argument("--dtype", default="auto", choices=("auto", "float32", "float16", "bfloat16"))
    parser.add_argument("--threshold", type=float, default=0.35)
    parser.add_argument("--allow-download", action="store_true")
    parser.add_argument("--empty-cache", action=argparse.BooleanOptionalAction, default=None,
                        help="Pass --empty-cache / --no-empty-cache to spawned server")
    parser.add_argument("--tracker-points", action=argparse.BooleanOptionalAction, default=True,
                        help="Enable tracker decoder for point_px on spawned server")
    parser.add_argument("--port", type=int, default=8100)
    parser.add_argument("--startup-timeout-s", type=float, default=180.0)
    parser.add_argument("--timeout-s", type=float, default=60.0)

    parser.add_argument("--images", nargs="*", default=[], help="Local image files, dirs, or globs")
    parser.add_argument("--max-images", type=int, default=6)
    parser.add_argument("--camera", action="append", choices=("top", "wrist"), default=[],
                        help="Also read live frames from Camera Broker (repeatable)")
    parser.add_argument("--prompt", action="append", default=[], help="Detection prompt (repeatable)")
    parser.add_argument("--skip-segment", action="store_true", help="Skip /v1/segment point/box checks")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output directory for report & overlays")
    args = parser.parse_args(argv)

    prompts = args.prompt or list(DEFAULT_PROMPTS)
    ts = datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir = args.out_dir or Path("outputs/perception") / f"sam3-{ts}"
    out_dir.mkdir(parents=True, exist_ok=True)

    proc: subprocess.Popen[str] | None = None
    mock_server = None
    mock_thread = None
    exit_code = 0
    report: dict[str, Any] = {
        "timestamp": ts,
        "mode": "mock" if args.mock else ("spawn_local" if args.spawn_local else "endpoint"),
        "prompts": prompts,
        "threshold": args.threshold,
        "memory_timeline": [],
        "images": [],
        "cameras": [],
        "segment_checks": [],
        "latency": {},
    }

    try:
        if args.mock:
            mock_server, url, mock_thread = _run_mock_server()
        elif args.spawn_local:
            proc, url = _spawn_server(args)
        else:
            url = args.endpoint.rstrip("/")
        report["endpoint"] = url

        client = HttpPerceptionClient(url, name="sam3", timeout_s=args.timeout_s)
        health_before = client.health()
        report["health_before"] = health_before
        server_pid = health_before.get("pid")
        mem_snap = {
            "stage": "after_load",
            "server": health_before.get("memory"),
            "server_ps_rss_mb": _rss_mb_of_pid(int(server_pid)) if isinstance(server_pid, int) else None,
            "client": _self_memory_mb(),
        }
        report["memory_timeline"].append(mem_snap)
        print(f"[health] backend={health_before.get('backend')} mem={health_before.get('memory')}", flush=True)

        # 1. Local images
        image_paths = _expand_images(args.images, args.max_images)
        detect_rtts: list[float] = []
        first_detect_s: float | None = None
        first_frame: tuple[str, np.ndarray] | None = None
        first_box: tuple[float, float, float, float] | None = None

        for img_path in image_paths:
            rgb = _load_rgb(img_path)
            if first_frame is None:
                first_frame = (img_path.name, rgb)
            img_entry: dict[str, Any] = {
                "path": str(img_path),
                "shape": [int(rgb.shape[0]), int(rgb.shape[1])],
                "results": {},
            }
            for prompt in prompts:
                t0 = time.perf_counter()
                dets = client.detect(rgb, query=prompt, threshold=args.threshold, max_results=5)
                rtt = round(time.perf_counter() - t0, 4)
                if first_detect_s is None:
                    first_detect_s = rtt
                else:
                    detect_rtts.append(rtt)
                if first_box is None and dets:
                    first_box = dets[0].box_px
                img_entry["results"][prompt] = {
                    "rtt_s": rtt,
                    "count": len(dets),
                    "detections": [d.describe() for d in dets],
                }
                if dets:
                    slug = "".join(c if c.isalnum() else "_" for c in prompt).strip("_")
                    overlay = annotate_detections(rgb, dets)
                    ov_path = out_dir / "overlays" / f"{img_path.stem}__{slug}.jpg"
                    _write_jpeg(ov_path, overlay)
                    img_entry["results"][prompt]["overlay"] = str(ov_path)
                print(
                    f"[img] {img_path.name} | {prompt!r} -> n={len(dets)} "
                    f"top={(round(dets[0].score, 3) if dets else None)} rtt={rtt:.3f}s",
                    flush=True,
                )
            report["images"].append(img_entry)

        # 2. Live Camera Broker frames
        for role in args.camera:
            rgb, meta = _read_camera_broker(role)
            if rgb is None:
                print(f"[camera] {role}: unavailable ({meta['error']})", flush=True)
                report["cameras"].append(meta)
                continue
            raw_path = out_dir / "cameras" / f"{role}-seq{meta.get('seq')}.jpg"
            ok, enc = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            if ok:
                _write_jpeg(raw_path, enc.tobytes())
                meta["raw_path"] = str(raw_path)
            if first_frame is None:
                first_frame = (f"camera_{role}", rgb)
            meta["results"] = {}
            for prompt in prompts:
                t0 = time.perf_counter()
                dets = client.detect(rgb, query=prompt, threshold=args.threshold, max_results=5)
                rtt = round(time.perf_counter() - t0, 4)
                if first_detect_s is None:
                    first_detect_s = rtt
                else:
                    detect_rtts.append(rtt)
                meta["results"][prompt] = {
                    "rtt_s": rtt,
                    "count": len(dets),
                    "detections": [d.describe() for d in dets],
                }
                if dets:
                    slug = "".join(c if c.isalnum() else "_" for c in prompt).strip("_")
                    ov_path = out_dir / "overlays" / f"camera_{role}__{slug}.jpg"
                    _write_jpeg(ov_path, annotate_detections(rgb, dets))
                    meta["results"][prompt]["overlay"] = str(ov_path)
                print(
                    f"[camera] {role} seq={meta.get('seq')} | {prompt!r} -> n={len(dets)} rtt={rtt:.3f}s",
                    flush=True,
                )
            report["cameras"].append(meta)

        # 3. /v1/segment checks (text, box, point)
        if not args.skip_segment and first_frame is not None and health_before.get("supports_segment"):
            frame_name, rgb = first_frame
            h, w = rgb.shape[:2]
            seg_cases: list[tuple[str, dict[str, Any]]] = [("text", {"text": prompts[0]})]
            probe_box = first_box or (w * 0.35, h * 0.35, w * 0.3, h * 0.3)
            probe_pt = (probe_box[0] + probe_box[2] * 0.5, probe_box[1] + probe_box[3] * 0.5)
            seg_cases.append(("box_px", {"box_px": probe_box}))
            seg_cases.append(("point_px", {"point_px": probe_pt}))
            for case_name, kw in seg_cases:
                t0 = time.perf_counter()
                try:
                    dets = client.segment(rgb, **kw)
                    rtt = round(time.perf_counter() - t0, 4)
                    entry = {
                        "case": case_name,
                        "frame": frame_name,
                        "ok": True,
                        "rtt_s": rtt,
                        "count": len(dets),
                        "has_mask": bool(dets and dets[0].mask is not None),
                    }
                    if dets:
                        ov_path = out_dir / "overlays" / f"segment_{case_name}.jpg"
                        _write_jpeg(ov_path, annotate_detections(rgb, dets))
                        entry["overlay"] = str(ov_path)
                    print(f"[segment] {case_name} -> n={len(dets)} mask={entry['has_mask']} rtt={rtt:.3f}s", flush=True)
                except Exception as exc:
                    entry = {"case": case_name, "frame": frame_name, "ok": False, "error": str(exc)}
                    print(f"[segment] {case_name} FAILED: {exc}", flush=True)
                report["segment_checks"].append(entry)

        health_after = client.health()
        report["health_after"] = health_after
        report["memory_timeline"].append({
            "stage": "after_benchmark",
            "server": health_after.get("memory"),
            "server_ps_rss_mb": _rss_mb_of_pid(int(server_pid)) if isinstance(server_pid, int) else None,
            "client": _self_memory_mb(),
        })
        report["latency"] = {
            "first_detect_s": first_detect_s,
            "warm_count": len(detect_rtts),
            "warm_p50_s": _percentile(detect_rtts, 50),
            "warm_p95_s": _percentile(detect_rtts, 95),
            "warm_mean_s": round(float(np.mean(detect_rtts)), 4) if detect_rtts else None,
        }
        print(f"[latency] {report['latency']}", flush=True)
        print(f"[memory_after] server={health_after.get('memory')} "
              f"ps_rss={report['memory_timeline'][-1]['server_ps_rss_mb']}MB", flush=True)

        report_path = out_dir / "report.json"
        report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"[report] {report_path}", flush=True)
    except Exception as exc:
        print(f"[error] {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        if mock_server is not None:
            mock_server.shutdown()
            mock_server.server_close()
            if mock_thread is not None:
                mock_thread.join(timeout=2.0)
        if proc is not None and proc.poll() is None:
            proc.send_signal(signal.SIGTERM)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
