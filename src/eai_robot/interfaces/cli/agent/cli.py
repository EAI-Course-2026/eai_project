"""Provider-configurable Robot Use Agent CLI backed by the unified Python harness."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from threading import Lock

from eai_robot.harness.model_io.contracts import ProviderError
from eai_robot.harness.robot.capabilities import RobotCapabilities
from eai_robot.harness.robot.configuration import load_provider
from eai_robot.harness.robot.demo import HarnessDemoProvider
from eai_robot.harness.robot.episode import create_harness_session
from eai_robot.harness.robot.harness import tool_definitions
from eai_robot.harness.robot.prompts import EMBODIMENTS
from eai_robot.harness.robot.recorder import EpisodeRecorder
from eai_robot.harness.robot.robot import TOOL_PROFILES
from eai_robot.harness.robot.session import is_stop, run_stdin
from eai_robot.perception.service import PerceptionService


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--text", help="One text turn")
    source.add_argument("--stdin", action="store_true", help="UTF-8, one final transcript per line")
    source.add_argument("--list-tools", action="store_true",
                        help="Print standard OpenAI tool definitions without inference")
    source.add_argument("--demo", action="store_true",
                        help="Offline tabletop perception + dry-run replay; no model, camera or robot")
    parser.add_argument("--provider-config", type=Path,
                        help="User-selected TOML; credentials via environment")
    parser.add_argument("--env-file", type=Path,
                        help="Explicit dotenv file; existing process environment takes precedence")
    parser.add_argument("--strict-tools", action=argparse.BooleanOptionalAction, default=None,
                        help="Explicit server strict mode; local validation always applies")
    parser.add_argument("--max-rounds", type=int, default=8)
    parser.add_argument("--max-calls", type=int, default=16)
    parser.add_argument("--turn-timeout", type=float, default=60.0)
    parser.add_argument("--broker-view", action="append", choices=("top", "wrist"), default=[],
                        help="Allow robo.look/find to read this Camera Broker view. Repeat for both.")
    parser.add_argument("--readonly-broker", action="store_true",
                        help="Connect to live Arm/Camera Brokers in read-only mode (no motion)")
    parser.add_argument("--enable-motion", action="store_true",
                        help="Authorize motion via Arm Broker (acquires a lease on startup)")
    parser.add_argument("--perception-endpoint",
                        help="Optional HTTP perception microservice URL (e.g. http://127.0.0.1:8100)")
    parser.add_argument("--tool-profile", choices=TOOL_PROFILES, default="rua",
                        help="Tool abstraction tier for ablation (minimal, geo, rua; default: rua)")
    parser.add_argument("--embodiment", choices=EMBODIMENTS, default="so101",
                        help="Prompt embodiment card (so101 or libero; default: so101)")
    parser.add_argument("--task-notes", default="",
                        help="Optional objective task prior / acceptance notes")
    parser.add_argument("--record-dir", type=Path,
                        help="Directory to record JSONL episode trace and summary.json")
    args = parser.parse_args(argv)

    if (args.demo or args.list_tools) and args.provider_config:
        parser.error("--demo/--list-tools do not use a provider config")
    if args.env_file and not args.provider_config:
        parser.error("--env-file requires --provider-config")
    if not args.demo and not args.list_tools and not args.provider_config:
        parser.error("--provider-config is required for a real API call")
    if args.enable_motion and args.readonly_broker:
        parser.error("choose either --readonly-broker or --enable-motion")
    if (args.enable_motion or args.readonly_broker or args.broker_view) and args.demo:
        parser.error("--demo is strictly offline and cannot use live brokers")

    output_lock = Lock()

    def output(value):
        with output_lock:
            print(json.dumps(value, ensure_ascii=False, allow_nan=False), flush=True)

    provider = session = robot_client = None
    exit_code = 1
    try:
        if args.list_tools:
            output({"tools": tool_definitions(args.strict_tools), "mode": "dry_run",
                    "hardware_connected": False})
            return 0

        from eai_robot.perception.client import (
            HttpPerceptionClient,
            resolve_perception_endpoint,
            resolve_perception_timeout_s,
        )
        url = resolve_perception_endpoint(args.perception_endpoint)
        if url:
            client = HttpPerceptionClient(url, name="sam3", timeout_s=resolve_perception_timeout_s())
            perception = PerceptionService(backends={"sam3": client}, default_detector="sam3", default_segmenter="sam3")
        else:
            perception = PerceptionService()

        provider = HarnessDemoProvider() if args.demo else load_provider(args.provider_config, args.env_file)
        sources = provider.sources if args.demo else {}

        if args.enable_motion or args.readonly_broker:
            from eai_robot.robot import Robot as SdkRobot
            robot_client = SdkRobot.connect("so101")
            if args.enable_motion:
                robot_client.acquire("agent-harness")
            cams = tuple(args.broker_view) if args.broker_view else ("top", "wrist")
            capabilities = RobotCapabilities(
                mode="broker_motion" if args.enable_motion else "readonly",
                physical_execution=args.enable_motion,
                allow_motion=args.enable_motion,
                cameras=cams,
                evidence="Connected via Arm/Camera Broker" if args.enable_motion else "Read-only Broker observation",
            )
        else:
            if args.broker_view:
                from eai_robot.runtime.camera_broker import Observer
                observer = Observer()
                sources.update({role: observer.source(role) for role in args.broker_view})
            cams = tuple(sorted(sources)) if sources else ()
            capabilities = RobotCapabilities(
                mode="dry_run",
                physical_execution=False,
                allow_motion=False,
                cameras=cams,
                evidence="Offline dry-run rehearsal; no physical motion",
            )

        options = dict(
            max_rounds=args.max_rounds,
            max_calls=args.max_calls,
            timeout_s=args.turn_timeout,
            emit=lambda event: output({"event": event}),
        )
        recorder = None
        if args.record_dir is not None:
            recorder = EpisodeRecorder(
                args.record_dir,
                suite=args.embodiment,
                tool_profile=args.tool_profile,
                model=str(provider.describe().get("model", provider.describe().get("adapter", "unknown"))),
                provider=provider.describe(),
                mode=capabilities.mode,
                task_text=args.text or ("demo" if args.demo else "stdin"),
            )
        session = create_harness_session(
            provider,
            robot=robot_client,
            perception=perception,
            capabilities=capabilities,
            frame_sources=sources,
            strict=args.strict_tools,
            tool_profile=args.tool_profile,
            embodiment=args.embodiment,
            task_notes=args.task_notes,
            recorder=recorder,
            **options,
        )
        output({
            "mode": capabilities.mode,
            "tool_profile": args.tool_profile,
            "embodiment": args.embodiment,
            "provider": provider.describe(),
            "hardware_connected": capabilities.mode != "dry_run",
            "motion_authorized": capabilities.allow_motion,
        })
        if args.stdin:
            return run_stdin(sys.stdin, session, output)
        text = "离线桌面感知与运动演练" if args.demo else args.text
        if is_stop(text):
            output({"status": "cancelled", "stop": asdict(session.cancel())})
            return 0
        result = session.run_turn(text)
        if recorder is not None:
            recorder.finalize(
                status=result.status,
                summary=result.text,
                failure_reason=result.error_code,
            )
        output(asdict(result))
        exit_code = 0 if result.status in {"completed", "cancelled"} else 1
    except ProviderError as exc:
        print(f"Agent provider error: {exc.code}", file=sys.stderr)
        exit_code = 1
    except (OSError, ValueError):
        print("Agent configuration/provider error; check config and credential environment.", file=sys.stderr)
        exit_code = 1
    except KeyboardInterrupt:
        exit_code = 130
    finally:
        if session is not None:
            session.close()
        elif provider is not None:
            provider.close()
        if robot_client is not None:
            robot_client.close()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
