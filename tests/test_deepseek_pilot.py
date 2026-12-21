"""All broker and inference calls are fake."""

from contextlib import nullcontext
import json
import shutil
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from eai_robot.harness.eval import dsh
from eai_robot.harness.eval.deepseek_api import run_api
from eai_robot.harness.eval import video
from eai_robot.interfaces.cli import deepseek_pilot as p
from eai_robot.interfaces.cli.pilot_gate import Gate, parse

from dsh_fake import fake_model, last_results, text, tool_use


class PilotTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(dir="/private/tmp")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.work = self.root / "work"
        self.work.mkdir()
        self.log = lambda *a, **kw: None

    def test_permissions(self):
        for argv in [
            ["goto", "10", "20", "30"],
            ["home"],
            ["find", "blue"],
            ["stop"],
            ["enable"],
            ["raw", "joint", "1", "1"],
        ]:
            with self.assertRaises(ValueError):
                parse("minimal", argv)
        for argv in [
            ["stop"],
            ["find", "blue", "--endpoint", "http://localhost"],
            ["goto", "1", "nan", "2"],
            ["step", "x", "20"],
        ]:
            with self.assertRaises(ValueError):
                parse("rua", argv)
        self.assertEqual(parse("rua", ["goto", "1", "2", "3", "--dry-run"])[0], "goto")
        self.assertEqual(parse("minimal", ["step", "z", "-10"])[1]["mm"], -10)
        # goto --dry-run is a read-only reachability preview: no episode token required.
        seen = []
        preview_gate = Gate(
            self.root, "rua", {"id": "L1"}, time.monotonic() + 60, self.log,
            lambda n, a, **kw: (seen.append((n, a, kw.get("lease"))), {"ok": True, "dry_run": True})[1],
        )
        self.assertTrue(preview_gate.request(["goto", "10", "20", "30", "--dry-run"], None, self.work)["ok"])
        self.assertEqual(len(seen), 1)
        self.assertEqual(seen[0][0], "goto")
        self.assertEqual(seen[0][1]["xyz"], [10.0, 20.0, 30.0])
        self.assertTrue(seen[0][1]["dry_run"])
        self.assertIsNone(seen[0][2])

    def test_rua_goto_accepts_roll_and_grasp_yaw_with_lease(self):
        lease = {"id": "L1"}
        gate = Gate(self.root, "rua", lease, time.monotonic() + 60, self.log,
                    lambda name, args, **kw: {"ok": True, "args": args, "lease": kw["lease"]})
        for flag, key in (("--roll", "roll"), ("--grasp-yaw", "grasp_yaw")):
            with self.subTest(flag=flag):
                argv = ["goto", "10", "20", "30", flag, "15"]
                reply = gate.request(argv, gate.token, self.work)
                self.assertEqual(reply["args"][key], 15)
                self.assertEqual(reply["lease"], lease)
                with self.assertRaises(ValueError):
                    gate.request(argv, None, self.work)
                with self.assertRaises(ValueError):
                    parse("minimal", argv)

    def test_reject_expired_and_foreign_lease(self):
        gate = Gate(
            self.root,
            "minimal",
            {},
            time.monotonic() + 60,
            self.log,
            lambda *a, **kw: self.fail(),
        )
        with self.assertRaises(ValueError):
            gate.request(["step", "x", "1"], "wrong", self.work)
        gate.deadline = 0
        with self.assertRaises(ValueError):
            gate.request(["step", "x", "1"], gate.token, self.work)

    def test_fault_latches(self):
        gate = Gate(
            self.root,
            "rua",
            {},
            time.monotonic() + 60,
            self.log,
            lambda *a, **kw: dict(ok=False, code="device_fault"),
        )
        gate.request(["gripper", "--open"], gate.token, self.work)
        self.assertTrue(gate.closed.is_set())
        with self.assertRaises(ValueError):
            gate.request(["home"], gate.token, self.work)

    def test_timeout_pauses(self):
        gate = Gate(self.root, "minimal", {}, 0, self.log)
        with patch.object(p, "require") as cmd:
            end, _ = p.agent_turn(
                gate, self.work, "test", lambda *a: "late", threading.Event()
            )
            self.assertEqual(end, "timeout")
            cmd.assert_called_once_with("pause", lease={})

    def test_api_usage(self):
        def mock(body, timeout):
            self.assertEqual(body["model"], "deepseek-flash")
            return {
                "model": body["model"],
                "usage": {
                    "prompt_tokens": 3,
                    "completion_tokens": 2,
                    "total_tokens": 5,
                },
                "choices": [
                    {
                        "message": {"role": "assistant", "content": "ok"},
                        "finish_reason": "stop",
                    }
                ],
            }

        samples = []
        text = run_api(
            self.work,
            "test",
            time.monotonic() + 2,
            lambda k, **d: samples.append(d),
            exchange=mock,
        )
        self.assertEqual((text, samples[0]["usage"]["total_tokens"]), ("ok", 5))

    def test_no_missing_as_failure(self):
        for point, profile in p.PLAN[:2]:
            folder = self.root / profile
            folder.mkdir()
            p.save(
                folder / "summary.json",
                dict(position=point, profile=profile, success=None),
            )
        p.report(self.root)
        self.assertEqual(
            json.loads((self.root / "report.json").read_text())["paired"], 0
        )

    def test_six_episodes_and_resume(self):
        jpg = self.root / "frame.jpg"
        cv2.imwrite(str(jpg), np.zeros((120, 160, 3), np.uint8))
        actions = []

        def broker(cmd, args, lease=None, **kw):
            actions.append(cmd)
            state = dict(
                connected=True,
                enabled=True,
                busy=False,
                torque=True,
                motion="reached",
                joints=[dict(status=0, torque=1)] * 6,
                ownership=dict(holder=None, blocked=False, faulted=False, ttl_s=300),
            )
            return dict(
                ok=True,
                arm="arm_02",
                state=state,
                path=str(jpg),
                lease={"secret": "private"},
            )

        prompts = []

        def turn(gate, work, task, run, lost):
            self.assertNotIn("private", task)
            self.assertNotIn("<RUA_LEASE>", task)
            self.assertIn(gate.token, task)
            self.assertEqual("to-world" in task, gate.profile == "rua")
            prompts.append(gate.token)
            gate.log("completion", usage={"total_tokens": 5})
            return "completed", "success"

        def grade(folder, info):
            info.update(grade="s", success=True)
            p.save(folder / "summary.json", info)

        with (
            patch.object(p, "dispatch", broker),
            patch.object(p, "preflight"),
            patch.object(p, "agent_turn", turn),
            patch.object(p, "record_rollout"),
            patch.object(p, "confirm_home"),
            patch.object(
                p,
                "positions",
                return_value=dict.fromkeys(("P01", "P02", "P03"), [1, 1]),
            ),
            patch.object(p, "grade", grade),
            patch.object(p, "place"),
        ):
            p.live(self.root)
            p.live(self.root)
        self.assertEqual(len(set(prompts)), 6)
        self.assertEqual(actions.count("home"), 7)
        self.assertEqual(actions.count("release"), 7)
        report = json.loads((self.root / "report.json").read_text())
        self.assertEqual(report["engine"], "api")
        self.assertEqual(report["paired"], 3)
        self.assertEqual(report["attempts_total"], 6)
        self.assertEqual(report["rates"], {"rua": 1, "minimal": 1})
        self.assertEqual(report["not_scored"], {})
        self.assertTrue(report["usage_complete"])

    def test_real_cli_in_isolated_workspace(self):
        called = []

        def fake(name, args, **options):
            called.append((name, options["lease"]))
            return {"ok": True}

        gate = Gate(
            self.root,
            "minimal",
            {"secret": "host-only"},
            time.monotonic() + 10,
            self.log,
            fake,
        )
        (self.root / "outside").write_text("fixture")
        with p.serve(gate, self.work):
            code, out = p.shell(
                self.work,
                f"""set -e
! cat ../outside 2>/dev/null
./robot state
! ./robot find blue
! ./robot step x 1
RUA_LEASE='{gate.token}' ./robot step x 1
""",
                gate.deadline,
            )
        self.assertEqual(code, 0, out)
        self.assertNotIn("fixture", out)
        self.assertNotIn("host-only", out)
        self.assertEqual(called, [("state", None), ("step", gate.lease)])

    def test_retry_only_selected_position_and_keep_video(self):
        old = self.root / "03-P02-rua-100"
        old.mkdir()
        summary = old / "summary.json"
        p.save(summary, {"engine": "dsh", "position": "P02", "profile": "rua",
                         "ready": True, "grade": "f"})
        info = {"video_status": "pending", "videos": {}}

        def episode(folder, point, profile, engine):
            self.assertEqual((point, profile, engine), ("P02", "rua", "dsh"))
            folder.mkdir()
            return info

        with (
            patch.object(p, "preflight"),
            patch.object(p, "positions", return_value={"P02": [1, 2]}),
            patch.object(p, "control", side_effect=lambda: nullcontext(({}, None))),
            patch.object(p, "state", return_value={"enabled": True}),
            patch.object(p, "home"),
            patch.object(p, "place") as place,
            patch.object(p, "episode", side_effect=episode) as run,
            patch.object(p, "grade"),
            patch.object(p, "report"),
            patch("builtins.input", side_effect=AssertionError("unexpected terminal prompt")),
        ):
            p.live(self.root, "dsh", "rua", retry_position="P02", keep_video=True)
        place.assert_called_once_with("P02", [1, 2])
        run.assert_called_once()
        self.assertEqual(info["video_status"], "kept")
        self.assertEqual(json.loads(summary.read_text())["grade"], "f")

    def test_preexisting_fault_never_acquires(self):
        calls = []

        def fake(cmd, **kwargs):
            calls.append(cmd)
            return {
                "arm": "arm_02",
                "state": {
                    "connected": True,
                    "busy": False,
                    "ownership": {"faulted": True},
                },
            }

        with patch.object(p, "require", fake), self.assertRaises(RuntimeError):
            with p.control():
                self.fail()
        self.assertEqual(calls, ["state"])

    def test_rejected_goto_still_records_final_state_and_confirms_home(self):
        actions = []
        arm_state = dict(
            connected=True, enabled=True, busy=False, torque=True, motion="reached",
            joints=[dict(status=0, torque=1)] * 6,
            ownership=dict(holder=None, blocked=False, faulted=False, ttl_s=300),
        )

        def dispatch(cmd, args, lease=None):
            actions.append(cmd)
            if cmd == "home":
                arm_state.update(motion="reached", error=None)
            return dict(ok=True, arm="arm_02", state=dict(arm_state), lease={})

        def turn(*args):
            arm_state.update(motion="paused", error="unreachable five-axis pose")
            return "completed", "stopped after two unreachable poses"

        folder = self.root / "P01"
        with (
            patch.object(p, "dispatch", dispatch),
            patch.object(p, "agent_turn", turn),
            patch.object(p, "record_rollout"),
            patch.object(p, "snapshot"),
            patch.object(p, "confirm_home") as confirm,
        ):
            info = p.episode(folder, "P01", "rua")
        confirm.assert_called_once()
        self.assertEqual(info["status"], "completed")
        self.assertTrue(info["ready"])
        self.assertIn("home", actions)
        self.assertIn("release", actions)
        events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
        final = next(event["state"] for event in events if event["kind"] == "final_state")
        self.assertEqual(final["error"], "unreachable five-axis pose")

    @unittest.skipUnless(shutil.which("ffmpeg"), "ffmpeg required for video encoding")
    def test_rollout_writes_two_playable_videos_and_reviews_them(self):
        colors = {"top": 32, "wrist": 192}
        frames = {
            role: cv2.imencode(".jpg", np.full((48, 64, 3), color, np.uint8))[1].tobytes()
            for role, color in colors.items()
        }
        samples = dict.fromkeys(colors, 0)
        captured = {role: threading.Event() for role in colors}

        def read(role, **kwargs):
            samples[role] += 1
            if samples[role] >= 3:
                captured[role].set()
            return frames[role], {}

        info = {"status": "completed", "grade": "s"}
        with patch.object(video, "Observer") as observer:
            observer.return_value.read.side_effect = read
            with video.record_rollout(self.root, info):
                for role, ready in captured.items():
                    self.assertTrue(ready.wait(2), role)
        self.assertEqual(info["video_status"], "pending")
        self.assertEqual({p.name for p in self.root.glob("*.mp4")}, {"top.mp4", "wrist.mp4"})
        for role, stream in info["videos"].items():
            self.assertNotIn("error", stream)
            self.assertGreaterEqual(stream["frames"], 2)
            capture = cv2.VideoCapture(str(self.root / stream["file"]))
            try:
                ok, frame = capture.read()
                self.assertTrue(ok, role)
                self.assertAlmostEqual(float(frame.mean()), colors[role], delta=8)
            finally:
                capture.release()

        with patch("builtins.input", return_value="keep"):
            p.review_video(self.root, info)
        self.assertEqual(info["video_status"], "kept")
        self.assertEqual(len(list(self.root.glob("*.mp4"))), 2)
        self.assertTrue((self.root / "summary.json").exists())

    def test_delete_videos_keeps_episode_artifacts(self):
        info = {"video_status": "pending", "videos": {}}
        for role, name in video.VIDEO_NAMES.items():
            (self.root / name).touch()
            info["videos"][role] = {"file": name, "frames": 6}
        (self.root / "events.jsonl").touch()
        (self.root / "final.jpg").touch()
        with patch("builtins.input", return_value="d"):
            p.review_video(self.root, info)
        self.assertEqual(info["video_status"], "deleted")
        self.assertFalse(list(self.root.glob("*.mp4")))
        self.assertEqual({path.name for path in self.root.iterdir()}, {
            "work", "events.jsonl", "final.jpg", "summary.json",
        })

    def test_engine_isolation_and_resume_guard(self):
        for name, engine in [("a", "api"), ("b", "dsh")]:
            folder = self.root / name
            folder.mkdir()
            p.save(
                folder / "summary.json",
                dict(position="P01", profile="minimal", engine=engine, success=True),
            )
        with self.assertRaises(RuntimeError):
            p.report(self.root)
        api_dir = self.root / "api_batch"
        api_dir.mkdir()
        p.batch_engine(api_dir, "api")
        with self.assertRaises(RuntimeError):
            p.batch_engine(api_dir, "dsh")
        self.assertEqual(p.batch_engine(api_dir, "api"), "api")

    def test_usage_aggregation_and_incomplete_flag(self):
        folder = self.root / "ep"
        folder.mkdir()
        with patch.object(dsh, "runtime", return_value={"dsh_version": "test"}):
            info = p.new_info("dsh", 60, position="P01", profile="minimal")
        log, hide = p.recorder(folder, info, "dsh", "test")
        hide("secret-token-xyz")
        log(
            "completion",
            model="deepseek-flash",
            usage={
                "inputTokens": 100,
                "outputTokens": 20,
                "cacheReadTokens": 80,
                "totalTokens": 120,
            },
            elapsed_s=0.5,
        )
        log("completion", model="deepseek-flash", usage=None, elapsed_s=0.2)
        log("note", msg="leaked secret-token-xyz")
        p.finish_turn(info, "completed", "ok secret-token-xyz", "secret-token-xyz", time.monotonic() - 1)
        self.assertEqual(info["tokens"], 120)
        self.assertEqual(info["prompt_tokens"], 100)
        self.assertEqual(info["completion_tokens"], 20)
        self.assertEqual(info["steps"], 2)
        self.assertEqual(info["steps_without_usage"], 1)
        self.assertFalse(info["usage_complete"])
        self.assertNotIn("secret-token-xyz", info["agent_report"])
        self.assertNotIn("secret-token-xyz", (folder / "events.jsonl").read_text())

    def test_heartbeat_renews_past_ttl_and_releases(self):
        beats = []
        renewed_past_ttl = threading.Event()
        released = []

        def fake_require(cmd, args=None, lease=None):
            if cmd == "state":
                return {
                    "ok": True,
                    "arm": "arm_02",
                    "state": dict(
                        connected=True,
                        busy=False,
                        enabled=True,
                        torque=True,
                        joints=[dict(status=0, torque=1)] * 6,
                        ownership=dict(holder=None, blocked=False, faulted=False, ttl_s=0.3),
                    ),
                }
            if cmd == "acquire":
                return {"ok": True, "lease": {"lease_id": "L1"}}
            if cmd == "heartbeat":
                beats.append(lease)
                if len(beats) >= 4:
                    renewed_past_ttl.set()
                return {"ok": True}
            if cmd == "release":
                released.append(lease)
                return {"ok": True}
            raise AssertionError(cmd)

        with patch.object(p, "require", fake_require):
            with p.control() as (lease, lost):
                self.assertTrue(renewed_past_ttl.wait(5), "heartbeat worker did not renew the lease")
                self.assertFalse(lost.is_set())
                self.assertEqual(lease, {"lease_id": "L1"})
        self.assertGreaterEqual(len(beats), 4)
        self.assertTrue(all(beat == lease for beat in beats))
        self.assertEqual(released, [{"lease_id": "L1"}])

    def test_confirm_home_stop_aborts(self):
        with (
            patch("builtins.input", return_value="stop"),
            self.assertRaises(RuntimeError),
        ):
            p.confirm_home(dict(position="P01", profile="minimal", status="timeout"))

    def test_broker_offline_latches_gate_fault(self):
        gate = Gate(
            self.root,
            "minimal",
            {},
            time.monotonic() + 60,
            self.log,
            lambda *a, **kw: dict(ok=False, code="broker_offline", error="offline"),
        )
        reply = gate.request(["state"], None, self.work)
        self.assertFalse(reply["ok"])
        self.assertEqual(gate.fault, "broker_offline")
        self.assertTrue(gate.closed.is_set())

    @unittest.skipUnless(dsh.CLI.is_file(), "optional dsh CLI is not installed")
    def test_dsh_multiturn_images_and_isolation_offline(self):
        if not dsh.nesting_available():
            self.skipTest("nested sandbox-exec unavailable in this environment")
        frames = {}
        for role in ("top", "wrist"):
            img = self.root / f"{role}.jpg"
            arr = np.full((120, 160, 3), 255, np.uint8)
            color = (255, 0, 0) if role == "top" else (0, 0, 255)
            cv2.circle(arr, (80, 60), 30, color, -1)
            cv2.imwrite(str(img), arr)
            frames[role] = img
        seq = {"top": 0, "wrist": 0}
        actions = []

        def broker(cmd, args, **kw):
            actions.append((cmd, kw.get("lease")))
            if cmd == "look":
                role = args["role"]
                seq[role] += 1
                return dict(ok=True, path=str(frames[role]), role=role, run="r1", seq=seq[role], rotation=180)
            return dict(ok=True, state=dict(motion="idle"), cmd=cmd)

        def last_json(body):
            res = last_results(body)
            return json.loads(res[0]["text"].strip().splitlines()[-1])

        def script(body, n):
            if n == 1:
                return [tool_use("bash", command="./robot state", description="state")]
            if n == 2:
                return [tool_use("bash", command="./robot look top", description="look top 1")]
            if n == 3:
                return [tool_use("read_image", file_path=last_json(body)["path"])]
            if n == 4:
                self.assertEqual(last_results(body)[0]["images"], 1)
                return [tool_use("bash", command="./robot look wrist", description="look wrist")]
            if n == 5:
                return [tool_use("read_image", file_path=last_json(body)["path"])]
            if n == 6:
                self.assertEqual(last_results(body)[0]["images"], 1)
                return [tool_use("bash", command="./robot look top", description="look top 2")]
            if n == 7:
                self.assertEqual(last_json(body)["seq"], 2)
                return [tool_use("read_image", file_path=last_json(body)["path"])]
            if n == 8:
                self.assertEqual(last_results(body)[0]["images"], 1)
                return [tool_use("bash", command="./robot find 'blue cube'", description="denied find")]
            if n == 9:
                self.assertIn("command not in profile", last_results(body)[0]["text"])
                return [tool_use("bash", command="RUA_LEASE='wrong' ./robot step x 1", description="wrong lease")]
            if n == 10:
                self.assertIn("invalid episode authorization", last_results(body)[0]["text"])
                return [tool_use("bash", command=f"RUA_LEASE='{gate.token}' ./robot step x 1", description="allowed step")]
            if n == 11:
                self.assertTrue(last_json(body)["ok"])
                return [text("ok")]
            return [text("unexpected")]

        archive = self.root / "archive"
        archive.mkdir()
        info = p.new_info("dsh", 120, position="P01", profile="minimal")
        log, hide = p.recorder(archive, info, "dsh", "test")
        gate = Gate(archive, "minimal", {"id": "L1"}, time.monotonic() + 120, log, broker)
        hide(json.loads(gate.token)["episode"])
        with fake_model(script) as (url, bodies):
            with p.serve(gate, self.work):
                reply = dsh.run_dsh(
                    self.work, "test", gate.deadline, log, stop=gate.closed, upstream=url, key="fake"
                )
        self.assertEqual(reply, "ok")
        self.assertEqual(len(bodies), 11)
        self.assertEqual(info["steps"], 11)
        self.assertEqual(info["tokens"], 11 * 15)
        self.assertEqual(seq, {"top": 2, "wrist": 1})
        self.assertEqual(
            actions,
            [
                ("state", None),
                ("look", None),
                ("look", None),
                ("look", None),
                ("step", {"id": "L1"}),
            ],
        )

    @unittest.skipUnless(dsh.CLI.is_file(), "optional dsh CLI is not installed")
    def test_dsh_stop_kills_process_group(self):
        if not dsh.nesting_available():
            self.skipTest("nested sandbox-exec unavailable in this environment")
        stop = threading.Event()

        def slow_script(body, n):
            stop.set()
            time.sleep(0.5)
            return [text("late")]

        events = []
        started = time.monotonic()
        with fake_model(slow_script) as (url, _):
            with self.assertRaises(TimeoutError):
                dsh.run_dsh(
                    self.work,
                    "test",
                    time.monotonic() + 30,
                    lambda k, **d: events.append(k),
                    stop=stop,
                    upstream=url,
                    key="fake",
                )
        self.assertLess(time.monotonic() - started, 10)

    def test_post_episode_home_failure_preserves_completed_status(self):
        jpg = self.root / "frame.jpg"
        cv2.imwrite(str(jpg), np.zeros((16, 16, 3), np.uint8))

        def broker(cmd, opts=None, lease=None, **kw):
            if cmd == "acquire":
                return dict(ok=True, lease={"id": "L1"})
            if cmd == "home":
                return dict(ok=False, code="not_reached", error="ResetIncomplete: shoulder_lift diff 20")
            return dict(
                ok=True,
                arm="arm_02",
                path=str(jpg),
                state=dict(
                    connected=True,
                    enabled=True,
                    busy=False,
                    torque=True,
                    motion="settled",
                    error=None,
                    joints=[dict(status=0, torque=1)] * 6,
                    ownership=dict(holder=None, blocked=False, faulted=False, ttl_s=300),
                ),
            )

        def turn(gate, work, task, run, lost):
            gate.log("completion", usage={"total_tokens": 12})
            return "completed", "done"

        ep_dir = self.root / "ep1"
        with (
            patch.object(p, "dispatch", broker),
            patch.object(p, "agent_turn", turn),
            patch.object(p, "record_rollout"),
            patch.object(p, "confirm_home"),
        ):
            info = p.episode(ep_dir, "P01", "rua", engine="api")
        self.assertEqual(info["status"], "completed")
        self.assertFalse(info["ready"])
        self.assertIn("ResetIncomplete", info["home_error"])
        self.assertTrue((ep_dir / "final.jpg").is_file())
