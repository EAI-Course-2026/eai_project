"""Exercise the pinned RUA executor against an in-memory task backend."""
import argparse
from io import BytesIO
from pathlib import Path
from threading import Event

from PIL import Image, ImageDraw
from uni_robot_agent import RunRecord
from uni_robot_agent.artifacts.run import write_result_json
from uni_robot_agent.artifacts.store import ArtifactStore
from uni_robot_agent.events import EventBus
from uni_robot_agent.events.subscribers import EventJsonlSubscriber
from uni_robot_agent.execution.replanning import ReplanningToolExecutor
from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.tools.toolkit import (
    ActionOutcome, ImageAttachment, Toolkit, ToolOutput, ToolSpec, bind_tools, schema,
)


class Fixture:
    def __init__(self, fault):
        self.fault = fault
        self.started = Event()
        self.interrupt_requested = Event()
        self.place_calls = 0
        self.snapshot_id = "before"
        self.object_position = "table"

    def capture(self):
        frame = Image.new("RGB", (64, 40), "white")
        draw = ImageDraw.Draw(frame)
        draw.rectangle((40, 10, 59, 30), outline="blue")
        x = 48 if self.object_position == "box" else 8
        draw.rectangle((x, 17, x + 5, 22), fill="red")
        buffer = BytesIO()
        frame.save(buffer, "PNG")
        return ToolOutput(
            extra={"snapshot_id": self.snapshot_id, "object": self.object_position},
            images=[ImageAttachment(buffer.getvalue())],
        )

    def perform(self, operation, snapshot_id):
        if snapshot_id != self.snapshot_id:
            return ToolOutput(success=False, error="stale_observation", extra={"no_execution": True})
        if operation == "transfer":
            self.started.set()
            if self.interrupt_requested.wait(5) is False:
                raise TimeoutError("fixture never received stop")
            known = self.fault == "confirmed"
            self.snapshot_id = "after-stop"
            return ToolOutput(
                success=False,
                error="interrupted_transfer",
                extra={"snapshot_id": snapshot_id, "stop_confirmed": known},
                action=ActionOutcome(False, "some" if known else "unknown", known, not known),
            )
        self.place_calls += 1
        self.object_position = "box"
        self.snapshot_id = "after-place"
        return ToolOutput(action=ActionOutcome(True, "some", True))


def run_case(directory, fault):
    directory.mkdir()
    artifacts = ArtifactStore(directory)
    writer = EventJsonlSubscriber(directory, artifacts=artifacts)
    bus = EventBus()
    bus.subscribe(writer)
    fixture = Fixture(fault)
    toolkit = Toolkit()
    toolkit.set_event_bus(bus)
    toolkit.register_tools(bind_tools(
        [
            ToolSpec("capture", "Replay a simulated observation.", schema({}), readonly=True),
            ToolSpec("perform", "Call the mock task backend.", schema({
                "operation": {"enum": ["transfer", "place"]},
                "snapshot_id": {"type": "string"},
            }, required=("operation", "snapshot_id"))),
        ],
        provider_id="eai_fixture",
        handlers={"capture": fixture.capture, "perform": fixture.perform},
    ))
    executor = ReplanningToolExecutor(
        toolkit,
        {
            "capture": ToolExecutionPolicy(concurrency="exclusive", replan_observation=True),
            "perform": ToolExecutionPolicy(concurrency="exclusive", mutates_world=True),
        },
        require_result_read=False,  # Queue a follow-up to exercise failure cancellation.
        tool_return_mode="immediate",
    )
    try:
        initial = executor.call("capture", {}).output
        assert initial.extra["snapshot_id"] == "before"
        transfer = executor.submit("perform", {"operation": "transfer", "snapshot_id": "before"})
        assert fixture.started.wait(5)
        old_place = executor.submit("perform", {"operation": "place", "snapshot_id": "before"})
        assert old_place.job_id
        assert not executor.cancel_job(transfer.job_id), "queue cancel must not stop active work"
        fixture.interrupt_requested.set()
        failed = executor.job_result(transfer.job_id, timeout=5).output
        assert failed.extra["stop_confirmed"] == (fault == "confirmed")
        cancelled = executor.job_result(old_place.job_id, timeout=5).output
        assert cancelled.extra["execution_status"] == "cancelled_before_dispatch"
        assert cancelled.extra["reason"] == "replan_after_failure"
        assert fixture.place_calls == 0
        blocked = executor.call("perform", {"operation": "place", "snapshot_id": "before"}).output
        assert blocked.extra["reason"] == "replan_required"
        fresh = executor.call("capture", {}).output
        assert fresh.extra["snapshot_id"] == "after-stop"
        if fault == "confirmed":
            assert fresh.extra["replan"]["phase"] == "ready_to_replan"
            stale = executor.call("perform", {"operation": "place", "snapshot_id": "before"}).output
            assert stale.error == "stale_observation"
            result = executor.call("perform", {"operation": "place", "snapshot_id": "after-stop"}).output
            assert result.success and fixture.place_calls == 1
        else:
            assert fresh.extra["replan"]["phase"] == "operator_required"
            result = executor.call("perform", {"operation": "place", "snapshot_id": "after-stop"}).output
            assert result.extra["reason"] == "replan_required" and fixture.place_calls == 0
        final = executor.call("capture", {}).output
        task_success = final.extra["object"] == "box"
        assert task_success == (fault == "confirmed")
    finally:
        fixture.interrupt_requested.set()
        executor.close()
        writer.close()
        artifacts.close()
    write_result_json(directory, {"task_success": task_success, "agent_finished": False, "mode": "fixture"})
    replay = RunRecord.open(directory)
    assert replay.result["task_success"] == task_success
    with_image = [event for event in replay.events() if event.get("images")]
    assert len(with_image) == 3
    assert replay.artifact(with_image[0]["images"][0]["path"]).read_bytes() == initial.images[0].data
    assert replay.artifact(with_image[-1]["images"][0]["path"]).read_bytes() == final.images[0].data
    print(f"{fault}: queue cancelled, stop distinguished, trajectory and RGB replay passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New directory for fixture artifacts")
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    for scenario in ("confirmed", "unknown"):
        run_case(args.output / scenario, scenario)
