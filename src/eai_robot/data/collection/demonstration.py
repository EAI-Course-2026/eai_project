import time

import numpy as np

from eai_robot.policies.execution.safety import Gate


def record_demonstration(owner, manifest, source, journal, budgets, task, duration_s, *, clock=time.perf_counter, sleep=time.sleep):
    """Runs only on explicit collection; source never owns or touches the hardware."""
    gate = Gate(manifest, budgets, clock=clock)
    gate.arm(owner.feedback())
    started = clock()
    index = 0
    try:
        while clock() - started < duration_s and not source.stop_event.is_set():
            due = started + index / manifest.data["action_hz"]
            if due - started >= duration_s:
                break
            if clock() < due:
                sleep(due - clock())
            if clock() - due >= 1 / manifest.data["action_hz"]:
                raise RuntimeError("Operator recording missed cadence; discard incomplete episode")
            obs = owner.observe(task)
            ticket = gate.request(obs)
            action = source.action(gate.previous)
            gate.accept(ticket, np.asarray(action)[None])
            state = owner.feedback()
            target = gate.next_action(state, **owner.health())
            if target is None:
                raise RuntimeError("Unexpected unscheduled operator action")

            def before_write():
                if source.stop_event.is_set() or not gate.active or clock() >= ticket.expires_at or clock() - started >= duration_s:
                    raise RuntimeError("Operator stop or expired collection action")

            sent = owner.send(target, before_write=before_write)
            feedback = owner.feedback()
            journal.append(obs, requested=target, sent=sent, feedback=feedback, feedback_at=clock())
            index += 1
        return index
    except BaseException as exc:
        gate.stop(str(exc))
        raise
    finally:
        gate.stop("operator collection ended")
