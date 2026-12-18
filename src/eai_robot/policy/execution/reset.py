"""B-only reset skill for an existing device owner. No recording or torque changes."""
import json
import time
from dataclasses import dataclass
from pathlib import Path

from . import pair_ready


def _blocked_progressed(exc):
    if exc.axes is None or exc.start_error is None or exc.end_error is None:
        return False
    starts = list(exc.start_error) if isinstance(exc.start_error, (list, tuple)) else [exc.start_error]
    ends = list(exc.end_error) if isinstance(exc.end_error, (list, tuple)) else [exc.end_error]
    try:
        return bool(exc.axes) and all(
            float(starts[i]) - float(ends[i]) >= pair_ready.PROGRESS_MIN_POINTS for i in exc.axes)
    except (IndexError, TypeError):
        return False


def _precision_retryable(exc):
    if exc.axes is None:
        return True
    return any(i == 5 or pair_ready.ENDPOINT_CAPS[i] > 0 for i in exc.axes)


@dataclass(frozen=True)
class ResetSkill:
    owner: object
    anchor: object
    compensate: bool = False
    deadline_s: float = pair_ready.RESET_TOTAL_DEADLINE

    def reset(self, *, empty, path_clear, read_key, trace: Path):
        """Caller supplies verified scene conditions, cancellation and a fresh trace."""
        if empty is not True or path_clear is not True:
            raise ValueError("回位需要空爪及整条路径净空")
        deadline = time.perf_counter() + self.deadline_s
        with trace.open("x", buffering=1) as stream:
            def emit(**fields):
                stream.write(json.dumps(dict(t=time.monotonic(), attempt=attempt, **fields),
                                        ensure_ascii=False, allow_nan=False) + "\n")

            def log(index, measured, sent, supply=None):
                fields = dict(index=index, raw=measured.tolist(), sent=sent)
                if supply is not None:
                    fields["supply"] = supply
                emit(**fields)

            def note(fields):
                emit(**fields)

            last_failure = None
            for attempt, band in enumerate(pair_ready.RESET_RETRY_BANDS, 1):
                def deadline_error(message="回位总时限到"):
                    context = f"第 {attempt} 次尝试"
                    if last_failure:
                        context += f"，上次失败：{last_failure}"
                    return pair_ready.ResetDeadline(f"{message}（{context}）")

                if time.perf_counter() >= deadline:
                    exceeded = deadline_error()
                    emit(error=str(exceeded))
                    raise exceeded
                emit(retry_band=band)
                try:
                    final = pair_ready.return_home(
                        self.owner, self.anchor, read_key, log, compensate=self.compensate,
                        retry_band=band, deadline=deadline, event=note)
                except pair_ready.ReadyPrecisionError as exc:
                    emit(precision_miss=str(exc), axes=exc.axes)
                    last_failure = f"第 {attempt} 次 {exc}"
                    if attempt == pair_ready.RESET_ATTEMPTS or not _precision_retryable(exc):
                        raise
                    if read_key(pair_ready.RESET_RETRY_GAP) is not None:
                        raise pair_ready.ResetCancelled("已取消重试") from exc
                except pair_ready.ResetIncomplete as exc:
                    fields = dict(incomplete=str(exc))
                    if exc.start_error is not None and exc.end_error is not None:
                        starts = list(exc.start_error) if isinstance(exc.start_error, (list, tuple)) else [exc.start_error]
                        ends = list(exc.end_error) if isinstance(exc.end_error, (list, tuple)) else [exc.end_error]
                        fields.update(axes=exc.axes, start_error=starts, end_error=ends,
                                      delta=[round(float(s)-float(e), 3) for s, e in zip(starts, ends, strict=False)])
                    emit(**fields)
                    last_failure = f"第 {attempt} 次 {exc}"
                    if attempt == pair_ready.RESET_ATTEMPTS or not _blocked_progressed(exc):
                        raise
                    if read_key(pair_ready.RESET_RETRY_GAP) is not None:
                        raise pair_ready.ResetCancelled("已取消重试") from exc
                except pair_ready.ResetDeadline as exc:
                    wrapped = deadline_error(str(exc))
                    emit(error=str(wrapped))
                    raise wrapped from exc
                except Exception as exc:
                    emit(error=str(exc))
                    raise
                else:
                    emit(settled=final.tolist())
                    return final
