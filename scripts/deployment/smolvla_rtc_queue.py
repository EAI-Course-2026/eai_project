"""Simulate playback using LeRobot's RTC ActionQueue and a recorded latency trace."""

import argparse
import json
import math
from pathlib import Path

import torch
from lerobot.inference.factory import RTCInferenceConfig
from lerobot.policies.rtc.action_queue import ActionQueue


def simulate(delays, hz, chunk_steps):
    config = RTCInferenceConfig()
    queue = ActionQueue(config.rtc)
    chunk = torch.zeros((chunk_steps, 6))
    queue.merge(chunk, chunk, 0, snapshot=queue.snapshot(), provenance=0)
    tick = 0
    missing = 0
    min_remaining = chunk_steps
    oldest_age = 0
    for delay in delays:
        while queue.qsize() > config.queue_threshold:
            _, _, capture_tick = queue.get_with_provenance()
            oldest_age = max(oldest_age, tick - capture_tick)
            tick += 1
        requested_at = tick
        snapshot = queue.snapshot()
        delay_ticks = math.ceil(delay * hz)
        for _ in range(delay_ticks):
            item = queue.get_with_provenance()
            if item is None:
                missing += 1
            else:
                oldest_age = max(oldest_age, tick - item[2])
            tick += 1
        min_remaining = min(min_remaining, queue.qsize())
        queue.merge(chunk, chunk, delay_ticks, snapshot=snapshot, provenance=requested_at)
    return {
        "requests": len(delays), "hz": hz, "chunk_steps": chunk_steps,
        "queue_threshold": config.queue_threshold, "execution_horizon": config.rtc.execution_horizon,
        "steady_state_ticks": tick, "starved_ticks": missing, "min_remaining_before_merge": min_remaining,
        "max_simulated_observation_age_s": oldest_age / hz,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, help="Held-out predictions.jsonl with HTTP latency samples")
    parser.add_argument("--hz", type=float, default=15)
    parser.add_argument("--chunk-steps", type=int, default=50)
    args = parser.parse_args()
    delays = [json.loads(line)["http_s"] for line in args.trace.read_text().splitlines()]
    if (not delays or any(not math.isfinite(delay) or delay <= 0 for delay in delays)
            or not math.isfinite(args.hz) or args.hz <= 0 or args.chunk_steps < 1):
        parser.error("Expected positive finite latencies, frequency and chunk length")
    print(json.dumps(simulate(delays, args.hz, args.chunk_steps), indent=2))


if __name__ == "__main__":
    main()
