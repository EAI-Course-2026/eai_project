"""Follower-only operator collection: bounded joint jogging with a keyboard input lease."""
import threading
import time


from eai_robot.core.contracts import vector

JOG_KEYS = (("q", "a"), ("w", "s"), ("e", "d"), ("r", "f"), ("t", "g"), ("y", "h"))


class KeyboardJog:
    def __init__(self, *, step, input_lease_s=0.3):
        self.step = step
        self.input_lease_s = input_lease_s
        self.keys = set()
        self.updated_at = 0.0
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.listener = None

    def start(self):
        from pynput import keyboard

        def press(key):
            if key == keyboard.Key.esc:
                self.stop_event.set()
                return False
            char = getattr(key, "char", None)
            if char and char.lower() in {c for pair in JOG_KEYS for c in pair}:
                with self.lock:
                    self.keys.add(char.lower())
                    self.updated_at = time.perf_counter()

        def release(key):
            char = getattr(key, "char", None)
            if char:
                with self.lock:
                    self.keys.discard(char.lower())
                    self.updated_at = time.perf_counter()

        self.listener = keyboard.Listener(on_press=press, on_release=release)
        self.listener.start()

    def action(self, previous):
        with self.lock:
            if time.perf_counter() - self.updated_at > self.input_lease_s:
                self.keys.clear()
            keys = self.keys.copy()
        action = vector(previous).copy()
        for i, (positive, negative) in enumerate(JOG_KEYS):
            action[i] += self.step * ((positive in keys) - (negative in keys))
        # Reject range violations through the gate; never clip labels to hide rejection.
        return action

    def close(self):
        if self.listener:
            self.listener.stop()
            self.listener.join(timeout=1)
