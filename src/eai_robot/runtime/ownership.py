"""One device owner per service generation. Never renew a lease on observation."""
from dataclasses import dataclass
from math import isfinite
from threading import Lock
from secrets import token_hex
from time import monotonic
from typing import Callable, TypeVar

T = TypeVar("T")


class Preempted(RuntimeError):
    """A queued command belongs to a previous or expired motion session."""


class HoldUnconfirmed(RuntimeError):
    """Control cannot transfer until the device owner verifies HOLD."""


@dataclass(frozen=True)
class Lease:
    run: str
    holder: str
    lease_id: int
    secret: str


class MotionOwnership:
    """Serialize revocation with individual packets, never with an entire trajectory.

    Only the local operator handler may call takeover. confirm_hold runs on the
    device owner thread after cancellation and must read back the last safe
    goals and device health. It must never issue a corrective position command.
    """

    def __init__(self, run: str, ttl: float, *, cancel: Callable[[], None],
                 confirm_hold: Callable[[], bool], clock=monotonic):
        if not run or not isfinite(ttl) or ttl <= 0:
            raise ValueError("invalid generation or lease lifetime")
        self._run, self._ttl, self._clock = run, ttl, clock
        self._cancel, self._confirm_hold = cancel, confirm_hold
        self._lock = Lock()
        self._transfer = Lock()
        self._active: Lease | None = None
        self._deadline = 0.
        self._generation = 0
        self._blocked = False
        self._fault = False

    def _grant(self, holder):
        self._generation += 1
        self._active = Lease(self._run, holder, self._generation, token_hex(24))
        self._deadline = self._clock() + self._ttl
        return self._active

    @staticmethod
    def _validate_holder(holder):
        if not isinstance(holder, str) or not holder.strip():
            raise ValueError("missing holder")

    def acquire(self, holder: str) -> Lease:
        self._validate_holder(holder)
        with self._lock:
            self._expire()
            if self._blocked:
                raise HoldUnconfirmed("motion blocked")
            if self._active:
                raise RuntimeError(f"motion held by {self._active.holder}")
            return self._grant(holder)

    def _revoke(self):
        self._active = None
        self._blocked = True
        self._cancel()  # signal only, no blocking I/O

    def _expire(self):
        if self._active and self._clock() >= self._deadline:
            self._revoke()
            return True
        return False

    def suspend(self):
        with self._lock:
            self._revoke()

    def expire(self) -> bool:
        """Watchdog tick. Expiry never authorizes a waiting client."""
        with self._lock:
            return self._expire()

    def _check(self, lease):
        self._expire()
        if (self._active is None or not isinstance(lease, Lease)
                or type(lease.lease_id) is not int or lease != self._active):
            holder = self._active.holder if self._active else "none"
            if lease is None:
                state = "motion blocked" if self._blocked else f"holder={holder}"
                raise Preempted(f"missing motion lease; {state}")
            if self._blocked:
                raise Preempted("motion lease revoked or expired; motion blocked")
            raise Preempted(f"motion lease revoked or expired; holder={holder}")

    def status(self) -> dict:
        with self._lock:
            active = self._active
            remaining = None if not active else round(self._deadline - self._clock(), 1)
            if active and remaining <= 0:
                active = None
                remaining = None
                blocked = True
            else:
                blocked = self._blocked
            return dict(
                holder=active.holder if active else None,
                lease_id=active.lease_id if active else None,
                ttl_s=self._ttl,
                remaining_s=remaining,
                blocked=blocked,
                faulted=self._fault,
            )

    def heartbeat(self, lease: Lease):
        with self._lock:
            self._check(lease)
            self._deadline = self._clock() + self._ttl

    def send(self, lease: Lease, packet: Callable[[], T]) -> T:
        """Last check at the device write boundary. Unknown outcomes lock the session."""
        with self._lock:
            self._check(lease)
            try:
                return packet()
            except BaseException:
                self._fault = True
                self._revoke()
                raise

    def fault(self):
        with self._lock:
            self._fault = True
            self._revoke()

    def check(self, lease):
        with self._lock:
            self._check(lease)

    def _transfer_to(self, holder, previous=None, *, verify_previous=False):
        # The device worker may itself be waiting to enter send().
        with self._transfer:
            with self._lock:
                if verify_previous:
                    self._check(previous)
                self._revoke()
                if self._fault:
                    raise HoldUnconfirmed("device fault")
            confirmed = self._confirm_hold()
            with self._lock:
                if self._fault or confirmed is not True:
                    raise HoldUnconfirmed("hardware HOLD not confirmed")
                self._blocked = False
                if holder is not None:
                    return self._grant(holder)

    def release(self, lease: Lease):
        self._transfer_to(None, lease, verify_previous=True)

    def unlock(self):
        """Operator confirms HOLD and clears blocked state without granting a lease."""
        self._transfer_to(None)

    def takeover(self, holder: str) -> Lease:
        self._validate_holder(holder)
        return self._transfer_to(holder)
