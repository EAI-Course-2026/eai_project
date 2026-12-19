from dataclasses import replace
from threading import Event, Thread
from unittest import TestCase
from unittest.mock import Mock

from eai_robot.runtime.ownership import HoldUnconfirmed, MotionOwnership, Preempted


class OwnershipTests(TestCase):
    def setUp(self):
        self.events = []
        self.now = 0
        self.hold = Mock(side_effect=lambda: self.events.append("readback") or True)
        self.owner = MotionOwnership("run", 2, cancel=lambda: self.events.append("cancel"),
                                     confirm_hold=self.hold, clock=lambda: self.now)
        self.old = self.owner.acquire("agent")

    def test_fencing(self):
        with self.assertRaisesRegex(RuntimeError, "agent"):
            self.owner.acquire("policy")
        new = self.owner.takeover("operator")
        self.assertEqual(self.events, ["cancel", "readback"])
        self.assertGreater(new.lease_id, self.old.lease_id)
        for stale in (self.old, replace(new, holder="agent"), replace(new, run="prev"), None):
            with self.assertRaises(Preempted):
                self.owner.send(stale, lambda: self.fail("stale packet"))
            with self.assertRaises(Preempted):
                self.owner.heartbeat(stale)
        self.assertEqual(self.owner.send(new, lambda: 7), 7)

    def test_failed_hold_blocks_acquisition(self):
        self.hold.side_effect = [False, True]
        with self.assertRaises(HoldUnconfirmed):
            self.owner.takeover("operator")
        with self.assertRaises(HoldUnconfirmed):
            self.owner.acquire("policy")
        with self.assertRaises(Preempted):
            self.owner.send(self.old, Mock())
        self.assertEqual(self.owner.takeover("operator").lease_id, 2)

    def test_only_current_heartbeat_renews(self):
        self.now = 1
        self.owner.heartbeat(self.old)
        self.now = 2
        self.assertFalse(self.owner.expire())
        self.owner.send(self.old, lambda: None)
        self.now = 3
        self.assertTrue(self.owner.expire())
        self.assertFalse(self.owner.expire())
        with self.assertRaises(Preempted):
            self.owner.heartbeat(self.old)
        self.assertEqual(self.events, ["cancel"])

    def test_unknown_write_locks_session(self):
        with self.assertRaises(OSError):
            self.owner.send(self.old, Mock(side_effect=OSError()))
        with self.assertRaises(HoldUnconfirmed):
            self.owner.takeover("operator")
        self.hold.assert_not_called()

    def test_release_never_reuses_token(self):
        self.owner.release(self.old)
        new = self.owner.acquire("agent")
        self.assertGreater(new.lease_id, self.old.lease_id)
        with self.assertRaises(Preempted):
            self.owner.release(self.old)

    def test_revocation_serialized_with_packet(self):
        entered, finish = Event(), Event()
        def packet():
            entered.set()
            finish.wait(2)
            self.events.append("packet")
        writer = Thread(target=self.owner.send, args=(self.old, packet))
        writer.start()
        self.assertTrue(entered.wait(2))
        operator = Thread(target=self.owner.takeover, args=("operator",))
        operator.start()
        finish.set()
        writer.join(2)
        operator.join(2)
        self.assertEqual(self.events, ["packet", "cancel", "readback"])

    def test_unlock_clears_blocked_without_granting_and_status_hides_secret(self):
        st = self.owner.status()
        self.assertEqual(st["holder"], "agent")
        self.assertEqual(st["lease_id"], 1)
        self.assertEqual(st["ttl_s"], 2)
        self.assertFalse(st["blocked"])
        self.assertNotIn("secret", st)

        self.now = 3
        self.assertTrue(self.owner.expire())
        with self.assertRaises(HoldUnconfirmed):
            self.owner.acquire("next")
        self.assertTrue(self.owner.status()["blocked"])

        self.owner.unlock()
        st2 = self.owner.status()
        self.assertIsNone(st2["holder"])
        self.assertFalse(st2["blocked"])
        new = self.owner.acquire("next")
        self.assertEqual(new.lease_id, 2)
        self.assertEqual(new.holder, "next")
