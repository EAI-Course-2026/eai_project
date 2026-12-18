"""Exercise only synthetic cached images. No camera, serial port, GUI or live broker."""
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/"src"), str(ROOT/"scripts")]
from eai_robot.interfaces.cli.camera_watch import Feeds
from eai_robot.perception.capture import watch


class WatchTests(unittest.TestCase):
    def setUp(self):
        base = ROOT/"local_artifacts/tmp/watch-tests"
        base.mkdir(parents=True, exist_ok=True)
        tmp = tempfile.TemporaryDirectory(dir=base)
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.rgb = np.zeros((64, 96, 3), dtype=np.uint8)
        self.rgb[:32, :, 0] = 255
        self.rgb.setflags(write=False)
        self.camera = SimpleNamespace(latest_frame=self.rgb, latest_timestamp=time.perf_counter(),
                                      new_frame_event=threading.Event(), frame_lock=threading.Lock(),
                                      read_latest=Mock(), async_read=Mock())
        self.camera.new_frame_event.set()
        self.viewer = Feeds("policy", self.path, self.path/"missing")
        self.viewer.angles = {"top_rotation": 180}

    def test_nonblocking_and_no_event_consumption(self):
        with self.camera.frame_lock:
            self.assertIsNone(watch.policy_frame(self.camera, 0))
        jpeg, stamp, angle = watch.policy_frame(self.camera, 0)
        self.assertEqual(stamp, self.camera.latest_timestamp)
        self.assertEqual(angle, 0)
        self.assertTrue(jpeg)
        self.assertTrue(self.camera.new_frame_event.is_set())
        self.camera.read_latest.assert_not_called()
        self.camera.async_read.assert_not_called()
        self.assertEqual(self.rgb[5,5,0], 255)
        self.assertFalse(self.rgb.flags.writeable)

    def test_drop_stale_duplicate_corrupt_and_contended(self):
        slot = watch.Slot(self.path/"policy-test-top.slot")
        self.addCleanup(slot.close)
        jpeg, stamp, angle = watch.policy_frame(self.camera, 0)
        slot.put(jpeg, stamp-2, angle)
        self.assertFalse(self.viewer.poll())
        slot.put(jpeg, stamp, angle)
        with slot.path.open("rb") as other:
            watch.fcntl.flock(other, watch.fcntl.LOCK_SH)
            slot.put(b"bad", stamp+.1, angle)
        image, _, rotation = self.viewer.poll()["top"]
        self.assertEqual(rotation, 180)
        self.assertGreater(image.getpixel((5,60))[0], 240)
        self.assertFalse(self.viewer.poll())
        slot.buffer[watch.HEADER.size] = 0
        self.assertIsNone(watch.latest(slot.path))

    def test_no_viewer_no_publishing_and_slow_reader_drops_frames(self):
        calls = []
        def sample():
            calls.append(time.monotonic())
            return b"test", calls[-1], 0
        stop = watch.start("policy", {"top":sample, "wrist":Mock(side_effect=OSError)}, self.path)
        try:
            time.sleep(.08)
            self.assertFalse(calls)
            self.viewer.poll()
            self.assertFalse((self.path/"watching-broker").exists())
            deadline = time.monotonic()+1.5
            while len(calls)<3 and time.monotonic()<deadline:
                time.sleep(.02)
            self.assertGreaterEqual(len(calls),3)
            slots = list(self.path.glob("*.slot"))
            self.assertEqual(len(slots),1)
            self.assertEqual(slots[0].stat().st_size, watch.SIZE)
        finally:
            stop.set()
        deadline = time.monotonic()+1
        while list(self.path.glob("*.slot")) and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertFalse(list(self.path.glob("*.slot")))

    def test_new_broker_never_requests_agent_images(self):
        viewer = Feeds("broker", self.path, self.path)
        with patch("eai_robot.interfaces.cli.camera_watch.camera_broker.status", return_value={"display_tap":True}):
            self.assertFalse(viewer.poll())
        self.assertFalse(list(self.path.glob("*.request")))
        self.assertFalse((self.path/"watching-policy").exists())

    def test_two_viewers_do_not_consume_frames(self):
        other = Feeds("policy", self.path, self.path/"missing")
        for role in watch.ROLES:
            slot = watch.Slot(self.path/f"policy-test-{role}.slot")
            self.addCleanup(slot.close)
            slot.put(*watch.policy_frame(self.camera, 0))
        for viewer in (self.viewer, other):
            self.assertEqual(set(viewer.poll()), set(watch.ROLES))
