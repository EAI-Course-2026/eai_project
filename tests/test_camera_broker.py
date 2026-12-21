"""No device access, provider or active broker required."""
from pathlib import Path
import json
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts")]
from eai_robot.runtime.camera_broker import Observer, Unavailable, atomic, owner, publish, resolve, status
from eai_robot.interfaces.cli.robot_tools import CameraTools


class BrokerTests(unittest.TestCase):
    def setUp(self):
        base = ROOT / "local_artifacts/tmp/broker-tests"
        base.mkdir(parents=True, exist_ok=True)
        tmp = tempfile.TemporaryDirectory(dir=base)
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.reader = Observer(self.root)
        self.heartbeat()
        self.frame()

    def heartbeat(self, run="a", age=0, running=True):
        atomic(self.root/"broker.json", dict(run=run, heartbeat=time.monotonic()-age, running=running,
                                             stats={"top": {"seq": 1}, "wrist": {"seq": 2}}))

    def frame(self, run="a", seq=1, age=0):
        publish(self.root, "top", run, dict(width=640, height=480, rotation=0),
                (b"jpeg", seq, time.monotonic()-age))

    def read(self):
        return self.reader.read("top", timeout=0, request=False)

    def test_duplicate_restart_and_independent_clients(self):
        self.assertEqual(self.read()[0], b"jpeg")
        with self.assertRaises(Unavailable):
            self.read()
        self.assertEqual(Observer(self.root).read("top", request=False)[0], b"jpeg")
        self.heartbeat("b")
        with self.assertRaises(Unavailable):
            self.read()
        self.frame("b")
        self.assertEqual(self.read()[1]["run"], "b")

    def test_reject_stale_and_future(self):
        for age in (1, -2):
            self.frame(age=age)
            with self.assertRaises(Unavailable):
                self.read()

    def test_inconsistent_publication(self):
        (self.root/"top.jpg").write_bytes(b"next")
        with self.assertRaises(Unavailable):
            self.read()

    def test_missing_or_dead(self):
        self.heartbeat(age=5)
        with self.assertRaises(Unavailable):
            self.read()
        self.heartbeat(running=False)
        with self.assertRaises(Unavailable):
            self.read()
        (self.root/"broker.json").unlink()
        with self.assertRaises(Unavailable):
            status(self.root)

    def test_lock(self):
        with owner(self.root):
            with self.assertRaises(Unavailable), owner(self.root):
                pass
        with owner(self.root):
            pass

    def test_camera_identity(self):
        config = {"teleop": {"cameras": {r: dict(device=r, width=640, height=480)
                                         for r in ("top", "wrist")}}}
        devices = [dict(index=0, name="wrist"), dict(index=1, name="top")]
        self.assertEqual(resolve(config, devices)["top"]["index"], 1)
        for bad in (devices[:1], devices+devices):
            with self.assertRaises(Unavailable):
                resolve(config, bad)

    def test_mcp_scoped_views(self):
        server = CameraTools(["top"], self.reader)
        def invoke(method, **params):
            return server.handle({"jsonrpc":"2.0", "id":1, "method":method, "params":params})
        self.assertIn("error", invoke("tools/list"))
        invoke("initialize")
        server.handle({"jsonrpc":"2.0", "method":"notifications/initialized"})
        self.assertEqual(len(invoke("tools/list")["result"]["tools"]), 2)
        self.assertIn("error", invoke("tools/call", name="get_observation", arguments={"camera":"wrist"}))
        self.assertIn("error", invoke("tools/call", name="start_tracking"))
        result = invoke("tools/call", name="camera_status")["result"]
        self.assertEqual(list(json.loads(result["content"][0]["text"])), ["top"])
        self.heartbeat(running=False)
        self.assertTrue(invoke("tools/call", name="get_observation", arguments={"camera":"top"})["result"]["isError"])

    def test_continuous_no_request_file(self):
        atomic(self.root/"broker.json", dict(run="a", running=True, continuous=True,
                                             heartbeat=time.monotonic()))
        with self.assertRaises(Unavailable):
            self.reader.read("top", timeout=0)
        self.assertFalse((self.root/"top.request").exists())

    def test_demand_signals_new_capture(self):
        with self.assertRaises(Unavailable):
            self.reader.read("wrist", timeout=0)
        self.assertTrue((self.root/"wrist.request").exists())

    def test_resolve_keeps_broker_and_recording_rotations_independent(self):
        config = {"teleop": {"cameras": {
            "top": dict(device="top", width=640, height=480, rotation=180),
            "wrist": dict(device="wrist", width=640, height=480, rotation=0),
        }}}
        devices = [dict(index=0, name="top"), dict(index=1, name="wrist")]
        self.assertEqual(resolve(config, devices)["top"]["rotation"], 180)

        config["teleop"]["cameras"]["top"]["rotation"] = 0
        config["camera_broker"] = {"top_rotation": 180}
        views = resolve(config, devices)
        self.assertEqual(views["top"]["rotation"], 180)
        self.assertEqual(views["wrist"]["rotation"], 0)
        self.assertEqual(config["teleop"]["cameras"]["top"]["rotation"], 0)
