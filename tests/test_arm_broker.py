from pathlib import Path
import sys
import tempfile
import time
import unittest
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eai_robot.applications.arm_broker import Broker, translate, read, write
from eai_robot.applications.desktop.service import ArmDeskService
from test_arm import FakeArm


class BrokerTests(unittest.TestCase):
    def setUp(self):
        root = ROOT/"local_artifacts/tmp/arm-broker-tests"
        root.mkdir(parents=True,exist_ok=True)
        tmp = tempfile.TemporaryDirectory(dir=root)
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        self.bus = FakeArm()
        for i,p in enumerate((349,81,771,93,812,278),1):
            self.bus.registers[i]["Present_Position"] = p
        self.desk = ArmDeskService(ROOT/"calibration/scs215_so101.json",
                                   backend_factory=lambda *_:self.bus)
        self.addCleanup(self.desk.close)
        self.desk.submit("connect",dict(port="mock",backend="serial",baudrate=1000000))
        self.desk.queue.join()
        self.assertTrue(self.desk.snapshot()["connected"])
        self.b = Broker(self.desk,"fake",True,self.base)

    def send(self, action, args=None, **kw):
        token = uuid.uuid4().hex
        msg = dict(action=action, args=args or {}, sent=time.monotonic(),run=self.b.run)
        write(self.base/(token+".req"),{**msg,**kw})
        return self.base/(token+".out")

    def wait(self,path):
        deadline=time.monotonic()+5
        while not path.exists():
            self.b.tick()
            time.sleep(.01)
            self.assertLess(time.monotonic(),deadline)
        return read(path)

    def call(self,*a,**kw):
        return self.wait(self.send(*a,**kw))

    def test_control(self):
        self.assertFalse(self.call("jog",dict(joint="gripper",delta=5))["ok"])
        self.assertTrue(self.call("enable")["state"]["enabled"])
        self.assertTrue(self.call("jog",dict(joint="gripper",delta=5))["ok"])
        self.assertEqual(self.bus.registers[6]["Present_Position"],283)
        self.assertTrue(self.call("grip",dict(percent=50))["ok"])
        self.assertTrue(self.call("pause")["state"]["torque"])
        self.assertFalse(self.call("stop")["state"]["torque"])
        self.assertEqual([r["Torque_Enable"] for r in self.bus.registers.values()],[0]*6)

    def test_read_only(self):
        self.b.motion=False
        self.assertTrue(self.call("state")["ok"])
        self.assertFalse(self.call("enable")["ok"])
        self.assertEqual(self.bus.writes,[])

    def test_stale(self):
        self.assertFalse(self.call("enable",run="old")["ok"])
        self.assertFalse(self.call("enable",sent=time.monotonic()-3)["ok"])
        self.assertFalse(self.call("enable",sent=time.monotonic()+3)["ok"])
        self.assertEqual(self.bus.writes,[])

    def test_priority(self):
        enable = self.send("enable")
        stop = self.send("stop")
        self.assertTrue(self.wait(stop)["ok"])
        self.assertFalse(self.wait(enable)["ok"])
        self.assertFalse(self.bus.packets)

    def test_no_arbitrary_actions(self):
        for name,args in [("connect",{}),("move",{}),("save_calibration",{}),
                          ("grip",dict(percent=float("nan"))),
                          ("step",dict(axis="x",mm=True)),("jog",dict(joint="gripper",delta=100))]:
            with self.assertRaises(ValueError):
                translate(name,args)

    def test_mismatched_plan(self):
        self.assertTrue(self.call("enable")["ok"])
        result=self.call("execute",dict(preview_id="not_a_plan"))
        self.assertFalse(result["ok"])
        self.assertTrue(result["state"]["torque"])

    def test_endpoint_trim_caps_and_gripper(self):
        from eai_robot.applications.arm_broker import endpoint_trim
        cal = self.desk.calibration
        target = {v.id:v.position(.5) for v in cal.values()}
        raw = {i:p-6 for i,p in target.items()}
        sent = target
        for _ in range(10):
            result = endpoint_trim(cal,target,sent,raw)
            self.assertLessEqual(max(abs(sent[i]-result[i]) for i in sent),2)
            self.assertEqual(result[6],target[6])
            sent = result
        self.assertEqual(sent[1],target[1]+5)
        target[1] = cal["shoulder_pan"].range_max-3
        raw[1] = target[1]-4
        self.assertEqual(endpoint_trim(cal,target,target,raw)[1],target[1])

    def test_joint_and_grip_units(self):
        for joint in ("gripper", "wrist_roll", "shoulder_pan"):
            action, payload = translate("joint", {"joint": joint, "percent": 44})
            self.assertEqual(action, "move")
            self.assertEqual(payload["joints"], [joint])
            self.assertEqual(list(self.desk._targets(**payload).values()),
                             [self.desk.calibration[joint].position(.44)])
        self.assertEqual(translate("grip", {"percent": 44}),
                         translate("joint", {"joint":"gripper", "percent":44}))

    def test_replay_refused(self):
        self.assertTrue(self.call("enable")["ok"])
        token = uuid.uuid4().hex
        message = dict(action="jog", args=dict(joint="gripper",delta=5),
                       sent=time.monotonic(), run=self.b.run)
        self.b.handle(token,message)
        self.assertTrue(self.wait(self.base/(token+".out"))["ok"])
        packets = len(self.bus.packets)
        self.b.handle(token,message)
        self.assertIsNone(self.b.active)
        self.assertEqual(len(self.bus.packets),packets)
