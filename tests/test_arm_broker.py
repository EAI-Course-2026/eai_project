from pathlib import Path
import sys
import tempfile
import time
import unittest
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eai_robot.runtime.arm_broker import Broker, translate, read, write
from eai_robot.runtime.service import ArmDeskService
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
            self.bus.registers[i]["Present_Load"] = 0
            self.bus.registers[i]["Present_Position"] = p
        self.desk = ArmDeskService(ROOT/"calibration/scs215_so101.json",
                                   backend_factory=lambda *_:self.bus)
        self.addCleanup(self.desk.close)
        self.desk.submit("connect",dict(port="mock",backend="serial",baudrate=1000000))
        self.desk.queue.join()
        self.assertTrue(self.desk.snapshot()["connected"])
        self.b = Broker(self.desk,"fake",self.base)
        self.lease = self.call("acquire", {"holder":"test"})["lease"]

    def send(self, action, args=None, **kw):
        token = uuid.uuid4().hex
        msg = dict(lease=getattr(self, "lease", None), action=action, args=args or {}, sent=time.monotonic(),run=self.b.run)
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

    def test_observers_do_not_renew_controller(self):
        before = self.desk.last_client_seen
        for _ in range(2):
            self.assertTrue(self.call("state")["ok"])
        self.assertEqual(self.desk.last_client_seen, before)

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
        self.lease=None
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
        from eai_robot.control.reset.pair_ready import ENDPOINT_CAPS
        from eai_robot.runtime.arm_broker import endpoint_trim
        cal = self.desk.calibration
        target = {v.id:v.position(.5) for v in cal.values()}
        raw = {i:p-8 for i,p in target.items()}
        raw[3] = target[3] - 15
        sent = target
        for _ in range(15):
            result = endpoint_trim(cal,target,sent,raw)
            self.assertLessEqual(max(abs(sent[i]-result[i]) for i in sent),2)
            self.assertEqual(result[6],target[6])
            sent = result
        self.assertEqual(sent[1],target[1]+ENDPOINT_CAPS[0])
        self.assertEqual(sent[3],target[3]+ENDPOINT_CAPS[2])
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
        message = dict(lease=self.lease, action="jog", args=dict(joint="gripper",delta=5),
                       sent=time.monotonic(), run=self.b.run)
        self.b.handle(token,message)
        self.assertTrue(self.wait(self.base/(token+".out"))["ok"])
        packets = len(self.bus.packets)
        self.b.handle(token,message)
        self.assertIsNone(self.b.active)
        self.assertEqual(len(self.bus.packets),packets)

    def test_transfer_checks_hardware_and_fences_old_client(self):
        self.assertTrue(self.call("enable")["ok"])
        self.assertIn("test", self.call("acquire", {"holder":"second"})["error"])
        self.assertFalse(self.call("takeover", {"holder":"second"})["ok"])
        packets = list(self.bus.packets)
        old = self.lease
        self.lease = self.b.takeover("operator")
        self.assertGreater(self.lease["lease_id"], old["lease_id"])
        for action in ("stop", "heartbeat", "release"):
            self.assertIn("Preempted", self.call(action, lease=old)["error"])
        self.assertFalse(self.call("heartbeat", lease=dict(self.lease, secret="fake"))["ok"])
        self.assertTrue(self.call("heartbeat")["ok"])
        self.assertTrue(self.call("release")["ok"])
        self.assertTrue(self.call("state")["state"]["torque"])
        self.assertEqual(packets, self.bus.packets)

    def test_expire_between_feedback_and_final_packet(self):
        self.assertTrue(self.call("enable")["ok"])
        packets = list(self.bus.packets)
        now = time.monotonic()
        self.b.owner._clock = lambda: now
        def expire(*args):
            nonlocal now
            now += 100
        self.desk.trace = expire
        result = self.call("jog", dict(joint="gripper",delta=5))
        self.assertFalse(result["ok"])
        self.desk.queue.join()
        self.assertEqual(packets, self.bus.packets)
        self.assertTrue(self.call("state")["state"]["torque"])
        self.assertFalse(self.call("heartbeat")["ok"])

    def test_bad_hold_latches_fault(self):
        self.assertTrue(self.call("enable")["ok"])
        self.bus.registers[1]["Goal_Position"] += 10
        with self.assertRaises(RuntimeError):
            self.b.takeover("operator")
        self.assertFalse(self.call("acquire", {"holder":"next"})["ok"])
        self.assertTrue(self.desk.snapshot()["faulted"])
        self.desk.operator_release()
        self.desk.queue.join()
        self.assertFalse(self.desk.snapshot()["torque_on"])

    def test_power_fault_before_enable(self):
        self.bus.registers[2]["Present_Load"] = 500
        self.assertFalse(self.call("enable")["ok"])
        self.assertTrue(self.desk.snapshot()["faulted"])
        self.assertFalse(self.bus.writes)

    def test_primitives_require_enable(self):
        self.b.arm = "arm_02"
        for action, args in (("goto", {"xyz":[0,0,0]}), ("gripper", {"ratio":.3}), ("home", {})):
            self.assertFalse(self.call(action, args)["ok"])
        self.assertFalse(self.bus.packets)
        self.assertFalse(self.bus.writes)

    def test_idle_expiry_preserves_goal(self):
        self.assertTrue(self.call("enable")["ok"])
        before = list(self.bus.packets)
        self.b.owner._clock = lambda: time.monotonic()+100
        self.assertFalse(self.call("heartbeat")["ok"])
        self.desk.queue.join()
        deadline = time.monotonic()+3
        while self.desk.snapshot(observer=True)["motion_state"] != "paused":
            self.assertLess(time.monotonic(), deadline)
            time.sleep(.02)
        self.assertFalse(self.call("acquire", {"holder":"other"})["ok"])
        self.assertEqual(self.bus.packets, before)

    def test_low_voltage_denies_transfer(self):
        self.assertTrue(self.call("enable")["ok"])
        self.bus.registers[2]["Present_Voltage"] = 43
        with self.assertRaises(RuntimeError):
            self.b.takeover("new")
        self.assertFalse(self.desk.snapshot()["faulted"])
        self.bus.registers[2]["Present_Voltage"] = 50
        self.assertEqual(self.b.takeover("new")["holder"], "new")

    def test_sdk_to_worker_with_two_sessions(self):
        from threading import Thread, Event
        from unittest.mock import patch
        from eai_robot import Robot
        from eai_robot.runtime.arm_broker import request, BrokerError
        from eai_robot.runtime.ownership import Preempted

        self.assertTrue(self.call("release")["ok"])
        self.b.arm = "arm_02"
        stop = Event()
        def poll():
            while not stop.wait(.005):
                self.b.tick()
        worker = Thread(target=poll)
        worker.start()
        try:
            with patch("eai_robot.runtime.arm_broker.request",
                       side_effect=lambda *a, **kw: request(*a, directory=self.base, **kw)):
                with Robot.connect() as robot, Robot.connect() as observer:
                    self.assertEqual(robot.acquire("SDK"), 2)
                    with self.assertRaisesRegex(BrokerError, "SDK"):
                        observer.acquire("other")
                    robot.enable()
                    robot.heartbeat()
                    initial = self.bus.packets[-1].copy()
                    robot.gripper(ratio=.3)
                    for i in range(1, 6):
                        self.assertEqual(initial[i], self.bus.packets[-1][i])
                    self.assertTrue(observer.state().joints[0].torque)
                    self.b.takeover("operator")
                    with self.assertRaises(Preempted):
                        robot.gripper("open")
        finally:
            stop.set()
            worker.join()

    def test_takeover_while_worker_prepares_packet(self):
        from threading import Event, Thread
        self.assertTrue(self.call("enable")["ok"])
        packets = list(self.bus.packets)
        entered = Event()
        def block(lease, label, supply):
            if isinstance(label, dict):
                entered.set()
                if not self.desk.pause_event.wait(2):
                    raise TimeoutError("worker never saw cancellation")
        self.desk.trace = block
        pending = self.send("jog", dict(joint="gripper", delta=5))
        self.b.tick()
        self.assertTrue(entered.wait(2))
        result = []
        operator = Thread(target=lambda: result.append(self.b.takeover("operator")), daemon=True)
        operator.start()
        operator.join(3)
        self.assertFalse(operator.is_alive())
        self.assertEqual(result[0]["lease_id"], 2)
        self.assertIn("Preempted", read(pending)["error"])
        self.assertEqual(packets, self.bus.packets)
        self.assertTrue(self.desk.snapshot()["torque_on"])

    def test_error_codes_unlock_and_control_renewal(self):
        from eai_robot.runtime.arm_broker import DEFAULT_LEASE_TTL
        self.assertEqual(DEFAULT_LEASE_TTL, 300)

        # Missing lease gets structured lease_missing code
        missing = self.call("enable", lease=None)
        self.assertFalse(missing["ok"])
        self.assertEqual(missing["code"], "lease_missing")

        # Duplicate acquire gets lease_held code
        held = self.call("acquire", {"holder": "other"})
        self.assertFalse(held["ok"])
        self.assertEqual(held["code"], "lease_held")

        # Motion before enable gets not_enabled code
        before_enable = self.call("jog", dict(joint="gripper", delta=5))
        self.assertFalse(before_enable["ok"])
        self.assertEqual(before_enable["code"], "not_enabled")

        # Control command renews deadline; read-only state does not
        now = 100.0
        self.b.owner._clock = lambda: now
        self.b.owner._ttl = 10.0
        self.assertTrue(self.call("heartbeat")["ok"])
        now = 106.0
        st = self.call("state")
        self.assertTrue(st["ok"])
        self.assertEqual(st["state"]["ownership"]["holder"], "test")
        self.assertAlmostEqual(st["state"]["ownership"]["remaining_s"], 4.0)
        # Issuing enable refreshes lease deadline to now + 10 = 116
        self.assertTrue(self.call("enable")["ok"])
        now = 112.0
        self.assertTrue(self.call("jog", dict(joint="gripper", delta=5))["ok"])

        # Expire -> blocked -> operator unlock -> new acquire succeeds
        now = 200.0
        expired = self.call("heartbeat")
        self.assertFalse(expired["ok"])
        self.assertEqual(expired["code"], "motion_blocked")
        blocked = self.call("acquire", {"holder": "next"})
        self.assertFalse(blocked["ok"])
        self.assertEqual(blocked["code"], "motion_blocked")

        ownership = self.b.unlock()
        self.assertFalse(ownership["blocked"])
        self.assertIsNone(ownership["holder"])
        reacquired = self.call("acquire", {"holder": "next"})
        self.assertTrue(reacquired["ok"])
        self.assertEqual(reacquired["lease"]["holder"], "next")

    def test_home_precision_miss_is_recoverable_not_device_fault(self):
        from unittest.mock import patch
        from eai_robot.control.reset.pair_ready import ReadyPrecisionError

        self.b.arm = "arm_02"
        self.assertTrue(self.call("enable")["ok"])
        with patch("eai_robot.runtime.primitives.ready_anchor", return_value=object()), \
             patch("eai_robot.runtime.primitives.home", side_effect=ReadyPrecisionError("肩转 实测 507，目标 510")):
            res = self.call("home")
        self.assertFalse(res["ok"])
        self.assertEqual(res["code"], "not_reached")
        self.assertFalse(self.desk.snapshot(observer=True)["faulted"])
        self.assertTrue(self.desk.snapshot(observer=True)["torque_on"])
        self.assertTrue(self.call("heartbeat")["ok"])

    def test_cartesian_settled_returns_ok_with_residual(self):
        from eai_robot.runtime.arm_broker import endpoint_trim
        self.desk.endpoint_trim = endpoint_trim
        self.assertTrue(self.call("enable")["ok"])
        # Simulate slight gravity droop (~6 counts on elbow) while settled
        original_sync = self.bus.sync_positions
        def droopy_sync(goals):
            original_sync(goals)
            self.bus.registers[3]["Present_Position"] = goals[3] - 6
        self.bus.sync_positions = droopy_sync
        res = self.call("step", {"axis": "x", "mm": 5})
        self.assertTrue(res["ok"], res)
        self.assertIn(res["state"]["motion"], ("reached", "settled"))
        self.assertIsNotNone(res["state"]["last_endpoint"])
