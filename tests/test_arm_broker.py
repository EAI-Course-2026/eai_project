from itertools import cycle
from pathlib import Path
import sys
import tempfile
import time
from math import dist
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
        self.bus.registers[2]["Present_Load"] = 600
        self.assertFalse(self.call("enable")["ok"])
        self.assertTrue(self.desk.snapshot()["faulted"])
        self.assertFalse(self.bus.writes)

    def test_separated_voltage_dips_recover_within_one_motion(self):
        from unittest.mock import patch

        self.b.arm = "arm_02"
        self.assertTrue(self.call("enable")["ok"])
        before = len(self.bus.packets)
        recovery = [(49, 48)] * 3
        samples = iter(
            [(49, 44), *recovery, (49, 43), *recovery,
             (48, 44), *recovery, (45, 48), *recovery]
        )
        packet_counts = []

        def read_supply():
            volts = next(samples, (49, 48))
            packet_counts.append(len(self.bus.packets) - before)
            return {sid: {"load": 0, "voltage": volts[sid - 2]} for sid in (2, 3)}

        with patch.object(self.desk, "_supply", side_effect=read_supply), \
             patch("eai_robot.runtime.execution.power.SUPPLY_PAUSE_BACKOFF", 0):
            result = self.call("gripper", {"ratio": .12})
        self.assertTrue(result["ok"], result)
        self.assertEqual(packet_counts[:16], [0]*4 + [1]*4 + [2]*4 + [3]*4)
        self.assertTrue(self.call("release")["ok"])

    def test_confirmed_undervoltage_pauses_without_revoking_lease(self):
        self.b.arm = "arm_02"
        self.assertTrue(self.call("enable")["ok"])
        before = list(self.bus.packets)
        self.bus.registers[3]["Present_Voltage"] = 43
        result = self.call("gripper", {"ratio": .12})
        self.assertEqual(result["code"], "not_reached")
        self.assertIn("ResetSupplyError", result["error"])
        self.assertEqual(self.bus.packets, before)
        self.assertTrue(result["state"]["torque"])
        self.assertTrue(self.call("heartbeat")["ok"])

    def test_four_separate_overload_pauses_still_lock_motion(self):
        from unittest.mock import patch

        self.b.arm = "arm_02"
        self.assertTrue(self.call("enable")["ok"])
        before = len(self.bus.packets)
        loads = iter([580, 0, 0, 0] * 3 + [580])

        def read_supply():
            return {2: {"load": 0, "voltage": 49},
                    3: {"load": next(loads, 0), "voltage": 48}}

        with patch.object(self.desk, "_supply", side_effect=read_supply), \
             patch("eai_robot.runtime.execution.power.SUPPLY_PAUSE_BACKOFF", 0):
            result = self.call("gripper", {"ratio": .12})
        self.assertEqual(result["code"], "device_fault")
        self.assertIn("overload/overvoltage pause limit exceeded", result["error"])
        self.assertEqual(len(self.bus.packets) - before, 3)
        self.assertTrue(result["state"]["torque"])
        self.assertTrue(result["state"]["ownership"]["blocked"])

    def test_primitives_require_enable(self):
        self.b.arm = "arm_02"
        for action, args in (("goto", {"xyz":[0,0,0]}), ("gripper", {"ratio":.3}), ("home", {})):
            self.assertFalse(self.call(action, args)["ok"])
        self.assertFalse(self.bus.packets)
        self.assertFalse(self.bus.writes)

    def test_gripper_opening_reaches_with_four_count_residual(self):
        self.b.arm = "arm_02"
        self.desk.calibration_path = self.base / "joints.json"
        write(self.desk.calibration_path.with_suffix(".gap.json"), {
            "张开": {"gap_raw": [[12, 364], [28, 400], [30, 404], [40, 428]]},
            "合拢": {"gap_raw": [[16, 371], [32, 409]]},
        })
        jaw = self.bus.registers[6]
        jaw["Present_Position"] = 364
        self.assertTrue(self.call("enable")["ok"])
        hold = self.bus.packets[-1]
        sync = self.bus.sync_positions

        def follow_with_deadband(goals):
            sync(goals)
            jaw["Present_Position"] = goals[6] - 4

        self.bus.sync_positions = follow_with_deadband
        result = self.call("gripper", {"opening_mm": 30})
        self.assertTrue(result["ok"], result)
        state = result["state"]
        self.assertEqual(state["motion"], "reached")
        self.assertEqual(state["joints"][5]["raw"], 400)
        self.assertEqual(state["last_gripper"]["raw"], 400)
        self.assertEqual(state["last_gripper"]["target_raw"], 404)
        self.assertEqual(state["last_gripper"]["opening_mm"], 28)
        self.assertEqual(self.bus.packets[-1], {**hold, 6: 404})
        self.assertTrue(self.call("release")["ok"])

    def test_gripper_closing_can_settle_against_an_object(self):
        self.b.arm = "arm_02"
        jaw = self.bus.registers[6]
        jaw["Present_Position"] = 404
        self.assertTrue(self.call("enable")["ok"])
        sync = self.bus.sync_positions

        def follow_until_contact(goals):
            sync(goals)
            jaw["Present_Position"] = max(378, goals[6])

        self.bus.sync_positions = follow_until_contact
        result = self.call("gripper", {"ratio": .3})
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["state"]["motion"], "settled")
        self.assertEqual(result["state"]["last_gripper"]["raw"], 378)
        self.assertEqual(result["state"]["last_gripper"]["goal_raw"], 372)
        self.assertEqual(jaw["Goal_Position"], 372)
        self.assertTrue(self.call("heartbeat")["ok"])

    def test_gripper_stall_pauses_and_keeps_lease_and_goal(self):
        self.b.arm = "arm_02"
        jaw = self.bus.registers[6]
        jaw["Present_Position"] = 404
        self.assertTrue(self.call("enable")["ok"])
        self.bus.follow = False
        original_timeout = self.desk.arm.timeout
        self.desk.arm.timeout = .35
        for ratio in (.3, .5):
            with self.subTest(ratio=ratio):
                result = self.call("gripper", {"ratio": ratio})
                self.assertFalse(result["ok"], result)
                self.assertEqual(result["code"], "not_reached")
                self.assertEqual(result["state"]["motion"], "paused")
                self.assertTrue(result["state"]["torque"])
                self.assertFalse(self.desk.snapshot(observer=True)["faulted"])
                target = self.desk.calibration["gripper"].position(ratio, self.desk.cartesian.margin)
                self.assertEqual(jaw["Goal_Position"], target)
                self.assertEqual(jaw["Present_Position"], 404)
                self.assertTrue(self.call("heartbeat")["ok"])
        self.bus.follow = True
        self.desk.arm.timeout = original_timeout
        self.assertTrue(self.call("gripper", {"ratio": .55})["ok"])
        self.assertTrue(self.call("release")["ok"])

    def test_gripper_oscillation_near_target_does_not_count_as_settled(self):
        self.b.arm = "arm_02"
        self.assertTrue(self.call("enable")["ok"])
        self.desk.arm.timeout = .35
        target = self.desk.calibration["gripper"].position(.1, self.desk.cartesian.margin)
        read_register = self.bus.read
        offsets = cycle((2, -2))

        def oscillating_read(sid, register):
            raw = read_register(sid, register)
            if sid == 6 and register == "Present_Position" and raw == target:
                return raw + next(offsets)
            return raw

        self.bus.read = oscillating_read
        result = self.call("gripper", {"ratio": .1})
        self.assertFalse(result["ok"], result)
        self.assertEqual(result["code"], "not_reached")
        self.assertTrue(self.call("heartbeat")["ok"])

    def test_gripper_status_alarm_is_a_device_fault_even_at_target(self):
        self.b.arm = "arm_02"
        self.assertTrue(self.call("enable")["ok"])
        sync = self.bus.sync_positions
        target = self.desk.calibration["gripper"].position(.1, self.desk.cartesian.margin)

        def alarm_at_target(goals):
            sync(goals)
            if goals[6] == target:
                self.bus.registers[6]["Status"] = 1

        self.bus.sync_positions = alarm_at_target
        result = self.call("gripper", {"ratio": .1})
        self.assertFalse(result["ok"], result)
        self.assertEqual(result["code"], "device_fault")
        self.assertTrue(result["state"]["torque"])
        self.assertTrue(self.desk.snapshot(observer=True)["faulted"])
        self.assertFalse(self.call("heartbeat")["ok"])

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

    def test_goto_preview_uses_five_axis_ik_and_pause_clears_stale_error(self):
        from eai_robot.runtime.primitives import configure_geometry

        self.b.arm = "arm_02"
        configure_geometry(self.desk)
        if self.desk.tip is None:
            self.desk.tip = [0.0, 0.0, 0.0]
        self.assertTrue(self.call("enable")["ok"])
        before_packets = list(self.bus.packets)

        # Unreachable 5-axis pose must fail preview with code='unreachable' without moving
        bad_preview = self.call(
            "goto_preview",
            {"xyz": [500.0, -500.0, 100.0], "pitch": 90.0, "speed": 10.0},
            lease=None,
        )
        self.assertFalse(bad_preview["ok"])
        self.assertEqual(bad_preview["code"], "unreachable")
        self.assertIn("unreachable five-axis pose", bad_preview["error"])
        self.assertEqual(self.bus.packets, before_packets)
        self.assertFalse(self.desk.snapshot(observer=True)["faulted"])

        # Real goto to the same unreachable pose fails with not_reached and sets state.error
        bad_goto = self.call(
            "goto",
            {"xyz": [500.0, -500.0, 100.0], "pitch": 90.0, "speed": 10.0},
        )
        self.assertFalse(bad_goto["ok"])
        self.assertEqual(bad_goto["code"], "not_reached")

        # Subsequent pause must clear stale non-fault error and succeed (not fail with code='error')
        paused = self.call("pause")
        self.assertTrue(paused["ok"], paused)
        self.assertIsNone(paused["state"]["error"])
        self.assertEqual(paused["state"]["motion"], "paused")
        self.assertTrue(paused["state"]["torque"])

        # Reachable 5-axis preview near current pose succeeds read-only without moving
        from eai_robot.geometry.pose_ik import PoseIK
        cur_q = self.desk.cartesian.angles(self.desk.arm.positions())
        cur_pose = PoseIK(self.desk.cartesian.fk, self.desk.tip, self.desk.table).pose(cur_q)
        ok_preview = self.call(
            "goto_preview",
            {"xyz": cur_pose[:3].tolist(), "pitch": float(cur_pose[3]), "tcp": "fixed_finger_tip", "speed": 10.0},
            lease=None,
        )
        self.assertTrue(ok_preview["ok"], ok_preview)
        self.assertTrue(ok_preview["state"]["preview"]["reachable"])
        self.assertEqual(ok_preview["state"]["preview"]["tcp"], "fixed_finger_tip")
        self.assertEqual(self.bus.packets, before_packets)

        # Default TCP is grasp_center (derived from tip + [0, -11.5, -6.0] mm)
        gc_offset = [self.desk.tip[0], self.desk.tip[1] - 11.5, self.desk.tip[2] - 6.0]
        gc_pose = PoseIK(self.desk.cartesian.fk, gc_offset, self.desk.table).pose(cur_q)
        gc_preview = self.call(
            "goto_preview",
            {"xyz": gc_pose[:3].tolist(), "pitch": float(gc_pose[3]), "speed": 10.0},
            lease=None,
        )
        self.assertTrue(gc_preview["ok"], gc_preview)
        self.assertEqual(gc_preview["state"]["preview"]["tcp"], "grasp_center")
        self.assertEqual(self.bus.packets, before_packets)

    def test_goto_auto_pitch_fallback_and_pitch_hint(self):
        from eai_robot.runtime.primitives import configure_geometry
        from eai_robot.geometry.pose_ik import PoseIK

        self.b.arm = "arm_02"
        configure_geometry(self.desk)
        if self.desk.tip is None:
            self.desk.tip = [0.0, 0.0, 0.0]
        # Start from a realistic mid-travel pose (not the top-limit fixture pose)
        for sid, name in enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"), 1):
            self.bus.registers[sid]["Present_Position"] = self.desk.calibration[name].position(0.5)
        self.assertTrue(self.call("enable")["ok"])

        cur_q = self.desk.cartesian.angles(self.desk.arm.positions())
        cur_pose = PoseIK(self.desk.cartesian.fk, self.desk.tip, self.desk.table).pose(cur_q)

        # Omitting pitch near current pose must succeed via adaptive pitch selection
        near_xyz = [float(cur_pose[0] + 10.0), float(cur_pose[1]), float(cur_pose[2])]
        near_auto = self.call("goto_preview", {"xyz": near_xyz, "speed": 15.0}, lease=None)
        self.assertTrue(near_auto["ok"], near_auto)
        self.assertTrue(near_auto["state"]["preview"]["reachable"])

        # Tabletop target reachable at shallower pitch (45/60/75) but unreachable at 90
        far_xyz = [340.0, 0.0, 120.0]
        explicit_90 = self.call(
            "goto_preview",
            {"xyz": far_xyz, "pitch": 90.0, "speed": 15.0},
            lease=None,
        )
        auto_far = self.call(
            "goto_preview",
            {"xyz": far_xyz, "speed": 15.0},
            lease=None,
        )
        self.assertFalse(explicit_90["ok"])
        self.assertTrue(auto_far["ok"], auto_far)
        self.assertIn("reachable with --pitch", explicit_90["error"])

    def test_gripper_opening_settles_with_eight_count_deadband(self):
        self.b.arm = "arm_02"
        jaw = self.bus.registers[6]
        jaw["Present_Position"] = 364
        self.assertTrue(self.call("enable")["ok"])
        sync = self.bus.sync_positions

        def follow_with_eight_count_deadband(goals):
            sync(goals)
            jaw["Present_Position"] = goals[6] - 8

        self.bus.sync_positions = follow_with_eight_count_deadband
        result = self.call("gripper", {"ratio": 0.6})
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["state"]["motion"], "settled")

    def test_cartesian_twelve_mm_droop_reports_not_reached(self):
        from eai_robot.runtime.arm_broker import endpoint_trim
        self.desk.endpoint_trim = endpoint_trim
        self.desk.arm.timeout = 0.8
        self.assertTrue(self.call("enable")["ok"])
        original_sync = self.bus.sync_positions

        def droopy_sync(goals):
            original_sync(goals)
            # ~10-count droop on shoulder_lift/elbow produces ~11-14 mm Cartesian residual
            self.bus.registers[2]["Present_Position"] = goals[2] - 8
            self.bus.registers[3]["Present_Position"] = goals[3] - 10

        self.bus.sync_positions = droopy_sync
        res = self.call("step", {"axis": "x", "mm": 5})
        self.assertFalse(res["ok"], res)
        self.assertEqual(res["code"], "not_reached")
        self.assertEqual(res["state"]["last_endpoint"]["outcome"], "not_reached")
        endpoint = res["state"]["last_endpoint"]
        self.assertGreater(endpoint["error_mm"], 10.0)
        self.assertAlmostEqual(endpoint["error_mm"], dist(endpoint["target_mm"], endpoint["measured_mm"]))

    def test_goto_reports_grasp_center_in_state_tcp_and_skips_elbow_trim(self):
        import numpy as np
        from eai_robot.runtime.arm_broker import endpoint_trim
        from eai_robot.runtime.primitives import configure_geometry

        self.b.arm = "arm_02"
        self.desk.endpoint_trim = endpoint_trim
        configure_geometry(self.desk)
        if self.desk.tip is None:
            self.desk.tip = [-8.0, 4.4, -0.1]
            self.desk.grasp_center = [-8.0, -7.1, -6.1]
        for sid, name in enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"), 1):
            self.bus.registers[sid]["Present_Position"] = self.desk.calibration[name].position(0.5)
        self.assertTrue(self.call("enable")["ok"])

        # Simulate gravity droop on elbow_flex during goto
        original_sync = self.bus.sync_positions
        def droopy_sync(goals):
            original_sync(goals)
            self.bus.registers[3]["Present_Position"] = goals[3] - 4
        self.bus.sync_positions = droopy_sync

        st0 = self.call("state")["state"]
        target = [st0["tcp"]["xyz_mm"][0] - 10.0, st0["tcp"]["xyz_mm"][1], st0["tcp"]["xyz_mm"][2] - 10.0]
        res = self.call("goto", {"xyz": target, "speed": 15.0})
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["state"]["motion"], "settled")
        le = res["state"]["last_endpoint"]
        # 5-axis goto must NOT run per-joint elbow trims that lift/pitch off a grasp
        self.assertEqual(le["trims"], 0)
        self.assertEqual(le["sent_counts"], le["nominal_counts"])
        # state.tcp must match grasp_center (last_endpoint.measured_mm), not gripper_frame_link
        np.testing.assert_allclose(res["state"]["tcp"]["xyz_mm"], le["measured_mm"], atol=0.5)

    def test_cartesian_step_preserves_relaxed_gripper_pinch_goal(self):
        self.b.arm = "arm_02"
        jaw = self.bus.registers[6]
        jaw["Present_Position"] = 404
        self.assertTrue(self.call("enable")["ok"])
        sync = self.bus.sync_positions

        def follow_until_contact(goals):
            sync(goals)
            jaw["Present_Position"] = max(378, goals[6])

        self.bus.sync_positions = follow_until_contact
        grasp = self.call("gripper", {"ratio": 0.3})
        self.assertTrue(grasp["ok"], grasp)
        self.assertEqual(jaw["Present_Position"], 378)
        self.assertEqual(jaw["Goal_Position"], 372)

        step = self.call("step", {"axis": "z", "mm": 5})
        self.assertTrue(step["ok"], step)
        self.assertEqual(jaw["Goal_Position"], 372)
        self.assertEqual(jaw["Present_Position"], 378)

    def test_grasp_approach_trims_only_pan_and_checks_fresh_xy(self):
        import numpy as np
        from types import SimpleNamespace
        from unittest.mock import patch
        from eai_robot.geometry.cartesian_planner import CartesianPlan, CartesianWaypoint
        from eai_robot.runtime.arm_broker import endpoint_trim

        self.b.arm = "arm_02"
        self.desk.grasp_center = [-8.08, -7.07, -6.10]
        self.desk.endpoint_trim = endpoint_trim
        self.bus.registers[6]["Present_Position"] = 404
        self.assertTrue(self.call("enable")["ok"])
        nominal = self.bus.packets[-1]
        nominal_q = self.desk.cartesian.angles(nominal)
        per_count = self.desk.cartesian.angles({**nominal, 1: nominal[1] + 1})[0] - nominal_q[0]
        target = np.array([0., 0., .01])
        plan = CartesianPlan(target, target, (CartesianWaypoint(target, target, nominal_q, 0.),),
                             True, False, "ok")
        ik = SimpleNamespace(pose=lambda q: np.array([(q[0] - nominal_q[0]) / per_count * 1.5, 0., 10.]))
        sync = self.bus.sync_positions

        def pan_deadband(goals):
            sync(goals)
            self.bus.registers[1]["Present_Position"] -= 5

        self.bus.sync_positions = pan_deadband
        with (
            patch("eai_robot.runtime.primitives.plan_goto", return_value=(plan, 10, ik, None)),
            patch.object(self.desk, "_tcp_pose",
                         side_effect=lambda raw: {"xyz_mm": ik.pose(self.desk.cartesian.angles(raw)).tolist()}),
        ):
            before = len(self.bus.packets)
            result = self.call("goto", {"xyz": [0, 0, 10]})
            self.assertTrue(result["ok"], result)
            self.assertEqual([p[1] - nominal[1] for p in self.bus.packets[before:]], [0, 2, 4])
            for packet in self.bus.packets[before:]:
                self.assertEqual({sid: packet[sid] for sid in range(2, 7)},
                                 {sid: nominal[sid] for sid in range(2, 7)})
            self.bus.registers[1]["Present_Position"] = nominal[1] - 5
            before = len(self.bus.packets)
            refused = self.call("gripper", {"ratio": 0})
            self.assertEqual(refused["code"], "not_reached")
            self.assertIn("XY", refused["error"])
            self.assertEqual(len(self.bus.packets), before)
            self.bus.registers[1]["Present_Position"] = nominal[1] - 1
            self.assertTrue(self.call("gripper", {"ratio": 0})["ok"])

    def test_step_plans_and_reports_at_grasp_center(self):
        import numpy as np
        from eai_robot.runtime.arm_broker import endpoint_trim

        self.desk.endpoint_trim = endpoint_trim
        self.desk.grasp_center = [-8.08, -7.07, -6.10]
        self.assertTrue(self.call("enable")["ok"])
        start = self.call("state")["state"]["tcp"]["xyz_mm"]
        result = self.call("step", {"axis": "x", "mm": 5})
        self.assertTrue(result["ok"], result)
        state = result["state"]
        endpoint = state["last_endpoint"]
        expected = np.array(start) + [5, 0, 0]
        np.testing.assert_allclose(endpoint["target_mm"], expected)
        np.testing.assert_allclose(endpoint["measured_mm"], state["tcp"]["xyz_mm"])
        self.assertLess(np.linalg.norm(expected - state["tcp"]["xyz_mm"]), 3)

    def test_far_reach_cantilever_droop_reports_not_reached(self):
        from eai_robot.runtime.primitives import configure_geometry

        self.b.arm = "arm_02"
        configure_geometry(self.desk)
        if self.desk.tip is None:
            self.desk.tip = [-8.0, 4.4, -0.1]
            self.desk.grasp_center = [-8.0, -7.1, -6.1]
        for sid, name in enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"), 1):
            self.bus.registers[sid]["Present_Position"] = self.desk.calibration[name].position(0.5)
        self.desk.arm.timeout = 0.8
        self.assertTrue(self.call("enable")["ok"])
        original_sync = self.bus.sync_positions

        def cantilever_droop_sync(goals):
            original_sync(goals)
            # ~12-14 count droop at 385 mm reach produces ~40-48 mm Cartesian sag
            self.bus.registers[2]["Present_Position"] = goals[2] - 12
            self.bus.registers[3]["Present_Position"] = goals[3] - 14

        self.bus.sync_positions = cantilever_droop_sync
        st0 = self.call("state")["state"]
        target = [st0["tcp"]["xyz_mm"][0] - 5.0, st0["tcp"]["xyz_mm"][1], st0["tcp"]["xyz_mm"][2] - 5.0]
        res = self.call("goto", {"xyz": target, "pitch": 0.0, "speed": 20.0})
        self.assertFalse(res["ok"], res)
        self.assertEqual(res["code"], "not_reached")
        self.assertEqual(res["state"]["last_endpoint"]["outcome"], "not_reached")
        self.assertGreater(res["state"]["last_endpoint"]["error_mm"], 35.0)
        self.assertLessEqual(res["state"]["last_endpoint"]["error_mm"], 50.0)
