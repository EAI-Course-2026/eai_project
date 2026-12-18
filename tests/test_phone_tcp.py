import unittest
import numpy as np
from scripts.calibration import phone_tcp as m


class Geometry(unittest.TestCase):
    def test_joint_angles_against_fk(self):
        rows = []
        rng = np.random.default_rng(24)
        for i, kind in enumerate(m.KINDS):
            for k in range(9):
                raw = rng.integers(350, 650, size=5)
                q = (raw-500)*.3
                if i==4:
                    raw[1:4] = 500
                    q[1:4] = 0
                T = m.FK.forward_kinematics(q)
                a = np.radians(q[0])
                forward = np.array([np.cos(a),-np.sin(a),0])
                left = np.array([np.sin(a),np.cos(a),0])
                pts = [m.URDFFK(m.URDF,link,m.N[:j]).forward_kinematics(q[:j])[:3,3]
                       for j,link in enumerate(("upper_arm_link","lower_arm_link","wrist_link"),2)]
                if i==0:
                    v = pts[1]-pts[0]
                    angle = np.degrees(np.arctan2(-v[1],v[0]))
                    if v@forward < 0:
                        angle = m.wrap(angle+180)
                elif i==4:
                    angle = np.degrees(np.arctan2(-T[:3,0]@left,-T[2,0]))
                else:
                    v = [pts[1]-pts[0],pts[2]-pts[1],T[:3,2]][i-1]
                    angle = np.degrees(np.arctan2(v[2],v@forward))
                rows.append(dict(kind=kind,raw=dict(zip(m.N,raw.tolist())),value=[angle],validation=k==8))
        mapper,side,report = m.fit_angles(m.load(m.ROOT/"calibration/scs215_so101.json"),
                                        dict(raw_to_urdf_deg={},zero_offset_deg={}),rows)
        for name in m.N:
            self.assertLess(report[name]["validation_deg"]["max_abs"],.02)
            self.assertAlmostEqual(mapper.raw_to_urdf_degrees(name,550,clip=False),15,delta=.02)

    def test_tcp(self):
        p = np.array([8.,-11.,37.])
        poses = []
        for i in range(10):
            T = m.FK.forward_kinematics([0,10,10,i*6,i*20-90])
            T[:3,3] = (np.array([250,0,80])-T[:3,:3]@p)/1000
            poses.append(T)
        result = m.pivot(poses[:8],poses[8:])
        np.testing.assert_allclose(result["offset_mm"],p,atol=1e-8)
        self.assertLess(result["validation_mm"]["rms"],1e-8)
        with self.assertRaises(ValueError):
            m.pivot([poses[0]]*6,[])
        np.testing.assert_allclose(m.orientation(p,p+[10,0,0],p+[0,10,0]),np.eye(3))
        tool = np.eye(4)
        tool[:3,3] = p/1000
        fk = m.ToolFK(tool)
        q = np.array([0.,-20,20,10,0])
        target = fk.forward_kinematics(q)[:3,3]
        result = m.DampedLeastSquaresIK(fk).solve(target,q+3)
        self.assertTrue(result.success)
        self.assertLess(result.position_error_m,.001)


class WristLive(unittest.TestCase):
    def test_retake_undo_resume_and_complete(self):
        from unittest.mock import Mock, patch
        bus = Mock()
        bus.read.return_value = 752
        data = dict(raw={"wrist_flex": 753}, stats={})
        rows = []
        with patch.object(m, "sample", return_value=data), patch.object(m, "save") as save, patch("builtins.print"):
            for keys in (" \n 1\nu -98\n-7.5\nq", " 0\n"*6+"q"):
                stream = iter(keys)
                m.wrist_live(bus, m.DEFAULT, rows, lambda *args: next(stream))
                rows = list(save.call_args.args[1])
        self.assertEqual([r["target_raw"] for r in rows], list(m.WRIST_TARGETS))
        self.assertEqual(rows[0]["value"], [-7.5])
        self.assertEqual(rows[0]["raw"]["wrist_flex"], 753)


class TripleCapture(unittest.TestCase):
    def test_three_numbers(self):
        for line in ("-5 -45 -102", "upper -5 fore -45 tool -102", "−5°，-45，-102"):
            self.assertEqual(m.triple_angles(line), [-5,-45,-102])
        for bad in ("nan 1 2", "30", "0 0 190"):
            with self.assertRaises(ValueError):
                m.triple_angles(bad)

    def test_resume_and_retake(self):
        from contextlib import nullcontext
        from unittest.mock import Mock, patch
        bus = Mock()
        bus.read.return_value = 400
        rows = []
        data = dict(raw=dict.fromkeys(m.N,400), stats={n:dict(spread=0) for n in m.N})
        with patch.object(m,"sample",return_value=data), patch.object(m,"save"), patch("builtins.print"), patch("builtins.input",return_value="-5 -45 -102"):
            for keys in (" rq"," q","  u q"):
                stream = iter(keys)
                with patch("eai_robot.skills.collection.demos.single_keys",side_effect=lambda:nullcontext(lambda timeout:next(stream))):
                    m.triple_live(bus,m.DEFAULT,rows)
        self.assertEqual([r["kind"] for r in rows],["upper","fore","tool"]*3)
        self.assertEqual(rows[-1]["value"],[-102])
