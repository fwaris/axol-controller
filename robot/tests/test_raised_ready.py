"""Captured SDK posture, independent upward recovery and live-bound regressions."""
import copy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_model import Model
from app_planner_fixture import plan
from preparation_geometry import asset, DEFAULT_POSE_POLICY
from preparation_kinematics import transforms
from raised_ready import POLICY, PROFILE, entry, heights, validate, check_live, complete
from test_tip_height import binding
from tip_height import check_path

START = np.array([-0.4534989595413208,-0.7498239874839783,0.05844855308532715,2.2895348072052,0.30771708488464355,0.03287768363952637,-0.4012414216995239,0.7020003795623779,0.4530029296875,0.31308579444885254,-2.5292160511016846,0.06956982612609863,-0.2636704444885254,0.1654895544052124])

# Keep the recorded right arm; mirror its start for the symmetric destination.
START = np.r_[-START[7:],START[7:]]

def sdk_fixture(folder):
    source = Path(__file__).resolve().parents[2] / "tests/Axol.Motion.Tests/sdk-0237-motion-profile.json"
    bundle = json.loads(source.read_text())
    data = json.loads(bundle["definition"])
    urdf = Path(folder) / "sdk.urdf"
    urdf.write_bytes(data["urdf"].encode("utf-8"))
    model = Model(urdf)
    data["simulation"] = True
    data["training"] = asset("training_ready_pose.json", model.id)
    bundle["definition"] = json.dumps(data, separators=(",", ":"), sort_keys=True)
    bundle["profile_id"] = hashlib.sha256(bundle["definition"].encode()).hexdigest()
    return model, bundle

def plan_sdk(model, bundle, request):
    with patch("app_motion_model.collision_context", return_value=(model, None, None, model.names)), \
         patch("app_motion_model.model_bundle", return_value=bundle):
        return plan(request, True)

class RaisedReadyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.model, cls.bundle = sdk_fixture(cls.folder.name)
        cls.action = dict(kind=PROFILE, raised_ready_policy=POLICY, operator_direct=True,
                          table_ready_goal_height=.570, **binding(.570),
                          model_id=cls.model.id, default_pose_policy=DEFAULT_POSE_POLICY,
                          preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,
                                                   location="unmodeled_scene"))
        cls.plan = plan_sdk(cls.model,cls.bundle,dict(start=START.tolist(), action=cls.action))
    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def test_exact_route_rises_with_jaws_unchanged_and_full_floor_at_destination(self):
        rows = np.asarray(self.plan["path"])
        validate(self.model,rows,self.action,self.plan)
        measured = heights(self.model,transforms(self.model,rows))
        self.assertGreaterEqual(measured[-1].min(), .588)
        self.assertGreaterEqual(np.diff(measured,axis=0).min(),-1e-7)
        self.assertNotIn("path16",self.plan)
        with self.assertRaisesRegex(ValueError,"Scene height clearance"):
            check_path(self.model,rows,.570)
        check_path(self.model,rows[-1:],.570)

    def test_changed_target_policy_height_and_lowering_are_rejected(self):
        rows = np.asarray(self.plan["path"])
        for changed in (dict(raised_ready_policy="old"),dict(operator_direct=False),
                        dict(table_ready_goal_height=.569),binding(.569)):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                validate(self.model,rows,dict(self.action,**changed),self.plan)
        altered = rows.copy()
        altered[len(rows)//2] = rows[0]-(rows[-1]-rows[0])*.05
        with self.assertRaises(ValueError):
            validate(self.model,altered,self.action,self.plan)
        altered = rows.copy()
        altered[-1,0] += .001
        with self.assertRaisesRegex(ValueError,"target changed"):
            validate(self.model,altered,self.action,self.plan)
        with self.assertRaisesRegex(ValueError,"both grippers"):
            entry(self.model,START,binding(.620))

    def test_live_floor_latches_and_completion_requires_measured_clearance(self):
        plan = copy.deepcopy(self.plan)
        plan["preparation_binding"].update(operator_token="token",arm_generation="g",arm_epoch=3)
        c = SimpleNamespace(operator=SimpleNamespace(token="token",mode="arms"),
                            state=SimpleNamespace(generation="g",epoch=3,measured=START),
                            backend=SimpleNamespace(model=self.model))
        check_live(c,plan,START)
        self.assertFalse(complete(self.model,START,plan))
        c.state.measured = np.asarray(plan["target"])
        check_live(c,plan,plan["target"])
        self.assertTrue(complete(self.model,c.state.measured,plan))
        c.state.measured = START
        with self.assertRaisesRegex(ValueError,"requires 0.5800"):
            check_live(c,plan,START)
        c.state.epoch += 1
        with self.assertRaisesRegex(ValueError,"authority changed"):
            check_live(c,plan,START)


