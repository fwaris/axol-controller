"""Independent acceptance and continuity of the retained elbows-up task replay."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from app_planner_fixture import plan
from test_raised_ready import sdk_fixture, plan_sdk
from tip_height import check_path, verify_repair, RETARGET_POLICY
from native_actions import ARM_SLOTS
from task_trajectory import sample


class TaskSurfaceRetargetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder=tempfile.TemporaryDirectory()
        cls.model,cls.bundle=sdk_fixture(cls.folder.name)
        path=Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/retarget-task-request.json"
        cls.request=json.loads(path.read_bytes())
        cls.result=plan_sdk(cls.model,cls.bundle,copy.deepcopy(cls.request))

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def test_retained_rejection_now_has_guarded_progress_and_unchanged_jaws(self):
        route=self.result
        rows=np.asarray(route["path16"])
        check_path(self.model,route["path"],.57)
        self.assertGreater(np.max(np.abs(rows[-1,ARM_SLOTS]-rows[0,ARM_SLOTS])),.008)
        np.testing.assert_allclose(rows[:,[7,15]],1.,atol=1e-10,rtol=0)
        self.assertEqual(RETARGET_POLICY,route["surface_repair"]["policy"])
        self.assertLess(route["surface_repair"]["approach_scale"],1)
        # The prior protocol deliberately retains its smaller correction bound.
        old=copy.deepcopy(self.request)
        old["action"].pop("surface_retarget_policy")
        with self.assertRaisesRegex(ValueError,"30 mm"):
            plan_sdk(self.model,self.bundle,old)

    def test_independent_checker_rejects_changed_bound_jaws_lifts_and_pose(self):
        predictions=np.asarray(self.request["action"]["actions"],dtype=float)
        predictions[:,[7,15]]=np.clip(predictions[:,[7,15]],0,1)
        for field,value in (("maximum_lift",.201),("policy","other"),("approach_lifts",[.201,.1])):
            changed=copy.deepcopy(self.result)
            changed["surface_repair"][field]=value
            with self.subTest(field=field),self.assertRaises(ValueError):
                verify_repair(self.model,predictions,changed,.57,action=self.request["action"])
        for channel in (0,7):
            changed=copy.deepcopy(self.result)
            for row in changed["surface_repair"]["rows"]:
                row[channel]+=.01
            with self.assertRaises(ValueError):
                verify_repair(self.model,predictions,changed,.57,action=self.request["action"])
        with self.assertRaisesRegex(ValueError,"Matching explicit"):
            verify_repair(self.model,predictions,self.result,.57,action={})

    def test_single_chunk_uses_the_same_cartesian_repair_and_stops(self):
        request=copy.deepcopy(self.request)
        request["action"].pop("continuity_version")
        result=plan_sdk(self.model,self.bundle,request)
        self.assertTrue(result["fresh_after_hold"])
        check_path(self.model,result["path"],.57)
        np.testing.assert_allclose(np.asarray(result["path16"])[:,[7,15]],1.,atol=1e-10)

    def test_moving_handoff_preserves_parent_derivatives_and_complete_clearance(self):
        parent=copy.deepcopy(self.result)
        parent["id"]="00000000-0000-0000-0000-000000000041"
        state,_,_=sample(parent,3.)
        q,v,a=sample(parent,5.)
        request=copy.deepcopy(self.request)
        request["start"]=state[ARM_SLOTS].tolist()
        action=request["action"]
        action["state"]=state.tolist()
        action["observation_budget"]["age_seconds"]=1.
        action["splice"]=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=100.,
                              parent_plan_id=parent["id"],handoff_delay=2.,elapsed=2.)
        result=plan_sdk(self.model,self.bundle,request)
        np.testing.assert_allclose(result["path16"][0],q,atol=1e-10)
        np.testing.assert_allclose(result["velocity16"][0],v,atol=1e-10)
        np.testing.assert_allclose(result["acceleration16"][0],a,atol=1e-10)
        check_path(self.model,result["path"],.57)

    def test_followup_rejection_accepts_minimum_hand_lift_then_elbow_ik(self):
        path=Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/retarget-followup-request.json"
        request=json.loads(path.read_bytes())
        result=plan_sdk(self.model,self.bundle,request)
        repair=result["surface_repair"]
        self.assertIsNone(repair["approach_scale"])
        self.assertEqual(.2,repair["maximum_lift"])
        check_path(self.model,result["path"],.57)
        from preparation_kinematics import transforms
        before=transforms(self.model,np.asarray(request["action"]["actions"])[:1,ARM_SLOTS])
        after=transforms(self.model,np.asarray(repair["rows"])[:1,ARM_SLOTS])
        lift=float(after["right_gripper"][0,2,3]-before["right_gripper"][0,2,3])
        self.assertGreater(lift,.165)
        self.assertLess(lift,.168)
        predictions=np.asarray(request["action"]["actions"])
        predictions[:,[7,15]]=np.clip(predictions[:,[7,15]],0,1)
        changed=copy.deepcopy(result)
        changed["surface_repair"]["policy"]="elbows_up_150mm_v1"
        with self.assertRaisesRegex(ValueError,"Matching explicit"):
            verify_repair(self.model,predictions,changed,.57,action=request["action"])
        # A feasible hand target cannot be arbitrarily raised to simplify elbow IK.
        from task_surface_retarget import _minimum_lift
        expected=_minimum_lift(self.model,"right",before["right_gripper"][0],.57)
        self.assertAlmostEqual(expected,lift,delta=.001)