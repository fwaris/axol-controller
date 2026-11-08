"""Independent acceptance and continuity of the retained elbows-up task replay."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from app_planner_fixture import plan
from test_raised_ready import sdk_fixture, plan_sdk
from tip_height import check_path, verify_repair, RETARGET_POLICY, check_rows, lows
from native_actions import ARM_SLOTS
from task_trajectory import sample


def raised_start(request):
    """Offline replay from a separately recorded higher start, with the same prediction."""
    request=copy.deepcopy(request)
    source=json.loads((Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/retarget-task-request.json").read_bytes())
    request['start']=source['start']
    state=request['action']['state']
    request['action']['state']=source['start'][:7]+[state[7]]+source['start'][7:]+[state[15]]
    return request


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
        check_path(self.model,route["path"],.575)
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
        check_path(self.model,result["path"],.575)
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
        check_path(self.model,result["path"],.575)

    def test_followup_rejection_accepts_minimum_hand_lift_then_elbow_ik(self):
        path=Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/retarget-followup-request.json"
        request=json.loads(path.read_bytes())
        request=raised_start(request)
        result=plan_sdk(self.model,self.bundle,request)
        repair=result["surface_repair"]
        complete = repair["approach_scale"] is None
        if not complete:
            self.assertGreater(repair["approach_scale"],0.)
            self.assertLess(repair["approach_scale"],1.)
        self.assertEqual(.2,repair["maximum_lift"])
        check_path(self.model,result["path"],.575)
        from preparation_kinematics import transforms
        before=transforms(self.model,np.asarray(request["action"]["actions"])[:1,ARM_SLOTS])
        after=transforms(self.model,np.asarray(repair["rows"])[:1,ARM_SLOTS])
        lift=float(after["right_gripper"][0,2,3]-before["right_gripper"][0,2,3])
        if complete:
            self.assertGreater(lift,.170)
            self.assertLess(lift,.173)
        predictions=np.asarray(request["action"]["actions"])
        predictions[:,[7,15]]=np.clip(predictions[:,[7,15]],0,1)
        changed=copy.deepcopy(result)
        changed["surface_repair"]["policy"]="elbows_up_150mm_v1"
        with self.assertRaisesRegex(ValueError,"Matching explicit"):
            verify_repair(self.model,predictions,changed,.57,action=request["action"])
        # Prefer the original minimum when it already clears the elbow.
        from task_surface_retarget import _minimum_lift
        expected=_minimum_lift(self.model,"right",before["right_gripper"][0],.57)
        if complete:
            self.assertAlmostEqual(expected,lift,delta=.001)

    def test_coordinated_lift_clears_elbow_and_tampered_limits_fail(self):
        request=json.loads((Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/coordinated-retarget-request.json").read_bytes())
        request=raised_start(request)
        result=plan_sdk(self.model,self.bundle,request)
        repair=result["surface_repair"]
        if repair["approach_scale"] is None:
            self.assertGreater(repair["hand_lifts"][0][1],.10)
            self.assertLess(repair["hand_lifts"][0][1],.15)
        else:
            self.assertGreaterEqual(repair["approach_scale"],.015625)
            self.assertLess(repair["approach_scale"],1.)
        # The independent verifier checks the blended Cartesian target, jaw
        # hold/order and bounded lift in both full and partial cases.
        predictions=np.asarray(request["action"]["actions"],dtype=float)
        predictions[:,[7,15]]=np.clip(predictions[:,[7,15]],0,1)
        verify_repair(self.model,predictions,result,.57,action=request["action"])
        check_path(self.model,result["path"],.575)
        predictions=np.asarray(request["action"]["actions"])
        predictions[:,[7,15]]=np.clip(predictions[:,[7,15]],0,1)
        for field,value in (("hand_lifts",[[.201,.1]]*32),("hand_lifts",[[0.,0.]]*32),
                            ("hand_lifts",[[float("nan"),.1]]*32),("policy","cartesian_table_retarget_v2"),("policy","cartesian_table_retarget_v3")):
            changed=copy.deepcopy(result);changed["surface_repair"][field]=value
            with self.subTest(field=field),self.assertRaises(ValueError):
                verify_repair(self.model,predictions,changed,.57,action=request["action"])
        for field in ("hand_lifts","policy"):
            changed=copy.deepcopy(result);changed["surface_repair"].pop(field)
            with self.assertRaises(ValueError):
                verify_repair(self.model,predictions,changed,.57,action=request["action"])


    def test_insufficient_start_reserve_rejects_without_relaxing_live_clearance(self):
        request=json.loads((Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/retarget-followup-request.json").read_bytes())
        check_rows(self.model,[request['start']],.57)
        with self.assertRaisesRegex(ValueError,'5 mm execution reserve'):
            plan_sdk(self.model,self.bundle,request)

    def test_adapter_checks_complete_reserve_not_only_retargeted_endpoints(self):
        from task_surface_retarget import check_task_path
        check_task_path(self.model,self.result['path'],.57,self.request['action'],self.result)
        low=json.loads((Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/retarget-followup-request.json").read_bytes())['start']
        path=copy.deepcopy(self.result['path'])
        path[len(path)//2]=low
        # This intermediate pose passes the live limit but violates task planning reserve.
        check_rows(self.model,[low],.57)
        with self.assertRaisesRegex(ValueError,'execution reserve'):
            check_task_path(self.model,path,.57,self.request['action'],self.result)
        for value in (None,0.,.004,.006):
            changed=copy.deepcopy(self.result)
            changed['surface_repair']['trajectory_reserve']=value
            with self.subTest(value=value),self.assertRaisesRegex(ValueError,'reserve'):
                check_task_path(self.model,self.result['path'],.57,self.request['action'],changed)

    def test_captured_post_stop_drift_still_clears_unchanged_guard_on_new_path(self):
        drift=np.array([-.0019174814,-.0011504889,0.,0.,0.,-.0003814697,-.0007629394,.0011504889,.0007669926,-.0007669926,0.,0.,0.,-.0011444092])
        check_path(self.model,np.asarray(self.result['path'])+drift,.57)
        measured=[-.5689294338,-.8840454221,-.01211357117,2.362014532,.3383960724,.2613815069,-.3665271997,.3814029694,.8556671739,.9186160564,-2.513109446,.2068591118,-.9442228079,.242929101]
        self.assertAlmostEqual(.579229946,dict(lows(self.model,self.model.transforms(measured)))['left_finger_1'],places=8)
        with self.assertRaisesRegex(ValueError,'left_finger_1'):
            check_rows(self.model,[measured],.57)

    def test_independent_reserve_detects_between_sample_dip(self):
        from unittest.mock import patch
        from preparation_kinematics import transforms
        from task_surface_retarget import check_task_path
        q=np.array(self.request['start'])
        frames=transforms(self.model,q[None,:])
        low=float(dict(lows(self.model,frames))['left_finger_1'][0])
        a,b=q.copy(),q.copy()
        a[6],b[6]=-1.,1.
        def dipping(model,rows):
            result={name:np.repeat(frame,len(rows),axis=0) for name,frame in frames.items()}
            result['left_gripper'][:,2,3]+=.583+.004*np.abs(np.asarray(rows)[:,6])-low
            return result
        with patch('preparation_kinematics.transforms',side_effect=dipping):
            check_rows(self.model,[a,b],.575)
            check_path(self.model,[a,b],.57)
            with self.assertRaisesRegex(ValueError,'execution reserve'):
                check_task_path(self.model,[a,b],.57,self.request['action'],self.result)

    def test_near_reserve_approach_and_successor_pass_independent_acceptance(self):
        source=Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/near-reserve-task-request.json"
        request=json.loads(source.read_bytes())
        for _ in range(2):
            result=plan_sdk(self.model,self.bundle,request)
            self.assertGreaterEqual(result["duration"],10.)
            self.assertNotIn("geometry_prefix",result)
            check_path(self.model,result["path"],.575)
            np.testing.assert_allclose(result["velocity16"][-1],0.,atol=1e-10)
            np.testing.assert_allclose(result["acceleration16"][-1],0.,atol=1e-10)
            request["start"]=result["path"][-1]
            request["action"]["state"]=result["path16"][-1]

    def test_live_prediction_fine_approach_and_successor_are_independently_validated(self):
        source=Path(__file__).resolve().parents[2]/"tests/Axol.Motion.Tests/live-clearance-task-request.json"
        request=json.loads(source.read_bytes())
        for index in range(2):
            result=plan_sdk(self.model,self.bundle,request)
            self.assertGreaterEqual(result["duration"],2.)
            if index==0:
                self.assertIn(result["surface_repair"]["approach_scale"],(.03125,.015625))
                predictions=np.asarray(request["action"]["actions"],dtype=float)
                predictions[:,[7,15]]=np.clip(predictions[:,[7,15]],0,1)
                for bad in (0.,.01,1.,True):
                    changed=copy.deepcopy(result)
                    changed["surface_repair"]["approach_scale"]=bad
                    with self.subTest(fraction=bad),self.assertRaisesRegex(ValueError,"approach fraction"):
                        verify_repair(self.model,predictions,changed,.57,action=request["action"])
                old=copy.deepcopy(request["action"]);old["surface_retarget_policy"]="cartesian_table_retarget_v4"
                with self.assertRaisesRegex(ValueError,"Matching explicit"):
                    verify_repair(self.model,predictions,result,.57,action=old)
            check_path(self.model,result["path"],.575)
            np.testing.assert_allclose(result["velocity16"][-1],0.,atol=1e-10)
            np.testing.assert_allclose(result["acceleration16"][-1],0.,atol=1e-10)
            request["start"]=result["path"][-1]
            request["action"]["state"]=result["path16"][-1]
