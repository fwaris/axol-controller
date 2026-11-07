"""Lift-first exact-pose retraction, independent collision acceptance and handoff."""
import copy,json,sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_model import Model
from app_planner_fixture import plan
from tip_height import check_rows,check_path
from test_tip_height import binding
from pose_retraction import POLICY,entry,validate,check_live,complete
from preparation_geometry import default_pose_target
from app_motion_bridge import accept_plan,digest
from types import SimpleNamespace
START=[-.1812212467,-.5599966049,-.04509353638,1.912564516,.225266695,-.3112132549,-.4016228914,
       .7802322507,.2305788994,.2106940746,-2.103158951,.001014471054,.2383514643,.07546138763]

class RetractionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=Model()
        cls.action=dict(kind='preparation_default_table',model_id=cls.model.id,request_id='00000000-0000-0000-0000-000000000001',
            carry_policy='forward_fold_v1',default_pose_policy='compact_defaults_v1',pose_retraction_policy=POLICY,
            operator_direct=True,side_limit=1.,rear_limit=.9,**binding(.451),
            preparation_binding=dict(carry_policy='forward_fold_v1',default_pose_policy='compact_defaults_v1',location='unmodeled_scene',
                operator_token='operator',arm_generation='generation',arm_epoch=4,base_generation='base',base_epoch=2,base_frame_epoch=3))
        cls.request=dict(start=START,action=cls.action)
        cls.result=plan(cls.request,True)

    def test_reported_start_has_a_complete_exact_table_ready_route(self):
        result=self.result;path=np.asarray(result['path']);n=result['pose_retraction']['prefix_samples']
        validate(self.model,path,self.action,result)
        self.assertLess(result['duration'],120.)
        self.assertEqual([False,True],entry(self.model,START,self.action)[1].tolist())
        np.testing.assert_array_equal(path[0],START)
        np.testing.assert_allclose(path[-1],default_pose_target('preparation_default_table'),atol=1e-10,rtol=0)
        np.testing.assert_array_equal(path[:n,:7],np.broadcast_to(START[:7],path[:n,:7].shape))
        check_path(self.model,path[n-1:],.451)
        self.assertTrue(complete(self.model,path[n-1],result))
        self.assertEqual((n-1)/120.,result['preparation_preview']['stages'][0])
        self.assertNotIn('path16',result)

    def test_ordinary_guard_and_old_margin_recovery_still_reject_the_start(self):
        from surface_recovery import entry as old_entry,POLICY as old_policy
        with self.assertRaises(ValueError):check_rows(self.model,[START],.451)
        with self.assertRaises(ValueError):old_entry(self.model,START,dict(self.action,surface_recovery_policy=old_policy))
        with self.assertRaises(ValueError):entry(self.model,START,dict(self.action,minimum_tip_height=.454))

    def test_missing_or_changed_prefix_and_destination_cannot_bypass_the_guard(self):
        path=np.asarray(self.result['path'])
        for changed in ('policy','count','phase','destination','preview'):
            result=copy.deepcopy(self.result);action=dict(self.action)
            if changed=='policy':action['pose_retraction_policy']='old'
            if changed=='count':result['pose_retraction']['prefix_samples']=len(path)
            if changed=='phase':result['preparation_preview']['stages'][0]+=.001
            if changed=='destination':action['kind']='task_policy'
            if changed=='preview':result['preparation_preview']['pose_retraction']={}
            with self.subTest(changed=changed),self.assertRaises(ValueError):validate(self.model,path,action,result)

    def test_missing_capability_cannot_silently_fall_back_or_approve_motion(self):
        with self.assertRaises(ValueError):entry(self.model,START,dict(self.action,pose_retraction_policy=None))
        with self.assertRaises(ValueError):plan(dict(start=START,action=dict(self.action,pose_retraction_policy='old')),True)

    def controller(self,q):
        return SimpleNamespace(operator=SimpleNamespace(token='operator',mode='arms'),state=SimpleNamespace(generation='generation',epoch=4,measured=q),backend=SimpleNamespace(model=self.model))

    def test_live_escape_latches_strict_floor_and_does_not_grant_early_completion(self):
        result=copy.deepcopy(self.result);n=result['pose_retraction']['prefix_samples'];goal=result['path'][n-1]
        c=self.controller(START);check_live(c,result,START)
        self.assertFalse(complete(self.model,START,result))
        c.state.measured=goal;check_live(c,result,goal)
        self.assertTrue(result['_recovery_strict'])
        c.state.measured=START
        with self.assertRaises(ValueError):check_live(c,result,goal)
        c=self.controller(goal);c.operator.token='changed'
        with self.assertRaises(ValueError):check_live(c,result,goal)

    def test_independent_sdk_acceptance_keeps_exact_endpoint_and_contact_guard(self):
        for changed in ('target','contact'):
            result=copy.deepcopy(self.result)
            if changed=='target':result['path'][-1][0]+=.000001;result['target'][0]+=.000001
            else:result['rest_contact_threshold']=0.
            text=json.dumps(self.request,separators=(',',':'))
            result['digest']=digest(text,result['collision_profile'],result)
            with self.assertRaises(ValueError):accept_plan(self.model,None,self.request,text,result['collision_profile'],result,dict(default_contact_threshold=6.))


    def test_latest_lower_start_reports_numeric_block_without_loosening_entry(self):
        measured=[-0.1804671288, -0.5560619235, -0.04450583458, 1.909564734, 0.2281146049, -0.3070169687, -0.3959008455, 0.7785913944, 0.230034411, 0.2111847401, -2.09352231, 0.001221656799, 0.2372069359, 0.08232796192]
        with self.assertRaisesRegex(ValueError,'right gripper 0.4437 m < starting limit 0.4460 m'):
            entry(self.model,measured,self.action)

    def test_live_start_bound_is_unchanged_and_identifies_the_measured_surface(self):
        plan=copy.deepcopy(self.result)
        matched=False
        for joint in range(7,14):
            for delta in (-.003,.003):
                measured=np.asarray(START).copy();measured[joint]+=delta
                c=self.controller(measured)
                try:check_live(c,plan,START)
                except ValueError as error:
                    if str(error).startswith('Upward recovery measured'):
                        self.assertIn('right_',str(error))
                        self.assertIn('requires',str(error))
                        self.assertIn('start ',str(error))
                        self.assertIn('tabletop 0.4510 m',str(error))
                        matched=True
                        break
            if matched:break
        self.assertTrue(matched,'Existing start-height bound must still stop a measured dip')