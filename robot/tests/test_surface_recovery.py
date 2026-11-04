"""Upward-only recovery, independent acceptance and retained live safeguards."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_model import Model
from tip_height import check_rows, GEOMETRY_ID
from surface_recovery import POLICY, entry, validate_path, check_live, complete
from test_tip_height import binding
from app_planner_fixture import plan
from app_motion_bridge import accept_plan, digest

START = [-.1804543734,-.5473414063,-.04701113701,1.921001196,.2206647396,-.3192242384,-.4218411446,
         .7813827395,.2324963212,.2106940746,-2.124634266,.001014471054,.2421661615,.06783187389]

class RecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=Model()
        cls.action=dict(kind='surface_recovery',surface_recovery_policy=POLICY,operator_direct=True,
            request_id='00000000-0000-0000-0000-000000000001',carry_policy='forward_fold_v1',
            preparation_binding=dict(operator_token='operator',arm_generation='generation',arm_epoch=4,
                base_generation='base',base_epoch=2,base_frame_epoch=3),**binding(.451))
        cls.request=dict(start=START,action=cls.action)
        cls.result=plan(cls.request,True)

    def test_full_fsharp_route_is_independently_accepted_and_clear_arm_is_fixed(self):
        initial, affected=validate_path(self.model,self.result['path'],self.action)
        self.assertEqual([False,True],affected.tolist())
        self.assertAlmostEqual(.4575601915,initial.min(),places=9)
        self.assertLessEqual(self.result['duration'],10.)
        path=np.asarray(self.result['path'])
        np.testing.assert_array_equal(path[:,:7],np.broadcast_to(START[:7],path[:,:7].shape))
        check_rows(self.model,[self.result['target']],.451)
        self.assertTrue(complete(self.model,self.result['target'],self.result))
        self.assertFalse(complete(self.model,START,self.result))
        self.assertNotIn('path16',self.result)

    def test_ordinary_guard_still_rejects_reported_start(self):
        with self.assertRaisesRegex(ValueError,'right_finger_1'):
            check_rows(self.model,[START],.451)

    def test_missing_support_below_table_and_already_clear_starts_are_rejected(self):
        for source,q in [(dict(self.action,surface_recovery_policy='old'),START),
                         (dict(self.action,minimum_tip_height=.457),START),
                         (self.action,self.result['target'])]:
            with self.subTest(source=source), self.assertRaises(ValueError):entry(self.model,q,source)

    def test_lowering_unsafe_start_and_moving_the_other_arm_are_rejected(self):
        path=np.asarray(self.result['path'])
        for bad in (path[::-1],np.array([START,START]),path.copy()):
            if len(bad)==len(path) and np.array_equal(bad,path):bad[len(bad)//2,0]+=.001
            with self.assertRaises(ValueError):validate_path(self.model,bad,self.action)

    def test_digest_cannot_hide_changed_session_or_recovery_policy(self):
        request=self.request;text=json.dumps(request,separators=(',',':'))
        for change in ('binding','policy','ordinary'):
            result=copy.deepcopy(self.result)
            if change=='binding':result['preparation_binding']['arm_epoch']+=1
            if change=='policy':result['surface_recovery_policy']='old'
            action=dict(self.action,kind='saved',target=self.result['target'],model_id=self.model.id) if change=='ordinary' else self.action
            request=dict(start=START,action=action);text=json.dumps(request,separators=(',',':'))
            result.update(collision_profile='fixture-profile')
            result['digest']=digest(text,'fixture-profile',result)
            with self.assertRaises(ValueError):
                accept_plan(self.model,None,request,text,'fixture-profile',result,dict(default_contact_threshold=result['rest_contact_threshold']))

    def controller(self,q=START):
        return SimpleNamespace(operator=SimpleNamespace(token='operator',mode='arms'),
            state=SimpleNamespace(generation='generation',epoch=4,measured=q),backend=SimpleNamespace(model=self.model))

    def test_live_guard_rejects_changed_binding_and_downward_drift(self):
        result=copy.deepcopy(self.result);c=self.controller()
        check_live(c,result,START)
        c.operator.token='changed'
        with self.assertRaisesRegex(ValueError,'authority'):check_live(c,result,START)
        c=self.controller();c.state.measured=np.asarray(START).copy();c.state.measured[10]+=.02
        with self.assertRaises(ValueError):check_live(c,result,START)

    def test_strict_floor_latches_after_escape_and_cannot_reopen(self):
        result=copy.deepcopy(self.result);c=self.controller(result['target'])
        check_live(c,result,result['target'])
        self.assertTrue(result['_recovery_strict'])
        c.state.measured=START
        with self.assertRaises(ValueError):check_live(c,result,result['target'])

    def test_measured_table_checks_and_preview_binding_cannot_be_omitted(self):
        action=dict(self.action,workspace=dict(height=.451,near=.1,far=1.2,right=-.8,left=.8))
        request=dict(start=START,action=action);text=json.dumps(request,separators=(',',':'))
        result=copy.deepcopy(self.result)
        result['preparation_preview']['workspace']=action['workspace']
        result['digest']=digest(text,result['collision_profile'],result)
        with self.assertRaisesRegex(ValueError,'[Tt]able'):
            accept_plan(self.model,None,request,text,result['collision_profile'],result,dict(default_contact_threshold=result['rest_contact_threshold']))
