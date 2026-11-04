"""Bounded task policy integration and independent validation; no hardware activation."""
import copy,json,sys,unittest,uuid
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_server import SimulatedArms
from native_actions import native
from app_planner_fixture import plan
import app_motion_bridge as bridge

class TaskPrefixTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        backend=SimulatedArms();cls.model=backend.model
        source=native(backend.q,[.4,.7]).tolist()
        actions=[]
        for step in range(32):
            q=source.copy()
            if step>=3:
                q[6]+=.6 if step%2 else -.6
                q[14]-=.6 if step%2 else -.6
                q[7]=1.3359375
            actions.append(q)
        cls.request=dict(start=backend.q.tolist(),action=dict(kind='task_policy',state=source,actions=actions,
            table_mode='model_led',workspace=None,run_id=str(uuid.uuid4()),observation_id=str(uuid.uuid4()),
            latency_budget=1.,operator_direct=True,operator_token=str(uuid.uuid4()),task_execution_policy='bounded_prefix_v1'))
        cls.result=plan(cls.request,True)
        cls.text=json.dumps(cls.request,separators=(',',':'))

    def accept(self,value,request=None):
        request=self.request if request is None else request
        text=json.dumps(request,separators=(',',':'))
        value=copy.deepcopy(value)
        value.update(planner='fsharp',collision_profile='fixture-profile')
        value['digest']=bridge.digest(text,'fixture-profile',value)
        return bridge.accept_plan(self.model,None,request,text,'fixture-profile',value,{})

    def test_long_chunks_use_stopped_prefix_without_changing_original_predictions(self):
        before=copy.deepcopy(self.request)
        result=self.accept(self.result)
        self.assertEqual(before,self.request)
        self.assertEqual(6.,result['duration']);self.assertTrue(result['fresh_after_hold'])
        self.assertEqual(3,result['task_prefix']['step'])
        self.assertGreater(result['task_prefix']['scale'],0.);self.assertLess(result['task_prefix']['scale'],1.)
        q=np.asarray(result['path16']);self.assertEqual((721,16),q.shape)
        for name in ('velocity16','acceleration16'):
            np.testing.assert_allclose(np.asarray(result[name])[[0,-1]],0.,atol=1e-10)
        self.assertNotEqual(q[0,6],q[-1,6]);self.assertNotEqual(q[0,14],q[-1,14])
        self.assertTrue(np.all((q[:,[7,15]]>=0)&(q[:,[7,15]]<=1)))

    def test_prefix_metadata_positions_and_derivatives_are_independently_bound(self):
        for case in ('step','scale','duration','policy','hold','start','target','curve','velocity','acceleration'):
            value=copy.deepcopy(self.result)
            if case=='step':value['task_prefix']['step']=4
            elif case=='scale':value['task_prefix']['scale']=1.01
            elif case=='duration':value['duration']=6.1
            elif case=='policy':value['task_execution_policy']='unbounded'
            elif case=='hold':value['fresh_after_hold']=False
            elif case=='start':value['native_start'][6]+=.001
            elif case=='target':value['native_target'][6]+=.001
            elif case=='curve':value['path16'][360][7]+=.001
            elif case=='velocity':value['velocity16'][360][7]=0.
            else:value['acceleration16'][180][7]=0.
            with self.subTest(case=case),self.assertRaises(ValueError):self.accept(value)

    def test_collisions_measured_table_and_invalid_selected_target_still_reject(self):
        with patch('sdk_collision.sdk_validate',side_effect=ValueError('SDK collision fixture')):
            with self.assertRaisesRegex(ValueError,'SDK collision fixture'):self.accept(self.result)
        value=copy.deepcopy(self.request)
        value['action'].update(table_mode='measured',workspace=dict(height=1.5,near=-.5,far=2.,right=-2.,left=2.))
        with self.assertRaises(ValueError):plan(value,True)
        value=copy.deepcopy(self.request);value['action']['actions'][3][0]=100.
        with self.assertRaises(ValueError):plan(value,True)

    def test_legacy_unknown_policy_and_moving_splice_cannot_request_fallback(self):
        for case in ('legacy','unknown','splice'):
            value=copy.deepcopy(self.request)
            if case=='legacy':value['action'].pop('task_execution_policy')
            elif case=='unknown':value['action']['task_execution_policy']='unbounded'
            else:value['action']['splice']={}
            with self.subTest(case=case),self.assertRaises(ValueError):plan(value,True)

    def test_finite_invalid_future_tail_is_discarded_only_for_an_exact_bound_prefix(self):
        request=copy.deepcopy(self.request)
        request['action']['actions'][30][11]=-2.625
        request['action']['actions'][31][11]=-2.640625
        before=copy.deepcopy(request)
        value=plan(request,True)
        accepted=self.accept(value,request)
        self.assertEqual(before,request)
        self.assertEqual(6.,accepted['duration'])
        path=np.asarray(accepted['path16'])
        self.assertTrue(np.all(path[:,11]>=self.model.limits[10,0]))
        self.assertEqual(3,accepted['task_prefix']['step'])
        complete=copy.deepcopy(value);complete.pop('task_prefix')
        with self.assertRaises(ValueError):self.accept(complete,request)
        request['action'].pop('task_execution_policy')
        with self.assertRaises(ValueError):plan(request,True)

    def test_independent_prefix_validator_rejects_an_illegal_original_early_target(self):
        request=copy.deepcopy(self.request)
        request['action']['actions'][3][0]=100.
        with self.assertRaisesRegex(ValueError,'Joint limit'):
            self.accept(self.result,request)
        with self.assertRaises(ValueError):plan(request,True)

    def test_nonfinite_tail_cannot_hide_behind_a_valid_prefix(self):
        for value in (float('nan'),float('inf')):
            request=copy.deepcopy(self.request);request['action']['actions'][31][0]=value
            with self.subTest(value=value),self.assertRaises(ValueError):plan(request,True)
            with self.subTest(value=value),self.assertRaises(ValueError):self.accept(self.result,request)

if __name__=='__main__':unittest.main()
