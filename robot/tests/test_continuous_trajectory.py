"""Continuous prefixes are checked through the real F# planner and independent adapter."""
import copy,json,math,sys,unittest,uuid
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_server import SimulatedArms
from native_actions import native
from app_planner_fixture import plan
from task_trajectory import sample
import app_motion_bridge as bridge

class ContinuousTrajectoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        backend=SimulatedArms();cls.model=backend.model
        source=native(backend.q,[.4,.7]).tolist()
        actions=[]
        for step in range(1,33):
            row=source.copy();row[6]+=.0005*step;actions.append(row)
        cls.request=dict(start=backend.q.tolist(),action=dict(kind='task_policy',state=source,actions=actions,
            table_mode='model_led',workspace=None,run_id=str(uuid.uuid4()),observation_id=str(uuid.uuid4()),
            latency_budget=2.,operator_direct=True,operator_token=str(uuid.uuid4()),continuity_version=1,
            task_execution_policy='bounded_prefix_v1',joint_target_policy='range_margin_10pct_v1',
            observation_budget=dict(version=1,age_seconds=0.,force_prefix=False)))
        cls.full=plan(cls.request,True)

    def accept(self,value,request=None):
        request=request or self.request;text=json.dumps(request,separators=(',',':'));value=copy.deepcopy(value)
        value.update(planner='fsharp',collision_profile='fixture-profile')
        value['digest']=bridge.digest(text,'fixture-profile',value)
        return bridge.accept_plan(self.model,None,request,text,'fixture-profile',value,{})

    def test_continuous_prefix_has_independent_exact_reconstruction_and_complete_stop(self):
        accepted=self.accept(self.full)
        self.assertEqual(1,accepted['continuity_version']);self.assertFalse(accepted['fresh_after_hold'])
        self.assertLessEqual(accepted['duration'],24.)
        self.assertTrue(np.allclose(accepted['velocity16'][-1],0.,atol=1e-10))
        self.assertTrue(np.allclose(accepted['acceleration16'][-1],0.,atol=1e-10))
        self.assertGreater(accepted['native_target'][6],self.request['action']['actions'][0][6])

    def test_moving_join_preserves_position_velocity_acceleration_and_parent(self):
        request=copy.deepcopy(self.request);q,v,a=sample(self.full,.5)
        request['action']['splice']=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=12.,
            parent_plan_id=str(uuid.uuid4()),elapsed=1.,handoff_delay=1.)
        joined=self.accept(plan(request,True),request)
        for key,expected in zip(('path16','velocity16','acceleration16'),(q,v,a)):
            np.testing.assert_allclose(joined[key][0],expected,atol=1e-10,rtol=0.)
        self.assertGreater(abs(v[6]),0.)
        self.assertEqual(12.,joined['start_at'])
        forged=copy.deepcopy(joined);forged['task_trajectory']['parent_plan_id']=str(uuid.uuid4())
        with self.assertRaisesRegex(ValueError,'parent'):self.accept(forged,request)

    def test_sample_derivative_and_clock_tampering_is_rejected(self):
        for key in ('path16','velocity16','acceleration16'):
            value=copy.deepcopy(self.full);value[key][20][6]+=.0001
            with self.subTest(key=key),self.assertRaises(ValueError):self.accept(value)
        value=copy.deepcopy(self.full);value['task_trajectory']['segment_seconds'][2]*=2
        with self.assertRaises(ValueError):self.accept(value)

    def test_smoothing_cannot_change_grippers_endpoints_or_exceed_bounds(self):
        for slot,step,delta in ((7,3,.0001),(6,0,.0001),(6,3,math.radians(2.1))):
            value=copy.deepcopy(self.full);value['task_trajectory']['rows'][step][slot]+=delta
            with self.subTest(slot=slot,step=step),self.assertRaises(ValueError):self.accept(value)

    def test_unknown_capability_or_unbound_continuous_metadata_fails(self):
        request=copy.deepcopy(self.request);request['action']['continuity_version']=2
        with self.assertRaises(ValueError):plan(request,True)
        with self.assertRaises(ValueError):self.accept(self.full,request)
        request['action'].pop('continuity_version')
        with self.assertRaises(ValueError):self.accept(self.full,request)

    def test_join_rejects_skipping_a_future_gripper_reversal(self):
        from continuous_trajectory import accept
        request=copy.deepcopy(self.request);source=request['action']['state']
        request['action']['actions'][0][7]=source[7]+.005
        request['action']['splice']=dict(q=source.copy(),v=[0.]*16,a=[0.]*16,start_at=12.,
            parent_plan_id=str(uuid.uuid4()),elapsed=0.,handoff_delay=1.)
        with self.assertRaises(ValueError):plan(request,True)

if __name__=='__main__':unittest.main()
