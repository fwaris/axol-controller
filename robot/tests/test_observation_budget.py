"""Observation lifetime includes inference, validation, transport and movement."""
import copy,json,sys,unittest,uuid
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_server import SimulatedArms
from native_actions import native
from app_planner_fixture import plan
import app_motion_bridge as bridge

class ObservationBudgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        backend=SimulatedArms();cls.model=backend.model
        source=native(backend.q,[.4,.7]).tolist()
        actions=[]
        for step in range(1,33):
            row=source.copy();row[6]+=.0001*step;actions.append(row)
        cls.request=dict(start=backend.q.tolist(),action=dict(kind='task_policy',state=source,actions=actions,
            table_mode='model_led',workspace=None,run_id=str(uuid.uuid4()),observation_id=str(uuid.uuid4()),
            latency_budget=7.,operator_direct=True,operator_token=str(uuid.uuid4()),
            task_execution_policy='bounded_prefix_v1',joint_target_policy='range_margin_10pct_v1',
            observation_budget=dict(version=1,age_seconds=0.,force_prefix=False)))
        cls.full=plan(cls.request,True)

    def accept(self,result,request):
        text=json.dumps(request,separators=(',',':'));value=copy.deepcopy(result)
        value.update(planner='fsharp',collision_profile='fixture-profile')
        value['digest']=bridge.digest(text,'fixture-profile',value)
        return bridge.accept_plan(self.model,None,request,text,'fixture-profile',value,{})

    def test_fresh_full_chunk_is_preserved_with_bound_original_age(self):
        accepted=self.accept(self.full,self.request)
        self.assertNotIn('task_prefix',accepted)
        self.assertEqual(self.request['action']['observation_budget'],accepted['observation_budget'])
        self.assertEqual(16.,accepted['duration'])

    def test_older_capture_uses_a_stopped_short_move_instead_of_outliving_its_images(self):
        request=copy.deepcopy(self.request);request['action']['observation_budget']['age_seconds']=22.
        original=copy.deepcopy(request);value=plan(request,True);accepted=self.accept(value,request)
        self.assertIn('task_prefix',accepted);self.assertEqual(6.,accepted['duration'])
        self.assertEqual(original,request)
        self.assertLess(22.+accepted['duration']+1.,30.)
        forged=copy.deepcopy(self.full);forged['observation_budget']=copy.deepcopy(request['action']['observation_budget'])
        with self.assertRaisesRegex(ValueError,'window'):self.accept(forged,request)

    def test_transport_replan_can_require_a_prefix_even_when_the_full_chunk_fits(self):
        request=copy.deepcopy(self.request);request['action']['observation_budget']['force_prefix']=True
        value=self.accept(plan(request,True),request)
        self.assertIn('task_prefix',value);self.assertEqual(6.,value['duration'])

    def test_budget_echo_cannot_be_missing_or_changed(self):
        for case in ('missing','age','version','forced'):
            value=copy.deepcopy(self.full)
            if case=='missing':value.pop('observation_budget')
            elif case=='age':value['observation_budget']['age_seconds']=1.
            elif case=='version':value['observation_budget']['version']=2
            else:value['observation_budget']['force_prefix']=True
            with self.subTest(case=case),self.assertRaises(ValueError):self.accept(value,self.request)

    def test_invalid_budget_values_are_rejected_independently(self):
        for field,value in (('age_seconds',-.1),('age_seconds',30.),('version',0),('force_prefix',1)):
            request=copy.deepcopy(self.request);request['action']['observation_budget'][field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):plan(request,True)
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):self.accept(self.full,request)

    def test_budget_cannot_be_added_to_an_unmarked_legacy_plan(self):
        request=copy.deepcopy(self.request);request['action'].pop('observation_budget')
        with self.assertRaises(ValueError):self.accept(self.full,request)

    def test_continuous_delivery_reserve_shortens_the_validated_stopping_path(self):
        request=copy.deepcopy(self.request)
        request["action"]["continuity_version"]=1
        budget=request["action"]["observation_budget"]
        budget.update(age_seconds=20.,delivery_reserve_seconds=.75)
        result=self.accept(plan(request,True),request)
        self.assertLessEqual(result["duration"],8.25)
        self.assertGreaterEqual(result["duration"],2.)
        self.assertTrue(np.max(np.abs(result["velocity16"][-1]))<1e-8)
        for reserve in (-1.,4.,float("nan"),True):
            bad=copy.deepcopy(request);bad["action"]["observation_budget"]["delivery_reserve_seconds"]=reserve
            with self.subTest(reserve=reserve),self.assertRaises(ValueError):plan(bad,True)

    def test_long_continuous_prediction_rebuilds_a_shorter_checked_stop(self):
        request=copy.deepcopy(self.request)
        action=request["action"]
        action["continuity_version"]=1
        action["observation_budget"].update(age_seconds=22.,delivery_reserve_seconds=.75)
        for step,row in enumerate(action["actions"]):
            row[6]=action["state"][6]+.04*(step+1)
        result=self.accept(plan(request,True),request)
        self.assertGreaterEqual(result["duration"],2.)
        self.assertLessEqual(result["duration"],6.25)
        self.assertTrue(np.max(np.abs(result["velocity16"][-1]))<1e-8)
        self.assertTrue(np.max(np.abs(result["acceleration16"][-1]))<1e-8)
        self.assertGreater(abs(result["path16"][-1][6]-result["path16"][0][6]),.001)

if __name__=='__main__':unittest.main()
