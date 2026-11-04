"""Model-output conversion and independent acceptance; no hardware activation."""
import copy,json,sys,unittest,uuid
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_server import SimulatedArms
from native_actions import native,policy_target,validate_native,ARM_SLOTS,GRIP_SLOTS
from app_planner_fixture import plan
import app_motion_bridge as bridge

class GripperConversionTests(unittest.TestCase):
    def test_only_model_gripper_slots_saturate_and_raw_values_are_preserved(self):
        backend=SimulatedArms();raw=native(backend.q,[1.3359375,-.1953125]).tolist();before=raw.copy()
        result=policy_target(backend.model,raw)
        np.testing.assert_array_equal(result[GRIP_SLOTS],[1.,0.])
        np.testing.assert_array_equal(result[ARM_SLOTS],np.asarray(raw)[ARM_SLOTS])
        self.assertEqual(before,raw)
        with self.assertRaises(ValueError):validate_native(backend.model,raw)

    def test_invalid_state_joints_types_and_nonfinite_predictions_remain_rejected(self):
        backend=SimulatedArms();raw=native(backend.q,[1.,1.]).tolist()
        for slot,value in [(0,100.),(7,float('nan')),(15,float('inf')),(7,True),(7,'1')]:
            changed=raw.copy();changed[slot]=value
            with self.subTest(slot=slot,value=value),self.assertRaises((ValueError,TypeError)):
                policy_target(backend.model,changed)

class GripperAcceptanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        backend=SimulatedArms();cls.model=backend.model
        source=native(backend.q,[1.,1.]).tolist()
        actions=[]
        for step in range(1,33):
            row=source.copy();row[6]+=.0001*step;row[14]-=.0001*step
            row[7]=1.3359375-.3459375*step/32;row[15]=1.1953125
            actions.append(row)
        cls.request=dict(start=backend.q.tolist(),action=dict(kind='task_policy',state=source,actions=actions,
            workspace=dict(height=.7,near=1.2,far=1.8,right=-.5,left=.5),table_mode='measured',
            run_id=str(uuid.uuid4()),observation_id=str(uuid.uuid4()),latency_budget=1.,
            operator_direct=True,operator_token=str(uuid.uuid4())))
        cls.result=plan(cls.request,True)
        cls.text=json.dumps(cls.request,separators=(',',':'))

    def accept(self,result):
        result=copy.deepcopy(result)
        result.update(planner='fsharp',collision_profile='fixture-profile')
        result['digest']=bridge.digest(self.text,'fixture-profile',result)
        return bridge.accept_plan(self.model,None,self.request,self.text,'fixture-profile',result,{})

    def test_explicit_both_arm_task_is_accepted_with_bounded_native_grippers(self):
        before=copy.deepcopy(self.request)
        result=self.accept(self.result)
        self.assertEqual(before,self.request)
        path=np.asarray(result['path16'])
        self.assertTrue(np.all((path[:,GRIP_SLOTS]>=0)&(path[:,GRIP_SLOTS]<=1)))
        self.assertAlmostEqual(.99,path[-1,7]);self.assertEqual(1.,path[-1,15])
        self.assertNotEqual(path[0,6],path[-1,6]);self.assertNotEqual(path[0,14],path[-1,14])

    def test_projection_metadata_and_native_bounds_cannot_be_forged(self):
        for change in ('missing_policy','unknown_policy','out_of_bounds','wrong_endpoint','speed'):
            result=copy.deepcopy(self.result)
            if change=='missing_policy':result.pop('gripper_target_policy')
            elif change=='unknown_policy':result['gripper_target_policy']='invert'
            elif change=='out_of_bounds':result['path16'][5][7]=1.01
            elif change=='wrong_endpoint':result['path16'][-1][7]=.5
            else:result['velocity16'][5][7]=.3
            with self.subTest(change=change),self.assertRaises(ValueError):self.accept(result)

    def test_legacy_right_arm_guard_is_preserved(self):
        request=copy.deepcopy(self.request)
        request['action'].pop('operator_direct');request['action'].pop('operator_token')
        with self.assertRaisesRegex(ValueError,'right arm'):plan(request,True)

if __name__=='__main__':unittest.main()
