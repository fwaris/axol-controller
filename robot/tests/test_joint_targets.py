"""Model-only joint correction and independent plan validation; no motor drivers."""
import copy,json,sys,unittest,uuid
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_server import SimulatedArms
from native_actions import native,projected_task_target,policy_target,validate_native,ARM_SLOTS,JOINT_TARGET_POLICY
from app_planner_fixture import plan
import app_motion_bridge as bridge

class JointTargetConversionTests(unittest.TestCase):
    def setUp(self):
        self.backend=SimulatedArms()
        self.source=native(self.backend.q,[.4,.7]).tolist()

    def test_exact_margin_inclusive_for_both_bounds_of_all_fourteen_joints(self):
        for joint,slot in enumerate(ARM_SLOTS):
            lo,hi=self.backend.model.limits[joint]
            for bound,sign in ((lo,-1),(hi,1)):
                raw=self.source.copy();raw[slot]=float(bound+sign*.1*(hi-lo));before=raw.copy()
                with self.subTest(joint=joint,bound=bound):
                    result=projected_task_target(self.backend.model,raw)
                    self.assertEqual(float(bound),result[slot]);self.assertEqual(before,raw)
                    validate_native(self.backend.model,result.tolist())
                    with self.assertRaises(ValueError):validate_native(self.backend.model,raw)
                    with self.assertRaises(ValueError):policy_target(self.backend.model,raw)

    def test_any_value_beyond_margin_rejects_instead_of_clamping(self):
        for joint,slot in enumerate(ARM_SLOTS):
            lo,hi=self.backend.model.limits[joint]
            for bound,sign in ((lo,-1),(hi,1)):
                raw=self.source.copy();raw[slot]=float(bound+sign*(.1*(hi-lo)+1e-6))
                with self.subTest(joint=joint,bound=bound),self.assertRaisesRegex(ValueError,'correction allowance'):
                    projected_task_target(self.backend.model,raw)

    def test_in_range_values_are_exact_and_gripper_conversion_is_unchanged(self):
        raw=self.source.copy();raw[7]=1.3359375;raw[15]=-.1953125;before=raw.copy()
        value=projected_task_target(self.backend.model,raw)
        np.testing.assert_array_equal(value[ARM_SLOTS],np.asarray(raw)[ARM_SLOTS])
        np.testing.assert_array_equal(value[[7,15]],[1.,0.]);self.assertEqual(before,raw)

    def test_nonfinite_and_invalid_types_cannot_be_corrected(self):
        for value in (float('nan'),float('inf'),True,'0'):
            raw=self.source.copy();raw[11]=value
            with self.subTest(value=value),self.assertRaises((ValueError,TypeError)):
                projected_task_target(self.backend.model,raw)

class JointTargetAcceptanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        backend=SimulatedArms();cls.model=backend.model
        source=native(backend.q,[.4,.7]).tolist()
        actions=[]
        for step in range(32):
            row=source.copy();row[6]+=.6 if step%2==0 else -.6
            if step>=30:row[11]=-2.625 if step==30 else -2.640625
            actions.append(row)
        cls.request=dict(start=backend.q.tolist(),action=dict(kind='task_policy',state=source,actions=actions,
            table_mode='model_led',workspace=None,run_id=str(uuid.uuid4()),observation_id=str(uuid.uuid4()),
            latency_budget=1.,operator_direct=True,operator_token=str(uuid.uuid4()),
            task_execution_policy='bounded_prefix_v1',joint_target_policy=JOINT_TARGET_POLICY))
        cls.result=plan(cls.request,True)

    def accept(self,result,request=None):
        request=self.request if request is None else request
        text=json.dumps(request,separators=(',',':'));value=copy.deepcopy(result)
        value.update(planner='fsharp',collision_profile='fixture-profile')
        value['digest']=bridge.digest(text,'fixture-profile',value)
        return bridge.accept_plan(self.model,None,request,text,'fixture-profile',value,{})

    def test_reported_elbow_predictions_are_accepted_without_modifying_raw_values(self):
        before=copy.deepcopy(self.request)
        result=self.accept(self.result)
        self.assertEqual(2,result['joint_correction_count'])
        self.assertEqual(JOINT_TARGET_POLICY,result['joint_target_policy'])
        self.assertEqual(before,self.request)
        self.assertEqual(-2.625,self.request['action']['actions'][30][11])
        self.assertEqual(-2.640625,self.request['action']['actions'][31][11])
        path=np.asarray(result['path16'])[:,ARM_SLOTS]
        self.assertTrue(np.all(path>=self.model.limits[:,0]));self.assertTrue(np.all(path<=self.model.limits[:,1]))

    def test_first_executable_target_is_corrected_before_scaling_and_independently_bound(self):
        request=copy.deepcopy(self.request);request['action']['actions'][0][11]=-2.640625
        value=plan(request,True);accepted=self.accept(value,request)
        self.assertEqual(3,accepted['joint_correction_count'])
        scale=accepted['task_prefix']['scale'];start=request['action']['state'][11]
        self.assertAlmostEqual(self.model.limits[10,0],start+(accepted['native_target'][11]-start)/scale)

    def test_over_margin_future_prediction_rejects_whole_chunk_in_both_implementations(self):
        request=copy.deepcopy(self.request)
        lo,hi=self.model.limits[10];request['action']['actions'][31][11]=float(lo-.1*(hi-lo)-1e-6)
        with self.assertRaisesRegex(ValueError,'correction allowance'):plan(request,True)
        with self.assertRaisesRegex(ValueError,'correction allowance'):self.accept(self.result,request)

    def test_projection_marker_count_and_resulting_motor_path_cannot_be_forged(self):
        for case in ('missing','unknown','count_missing','count_wrong','count_bool','endpoint','path','speed'):
            value=copy.deepcopy(self.result)
            if case=='missing':value.pop('joint_target_policy')
            elif case=='unknown':value['joint_target_policy']='unknown'
            elif case=='count_missing':value.pop('joint_correction_count')
            elif case=='count_wrong':value['joint_correction_count']+=1
            elif case=='count_bool':value['joint_correction_count']=True
            elif case=='endpoint':value['native_target'][11]+=.001
            elif case=='path':value['path16'][5][11]=float(self.model.limits[10,0]-.001)
            else:value['velocity16'][360][6]=1.
            with self.subTest(case=case),self.assertRaises(ValueError):self.accept(value)

    def test_collision_checks_and_strict_measured_state_remain_in_force(self):
        with patch('sdk_collision.sdk_validate',side_effect=ValueError('SDK collision fixture')):
            with self.assertRaisesRegex(ValueError,'SDK collision fixture'):self.accept(self.result)
        request=copy.deepcopy(self.request);request['action']['state'][11]=.001
        with self.assertRaises(ValueError):plan(request,True)
        with self.assertRaises(ValueError):self.accept(self.result,request)

    def test_unknown_and_unsolicited_joint_correction_metadata_is_rejected(self):
        request=copy.deepcopy(self.request);request['action']['joint_target_policy']='unknown'
        with self.assertRaises(ValueError):plan(request,True)
        with self.assertRaises(ValueError):self.accept(self.result,request)
        request['action'].pop('joint_target_policy')
        with self.assertRaises(ValueError):self.accept(self.result,request)

if __name__=='__main__':unittest.main()
