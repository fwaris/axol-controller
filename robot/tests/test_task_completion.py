"""Uniform endpoint acceptance and session settings; no robot hardware."""
import json,math,os,sys,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from task_completion import configured_joint_degrees,validate_joint_degrees,parse_joint_degrees
from sequential_cycle import endpoint_response,endpoint_failure_summary

class FixedTools:
    def transforms(self,_):
        return {'left_gripper':np.eye(4),'right_gripper':np.eye(4)}

class TaskCompletionTests(unittest.TestCase):
    def test_bounds_defaults_and_session_configuration(self):
        with patch.dict(os.environ,{},clear=True):self.assertEqual(.6,configured_joint_degrees())
        for value in [.1,.6,.85,1.]:
            self.assertEqual(value,validate_joint_degrees(value))
            with patch.dict(os.environ,{'AXOL_CONTROLLER_ENDPOINT_JOINT_DEGREES':str(value)}):self.assertEqual(value,configured_joint_degrees())
        for value in [False,True,None,'0.6',.099,1.001,float('nan'),float('inf')]:
            with self.subTest(value=value),self.assertRaises(ValueError):validate_joint_degrees(value)
        for value in ['nan','inf','0','1.01','0,6','garbage']:
            with self.subTest(value=value),self.assertRaises(ValueError):parse_joint_degrees(value)

    def test_all_fourteen_joints_share_the_same_boundary(self):
        for slot in [*range(7),*range(8,15)]:
            for deviation,expected in [(.535145697,True),(.599,True),(.601,False)]:
                q=np.zeros(16);q[slot]=math.radians(deviation)
                response=endpoint_response(FixedTools(),q,np.zeros(16),None,.6)
                self.assertEqual(expected,response['settled'],(slot,deviation))
                self.assertEqual(.6,response['joint_tolerance_deg'])
        q=np.zeros(16);q[1]=math.radians(.535145697)
        self.assertFalse(endpoint_response(FixedTools(),q,np.zeros(16),None,.5)['settled'])
        self.assertTrue(endpoint_response(FixedTools(),q,np.zeros(16),None,.6)['settled'])

    def test_joint_override_does_not_relax_other_endpoint_checks(self):
        errors=dict(maximum_joint_change_deg=.535145697,displacement_mm=[1.877,0.],rotation_deg=[.522,0.],jaw_change=[0.,0.])
        with patch('sequential_cycle.describe',return_value=errors),patch('tip_height.lows',return_value=[('finger',.588)]):
            self.assertTrue(endpoint_response(FixedTools(),np.zeros(16),np.zeros(16),.57,.6)['settled'])
            self.assertFalse(endpoint_response(FixedTools(),np.zeros(16),np.zeros(16),.57,.5)['settled'])
            for key,value in [('displacement_mm',[3.001,0.]),('rotation_deg',[1.001,0.]),('jaw_change',[.011,0.])]:
                with patch.dict(errors,{key:value}):self.assertFalse(endpoint_response(FixedTools(),np.zeros(16),np.zeros(16),.57,1.)['settled'])
            with patch('tip_height.lows',return_value=[('finger',.584)]):self.assertFalse(endpoint_response(FixedTools(),np.zeros(16),np.zeros(16),.57,1.)['settled'])
        response=dict(joint_error_deg=.7,position_error_mm=0.,orientation_error_deg=0.,jaw_error=0.,surface_clearance_m=.01)
        self.assertIn('maximum 0.600',endpoint_failure_summary(response,.6))
        self.assertNotIn('joint error',endpoint_failure_summary(response,.8))


    def test_position_completion_boundary_is_three_mm_and_independent_for_both_hands(self):
        errors=dict(maximum_joint_change_deg=.4,displacement_mm=[0.,0.],rotation_deg=[.4,.4],jaw_change=[0.,0.])
        for side in (0,1):
            for distance,expected in [(2.0088875556,True),(2.999,True),(3.,True),(3.001,False)]:
                delta=[0.,0.];delta[side]=distance
                with self.subTest(side=side,distance=distance),patch('sequential_cycle.describe',return_value=dict(errors,displacement_mm=delta)):
                    response=endpoint_response(FixedTools(),np.zeros(16),np.zeros(16),None,.6)
                    self.assertEqual(expected,response['settled'])
                    self.assertEqual(3.,response['position_tolerance_mm'])
                    if not expected:self.assertIn('maximum 3.000 mm',endpoint_failure_summary(response))

    def test_cycle_limits_are_bounded_and_complete(self):
        from task_completion import CYCLE_DEFAULTS, CYCLE_GUARD_CHOICES, cycle_limits
        for name, choices in CYCLE_GUARD_CHOICES.items():
            for v in choices:
                self.assertEqual(v,cycle_limits(dict(task_guard_limits=dict(CYCLE_DEFAULTS, **{name:v})))[name])
            for v in (True, -1, 99999):
                with self.assertRaises(ValueError):
                    cycle_limits(dict(task_guard_limits=dict(CYCLE_DEFAULTS, **{name:v})))
        with self.assertRaises(ValueError):
            cycle_limits(dict(task_guard_limits={}))

    def test_position_choices_and_recorded_december_endpoint(self):
        from task_completion import position_tolerance
        for bad in (None, False, 0, 3.5, 5, float("nan")):
            with self.assertRaises(ValueError):
                position_tolerance(dict(endpoint_position_tolerance_mm=bad))
        errors = dict(maximum_joint_change_deg=.756731, displacement_mm=[3.8616433908233705,0.], rotation_deg=[.9884120838618973,0.], jaw_change=[0.,0.])
        with patch("sequential_cycle.describe", return_value=errors):
            for limit in (3, 4):
                result = endpoint_response(FixedTools(), np.zeros(16), np.zeros(16), None, 1., position_mm=limit)
                self.assertEqual(result["settled"], limit == 4)
                self.assertEqual(result["position_tolerance_mm"], limit)

    def test_reported_cup_endpoint_passes_real_fk_with_all_other_criteria_unchanged(self):
        from arm_model import Model
        from sequential_cycle import advance_settling,EndpointSettling,SETTLED_SECONDS
        fixture=json.loads(Path(__file__).with_name('endpoint-position-cup.json').read_text(encoding='utf-8'))
        model=Model()
        self.assertIn(model.id,fixture['compatible_geometry_ids'])
        response=endpoint_response(model,fixture['measured'],fixture['target'],fixture['minimum_tip_height'],.6)
        self.assertAlmostEqual(2.0088875556028065,response['position_error_mm'],places=8)
        self.assertAlmostEqual(.5680802707249595,response['joint_error_deg'],places=8)
        self.assertAlmostEqual(.5709615802144675,response['orientation_error_deg'],places=8)
        self.assertAlmostEqual(.008572218321699632,response['surface_clearance_m'],places=8)
        self.assertTrue(response['settled'])
        # Repeating the recorded posture as FRESH simulated feedback still needs
        # the full stable window; this is not an assertion about unrecorded hardware samples.
        evidence=EndpointSettling()
        for step in range(22):
            evidence=advance_settling(evidence,response,step/100.,0.)
            if step<20:self.assertLess(evidence.stable_seconds,SETTLED_SECONDS)
        self.assertGreaterEqual(evidence.stable_seconds,SETTLED_SECONDS)
        self.assertFalse(endpoint_response(model,fixture['measured'],fixture['target'],.575,.6)['settled'])


class SessionToleranceContractTests(unittest.IsolatedAsyncioTestCase):
    async def test_capabilities_and_start_bind_the_configured_immutable_tolerance(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from task_executor import TaskExecutor
        owner=SimpleNamespace(clock=lambda:0.,policy_delivery=None,
            backend=SimpleNamespace(enabled=True),state=SimpleNamespace(fault=None,seen=0.,epoch=2,phase='holding'),
            interlock=SimpleNamespace(stationary_error=lambda:None),policy_initialized=True,
            operator=SimpleNamespace(require=Mock(side_effect=ValueError('independent operator gate'))))
        with patch.dict(os.environ,{'AXOL_CONTROLLER_ENDPOINT_JOINT_DEGREES':'.75'}):executor=TaskExecutor(owner)
        with patch.dict(os.environ,{'AXOL_CONTROLLER_ENDPOINT_JOINT_DEGREES':'.60'}):
            await executor.handle(dict(kind='task_capabilities'))
            self.assertEqual(2,owner.policy_delivery['endpoint_tolerance_version'])
            self.assertEqual(.75,owner.policy_delivery['endpoint_joint_tolerance_degrees'])
            message=dict(kind='task_begin',source_epoch=2,execution_intent='one_chunk',
                desktop_plan_version=1,execution_strategy='observe_move_hold_v1',sequential_cycle_version=2,endpoint_hold_version=2,
                endpoint_tolerance_version=2,endpoint_joint_tolerance_degrees=.75)
            for changes in [dict(endpoint_tolerance_version=None),dict(endpoint_tolerance_version=1),
                    dict(endpoint_joint_tolerance_degrees=None),dict(endpoint_joint_tolerance_degrees=.60),
                    dict(endpoint_joint_tolerance_degrees=True),dict(endpoint_joint_tolerance_degrees=float('nan'))]:
                with self.subTest(changes=changes),self.assertRaisesRegex(ValueError,'does not match this session'):
                    await executor.handle(dict(message,**changes))
                self.assertIsNone(executor.run)
                owner.operator.require.assert_not_called()
            with self.assertRaisesRegex(ValueError,'independent operator gate'):await executor.handle(message)
            owner.operator.require.assert_called_once()
            self.assertIsNone(executor.run)
