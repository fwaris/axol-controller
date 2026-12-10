"""Sequential execution tests use the simulated backend and independent acceptance."""
import copy
import asyncio
import math
import unittest
from unittest.mock import patch
import numpy as np
import test_continuous_executor as fixtures
from sequential_cycle import strategy, ordered_rows, progress_outcome, validate_bounds, endpoint_hold, endpoint_response, endpoint_failure_summary, EndpointSettling, advance_settling
from native_actions import native


class ProgressTests(unittest.TestCase):
    def outcome(self, command, actual):
        return dict(commanded=dict(features=command), achieved=dict(features=actual))

    def test_no_response_and_no_op_stop_after_three_not_two(self):
        stalled = self.outcome([2., 0.], [0., 0.])
        self.assertIsNone(progress_outcome([stalled]*2))
        self.assertEqual('Robot did not follow the target', progress_outcome([stalled]*3))
        self.assertIn('No feasible movement', progress_outcome([self.outcome([0.], [0.])]*3))

    def test_solved_endpoint_checks_measured_right_elbow_even_with_zero_tracking_error(self):
        from pathlib import Path
        from arm_model import Model
        model = Model(Path(__file__).resolve().parents[2] / "training/geometry/axol-runtime-sdk-0.2.37.urdf")
        state = [-.5509054661,-.8533661962,-.7077639103,2.586739302,-.1421165466,.8522871733,-.1204754114,.5,
                 .542468667,.8380267024,.7073132992,-2.591341257,.1408989429,-.8572463393,.1113200188,.5]
        result = endpoint_response(model, state, state, .570, full_arm=True)
        self.assertEqual(result["joint_error_deg"], 0.)
        self.assertFalse(result["settled"])
        self.assertAlmostEqual(result["surface_clearance_m"], -.00292308, places=7)

    def test_progress_settings_apply_independently_and_keep_tracking(self):
        from sequential_cycle import progress_guards
        defaults = progress_guards(None)
        for key, value in (('version', True), ('reversing', 0), ('extra', True)):
            with self.assertRaises(ValueError):
                progress_guards(dict(defaults, **{key: value}))
        negligible = [self.outcome([0.], [0.])] * 3
        reversing = [self.outcome([d], [d]) for d in (3., -6., 3.)]
        stalled = [self.outcome([2.], [0.])] * 3
        self.assertIsNone(progress_outcome(stalled, measured_response=False))
        self.assertTrue(progress_outcome(reversing, measured_response=False))
        self.assertIsNone(progress_outcome(negligible, negligible=False))
        self.assertIsNone(progress_outcome(reversing, reversing=False))
        self.assertTrue(progress_outcome(negligible, reversing=False))
        self.assertTrue(progress_outcome(reversing, negligible=False))
        self.assertEqual("Robot did not follow the target",
                         progress_outcome(stalled, negligible=False, reversing=False))

    def test_jaw_and_orientation_only_progress_are_not_rejected(self):
        for slot in (3, 6, 10, 13):
            delta=np.zeros(14);delta[slot]=2.
            self.assertIsNone(progress_outcome([self.outcome(delta,delta)]*3))

    def test_feedback_jitter_cannot_credit_negligible_planned_moves(self):
        history=[self.outcome([.2,.4],noise) for noise in ([1.2,-.7],[-.8,1.3],[.9,.6])]
        self.assertIsNone(progress_outcome(history[:2]))
        self.assertIn('three negligible planned moves',progress_outcome(history))

    def test_reversing_without_net_progress_holds(self):
        history=[self.outcome([d], [d]) for d in (3.,-6.,3.)]
        self.assertEqual('Repeated reversing predictions',progress_outcome(history))

    def test_jaws_change_only_after_corresponding_arm_target(self):
        start=np.zeros(16);start[[7,15]]=.8
        a=start.copy();a[0]=.1;a[7]=.1
        b=a.copy();b[0]=.2;b[7]=.9
        rows=ordered_rows(start,[a,b])
        np.testing.assert_array_equal(rows[:,7],[.8,.1,.1,.9])
        np.testing.assert_array_equal(rows[:,0],[.1,.1,.2,.2])

    def test_joint_tolerance_keeps_tool_jaw_and_clearance_criteria_independent(self):
        class Model:
            def transforms(self, _): return None
        errors=dict(maximum_joint_change_deg=.4, displacement_mm=[1.,0.],
                    rotation_deg=[.4,0.], jaw_change=[0.,0.])
        state=np.zeros(16)
        with patch('sequential_cycle.describe', return_value=errors), \
             patch('tip_height.lows', return_value=[('finger',.586)]):
            self.assertTrue(endpoint_response(Model(),state,state,.57)['settled'])
            for key,value in [('maximum_joint_change_deg',.601),
                              ('displacement_mm',[3.01,0.]),
                              ('rotation_deg',[.651,0.]),
                              ('jaw_change',[.011,0.])]:
                with self.subTest(key=key), patch.dict(errors,{key:value}):
                    self.assertFalse(endpoint_response(Model(),state,state,.57)['settled'])
        with patch('sequential_cycle.describe', return_value=errors), \
             patch('tip_height.lows', return_value=[('finger',.584)]):
            self.assertFalse(endpoint_response(Model(),state,state,.57)['settled'])

    def test_orientation_completion_boundary_and_precise_rejection_reasons(self):
        class Model:
            def transforms(self, _): return None
        errors=dict(maximum_joint_change_deg=.4, displacement_mm=[1.,0.],
                    rotation_deg=[.60,0.], jaw_change=[0.,0.])
        state=np.zeros(16)
        with patch('sequential_cycle.describe', return_value=errors), \
             patch('tip_height.lows', return_value=[('finger',.586)]):
            response=endpoint_response(Model(),state,state,.57)
            self.assertTrue(response['settled'])
            for measured, maximum, accepted in [(.740,1.,True),(.740,.70,False),(1.,1.,True),(1.001,1.,False)]:
                with self.subTest(measured=measured, maximum=maximum), patch.dict(errors, rotation_deg=[0.,measured]):
                    result=endpoint_response(Model(),state,state,.57,maximum)
                    self.assertEqual(accepted,result['settled'])
                    self.assertEqual(maximum,result['orientation_tolerance_deg'])
            with patch.dict(errors,{'rotation_deg':[.651,0.], 'displacement_mm':[3.1,0.]}):
                response=endpoint_response(Model(),state,state,.57)
                self.assertFalse(response['settled'])
                reason=endpoint_failure_summary(response)
                self.assertIn('hand orientation error 0.651 deg (maximum 0.600 deg)',reason)
                self.assertIn('hand position error 3.100 mm (maximum 3.000 mm)',reason)
                self.assertNotIn('joint error',reason)
        self.assertIn('0.20 seconds',endpoint_failure_summary(dict(
            joint_error_deg=.4,position_error_mm=1.,orientation_error_deg=.55,
            jaw_error=0.,surface_clearance_m=.006)))
        self.assertEqual('endpoint feedback unavailable',endpoint_failure_summary({}))
        self.assertIn('height clearance reserve 4.0 mm (minimum 5.0 mm)',
            endpoint_failure_summary(dict(joint_error_deg=.4,position_error_mm=1.,
                orientation_error_deg=.55,jaw_error=0.,surface_clearance_m=.004)))


    def test_settling_requires_distinct_fresh_feedback_after_the_stationary_boundary(self):
        good=dict(settled=True)
        evidence=EndpointSettling()
        self.assertEqual(evidence,advance_settling(evidence,good,2.49,2.5))
        evidence=advance_settling(evidence,good,2.5,2.5)
        for _ in range(40):
            evidence=advance_settling(evidence,good,2.5,2.5)
        self.assertEqual(0.,evidence.stable_seconds)
        for time in [2.55,2.60,2.65,2.71]:
            evidence=advance_settling(evidence,good,time,2.5)
        self.assertGreaterEqual(evidence.stable_seconds,.2)
        bad=dict(settled=False,orientation_error_deg=.6557)
        evidence=advance_settling(evidence,bad,2.75,2.5)
        self.assertEqual(0.,evidence.stable_seconds)
        self.assertEqual(bad,evidence.last_failure)
        self.assertGreaterEqual(evidence.longest_seconds,.2)
        evidence=advance_settling(evidence,good,2.8,2.5)
        evidence=advance_settling(evidence,good,2.95,2.5)
        self.assertEqual(0.,evidence.stable_seconds)  # missing feedback is not stability

    def test_late_in_tolerance_endpoint_reports_last_real_blocker(self):
        response=dict(settled=True,joint_error_deg=.494,position_error_mm=1.68,
            orientation_error_deg=.587,jaw_error=.0001,surface_clearance_m=.0094,
            stable_seconds=.075,last_unsettled_error=dict(joint_error_deg=.516,
                position_error_mm=1.699,orientation_error_deg=.6557,jaw_error=0.,surface_clearance_m=.009))
        reason=endpoint_failure_summary(response,.65)
        self.assertIn('0.075 seconds (requires 0.20 seconds)',reason)
        self.assertIn('last blocker: hand orientation error 0.656 deg',reason)
        self.assertNotIn('joint error',reason)

    def test_unknown_or_mixed_strategy_rejected(self):
        for value in ({'execution_strategy':'unknown'}, {'execution_strategy':'observe_move_hold_v1','continuity_version':1}):
            with self.assertRaises(ValueError):strategy(value)


class SequentialExecutorTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp=fixtures.ContinuousExecutorTests.asyncSetUp
    asyncTearDown=fixtures.ContinuousExecutorTests.asyncTearDown
    send=fixtures.ContinuousExecutorTests.send
    base_send=fixtures.ContinuousExecutorTests.base_send
    prepare=fixtures.ContinuousExecutorTests.prepare
    refresh_task_cameras=fixtures.ContinuousExecutorTests.refresh_task_cameras
    begin=fixtures.ContinuousExecutorTests.begin
    capture=fixtures.ContinuousExecutorTests.capture
    ticks=fixtures.ContinuousExecutorTests.ticks
    submit_desktop=fixtures.ContinuousExecutorTests.submit_desktop

    async def cycle(self,run):
        observed=await self.capture(run)
        self.assertEqual('observe_move_hold_v1', observed['execution_strategy'])
        self.assertTrue((await self.submit_desktop(run,observed,cartesian=True))['ok'])
        await self.c.operation
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        plan=self.c.state.plan
        self.assertLessEqual(plan['duration'],8.)
        self.assertEqual('observe_move_hold_v1',plan['cartesian_ik']['execution'])
        self.assertIsNone(self.c.tasks.pending)
        validate_bounds(self.backend.model,plan)
        receipts=list(self.c.tasks.deliveries)
        stages=[r.get('stage') for r in receipts if r['kind']=='task_cycle_receipt']
        self.assertEqual(['awaiting_acceptance','accepted','moving'], stages)
        self.c.tasks.deliveries.clear()
        await self.ticks(math.ceil(plan['duration']*120)+35)
        self.assertEqual('holding',self.c.state.phase)
        self.c.tasks.feedback()
        return list(self.c.tasks.deliveries)

    async def test_moving_receipt_reports_the_bound_command_without_crediting_execution(self):
        run=await self.begin(desktop=True,cartesian=True,sequential=True)
        observed=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,observed,cartesian=True))['ok'])
        await self.c.operation
        receipt=next(r for r in self.c.tasks.deliveries if r.get('kind')=='task_cycle_receipt' and r.get('stage')=='moving')
        self.assertIn('planned_motion',receipt)
        self.assertEqual(self.c.tasks.cycle['commanded'],receipt['planned_motion'])
        self.assertNotIn('outcome',receipt)
        from sequential_cycle import describe
        expected=describe(self.backend.model,receipt['state'],receipt['target'])
        self.assertEqual(expected,receipt['planned_motion'])

    async def test_one_chunk_has_separate_receipts_and_revokes_on_verified_hold(self):
        run=await self.begin(desktop=True,cartesian=True,continuous=False,sequential=True)
        receipts=await self.cycle(run)
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(['verifying','completed'],[r.get('stage') for r in receipts if r['kind']=='task_cycle_receipt'])
        self.assertEqual('task_chunk_complete',receipts[-1]['kind'])
        self.assertEqual(0,self.c.state.last_authority)

    async def test_continuous_recaptures_only_after_hold_no_handoff(self):
        run=await self.begin(desktop=True,cartesian=True,sequential=True)
        receipts=await self.cycle(run)
        self.assertEqual('task_segment_complete',receipts[-1]['kind'])
        self.assertIsNone(self.c.tasks.observation)
        self.assertGreater(self.c.tasks.run['observation_after'],0)
        self.c.tasks.deliveries.clear()
        await self.cycle(run)
        self.assertEqual(2,len(self.c.tasks.cycle_history))
        self.assertFalse(any(t['kind']=='handoff' for t in self.c.tasks.trace))

    async def test_late_pulse_drains_completed_one_chunk_without_false_failure(self):
        run=await self.begin(desktop=True,cartesian=True,continuous=False,sequential=True)
        await self.cycle(run)
        self.assertIsNone(self.c.tasks.run)
        epoch=self.c.state.epoch
        delivered=[]
        for _ in range(5):
            reply=await self.send('task_pulse',run_id=run)
            self.assertTrue(reply['ok'],reply)
            if reply.get('policy') is not None:delivered.append(reply['policy'])
            self.assertEqual(epoch,self.c.state.epoch)
            self.assertEqual('holding',self.c.state.phase)
            self.assertEqual(0,self.c.state.last_authority)
        self.assertIn('completed',[r.get('stage') for r in delivered])
        self.assertIn('task_chunk_complete',[r['kind'] for r in delivered])
        self.assertNotIn('task_failed',[r['kind'] for r in delivered])

    async def test_unfinished_revoked_run_still_reports_the_real_stop(self):
        run=await self.begin(desktop=True,cartesian=True,continuous=False,sequential=True)
        self.c.tasks.diagnostic('authority_packet',outcome='expired',ui_age_ms=12.,receive_gap_ms=750.)
        self.c.stop('Tracking fault retained')
        reply=await self.send('task_pulse',run_id=run)
        self.assertFalse(reply['ok'])
        self.assertEqual('task_failed',reply['policy']['kind'])
        self.assertIn('Tracking fault retained',reply['policy']['reason'])
        packet=next(item for item in reply['policy']['diagnostics'] if item['kind']=='authority_packet')
        self.assertEqual(12.,packet['ui_age_ms'])
        self.assertEqual(750.,packet['receive_gap_ms'])

    async def test_completed_run_pulse_cannot_renew_or_cancel_a_new_run(self):
        completed=await self.begin(desktop=True,cartesian=True,continuous=False,sequential=True)
        await self.cycle(completed)
        active=await self.begin(desktop=True,cartesian=True,sequential=True)
        authority=self.c.state.last_authority
        epoch=self.c.state.epoch
        reply=await self.send('task_pulse',run_id=completed)
        self.assertTrue(reply['ok'],reply)
        self.assertEqual(active,self.c.tasks.run['id'])
        self.assertEqual(authority,self.c.state.last_authority)
        self.assertEqual(epoch,self.c.state.epoch)
        self.assertNotEqual('task_failed',(reply.get('policy') or {}).get('kind'))

    async def test_stale_upload_never_starts_and_cancel_clears_cycle_authority(self):
        run=await self.begin(desktop=True,cartesian=True,sequential=True)
        obs=await self.capture(run)
        async def expire():
            self.now+=31
            await self.c.read_state()
        receipt=await self.submit_desktop(run,obs,before_upload=expire,cartesian=True)
        self.assertFalse(receipt['ok'])
        self.assertNotEqual('moving',self.c.state.phase)
        self.c.stop('Operator Freeze')
        self.assertIsNone(self.c.tasks.run)
        self.assertIsNone(self.c.tasks.cycle)

    async def test_independent_validator_rejects_tampered_sequential_duration(self):
        run=await self.begin(desktop=True,cartesian=True,sequential=True)
        obs=await self.capture(run)
        receipt=await self.submit_desktop(run,obs,change=lambda p:p.update(duration=5.),cartesian=True)
        self.assertTrue(receipt['ok'])  # Upload is not acceptance.
        await self.c.operation
        self.assertEqual('holding',self.c.state.phase)
        self.assertEqual(1,self.c.tasks.cycle_rejections)
        self.assertFalse(any(r.get('stage')=='moving' for r in self.c.tasks.deliveries))

    async def test_three_rejections_preserve_evidence_before_terminal_receipt(self):
        run=await self.begin(desktop=True,cartesian=True,sequential=True)
        for index in range(3):
            self.c.tasks.deliveries.clear()
            obs=await self.capture(run)
            self.assertTrue((await self.submit_desktop(run,obs,change=lambda p:p.update(duration=5.),cartesian=True))['ok'])
            if index==2:
                # The terminal stop cancels the planning operation itself.
                with self.assertRaises(asyncio.CancelledError):await self.c.operation
            else:await self.c.operation
            self.assertEqual('holding',self.c.state.phase)
        receipts=list(self.c.tasks.deliveries)
        self.assertEqual('rejected',receipts[-2]['stage'])
        self.assertEqual('task_failed',receipts[-1]['kind'])
        self.assertIn('3 rejected cycles',receipts[-1]['reason'])
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)
        self.assertIsNone(self.c.policy_delivery)

    async def test_progress_failure_keeps_completion_evidence_and_revokes_authority(self):
        run=await self.begin(desktop=True,cartesian=True,sequential=True)
        await self.capture(run)
        self.c.tasks.deliveries.clear()
        initial=native(np.asarray(self.c.state.measured),self.backend.grippers).tolist()
        no_change=dict(commanded=dict(features=[0.]*14),achieved=dict(features=[0.]*14))
        self.c.tasks.cycle_history=[no_change,no_change]
        self.c.tasks.cycle=dict(id=self.c.tasks.observation['id'],plan_id='no-op',
            before=initial,target=initial,started=self.now-1,stopped=self.now-.3,
            settled=True,settled_since=self.now-.6)
        self.c.tasks.verify_cycle(self.now)
        receipts=list(self.c.tasks.deliveries)
        self.assertEqual('completed',receipts[-2]['stage'])
        self.assertEqual('task_failed',receipts[-1]['kind'])
        self.assertIn('No feasible movement',receipts[-1]['reason'])
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)

    async def planned_cycle(self,continuous=True):
        run=await self.begin(desktop=True,cartesian=True,continuous=continuous,sequential=True)
        obs=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,obs,cartesian=True))['ok'])
        await self.c.operation
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        return run,self.c.state.plan

    async def settling_cycle(self):
        run,plan=await self.planned_cycle()
        await self.ticks(round(endpoint_hold(plan)*120)+2)
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.assertIn('settling_started',self.c.tasks.cycle)
        self.assertFalse(any(r.get('stage')=='completed' for r in self.c.tasks.deliveries))
        with self.assertRaisesRegex(ValueError,'settle|hold|movement|stopped|cycle'):
            await self.c.tasks.handle(dict(kind='task_observe',run_id=run))
        return run,plan

    async def test_lagging_servo_retains_validated_endpoint_across_three_cycles(self):
        async def lagging(target):
            self.backend.q+=.05*(target-self.backend.q)
            self.backend.grippers+=.05*(self.backend.gripper_target-self.backend.grippers)
        self.backend.command=lagging
        run=await self.begin(desktop=True,cartesian=True,sequential=True)
        for _ in range(3):
            observed=await self.capture(run)
            reply=await self.submit_desktop(run,observed,cartesian=True)
            self.assertTrue(reply['ok'],reply)
            await self.c.operation
            plan=self.c.state.plan
            endpoint=np.asarray(plan['native_target'])
            await self.ticks(math.ceil(plan['duration']*120)+1)
            self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
            np.testing.assert_array_equal(self.c.target,endpoint[np.r_[0:7,8:15]])
            np.testing.assert_array_equal(self.backend.gripper_target,endpoint[[7,15]])
            self.c.tasks.feedback()
            receipts=[r for r in self.c.tasks.deliveries if r.get('stage')=='completed']
            self.assertEqual(1,len(receipts))
            self.assertTrue(receipts[0]['endpoint_error']['settled'])
            self.assertGreaterEqual(receipts[0]['settled_seconds'],.20)
            self.assertLessEqual(receipts[0]['seconds'],8.+1/120+1e-8)
            self.c.tasks.deliveries.clear()
            # The next camera exposure must follow the acknowledged hold.
            await self.ticks(1)

    async def test_small_persistent_joint_offset_completes_without_extending_motion(self):
        run,plan=await self.planned_cycle(continuous=False)
        endpoint=np.asarray(plan['native_target'])
        async def compliant(target):
            self.backend.q=np.asarray(target).copy()
            self.backend.q[6]-=math.radians(.4)
            self.backend.grippers=self.backend.gripper_target.copy()
        self.backend.command=compliant
        await self.ticks(math.ceil(plan['duration']*120)+1)
        self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
        self.c.tasks.feedback()
        completed=next(r for r in self.c.tasks.deliveries if r.get('stage')=='completed')
        self.assertGreater(completed['endpoint_error']['joint_error_deg'],.25)
        self.assertLessEqual(completed['endpoint_error']['joint_error_deg'],.5)
        self.assertLessEqual(completed['endpoint_error']['position_error_mm'],2.)
        self.assertLessEqual(completed['endpoint_error']['orientation_error_deg'],.5)
        self.assertLessEqual(completed['seconds'],8.+1/120+1e-8)
        np.testing.assert_array_equal(self.c.target,endpoint[np.r_[0:7,8:15]])
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)


    async def test_one_second_servo_settling_fits_without_extending_the_eight_second_cycle(self):
        _,plan=await self.planned_cycle(continuous=False)
        self.assertEqual(2,plan['endpoint_hold']['version'])
        self.assertEqual(1.5,plan['endpoint_hold']['seconds'])
        self.assertLessEqual(endpoint_hold(plan),6.5)
        started=self.c.state.started
        def response(*args, full_arm=False, position_mm=None, limits=None):
            ready=self.now-started >= endpoint_hold(plan)+1.05
            return dict(settled=ready,joint_error_deg=.4,position_error_mm=1.,
                orientation_error_deg=.55 if ready else .6557,jaw_error=0.,surface_clearance_m=.009)
        with patch('task_executor.endpoint_response',side_effect=response):
            await self.ticks(math.ceil(plan['duration']*120)+1)
            self.c.tasks.feedback()
        completed=next(r for r in self.c.tasks.deliveries if r.get('stage')=='completed')
        self.assertGreaterEqual(completed['settled_seconds'],.2)
        self.assertLessEqual(completed['seconds'],8.+1/120+1e-8)
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)

    async def test_entering_tolerance_too_late_still_rejects_with_stability_and_last_blocker(self):
        _,plan=await self.planned_cycle(continuous=False)
        started=self.c.state.started
        def response(*args, full_arm=False, position_mm=None, limits=None):
            ready=self.now-started >= plan['duration']-.10
            return dict(settled=ready,joint_error_deg=.494,position_error_mm=1.68,
                orientation_error_deg=.587 if ready else .6557,jaw_error=0.,surface_clearance_m=.0094)
        with patch('task_executor.endpoint_response',side_effect=response):
            await self.ticks(math.ceil(plan['duration']*120))
        rejected=next(r for r in self.c.tasks.deliveries if r.get('stage')=='rejected')
        self.assertIn('requires 0.20 seconds',rejected['reason'])
        self.assertIn('last blocker: hand orientation error 0.656 deg',rejected['reason'])
        self.assertLess(rejected['endpoint_error']['stable_seconds'],.2)
        self.assertFalse(any(r.get('stage')=='completed' for r in self.c.tasks.deliveries))
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)

    async def test_stuck_servo_stops_at_budget_without_another_prediction(self):
        run,plan=await self.planned_cycle()
        self.backend.q=np.asarray(plan['native_target'])[np.r_[0:7,8:15]].copy()
        self.backend.q[6]-=math.radians(.7)
        self.backend.commanded_target = lambda: np.arange(14, dtype=float) / 100
        async def stuck(target):pass
        self.backend.command=stuck
        for _ in range(math.ceil(plan['duration']*120)):
            await self.ticks(1)
            self.c.tasks.feedback()
        self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)
        self.assertIn('did not settle inside the eight-second budget',self.c.state.reason)
        rejected = next(r for r in self.c.tasks.deliveries if r.get('stage')=='rejected')
        samples = rejected['measured_samples']
        self.assertGreater(len(samples), 2)
        self.assertLessEqual(len(samples), 64)
        self.assertTrue(all(len(sample['state']) == 16 and len(sample['target']) == 16 for sample in samples))
        self.assertTrue(all(sample['sdk_target'] == (np.arange(14, dtype=float) / 100).tolist() for sample in samples))
        self.assertTrue(all(0 <= sample['elapsed'] - sample['feedback_elapsed'] <= .1 for sample in samples))
        self.assertFalse(any(r.get('stage')=='completed' for r in self.c.tasks.deliveries))
        received = []
        for _ in range(len(self.c.tasks.deliveries)):
            response = await self.send('task_pulse', run_id=run)
            if response.get('policy'):
                received.append(response['policy'])
        stages = [event.get('stage') for event in received]
        self.assertIn('rejected', stages)
        failure = next(event for event in received if event['kind'] == 'task_failed')
        self.assertIn('did not settle', failure['reason'])
        self.assertLess(stages.index('rejected'), received.index(failure))
        held=self.c.target.copy()
        await self.ticks(120)
        np.testing.assert_array_equal(held,self.c.target)

    async def test_post_hold_verification_identifies_orientation_failure(self):
        run=await self.begin(desktop=True,cartesian=True,continuous=False,sequential=True)
        await self.capture(run)
        current=native(np.asarray(self.c.state.measured),self.backend.grippers).tolist()
        self.c.tasks.cycle=dict(id=self.c.tasks.observation['id'],plan_id='verify-test',
            before=current,target=current,started=self.now-1,stopped=self.now-.1,
            settled=True,settled_since=self.now-.4)
        self.c.state=fixtures.replace(self.c.state,phase='holding')
        bad=dict(settled=False,joint_error_deg=.3,position_error_mm=1.,
                 orientation_error_deg=.651,jaw_error=0.,surface_clearance_m=.009)
        with patch('task_executor.endpoint_response',return_value=bad):
            self.c.tasks.verify_cycle(self.now)
        self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.tasks.run)
        failure=self.c.policy_delivery
        self.assertEqual('task_failed',failure['kind'])
        self.assertIn('hand orientation error 0.651 deg (maximum 0.600 deg)',failure['reason'])

    async def test_orientation_failure_reports_the_actual_limit_and_holds(self):
        _,plan=await self.planned_cycle(continuous=False)
        measured=dict(settled=False,joint_error_deg=.459,position_error_mm=1.19,
                      orientation_error_deg=.651,jaw_error=0.,surface_clearance_m=.009)
        with patch('task_executor.endpoint_response',return_value=measured):
            await self.ticks(math.ceil(plan['duration']*120))
        self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)
        self.assertIn('hand orientation error 0.651 deg (maximum 0.600 deg)',self.c.state.reason)
        self.assertNotIn('joint error',self.c.state.reason)
        rejected=next(r for r in self.c.tasks.deliveries if r.get('stage')=='rejected')
        self.assertIn('hand orientation error',rejected['reason'])
        self.assertEqual(.651,rejected['endpoint_error']['orientation_error_deg'])

    async def test_stationary_tail_tampering_and_missing_contract_are_rejected(self):
        _,plan=await self.planned_cycle()
        for change in ('missing','legacy','timing','position','velocity','acceleration'):
            bad=copy.deepcopy(plan)
            if change=='missing':bad.pop('endpoint_hold')
            elif change=='legacy':bad['endpoint_hold'].update(version=1,seconds=.75)
            elif change=='timing':bad['endpoint_hold']['seconds']=1.
            else:
                key={'position':'path16','velocity':'velocity16','acceleration':'acceleration16'}[change]
                bad[key][-2][0]+=.00001
            with self.subTest(change=change),self.assertRaises(ValueError):validate_bounds(self.backend.model,bad)

    async def test_settling_still_enforces_local_feedback_freshness(self):
        await self.settling_cycle()
        self.c.state=fixtures.replace(self.c.state,seen=self.now-.101)
        await self.c.tick()
        self.assertIn('100 ms',self.c.state.reason)
        self.assertIsNone(self.c.tasks.run)

    async def test_settling_still_enforces_local_watchdog(self):
        await self.settling_cycle()
        self.now+=.051
        await self.c.tick()
        self.assertIn('50 ms',self.c.state.reason)
        self.assertIsNone(self.c.tasks.run)

    async def test_settling_still_enforces_independent_500ms_authority(self):
        from arm_authority import Lease
        await self.settling_cycle()
        self.c.remote_authority.required=True
        self.c.remote_authority.connected=True
        self.c.remote_authority.lease=Lease(str(fixtures.uuid.uuid4()),self.c.state.epoch,self.now)
        await self.c.tick()
        self.assertIn('500 ms',self.c.state.reason)
        self.assertIsNone(self.c.tasks.run)

    async def test_settling_still_enforces_two_degree_tracking(self):
        await self.settling_cycle()
        self.backend.q[6]+=math.radians(2.1)
        await self.c.read_state()
        await self.c.tick()
        self.assertIn('tracking error exceeds 2 degrees',self.c.state.reason)
        self.assertIsNone(self.c.tasks.run)

    async def test_task_tracks_with_selected_limit(self):
        await self.settling_cycle()
        self.c.live_tracking_degrees = 2.5
        self.backend.q[6] += math.radians(2.6)
        await self.c.read_state()
        await self.c.tick()
        self.assertIn("tracking error exceeds 2.5 degrees", self.c.state.reason)
        self.assertIsNone(self.c.tasks.run)

    async def test_old_desktop_cannot_start_unbounded_settling(self):
        await self.prepare('arms',True)
        reply=await self.send('task_begin',run_id=str(fixtures.uuid.uuid4()),source_epoch=self.c.state.epoch,
            execution_strategy='observe_move_hold_v1',execution_intent='one_chunk',desktop_plan_version=1)
        self.assertFalse(reply['ok'])
        self.assertIn('sequential movement budget',reply['error'])
        self.assertIsNone(self.c.tasks.run)




class SequentialBudgetTests(unittest.TestCase):
    class Model:
        def tips(self,q):
            return np.array([[q[0],0.,0.],[q[7],0.,0.]])

    def plan(self,distance=.03):
        duration=8.;motion=6.5
        path=np.zeros((961,16))
        path[:781,0]=np.linspace(0,distance,781)
        path[781:,0]=distance
        return dict(duration=duration,sequential_cycle_version=2,path16=path.tolist(),
                    velocity16=np.zeros_like(path).tolist(),acceleration16=np.zeros_like(path).tolist(),
                    endpoint_hold=dict(version=2,seconds=1.5,motion_seconds=motion))

    def test_new_budget_accepts_thirty_mm_within_eight_seconds(self):
        travel=validate_bounds(self.Model(),self.plan())
        np.testing.assert_allclose(travel,[.03,0.],atol=1e-12)

    def test_overtravel_overtime_and_old_budget_are_rejected(self):
        for field,value in [('duration',8.01),('sequential_cycle_version',1),
                            ('sequential_cycle_version',True),('sequential_cycle_version',None)]:
            plan=self.plan();plan[field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):
                validate_bounds(self.Model(),plan)
        with self.assertRaisesRegex(ValueError,'thirty millimetres'):
            validate_bounds(self.Model(),self.plan(.03001))

    def test_travel_is_cumulative_not_just_endpoint_distance(self):
        plan=self.plan();path=np.asarray(plan['path16'])
        path[:391,0]=np.linspace(0,.016,391)
        path[390:781,0]=np.linspace(.016,0.,391)
        path[781:,0]=0.;plan['path16']=path.tolist()
        with self.assertRaisesRegex(ValueError,'thirty millimetres'):
            validate_bounds(self.Model(),plan)

if __name__=='__main__': unittest.main()
