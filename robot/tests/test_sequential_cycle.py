"""Sequential execution tests use the simulated backend and independent acceptance."""
import copy
import asyncio
import math
import unittest
import numpy as np
import test_continuous_executor as fixtures
from sequential_cycle import strategy, ordered_rows, progress_outcome, validate_bounds
from native_actions import native


class ProgressTests(unittest.TestCase):
    def outcome(self, command, actual):
        return dict(commanded=dict(features=command), achieved=dict(features=actual))

    def test_no_response_and_no_op_stop_after_three_not_two(self):
        stalled = self.outcome([2., 0.], [0., 0.])
        self.assertIsNone(progress_outcome([stalled]*2))
        self.assertEqual('Robot did not follow the target', progress_outcome([stalled]*3))
        self.assertIn('No feasible movement', progress_outcome([self.outcome([0.], [0.])]*3))

    def test_jaw_and_orientation_only_progress_are_not_rejected(self):
        for slot in (3, 6, 10, 13):
            delta=np.zeros(14);delta[slot]=2.
            self.assertIsNone(progress_outcome([self.outcome(delta,delta)]*3))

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
        self.assertLessEqual(plan['duration'],4.)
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
        self.assertIn('three rejected cycles',receipts[-1]['reason'])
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
            before=initial,target=initial,started=self.now-1,stopped=self.now-.3)
        self.c.tasks.verify_cycle(self.now)
        receipts=list(self.c.tasks.deliveries)
        self.assertEqual('completed',receipts[-2]['stage'])
        self.assertEqual('task_failed',receipts[-1]['kind'])
        self.assertIn('No feasible movement',receipts[-1]['reason'])
        self.assertIsNone(self.c.tasks.run)
        self.assertEqual(0,self.c.state.last_authority)


if __name__=='__main__': unittest.main()
