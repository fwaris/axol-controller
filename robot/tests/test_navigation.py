import math
from pathlib import Path
import sys
import tempfile
import unittest
import uuid
from dataclasses import replace
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from adapter import Controller, Simulator, Motion
from arm_interlock import Interlock
from arm_server import ArmController, SimulatedArms


class NavigationTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.now = 10.
        self.interlock = Interlock(str(Path(self.temp.name)/'session'), lambda: self.now)
        self.driver = Simulator()
        self.base = Controller(self.driver, lambda: self.now)
        self.base.interlock = self.interlock
        self.base.claim()
        self.base.tick()
        self.backend = SimulatedArms()
        self.arms = ArmController(self.backend, self.interlock, lambda: self.now)
        await self.arms.claim()
        self.interlock.enter()
        await self.arms.enable()
        self.pose = str(uuid.uuid4())
        self.camera = str(uuid.uuid4())
        self.proposal = str(uuid.uuid4())
        self.seq = 0
        self.arm_seq = 0
        self.publish_camera()
        result = await self.arm_send('navigation_hold', pose_id=self.pose,
                                     model_id=self.backend.model.id, target=self.backend.q.tolist())
        self.assertTrue(result['ok'], result)
        await self.arms.tick()
        self.assertTrue((await self.send('navigation_prepare', arm_generation=self.arms.state.generation, pose_id=self.pose))['ok'])
        self.assertFalse(self.base.armed)
        self.assertEqual(Motion(), self.driver.requested)

    async def asyncTearDown(self):
        await self.arms.release()

    def publish_camera(self, sequence=1, seen=None, source=None, live=True):
        self.interlock.publish_snapshot('.camera-left_arm', {
            'live': live, 'seen': self.now if seen is None else seen,
            'source_id': self.camera if source is None else source,
            'history': [{'sequence': sequence, 'seen': self.now if seen is None else seen}]})

    async def fresh(self):
        await self.arms.read_state()
        await self.arms.tick()
        self.publish_camera()

    async def arm_send(self, kind, **fields):
        self.arm_seq += 1
        return await self.arms.handle(dict(version=1, generation=self.arms.state.generation,
            sequence=self.arm_seq, epoch=self.arms.state.epoch, kind=kind, **fields))

    async def send(self, kind, **fields):
        self.seq += 1
        return await self.base.handle(dict(version=1, generation=self.base.generation,
            sequence=self.seq, epoch=self.base.epoch, kind=kind, **fields))

    def start_fields(self, action='forward'):
        return dict(proposal_id=self.proposal, arm_generation=self.arms.state.generation,
                    pose_id=self.pose, camera_source=self.camera, camera_sequence=1,
                    age_ms=0, can_move=True, action=action)

    async def test_bounded_step_holds_arms_and_parks_at_deadline(self):
        original = self.backend.q.copy()
        self.assertTrue((await self.send('navigation_start', **self.start_fields()))['ok'])
        for elapsed in (.1, .2, .3, .4, .499):
            self.now = 10 + elapsed
            await self.fresh()
            self.assertTrue((await self.send('navigation_pulse', proposal_id=self.proposal, age_ms=0, can_move=True))['ok'])
            self.base.tick()
            self.assertEqual(Motion(.05, 0, 0), self.driver.requested)
        self.now = 10.5
        await self.fresh()
        self.base.tick()
        self.assertFalse(self.base.armed)
        self.assertTrue(self.driver.parked)
        self.assertEqual(Motion(), self.driver.requested)
        np.testing.assert_array_equal(original, self.backend.q)
        reply = await self.send('navigation_pulse', proposal_id=self.proposal, age_ms=0, can_move=True)
        self.assertFalse(reply['ok'])

    async def test_forward_left_right_are_fixed_single_axis_demands(self):
        for action, expected in [('forward', Motion(.05, 0, 0)), ('turn_left', Motion(0, 0, .05)), ('turn_right', Motion(0, 0, -.05))]:
            self.proposal = str(uuid.uuid4())
            result = await self.send('navigation_start', **self.start_fields(action))
            self.assertTrue(result['ok'], result)
            self.base.tick()
            self.assertEqual(expected, self.driver.requested)
            await self.send('stop')

    async def test_camera_source_pose_and_arm_generation_are_bound(self):
        for field in ('camera_source', 'pose_id', 'arm_generation'):
            fields = self.start_fields()
            fields[field] = str(uuid.uuid4())
            reply = await self.send('navigation_start', **fields)
            self.assertFalse(reply['ok'])
            self.assertFalse(self.base.armed)

    async def test_observation_and_live_capture_have_separate_expiry(self):
        camera = self.interlock.read_snapshot('.camera-left_arm')
        camera['history'][0]['seen'] = self.now-5.01
        self.interlock.publish_snapshot('.camera-left_arm', camera)
        self.assertFalse((await self.send('navigation_start', **self.start_fields()))['ok'])
        self.publish_camera(seen=self.now-.501)
        self.assertFalse((await self.send('navigation_start', **self.start_fields()))['ok'])
        self.publish_camera(sequence=2)
        self.assertFalse((await self.send('navigation_start', **self.start_fields()))['ok'])

    async def test_ui_stall_expires_before_delayed_pulse(self):
        self.assertTrue((await self.send('navigation_start', **self.start_fields()))['ok'])
        self.now += .151
        await self.fresh()
        reply = await self.send('navigation_pulse', proposal_id=self.proposal, age_ms=0, can_move=True)
        self.assertFalse(reply['ok'])
        self.assertFalse(self.base.armed)
        self.assertEqual(Motion(), self.driver.requested)

    async def test_stale_arms_stop_base_even_with_fresh_ui_and_camera(self):
        await self.send('navigation_start', **self.start_fields())
        self.now += .101
        self.publish_camera()
        self.base.tick()
        self.assertFalse(self.base.armed)
        self.assertIn('arm telemetry', self.base.reason)

    async def test_arm_drift_and_fault_revoke_navigation(self):
        for fault in (False, True):
            state = self.interlock.read_snapshot('.navigation')
            state['phase'] = 'navigation'
            state['fault'] = None
            state['error_rad'] = 0
            self.interlock.publish_snapshot('.navigation', state)
            self.proposal = str(uuid.uuid4())
            self.assertTrue((await self.send('navigation_start', **self.start_fields()))['ok'])
            state['fault'] = 'motor fault' if fault else None
            state['error_rad'] = 0 if fault else math.radians(2.01)
            self.interlock.publish_snapshot('.navigation', state)
            self.base.tick()
            self.assertFalse(self.base.armed)
            self.assertEqual(Motion(), self.driver.requested)

    async def test_stop_consumes_proposal_and_reconnect_never_resumes(self):
        await self.send('navigation_start', **self.start_fields())
        await self.send('stop')
        self.assertFalse((await self.send('navigation_start', **self.start_fields()))['ok'])
        old_generation = self.base.generation
        self.base.release(old_generation)
        self.base.claim()
        fields = dict(version=1, generation=old_generation, sequence=999, epoch=self.base.epoch,
                      kind='navigation_start', **self.start_fields())
        self.assertFalse((await self.base.handle(fields))['ok'])
        self.assertFalse(self.base.armed)

    async def test_keyboard_and_arm_plans_cannot_override_navigation(self):
        self.assertFalse((await self.send('arm', neutral=True))['ok'])
        self.assertTrue((await self.send('navigation_start', **self.start_fields()))['ok'])
        self.assertFalse((await self.send('sample', deadman=True, forward=.2, left=0, counterclockwise=0))['ok'])
        reply = await self.arm_send('plan', action={'kind': 'hold'})
        self.assertFalse(reply['ok'])
        self.base.tick()
        self.assertFalse(self.base.armed)

    async def test_exit_navigation_requires_stationary_base(self):
        await self.send('navigation_start', **self.start_fields())
        self.base.tick()
        self.assertFalse((await self.arm_send('exit_navigation'))['ok'])
        self.assertEqual('holding', self.arms.state.phase)
        self.base.tick()
        self.assertFalse(self.base.armed)

    async def test_invalid_directions_ui_values_and_sequences_fail_closed(self):
        for change in ({'action': 'reverse'}, {'action': 'strafe'}, {'age_ms': 101}, {'age_ms': float('nan')}, {'can_move': False}, {'camera_sequence': True}):
            fields = dict(self.start_fields(), **change)
            self.assertFalse((await self.send('navigation_start', **fields))['ok'])
            self.assertFalse(self.base.armed)
        self.assertTrue((await self.send('navigation_start', **self.start_fields()))['ok'])
        replay = dict(version=1, generation=self.base.generation, sequence=self.seq,
                      epoch=self.base.epoch, kind='navigation_pulse', proposal_id=self.proposal,
                      age_ms=0, can_move=True)
        self.assertFalse((await self.base.handle(replay))['ok'])
        self.assertFalse(self.base.armed)

    async def test_camera_fault_and_generation_change_stop_active_step(self):
        for live in (False, True):
            self.publish_camera()
            self.proposal = str(uuid.uuid4())
            self.assertTrue((await self.send('navigation_start', **self.start_fields()))['ok'])
            self.publish_camera(live=live, source=str(uuid.uuid4()) if live else self.camera)
            self.base.tick()
            self.assertFalse(self.base.armed)

    async def test_arm_pose_must_be_reached_and_model_must_match(self):
        await self.arm_send('exit_navigation')
        altered = self.backend.q.copy()
        altered[3] += math.radians(3)
        reply = await self.arm_send('navigation_hold', pose_id=self.pose,
                                   model_id=self.backend.model.id, target=altered.tolist())
        self.assertFalse(reply['ok'])
        reply = await self.arm_send('navigation_hold', pose_id=self.pose,
                                   model_id='wrong', target=self.backend.q.tolist())
        self.assertFalse(reply['ok'])
        self.assertFalse(self.base.armed)
