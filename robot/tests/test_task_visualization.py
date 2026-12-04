import asyncio
import copy
import sys
import tempfile
import unittest
import uuid
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from adapter import Controller, Simulator
from arm_interlock import Interlock
from app_planner_fixture import plan
from arm_model import Model
from arm_server import ArmController, SimulatedArms
from native_actions import native


class VisualizationTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.now = 100.
        self.interlock = Interlock(Path(self.directory.name) / "session", clock=lambda: self.now)
        base = Controller(Simulator(), clock=lambda: self.now)
        base.interlock = self.interlock
        base.tick()
        self.backend = SimulatedArms()
        self.controller = ArmController(self.backend, self.interlock, clock=lambda: self.now)
        await self.controller.claim()
        await self.controller.read_state()
        self.sequence = 0
        self.request = str(uuid.uuid4())
        self.cameras = []
        for slot in ("overhead", "left_arm", "right_arm"):
            self.interlock.publish_snapshot(".camera-" + slot, dict(
                live=True, seen=self.now, source_id=slot, history=[dict(sequence=1, seen=self.now)]))
            self.cameras.append(dict(slot=slot, source_id=slot, sequence=1))

    async def asyncTearDown(self):
        await self.controller.release()
        self.directory.cleanup()

    async def send(self, kind, **fields):
        self.sequence += 1
        return await self.controller.handle(dict(
            version=1, generation=self.controller.state.generation, epoch=self.controller.state.epoch,
            sequence=self.sequence, kind=kind, can_move=False, age_ms=999,
            request_id=self.request, **fields))

    async def observe(self, **fields):
        reply = await self.send("task_visualize_observe", cameras=self.cameras, **fields)
        self.assertTrue(reply["ok"], reply["error"])
        return reply["policy"]["observation"]

    def actions(self, observation):
        start = np.array(observation["state"])
        end = start.copy()
        end[0] += .02
        return np.linspace(start, end, 33)[1:].tolist()

    async def test_solved_preview_has_no_actuation_or_plan_identity(self):
        await self.controller.planner_warmup
        from tip_height import VERSION, MARGIN, GEOMETRY_ID
        obs=await self.observe(minimum_tip_height=-.5,tip_height_version=VERSION,gripper_surface_margin=MARGIN,
                               gripper_surface_geometry=GEOMETRY_ID,solved_joint_version=1,solved_joint_limits=dict(velocity=.05,acceleration=.1,tip=.02,elbow=.025))
        before=self.backend.q.copy()
        chunk=dict(solved_joint_version=1,joint_order=self.backend.model.names[:7]+["left_gripper"]+self.backend.model.names[7:]+["right_gripper"],source_count=32,solved_count=29,rows=self.actions(obs)[:29],
                   run_id=self.request,observation_id=obs["id"],model_id=obs["model_id"],profile_id=obs["profile_id"],parent_plan_id=None)
        reply=await self.send("task_visualize_predict",observation_id=obs["id"],solved_chunk=chunk)
        self.assertTrue(reply["ok"],reply)
        await self.controller.tasks.visualization_job
        result=self.controller.policy_delivery
        self.assertEqual("task_visualization_ready",result["kind"],result)
        self.assertEqual(33,len(result["preview"]["links"]))
        self.assertNotIn("path16",result["preview"])
        self.assertIsNone(self.controller.state.plan)
        np.testing.assert_array_equal(before,self.backend.q)

    async def test_visualization_uses_readonly_arms_without_table_or_motion_authority(self):
        before = self.backend.q.copy()
        observation = await self.observe()
        reply = await self.send("task_visualize_predict", observation_id=observation["id"], actions=self.actions(observation))
        self.assertTrue(reply["ok"], reply["error"])
        await self.controller.tasks.visualization_job
        event = self.controller.policy_delivery
        self.assertEqual("task_visualization_ready", event["kind"])
        self.assertTrue(event["preview"]["visualization_only"])
        self.assertEqual(33, len(event["preview"]["links"]))
        self.assertEqual("readonly", self.controller.state.phase)
        self.assertFalse(self.backend.enabled)
        self.assertFalse(self.controller.policy_initialized)
        self.assertIsNone(self.controller.state.plan)
        self.assertIsNone(self.controller.tasks.run)
        np.testing.assert_array_equal(before, self.backend.q)
        for key in ("id", "digest", "path", "path16", "workspace"):
            self.assertNotIn(key, event["preview"])
        result = await self.send("task_execute", run_id=self.request, plan_id=self.request, digest="a" * 64)
        self.assertFalse(result["ok"])
        self.assertFalse(self.backend.enabled)

    async def test_stop_cancels_visualization_and_late_prediction(self):
        observation = await self.observe()
        await self.send("stop")
        reply = await self.send("task_visualize_predict", observation_id=observation["id"], actions=self.actions(observation))
        self.assertFalse(reply["ok"])
        self.assertIsNone(self.controller.state.plan)
        self.assertFalse(self.backend.enabled)

    async def test_cartesian_preview_crosses_fsharp_and_independent_audit_without_authority(self):
        observation=await self.observe(preview_strategy='observe_move_hold_v1')
        def tools(row):
            frames=self.backend.model.transforms(np.r_[row[:7],row[8:15]])
            return [frames[side+'_gripper'] for side in ('left','right')]
        anchors=tools(observation['state'])
        def encode(frames,row):
            return [v for t,jaw in zip(frames,(row[7],row[15])) for v in [*t[:3,3],*t[:3,0],*t[:3,1],jaw]]
        rows=[encode([np.linalg.inv(a)@b for a,b in zip(anchors,tools(row))],row)
              for row in self.actions(observation)]
        binding=dict(version=1,representation='axol_cartesian_tools_v1',contract_id='a'*64,
            geometry_id=self.backend.model.id,observation_id=observation['id'],capture_time_s=observation['seen'],
            anchor=encode(anchors,observation['state']),actions=rows)
        reply=await self.send('task_visualize_predict',observation_id=observation['id'],actions=rows,cartesian=binding)
        self.assertTrue(reply['ok'],reply['error'])
        await self.controller.tasks.visualization_job
        event=self.controller.policy_delivery
        self.assertEqual('task_visualization_ready',event['kind'],event)
        self.assertEqual('preview_only',event['preview']['cartesian_ik']['execution'])
        self.assertEqual('measured',event['preview']['cartesian_ik']['ik_reference'])
        self.assertTrue(event['preview']['cartesian_validation']['accepted'],event['preview']['cartesian_validation'])
        self.assertLessEqual(event['preview']['duration'],8.)
        self.assertIn('cartesian_validation',event['preview'])
        self.assertFalse(self.backend.enabled)
        self.assertIsNone(self.controller.state.plan)
        self.assertIsNone(self.controller.tasks.run)

    async def test_unknown_preview_strategy_rejects_without_authority(self):
        reply=await self.send('task_visualize_observe', cameras=self.cameras, preview_strategy='unknown')
        self.assertFalse(reply['ok'])
        self.assertFalse(self.backend.enabled)
        self.assertIsNone(self.controller.state.plan)
        self.assertIsNone(self.controller.tasks.run)

    async def test_measured_preview_rejects_unbound_table_without_enabling(self):
        reply = await self.send('task_visualize_observe', cameras=self.cameras,
            table_mode='measured', workspace=dict(height=.5,near=.3,far=.8,right=-.5,left=.5))
        self.assertFalse(reply['ok'])
        self.assertIn('fresh table measurements',reply['error'])
        self.assertFalse(self.backend.enabled)
        self.assertIsNone(self.controller.state.plan)

    async def test_missing_or_stale_cameras_never_enable_or_change_epoch(self):
        epoch = self.controller.state.epoch
        self.now += 1
        reply = await self.send("task_visualize_observe", cameras=self.cameras)
        self.assertFalse(reply["ok"])
        self.assertEqual(epoch, self.controller.state.epoch)
        self.assertFalse(self.backend.enabled)
        self.assertIsNone(self.controller.tasks.run)

    async def test_transferred_display_snapshot_does_not_relax_execution_freshness(self):
        captured = self.now
        self.now += 1.
        base = Controller(Simulator(), clock=lambda: self.now)
        base.interlock = self.interlock
        base.tick()
        for camera in self.cameras:
            self.interlock.publish_snapshot(".camera-"+camera["slot"], dict(
                live=True,seen=self.now,source_id=camera["source_id"],
                history=[dict(sequence=1,seen=captured),dict(sequence=2,seen=self.now)]))
        await self.controller.read_state()
        with self.assertRaisesRegex(ValueError, "Frozen policy camera frame expired"):
            self.controller.check_policy_cameras(self.cameras)
        observation = await self.observe()
        self.assertEqual(captured, observation["seen"])
        self.assertFalse(self.backend.enabled)
        self.assertIsNone(self.controller.tasks.run)

    async def test_display_geometry_cannot_replace_required_execution_workspace(self):
        observation = await self.observe()
        value = dict(start=list(self.backend.q), action=dict(
            kind="task_visualization", state=observation["state"], actions=self.actions(observation)))
        preview = plan(value, True)
        self.assertEqual(18, len(preview["links"][0]))
        for kind in ("task_policy", "task_return"):
            executable = copy.deepcopy(value)
            executable["action"]["kind"] = kind
            with self.assertRaises((ValueError, KeyError)):
                plan(executable, True)

    async def test_display_can_illustrate_out_of_range_grippers_without_certifying_targets(self):
        observation = await self.observe()
        actions = self.actions(observation)
        actions[-1][7] = 1.01
        value = dict(start=list(self.backend.q), action=dict(
            kind="task_visualization", state=observation["state"], actions=actions))
        result = plan(value, True)
        self.assertTrue(result["visualization_only"])
        self.assertNotIn("path16", result)
        from native_actions import validate_native
        with self.assertRaisesRegex(ValueError, "Grippers"):
            validate_native(self.backend.model, actions[-1])
        actions[-1][0] = float("nan")
        with self.assertRaisesRegex(ValueError, "finite|JSON compliant"):
            plan(value, True)



class VisualizationSideIdentityTests(unittest.TestCase):
    # Model-only crossed-hand pose; never submitted to any robot controller.
    crossed_pose = (2.9585518, -.044209, -.5140381, 1.9298017, -1.5970572,
                    -.8267003, 1.1823764, -1.7843624, 2.9014273, -1.5692977,
                    -1.3598721, -1.4792257, .7147999, .5399977)

    def test_crossed_pose_places_hands_on_opposite_sides_without_swapping_shoulders(self):
        model = Model()
        q = np.asarray(self.crossed_pose)
        frames = model.transforms(q)
        left, right = model.tips(q)
        left_root, right_root = (frames[side + "_s2"][:3, 3] for side in ("left", "right"))
        self.assertLess(np.dot(left - right, left_root - right_root), 0.)

    def test_named_arm_identity_survives_starting_pose_and_unilateral_motion(self):
        model = Model()
        zero = model.transforms(np.zeros(14))
        roots = np.array([zero[side + "_s2"][:3, 3] for side in ("left", "right")])
        for q in (np.zeros(14), np.asarray(self.crossed_pose)):
            for channel, moving, stationary in ((0, slice(0, 9), slice(9, 18)),
                                                (8, slice(9, 18), slice(0, 9))):
                with self.subTest(channel=channel, crossed=bool(np.any(q))):
                    start = native(q, [1., 1.])
                    actions = np.tile(start, (32, 1))
                    actions[:, channel] += np.linspace(.01, .2, 32)
                    result = plan(dict(start=q.tolist(), action=dict(
                        kind="task_visualization", state=start.tolist(), actions=actions.tolist())), True)
                    geometry = np.asarray(result["links"])
                    np.testing.assert_allclose(geometry[:, [0, 9]], np.tile(roots, (33, 1, 1)), atol=1e-12)
                    np.testing.assert_allclose(geometry[-1, stationary], geometry[0, stationary], atol=1e-12)
                    self.assertGreater(np.linalg.norm(geometry[-1, moving] - geometry[0, moving]), 1e-4)
