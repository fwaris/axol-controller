import asyncio
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json
import math
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch, MagicMock, AsyncMock
import types

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app_planner_fixture import plan
from arm_model import Model, RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED, MEASURED_LIMIT_TOLERANCE, SUFFIXES
from arm_server import ArmController, SimulatedArms, HardwareArms, PlanningSession, serve
from arm_interlock import Interlock, open_base_snapshot
from adapter import Controller, Simulator
import session


class PlannerTests(unittest.TestCase):
    def test_each_joint_step_preserves_other_joints_and_motion_limits(self):
        backend = SimulatedArms()
        for side, offset in (("left", 0), ("right", 7)):
            for joint, name in enumerate(backend.model.names[offset:offset+7]):
                for sign in (-1, 1):
                    with self.subTest(side=side, joint=name, sign=sign):
                        delta = sign * math.radians(1)
                        result = plan({"start": backend.q.tolist(), "action": {
                            "kind": "joint", "side": side, "joint": name.split("_", 1)[1], "delta_rad": delta}}, True)
                        path = np.asarray(result["path"])
                        selected = offset + joint
                        other = [index for index in range(14) if index != selected]
                        np.testing.assert_array_equal(path[:, other], np.tile(backend.q[other], (len(path), 1)))
                        self.assertAlmostEqual(backend.q[selected] + delta, result["target"][selected])
                        velocity = np.diff(path, axis=0) * RATE
                        accel = np.diff(np.vstack((np.zeros((1, 14)), velocity, np.zeros((1, 14)))), axis=0) * RATE
                        self.assertLessEqual(np.abs(velocity).max(), MAX_VEL + 1e-6)
                        self.assertLessEqual(np.abs(accel).max(), MAX_ACCEL + 1e-6)
                        tips = np.asarray([backend.model.tips(q) for q in path])
                        self.assertLessEqual(np.linalg.norm(np.diff(tips, axis=0), axis=2).max() * RATE, MAX_TIP_SPEED + 1e-6)
                        self.assertTrue(np.all(path >= backend.model.limits[:, 0]))
                        self.assertTrue(np.all(path <= backend.model.limits[:, 1]))

    def test_joint_steps_reject_invalid_input_and_outward_boundary_targets(self):
        backend = SimulatedArms()
        action = {"kind": "joint", "side": "left", "joint": "elbow", "delta_rad": .01}
        for delta in (0, False, "0.01", float("nan"), float("inf"), math.radians(5.001)):
            with self.subTest(delta=delta), self.assertRaises(ValueError):
                plan({"start": backend.q.tolist(), "action": dict(action, delta_rad=delta)}, True)
        for changes in ({"side": "both"}, {"joint": "gripper"}, {"joint": 3}):
            with self.assertRaises(ValueError):
                plan({"start": backend.q.tolist(), "action": dict(action, **changes)}, True)
        q = backend.q.copy()
        q[3] = -math.radians(.030)
        with self.assertRaisesRegex(ValueError, "Joint limit|joint limits"):
            plan({"start": q.tolist(), "action": dict(action, delta_rad=-math.radians(1))}, True)
        result = plan({"start": q.tolist(), "action": dict(action, delta_rad=math.radians(1))}, True)
        self.assertEqual(0.0, result["start"][3])
        self.assertAlmostEqual(math.radians(1), result["target"][3])

    def test_translation_preserves_other_arm_orientation_and_limits(self):
        backend = SimulatedArms()
        q = backend.q
        for side, index in (("left", 0), ("right", 1)):
            result = plan({"start": q.tolist(), "action": {"kind": "translate", "side": side, "delta": [0, 0, .02]}}, True)
            path = np.asarray(result["path"])
            other = slice((1-index)*7, (2-index)*7)
            np.testing.assert_allclose(path[:, other], np.tile(q[other], (len(path), 1)))
            np.testing.assert_allclose(np.asarray(result["tip_target"])[index]-np.asarray(result["tip_start"])[index], [0,0,.02], atol=.005)
            velocity = np.diff(path, axis=0)*RATE
            accel = np.diff(np.vstack((np.zeros((1,14)), velocity, np.zeros((1,14)))), axis=0)*RATE
            self.assertLessEqual(np.abs(velocity).max(), MAX_VEL+1e-6)
            self.assertLessEqual(np.abs(accel).max(), MAX_ACCEL+1e-6)
            tips = np.asarray([backend.model.tips(p) for p in path])
            self.assertLessEqual(np.linalg.norm(np.diff(tips,axis=0),axis=2).max()*RATE, MAX_TIP_SPEED+1e-6)

    def test_invalid_actions_and_wrong_model_rejected(self):
        backend = SimulatedArms()
        actions = [{"kind":"translate", "side":"both", "delta":[0,0,.02]},
                   {"kind":"translate", "side":"left", "delta":[0,0,.11]},
                   {"kind":"translate", "side":"left", "delta":[0,0,float("nan")]},
                   {"kind":"saved", "model_id":"wrong", "target":backend.q.tolist()},
                   {"kind":"grasp"}]
        for action in actions:
            with self.assertRaises(ValueError): plan({"start":backend.q.tolist(),"action":action}, True)
        invalid = backend.q.copy(); invalid[0] = 99
        with self.assertRaises(ValueError): backend.model.validate(invalid)

    def test_saved_pose_and_hold(self):
        backend = SimulatedArms()
        target = backend.q.copy(); target[0] += .01
        result = plan({"start":backend.q.tolist(),"action":{"kind":"saved", "model_id":backend.model.id, "target":target.tolist()}}, True)
        np.testing.assert_allclose(result["target"], target)
        hold = plan({"start":backend.q.tolist(),"action":{"kind":"hold"}}, True)
        np.testing.assert_array_equal(hold["start"], hold["target"])

    def test_boundary_readings_are_projected_without_expanding_command_limits(self):
        backend = SimulatedArms()
        for joint in range(14):
            for edge, sign in ((0, -1), (1, 1)):
                with self.subTest(joint=joint, edge=edge):
                    q = backend.q.copy()
                    q[joint] = backend.model.limits[joint, edge] + sign * math.radians(.030)
                    backend.model.validate_measured(q)
                    with self.assertRaisesRegex(ValueError, "Joint limit|joint limits|boundary allowance"):
                        backend.model.validate(q)
                    hold = plan({"start": q.tolist(), "action": {"kind": "hold"}}, True)
                    bounded = np.clip(q, backend.model.limits[:, 0], backend.model.limits[:, 1])
                    np.testing.assert_array_equal(hold["start"], bounded)
                    np.testing.assert_array_equal(hold["target"], bounded)
                    self.assertEqual(("left" if joint<7 else "right")+"_"+SUFFIXES[joint%7], hold["boundary_adjustments"][0]["joint"])
                    for point in hold["path"]:
                        backend.model.validate(np.asarray(point))
                    saved, adjustments = backend.model.planning_pose(q, "saved target")
                    np.testing.assert_array_equal(saved, bounded)
                    self.assertEqual("saved target", adjustments[0]["source"])
                    np.testing.assert_array_equal(q[joint], backend.model.limits[joint, edge] + sign * math.radians(.030))
                    q[joint] = backend.model.limits[joint, edge] + sign * MEASURED_LIMIT_TOLERANCE
                    backend.model.validate_measured(q)
                    backend.model.validate(backend.model.planning_pose(q, "start")[0])
                    q[joint] = backend.model.limits[joint, edge] + sign * math.radians(.201)
                    with self.assertRaisesRegex(ValueError, "Joint limit|joint limits|boundary allowance"):
                        backend.model.validate_measured(q)
                    with self.assertRaisesRegex(ValueError, "Joint limit|joint limits|boundary allowance"):
                        plan({"start": q.tolist(), "action": {"kind": "hold"}}, True)
                    with self.assertRaisesRegex(ValueError, "Joint limit|joint limits|boundary allowance"):
                        plan({"start": backend.q.tolist(), "action": {"kind": "saved",
                             "model_id": backend.model.id, "target": q.tolist()}}, True)

    def test_translation_and_saved_pose_plan_from_a_small_encoder_offset(self):
        backend = SimulatedArms()
        q = backend.q.copy()
        q[3] = backend.model.limits[3, 0] - math.radians(.030)
        goal = q.copy()
        goal[10] -= .01
        actions = [{"kind": "translate", "side": "right", "delta": [0, 0, .01]},
                   {"kind": "saved", "model_id": backend.model.id, "target": goal.tolist()}]
        for action in actions:
            with self.subTest(action=action["kind"]):
                result = plan({"start": q.tolist(), "action": action}, True)
                path = np.asarray(result["path"])
                self.assertEqual(0.0, result["start"][3])
                np.testing.assert_array_equal(path[:, :7], np.tile(result["start"][:7], (len(path), 1)))
                self.assertTrue(np.all(path >= backend.model.limits[:, 0]))
                self.assertTrue(np.all(path <= backend.model.limits[:, 1]))
                velocity = np.diff(path, axis=0) * RATE
                accel = np.diff(np.vstack((np.zeros((1, 14)), velocity, np.zeros((1, 14)))), axis=0) * RATE
                self.assertLessEqual(np.abs(velocity).max(), MAX_VEL + 1e-6)
                self.assertLessEqual(np.abs(accel).max(), MAX_ACCEL + 1e-6)
                if action["kind"] == "saved":
                    self.assertEqual("saved target", result["boundary_adjustments"][1]["source"])

    def test_measured_tolerance_still_requires_finite_fourteen_joint_values(self):
        model = Model()
        for q in (np.zeros(13), np.full(14, float("nan")), np.full(14, float("inf"))):
            with self.assertRaisesRegex(ValueError, "Invalid joint vector"):
                model.validate_measured(q)
            with self.assertRaisesRegex(ValueError, "Invalid joint vector"):
                model.planning_pose(q, "start")


class InterlockSnapshotTests(unittest.TestCase):
    def test_concurrent_publication_keeps_snapshots_readable_and_coherent(self):
        with tempfile.TemporaryDirectory() as directory:
            interlock = Interlock(Path(directory)/"session")
            status = dict(armed=False, fault=None, requested=dict(forward=0, left=0, yaw=0),
                          enabled=False, parked=False)
            interlock.publish_base(dict(status, generation=0, payload=[0]*32))
            started = threading.Barrier(4)

            def publish():
                started.wait()
                for generation in range(1, 2001):
                    interlock.publish_base(dict(status, generation=generation, payload=[generation]*32))

            def read():
                started.wait()
                successful = 0
                for _ in range(4000):
                    try:
                        with open_base_snapshot(interlock.prefix.with_suffix(".base")) as snapshot:
                            state = json.load(snapshot)
                    except OSError as error:
                        # Windows rename can outlast the bounded 5 ms reopen
                        # window under contention. Production fails closed on
                        # that result; only successfully opened generations
                        # can be checked for publication coherence here.
                        if getattr(error, "winerror", None) not in (2, 32, 303):
                            raise
                        continue
                    self.assertEqual([state["generation"]]*32, state["payload"])
                    successful += 1
                self.assertGreater(successful, 0)

            with ThreadPoolExecutor(max_workers=4) as executor:
                jobs = [executor.submit(publish)] + [executor.submit(read) for _ in range(3)]
                for job in jobs:
                    job.result(timeout=30)
            with open_base_snapshot(interlock.prefix.with_suffix(".base")) as snapshot:
                self.assertEqual(2000, json.load(snapshot)["generation"])

    def test_unreadable_snapshot_never_reuses_previous_stationary_status(self):
        with tempfile.TemporaryDirectory() as directory:
            interlock = Interlock(Path(directory)/"session")
            interlock.publish_base(dict(armed=False, fault=None,
                requested=dict(forward=0, left=0, yaw=0), enabled=False, parked=False))
            self.assertTrue(interlock.stationary())
            with patch("arm_interlock.open_base_snapshot", side_effect=OSError("Snapshot unavailable")):
                self.assertFalse(interlock.stationary())
                self.assertIn("Base status unavailable", interlock.stationary_error())

    def test_opened_snapshot_does_not_block_atomic_replacement(self):
        with tempfile.TemporaryDirectory() as directory:
            now = 100.0
            interlock = Interlock(Path(directory)/"session", clock=lambda:now)
            status = dict(armed=False, fault=None, requested=dict(forward=0, left=0, counterclockwise=0), enabled=False, parked=False)
            interlock.publish_base(status)
            with open_base_snapshot(interlock.prefix.with_suffix(".base")) as snapshot:
                interlock.publish_base(dict(status, armed=True))
                self.assertFalse(json.load(snapshot)["armed"])
                self.assertEqual("Base is armed", interlock.stationary_error())
                self.assertFalse(interlock.stationary())
            interlock.publish_base(status)
            self.assertTrue(interlock.stationary())
            now += .150
            self.assertFalse(interlock.stationary())


class ControllerTests(unittest.IsolatedAsyncioTestCase):
    async def test_idle_guard_edit_reaches_next_plan_in_same_generation(self):
        await self.enable()
        generation = self.controller.state.generation
        guards = dict(tracking_tenths=15, endpoint_degrees=.35, elbow_speed=.025)
        reply = await self.send("guarded_plan", action={"kind": "hold"}, **guards)
        self.assertTrue(reply["ok"], reply["error"])
        await self.controller.operation
        self.assertEqual(generation, self.controller.state.generation)
        self.assertEqual("ready", self.controller.state.phase)
        self.assertEqual(1.5, self.controller.live_tracking_degrees)
        self.assertEqual(.35, self.controller.tasks.endpoint_joint_tolerance)
        self.assertEqual(.025, self.controller.planning_session.elbow_speed)
        invalid = await self.send("guarded_plan", action={"kind": "hold"}, **dict(guards, tracking_tenths=25, endpoint_degrees=float("nan")))
        self.assertFalse(invalid["ok"])
        self.assertEqual(1.5, self.controller.live_tracking_degrees)
        self.assertEqual(.35, self.controller.tasks.endpoint_joint_tolerance)

    async def test_repeated_plans_reuse_worker_but_disconnect_discards_it(self):
        await self.enable()
        for _ in range(2):
            self.assertTrue((await self.send("plan", action={"kind": "hold"}))["ok"])
            await self.controller.operation
            self.assertEqual("ready", self.controller.state.phase)
            process = self.controller.planning_session.process
            if _ == 0:
                first = process
            else:
                self.assertIs(first, process)
        await self.controller.release()
        self.assertIsNotNone(first.returncode)
        self.assertIsNone(self.controller.planning_session.process)

    async def test_cancel_discards_worker_and_old_reply_cannot_create_new_plan(self):
        await self.enable()
        pending = asyncio.Event()
        async def stalled(request):
            pending.set()
            await asyncio.sleep(10)
            return {"ok": True, "plan": {}}
        with patch.object(self.controller.planning_session, "request", stalled):
            self.assertTrue((await self.send("plan", action={"kind":"hold"}))["ok"])
            await pending.wait()
            self.assertTrue((await self.send("stop"))["ok"])
            await asyncio.gather(self.controller.operation, return_exceptions=True)
        self.assertEqual("holding", self.controller.state.phase)
        self.assertIsNone(self.controller.state.plan)
        self.assertTrue((await self.send("plan", action={"kind":"hold"}))["ok"])
        await self.controller.operation
        self.assertEqual("ready", self.controller.state.phase)

    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.now = 100.0
        self.interlock = Interlock(Path(self.directory.name)/"session", clock=lambda:self.now)
        self.backend = SimulatedArms()
        self.controller = ArmController(self.backend, self.interlock, clock=lambda:self.now)
        self.base = Controller(Simulator(), clock=lambda:self.now)
        self.base.interlock = self.interlock
        self.base.tick()
        await self.controller.claim()
        self.sequence = 0

    async def asyncTearDown(self):
        await self.controller.release()
        self.directory.cleanup()

    async def send(self, kind, **kwargs):
        self.sequence += 1
        return await self.controller.handle(dict(version=1, generation=self.controller.state.generation,
            epoch=self.controller.state.epoch, sequence=self.sequence, kind=kind, **kwargs))

    async def enable(self):
        reply = await self.send("enable")
        self.assertTrue(reply["ok"])
        await self.controller.operation
        self.assertEqual("holding", self.controller.state.phase)

    async def prepared(self):
        await self.enable()
        reply = await self.send("plan", action={"kind":"translate", "side":"left", "delta":[0,0,.02]})
        self.assertTrue(reply["ok"])
        await self.controller.operation
        self.assertEqual("ready", self.controller.state.phase, self.controller.state.reason)
        return self.controller.state.plan["id"]

    async def test_height_stop_records_pre_stop_target_and_measured_surface(self):
        plan_id=await self.prepared()
        self.assertTrue((await self.send('start',plan_id=plan_id,age_ms=0,can_move=True))['ok'])
        measured=list(self.controller.state.measured)
        with patch('arm_server.check_rows',side_effect=ValueError('Scene height clearance: left_finger_1 reaches 0.5799 m; requires 0.5800 m')):
            await self.controller.tick()
        self.assertEqual('holding',self.controller.state.phase)
        self.assertTrue(self.backend.enabled)
        self.assertIsNone(self.controller.state.plan)
        event=next(item for item in self.controller.tasks.trace if item['kind']=='tip_height_violation')
        self.assertEqual(plan_id,event['plan_id'])
        self.assertEqual(measured,event['measured'])
        self.assertEqual(14,len(event['target']))
        self.assertEqual(8,len(event['measured_heights']))
        self.assertEqual(min(event['measured_heights'].values()),event['measured_height_m'])
        self.assertEqual(min(event['target_heights'].values()),event['target_height_m'])

    async def test_rejected_sdk_command_latches_fault_without_retry_or_epoch_churn(self):
        await self.enable()
        failure = "Joint.SHOULDER_1 is in mode None, expected IMPEDANCE"
        self.backend.command = AsyncMock(side_effect=RuntimeError(failure))

        await self.controller.tick()
        first_epoch = self.controller.state.epoch
        self.assertEqual("faulted", self.controller.state.phase)
        self.assertEqual(failure, self.controller.state.fault)
        self.assertTrue(self.backend.enabled)
        self.assertIsNone(self.controller.state.plan)
        self.assertIsNone(self.controller.operator.token)
        self.assertEqual(0, self.controller.state.last_authority)

        for _ in range(5):
            self.now += .01
            self.base.tick()
            await self.controller.read_state()
            await self.controller.tick()
            reply = await self.send("status")
            self.assertTrue(reply["ok"])
            self.assertEqual(first_epoch, self.controller.state.epoch)
            self.assertEqual(failure, reply["status"]["fault"])

        self.backend.command.assert_awaited_once()
        rejected = await self.send("enable")
        self.assertFalse(rejected["ok"])
        self.assertEqual(first_epoch, self.controller.state.epoch)
        self.assertEqual(failure, self.controller.state.fault)
        await self.controller.release()
        self.backend.command = AsyncMock()
        await self.controller.claim()
        self.assertEqual("readonly", self.controller.state.phase)
        self.assertFalse(self.controller.command_faulted)
        self.backend.command.assert_not_awaited()

    async def test_concurrent_ticks_do_not_retry_a_failed_sdk_command(self):
        await self.enable()
        started, resume = asyncio.Event(), asyncio.Event()

        async def fail_once(target):
            started.set()
            await resume.wait()
            raise RuntimeError("SDK joint mode unavailable")

        self.backend.command = AsyncMock(side_effect=fail_once)
        first = asyncio.create_task(self.controller.tick())
        await started.wait()
        second = asyncio.create_task(self.controller.tick())
        await asyncio.sleep(0)
        resume.set()
        await asyncio.gather(first, second)
        self.backend.command.assert_awaited_once()
        self.assertEqual("faulted", self.controller.state.phase)
        self.assertEqual("SDK joint mode unavailable", self.controller.state.fault)

    async def test_disconnect_waits_for_inflight_command_before_closing_sdk(self):
        await self.enable()
        started, resume = asyncio.Event(), asyncio.Event()
        original_close = self.backend.close

        async def slow_command(target):
            started.set()
            await resume.wait()

        self.backend.command = AsyncMock(side_effect=slow_command)
        self.backend.close = AsyncMock(side_effect=original_close)
        ticking = asyncio.create_task(self.controller.tick())
        await started.wait()
        releasing = asyncio.create_task(self.controller.release())
        await asyncio.sleep(0)
        self.assertTrue(self.controller.closed)
        self.backend.close.assert_not_awaited()

        resume.set()
        await asyncio.gather(ticking, releasing)
        self.backend.close.assert_awaited_once()
        self.assertIsNone(self.controller.state.generation)

    async def test_gripper_handoff_waits_for_inflight_hold_command(self):
        await self.enable()
        started, finish_command = asyncio.Event(), asyncio.Event()
        order = []

        async def command(target):
            started.set()
            await finish_command.wait()
            order.append("command finished")

        async def initialize_grippers():
            # The SDK removes the old core's command sinks in disconnect().
            # It must not do that while a hold command is using those sinks.
            order.append("disconnect old core")
            self.backend.policy_enabled = True

        self.backend.command = AsyncMock(side_effect=command)
        self.backend.enable_policy = AsyncMock(side_effect=initialize_grippers)
        ticking = asyncio.create_task(self.controller.tick())
        await started.wait()
        self.controller.state = replace(self.controller.state, phase="enabling")
        enabling = asyncio.create_task(self.controller.enable(policy=True))
        try:
            await asyncio.sleep(0)
            self.backend.enable_policy.assert_not_awaited()
        finally:
            finish_command.set()
            await asyncio.gather(ticking, enabling)
        self.assertEqual(["command finished", "disconnect old core"], order)
        self.assertTrue(self.controller.policy_initialized)
        self.assertEqual("holding", self.controller.state.phase)
        self.assertIsNone(self.controller.state.fault)

    async def test_tick_waiting_for_command_gate_rechecks_initialization_phase(self):
        await self.enable()
        self.backend.command = AsyncMock()
        await self.controller.command_gate.acquire()
        ticking = asyncio.create_task(self.controller.tick())
        try:
            await asyncio.sleep(0)
            self.controller.state = replace(self.controller.state, phase="enabling")
        finally:
            self.controller.command_gate.release()
            await ticking
        self.backend.command.assert_not_awaited()

    async def test_stop_while_handoff_waits_discards_enable_and_gripper_calibration(self):
        await self.enable()
        self.backend.enable_policy = AsyncMock()
        self.controller.state = replace(self.controller.state, phase="enabling")
        await self.controller.command_gate.acquire()
        enabling = asyncio.create_task(self.controller.enable(policy=True))
        try:
            await asyncio.sleep(0)
            self.controller.stop("Stopped before SDK handoff")
        finally:
            self.controller.command_gate.release()
            await enabling
        self.backend.enable_policy.assert_not_awaited()
        self.assertFalse(self.controller.policy_initialized)
        self.assertIsNone(self.controller.operator.token)
        self.assertEqual("Stopped before SDK handoff", self.controller.state.reason)

    async def test_failed_inflight_command_prevents_gripper_handoff(self):
        await self.enable()
        started, finish_command = asyncio.Event(), asyncio.Event()
        failure = "SDK hold command failed"

        async def command(target):
            started.set()
            await finish_command.wait()
            raise RuntimeError(failure)

        self.backend.command = AsyncMock(side_effect=command)
        self.backend.enable_policy = AsyncMock()
        ticking = asyncio.create_task(self.controller.tick())
        await started.wait()
        self.controller.state = replace(self.controller.state, phase="enabling")
        enabling = asyncio.create_task(self.controller.enable(policy=True))
        await asyncio.sleep(0)
        finish_command.set()
        await asyncio.gather(ticking, enabling)
        self.backend.enable_policy.assert_not_awaited()
        self.assertFalse(self.controller.policy_initialized)
        self.assertTrue(self.controller.command_faulted)
        self.assertEqual("faulted", self.controller.state.phase)
        self.assertEqual(failure, self.controller.state.fault)
        self.assertIsNone(self.controller.operator.token)

    async def test_sdk_command_failure_during_move_revokes_plan_and_authority(self):
        plan_id = await self.prepared()
        self.assertTrue((await self.send('start', plan_id=plan_id, age_ms=0, can_move=True))['ok'])
        self.backend.command = AsyncMock(side_effect=RuntimeError("SDK command failed"))
        self.now += .01
        self.base.tick()
        await self.controller.read_state()
        await self.controller.tick()

        self.assertEqual('faulted', self.controller.state.phase)
        self.assertEqual('SDK command failed', self.controller.state.fault)
        self.assertIsNone(self.controller.state.plan)
        self.assertEqual(0, self.controller.state.last_authority)
        self.assertTrue(self.backend.enabled)
        failure_epoch = self.controller.state.epoch
        pulse = await self.send('pulse', age_ms=0, can_move=True)
        self.assertTrue(pulse['ok'])
        self.assertEqual('faulted', pulse['status']['phase'])
        self.assertEqual(0, self.controller.state.last_authority)
        self.assertEqual(failure_epoch, self.controller.state.epoch)
        self.backend.command.assert_awaited_once()

    async def test_connect_reads_without_enabling_and_enable_holds(self):
        initial = self.backend.q.copy()
        self.assertFalse(self.backend.enabled)
        await self.enable()
        np.testing.assert_array_equal(self.backend.q, initial)
        self.assertTrue(self.interlock.locked)
        generation = self.base.claim()
        reply = await self.base.handle(dict(version=1, generation=generation, sequence=1, epoch=self.base.epoch, kind="arm"))
        self.assertFalse(reply["ok"])
        self.assertFalse(self.base.armed)

    async def assert_start_refused(self, expected, **arguments):
        initial = self.backend.q.copy()
        reply = await self.send("start", **arguments)
        self.assertFalse(reply["ok"])
        self.assertIn(expected, reply["error"])
        self.assertEqual("holding", self.controller.state.phase)
        self.assertIsNone(self.controller.state.plan)
        np.testing.assert_array_equal(initial, self.backend.q)
        self.assertTrue(self.backend.enabled)

    async def test_start_reports_expired_ui_snapshot_without_movement(self):
        plan_id = await self.prepared()
        await self.assert_start_refused("UI snapshot age 101", plan_id=plan_id, age_ms=101, can_move=True)

    async def test_start_reports_missing_ui_authority_without_movement(self):
        plan_id = await self.prepared()
        await self.assert_start_refused("UI movement authority not granted", plan_id=plan_id, age_ms=0, can_move=False)

    async def test_start_reports_stale_arm_feedback_without_movement(self):
        plan_id = await self.prepared()
        self.controller.state = replace(self.controller.state, seen=self.now-.101)
        await self.assert_start_refused("arm telemetry age 101.0 ms", plan_id=plan_id, age_ms=0, can_move=True)

    async def test_start_reports_stale_base_without_movement(self):
        plan_id = await self.prepared()
        self.now += .151
        await self.controller.read_state()
        await self.assert_start_refused("Base status age 151.0 ms", plan_id=plan_id, age_ms=0, can_move=True)

    async def test_start_reports_missing_base_status_without_movement(self):
        plan_id = await self.prepared()
        self.interlock.prefix.with_suffix(".base").unlink()
        await self.assert_start_refused("Base status unavailable: FileNotFoundError", plan_id=plan_id, age_ms=0, can_move=True)

    async def test_joint_plan_is_reviewed_and_stop_invalidates_its_start(self):
        await self.enable()
        initial = self.backend.q.copy()
        reply = await self.send("plan", action={"kind": "joint", "side": "left",
            "joint": "elbow", "delta_rad": math.radians(1)})
        self.assertTrue(reply["ok"])
        await self.controller.operation
        self.assertEqual("ready", self.controller.state.phase, self.controller.state.reason)
        np.testing.assert_array_equal(self.backend.q, initial)
        plan_id = self.controller.state.plan["id"]
        self.assertTrue((await self.send("stop"))["ok"])
        self.assertFalse((await self.send("start", plan_id=plan_id, age_ms=0, can_move=True))["ok"])
        np.testing.assert_array_equal(self.backend.q, initial)
        self.assertTrue(self.backend.enabled)

    async def test_readonly_angle_beyond_hold_tolerance_cannot_enable_motors(self):
        await self.controller.release()
        self.backend.q[3] = self.backend.model.limits[3, 0] - math.radians(.201)
        await self.controller.claim()
        await self.controller.read_state()
        self.assertEqual("readonly", self.controller.state.phase)
        self.assertIsNone(self.controller.state.fault)
        self.assertEqual(self.backend.q[3], self.controller.state.measured[3])
        self.assertIn("left_elbow", self.controller.state.reason)
        self.assertFalse(self.backend.enabled)
        reply = await self.send("enable")
        self.assertFalse(reply["ok"])
        self.assertIn("Joint limit exceeded", reply["error"])
        self.assertFalse(self.backend.enabled)
        self.assertFalse(self.interlock.locked)

    async def test_small_encoder_deviation_allows_enable_hold_and_reviewed_start(self):
        await self.controller.release()
        self.backend.q[3] = self.backend.model.limits[3, 0] - math.radians(.030)
        self.backend.q[10] = self.backend.model.limits[10, 1] + math.radians(.030)
        initial = self.backend.q.copy()
        await self.controller.claim()
        self.assertIn("Enable/Hold and boundary-adjusted planning available", self.controller.state.reason)
        await self.enable()
        await self.controller.tick()
        await self.controller.read_state()
        np.testing.assert_array_equal(self.controller.target, initial)
        self.assertIsNone(self.controller.state.fault)
        for _ in range(2):
            self.assertTrue((await self.send("stop"))["ok"])
            await self.controller.tick()
            await self.controller.read_state()
            self.assertEqual("holding", self.controller.state.phase)
            self.assertTrue(self.backend.enabled)
            self.assertIsNone(self.controller.state.plan)
        reply = await self.send("plan", action={"kind": "hold"})
        self.assertTrue(reply["ok"])
        await self.controller.operation
        self.assertEqual("ready", self.controller.state.phase, self.controller.state.reason)
        self.assertIn("sensor boundary adjustments: left_e1_0 -0.030° → 0.000°", self.controller.state.reason)
        np.testing.assert_array_equal(self.backend.q, initial)  # planning grants no movement authority
        plan_id = self.controller.state.plan["id"]
        reply = await self.send("start", plan_id=plan_id, age_ms=0, can_move=True)
        self.assertTrue(reply["ok"], reply["error"])
        await self.controller.tick()
        self.backend.model.validate(self.backend.q)
        self.assertTrue((await self.send("stop"))["ok"])
        self.assertTrue(self.backend.enabled)
        self.assertIsNone(self.controller.state.plan)

    async def test_two_tenths_sensor_margin_allows_enable_and_boundary_adjusted_planning(self):
        self.assertAlmostEqual(math.radians(.2), MEASURED_LIMIT_TOLERANCE)
        await self.controller.release()
        self.backend.q[3] = self.backend.model.limits[3, 0] - math.radians(.2)
        self.backend.q[10] = self.backend.model.limits[10, 1] + math.radians(.2)
        initial = self.backend.q.copy()
        await self.controller.claim()
        self.assertIn("within 0.2-degree sensor tolerance", self.controller.state.reason)
        await self.enable()
        await self.controller.tick()
        await self.controller.read_state()
        self.assertTrue((await self.send("plan", action={"kind": "hold"}))["ok"])
        await self.controller.operation
        self.assertEqual("ready", self.controller.state.phase, self.controller.state.reason)
        self.assertIn("left_e1_0 -0.200° → 0.000°", self.controller.state.reason)
        for q in self.controller.state.plan["path"]:
            self.backend.model.validate(np.asarray(q))
        np.testing.assert_array_equal(self.backend.q, initial)

    async def test_enable_rechecks_current_angle_before_calling_sdk(self):
        invalid = self.backend.q.copy()
        invalid[3] = self.backend.model.limits[3, 0] - math.radians(.201)
        with patch.object(self.backend, "read", AsyncMock(return_value=(invalid, 0))), \
             patch.object(self.backend, "enable", AsyncMock()) as enable:
            self.assertTrue((await self.send("enable"))["ok"])
            await self.controller.operation
            enable.assert_not_awaited()
        self.assertFalse(self.backend.enabled)
        self.assertEqual("faulted", self.controller.state.phase)
        self.assertIn("Joint limit exceeded", self.controller.state.fault)

    async def test_enabled_feedback_beyond_tolerance_is_rejected(self):
        await self.enable()
        self.backend.q[3] = self.backend.model.limits[3, 0] - math.radians(.201)
        with self.assertRaisesRegex(ValueError, "Joint limit|joint limits|boundary allowance"):
            await self.controller.read_state()

    async def test_moving_target_never_uses_measured_pose_tolerance(self):
        await self.enable()
        initial = self.backend.q.copy()
        target = initial.copy()
        target[3] = self.backend.model.limits[3, 0] - math.radians(.030)
        self.controller.state = replace(self.controller.state, phase="moving", started=self.now,
            last_authority=self.now, plan={"path": [target.tolist()], "duration": 1})
        with self.assertRaisesRegex(ValueError, "Joint limit|joint limits|boundary allowance"):
            await self.controller.tick()
        np.testing.assert_array_equal(self.backend.q, initial)

    async def test_plan_does_not_move_stop_overrides_start_and_epoch(self):
        initial = self.backend.q.copy()
        plan_id = await self.prepared()
        np.testing.assert_array_equal(self.backend.q, initial)
        old_epoch = self.controller.state.epoch
        await self.send("stop")
        self.assertTrue(self.backend.enabled)
        self.assertIsNone(self.controller.state.plan)
        reply = await self.send("start", plan_id=plan_id, can_move=True, age_ms=0)
        self.assertFalse(reply["ok"])
        self.assertGreater(self.controller.state.epoch, old_epoch)

    async def test_expired_authority_cannot_be_renewed(self):
        plan_id = await self.prepared()
        self.assertTrue((await self.send("start", plan_id=plan_id, can_move=True, age_ms=0))["ok"])
        for _ in range(51):
            self.now += .01; self.base.tick(); await self.controller.read_state(); await self.controller.tick()
        self.assertEqual("holding", self.controller.state.phase)
        await self.send("pulse", can_move=True, age_ms=0)
        self.assertEqual("holding", self.controller.state.phase)
        self.assertIsNone(self.controller.state.plan)

    async def test_delayed_pulse_reports_original_watchdog_stop_cause(self):
        plan_id = await self.prepared()
        self.assertTrue((await self.send("start", plan_id=plan_id, can_move=True, age_ms=0))["ok"])
        old_epoch = self.controller.state.epoch
        self.now += .06
        reply = await self.send("pulse", age_ms=0, can_move=True)
        self.assertFalse(reply["ok"])
        self.assertIn(f"received {old_epoch}", reply["error"])
        self.assertIn("Control-loop gap 60.0 ms exceeds 50 ms", reply["error"])
        self.assertEqual("holding", self.controller.state.phase)
        self.assertIsNone(self.controller.state.plan)
        self.assertTrue(self.backend.enabled)

    async def test_ui_stale_telemetry_base_and_clock_stalls_cancel(self):
        for failure in ("ui", "telemetry", "base", "timing"):
            if not self.backend.enabled: await self.enable()
            await self.send("plan", action={"kind":"hold"}); await self.controller.operation
            plan_id = self.controller.state.plan["id"]
            self.base.tick(); await self.controller.read_state()
            self.assertTrue((await self.send("start", plan_id=plan_id, can_move=True, age_ms=0))["ok"])
            if failure == "ui": await self.send("pulse", can_move=False, age_ms=0)
            elif failure == "telemetry": self.controller.state = replace(self.controller.state, seen=self.now-.11)
            elif failure == "base": self.base.armed=True; self.interlock.publish_base(self.base.status()); self.base.armed=False
            else: self.now += .06
            await self.controller.tick()
            self.assertEqual("holding", self.controller.state.phase)
            self.assertTrue(self.backend.enabled)
            self.base.tick(); await self.controller.read_state()

    async def test_reordered_generation_and_reconnect_never_resume(self):
        await self.enable()
        reply = await self.controller.handle(dict(version=1, generation="stale", sequence=999, epoch=1, kind="enable"))
        self.assertFalse(reply["ok"])
        reply = await self.controller.handle(dict(version=1, generation=self.controller.state.generation, sequence=self.sequence, epoch=self.controller.state.epoch, kind="status"))
        self.assertFalse(reply["ok"])
        old = self.controller.state.generation
        await self.controller.release()
        self.assertFalse(self.interlock.locked)
        await self.controller.claim()
        self.assertNotEqual(old, self.controller.state.generation)
        self.assertEqual("readonly", self.controller.state.phase)
        self.assertIsNone(self.controller.state.plan)

    async def test_old_generation_and_sequence_cannot_stop_current_session(self):
        await self.enable()
        before = self.controller.state
        self.controller.policy_delivery = {"kind": "task_motion_diagnostics", "reason": "preserve"}
        stale_generation = await self.controller.handle(dict(
            version=1, generation="old-generation", sequence=999,
            epoch=before.epoch, kind="task_visualize_cancel"))
        self.assertFalse(stale_generation["ok"])
        self.assertEqual(before, self.controller.state)

        stale_sequence = await self.controller.handle(dict(
            version=1, generation=before.generation, sequence=before.sequence,
            epoch=before.epoch, kind="stop"))
        self.assertFalse(stale_sequence["ok"])
        self.assertEqual(before, self.controller.state)
        self.assertTrue(self.backend.enabled)
        self.assertEqual({"kind": "task_motion_diagnostics", "reason": "preserve"},
                         self.controller.policy_delivery)

    async def test_competing_owner_rejected(self):
        with self.assertRaises(ValueError): await self.controller.claim()



    async def test_reset_requires_review_and_contact_trip_stops_before_next_target(self):
        await self.enable()
        initial = self.backend.q.copy()
        self.assertTrue((await self.send("plan", action={"kind":"rest"}))["ok"])
        await self.controller.operation
        self.assertEqual("ready", self.controller.state.phase)
        np.testing.assert_array_equal(self.backend.q, initial)
        self.assertIsNotNone(self.controller.state.plan["rest_contact_threshold"])
        self.assertTrue((await self.send("start", plan_id=self.controller.state.plan["id"], age_ms=0, can_move=True))["ok"])
        self.backend.rest_contact = lambda: ("left ELBOW", 7.)
        self.now += .02
        self.base.tick()
        await self.controller.read_state()
        await self.controller.tick()
        self.assertEqual("faulted", self.controller.state.phase)
        self.assertIsNone(self.controller.state.plan)
        self.assertIn("contact guard", self.controller.state.fault)
        np.testing.assert_array_equal(self.backend.q, initial)
        self.assertTrue(self.backend.enabled)


    async def test_baseline_requires_completed_reviewed_reset_and_reconnect_clears_real_baseline(self):
        await self.enable()
        self.controller.state=replace(self.controller.state,baseline=None)
        original=self.backend.q.copy()
        reply=await self.send('plan',action={'kind':'translate','side':'left','delta':[0,0,.01]})
        self.assertTrue(reply['ok'],reply)
        await self.controller.operation
        self.assertIsNotNone(self.controller.state.plan)
        self.assertIsNone(self.controller.state.baseline)
        np.testing.assert_array_equal(self.backend.q,original)
        self.assertTrue((await self.send('plan',action={'kind':'rest'}))['ok'])
        await self.controller.operation
        self.assertIsNone(self.controller.state.baseline)
        np.testing.assert_array_equal(self.backend.q,original)
        plan=dict(self.controller.state.plan,baseline='vr_settled_rest')
        self.controller.state=replace(self.controller.state,plan=plan)
        self.assertTrue((await self.send('start',plan_id=plan['id'],age_ms=0,can_move=True))['ok'])
        self.controller.state=replace(self.controller.state,started=self.now-plan['duration']-.01,measured=tuple(plan['target']))
        await self.controller.tick()
        self.assertEqual(tuple(plan['target']),self.controller.state.baseline)
        self.controller.stop('operator Stop')
        self.assertIsNotNone(self.controller.state.baseline)
        await self.controller.release()
        self.backend.simulation=False
        await self.controller.claim()
        self.assertIsNone(self.controller.state.baseline)



    async def test_native_reset_advances_one_sample_per_tick_and_stop_cancels(self):
        await self.enable()
        await self.send('plan',action={'kind':'rest'})
        await self.controller.operation
        original=self.controller.state.plan
        native=dict(original,native_reset=True,baseline='vr_settled_rest')
        self.controller.state=replace(self.controller.state,plan=native,baseline=None)
        begun=MagicMock(); cancel=MagicMock()
        next_target=MagicMock(return_value=(np.asarray(native['start']),False))
        self.backend.begin_native_reset=begun
        self.backend.next_native_reset=next_target
        self.backend.cancel_native_reset=cancel
        reply=await self.send('start',plan_id=native['id'],age_ms=0,can_move=True)
        self.assertTrue(reply['ok'],reply)
        begun.assert_called_once()
        for _ in range(3):
            self.now+=.04
            self.base.tick()
            await self.controller.read_state()
            await self.send('pulse',age_ms=0,can_move=True)
            await self.controller.tick()
        self.assertEqual(3,next_target.call_count)
        self.assertIsNone(self.controller.state.baseline)
        await self.send('stop')
        self.assertGreater(cancel.call_count,0)
        self.assertIsNone(self.controller.state.plan)

    async def test_native_contact_uses_gravity_hold_and_never_sends_next_target(self):
        await self.enable()
        await self.send('plan',action={'kind':'rest'})
        await self.controller.operation
        plan=self.controller.state.plan
        await self.send('start',plan_id=plan['id'],age_ms=0,can_move=True)
        self.backend.contact_hold=AsyncMock()
        self.backend.command=AsyncMock()
        self.backend.rest_contact=lambda:('left ELBOW',7.)
        self.now+=.02
        self.base.tick()
        await self.controller.read_state()
        await self.controller.tick()
        self.backend.contact_hold.assert_awaited_once()
        self.backend.command.assert_not_awaited()
        self.assertEqual('faulted',self.controller.state.phase)

class ShutdownTests(unittest.TestCase):
    def test_arm_teardown_waits_without_repeating_a_termination_signal(self):
        process = MagicMock(); process.poll.return_value=None; process.wait.return_value=0
        with patch.object(session.os,"killpg",create=True) as terminate, \
             patch.object(session,"camera_group_alive",return_value=False):
            session.stop_arm_group(process, already_signalled=True)
            terminate.assert_not_called()
            process.wait.assert_called_once_with(timeout=15)

    def test_arm_teardown_requests_stop_when_not_previously_signalled(self):
        process = MagicMock(); process.poll.return_value=None; process.wait.return_value=0
        with patch.object(session.os,"killpg",create=True) as terminate, \
             patch.object(session,"camera_group_alive",return_value=False):
            session.stop_arm_group(process)
            terminate.assert_called_once_with(process.pid, session.signal.SIGTERM)

    def test_failed_arm_exit_still_refuses_restoration(self):
        process = MagicMock(); process.poll.return_value=1; process.wait.return_value=1
        with self.assertRaisesRegex(RuntimeError, "exit 1"):
            session.stop_arm_group(process, already_signalled=True)

    def test_live_arm_worker_blocks_restore(self):
        with patch.object(session, "wheel_processes", return_value=[]), patch.object(session,"session_workers",return_value=[7]), patch.object(session,"command") as command:
            with self.assertRaises(RuntimeError): session.restore_saved_service()
            command.assert_not_called()

    def test_arm_teardown_timeout_refuses_restore(self):
        process = MagicMock(); process.poll.return_value=None
        process.wait.side_effect=[session.subprocess.TimeoutExpired("arms",15),0]
        with patch.object(session.os,"killpg",create=True), patch.object(session.signal,"SIGKILL",9,create=True):
            with self.assertRaises(RuntimeError): session.stop_arm_group(process)


class HardwareBoundaryTests(unittest.IsolatedAsyncioTestCase):
    async def test_readonly_connect_excludes_grippers_and_disconnect_never_disables(self):
        arm_joints = tuple(range(7))
        fake = MagicMock()
        fake.connect = AsyncMock()
        fake.enable = AsyncMock()
        fake.disconnect = AsyncMock()
        fake.disable = AsyncMock()
        fake.fault = None; fake.limp = None
        fake.get_positions = AsyncMock(return_value=(np.zeros(8),np.zeros(8)))
        factory = MagicMock(return_value=fake)
        modules = {"almond_axol": types.ModuleType("almond_axol"),
                   "almond_axol.robot": types.SimpleNamespace(Axol=factory),
                   "almond_axol.constants": types.SimpleNamespace(ARM_JOINTS=arm_joints, URDF_PATH=Path(__file__).parents[1]/"axol_arms.urdf"),
                   "almond_axol.settings": types.SimpleNamespace(load_store=lambda:None, shared_config=lambda *a,**k:types.SimpleNamespace(frequency=120.,teleop_max_vel=2.,teleop_max_accel=3.,reset_torque_threshold=6.,reset_gravity_comp_kd=.25)),
                   "almond_axol.teleop.config": types.SimpleNamespace(VRTeleopConfig=object)}
        with patch.dict(sys.modules, modules):
            backend = HardwareArms()
            await backend.open()
            q, age = await backend.read()
            self.assertEqual(14, len(q))
            self.assertFalse(backend.enabled)
            fake.enable.assert_not_called()
            self.assertEqual(arm_joints, factory.call_args.kwargs["left_joints"])
            self.assertEqual(arm_joints, factory.call_args.kwargs["right_joints"])
            self.assertEqual(2., factory.call_args.kwargs["max_vel"])
            self.assertEqual(3., factory.call_args.kwargs["max_accel"])
            await backend.close()
            fake.disconnect.assert_awaited_once()
            fake.disable.assert_not_called()




class RestPoseTests(unittest.TestCase):
    def test_rest_plan_moves_both_arms_to_sdk_defaults_with_motion_limits(self):
        result = plan({'start':SimulatedArms().q.tolist(),'action':{'kind':'rest'}},True)
        np.testing.assert_allclose(result['target'],np.deg2rad([-9,0,0,18,0,0,-9,9,0,0,-18,0,0,9]))
        path=np.asarray(result['path']); model=Model()
        for q in path: model.validate(q); model.cross_arm_clearance(q)
        velocity=np.diff(path,axis=0)*RATE
        accel=np.diff(np.vstack((np.zeros((1,14)),velocity,np.zeros((1,14)))),axis=0)*RATE
        self.assertLessEqual(np.abs(velocity).max(),MAX_VEL+1e-6)
        self.assertLessEqual(np.abs(accel).max(),MAX_ACCEL+1e-6)
        tips=np.asarray([model.tips(q) for q in path])
        self.assertLessEqual(np.linalg.norm(np.diff(tips,axis=0)*RATE,axis=2).max(),.02+1e-6)
        self.assertGreater(result['rest_contact_threshold'],0)

    def test_recovery_checks_cross_batch_worsening_new_collisions_and_endpoint(self):
        from arm_validation import validate_rest_clearance
        floor=np.array([.01,.01]); initial=np.array([-.01,.02]); mask=initial<floor
        last=validate_rest_clearance(np.array([initial,[0,.02]]),floor,initial,mask)
        validate_rest_clearance(np.array([[.01,.02],[.02,.02]]),floor,initial,mask,last,True)
        for distances,previous,final,reason in [([[-.011,.02]],None,False,'worsens'),([[-.01,0]],None,False,'new clearance'),([[.005,.02]],None,True,'endpoint'),([[-.011,.02]],last,False,'worsens')]:
            with self.assertRaisesRegex(ValueError,reason):
                validate_rest_clearance(np.asarray(distances),floor,initial,mask,previous,final)

    def test_real_config_reads_saved_pose_and_does_not_disable_contact_guard(self):
        from sdk_reset import configured_rest_pose
        config=types.ModuleType('almond_axol.teleop.config')
        config.VRTeleopConfig=lambda:types.SimpleNamespace(rest_pose_left=np.zeros(7),rest_pose_right=np.zeros(7),reset_torque_threshold=6.)
        with tempfile.TemporaryDirectory() as directory:
            Path(directory,'settings.json').write_text(json.dumps({'teleop':{'rest_pose_left':[.01]*7,'reset_torque_threshold':0}}))
            with patch.dict(sys.modules,{'almond_axol.teleop.config':config}), patch.dict('os.environ',{'ALMOND_HOME':directory}):
                goal,threshold=configured_rest_pose(False)
                np.testing.assert_array_equal(goal[:7],[.01]*7)
                self.assertEqual(6.,threshold)

    def test_contact_feedback_is_finite_and_trip_is_reported(self):
        backend=HardwareArms.__new__(HardwareArms)
        backend.robot=types.SimpleNamespace(torque_residuals=lambda:(np.zeros(7),np.zeros(7)))
        backend.rest_watchdog=MagicMock()
        backend.rest_watchdog.update.return_value=('left ELBOW',7.)
        self.assertEqual(('left ELBOW',7.),backend.rest_contact())
        backend.robot.torque_residuals=lambda:(None,np.zeros(7))
        with self.assertRaisesRegex(RuntimeError,'feedback'): backend.rest_contact()


class VrBaselineTests(unittest.TestCase):
    def test_uses_sdk_settling_and_shared_settings_once_without_exposing_cache(self):
        import sdk_reset as ap
        config=types.SimpleNamespace(rest_pose_left=np.zeros(7),rest_pose_right=np.zeros(7),reset_torque_threshold=6.)
        kin=types.SimpleNamespace(elbow_weight=0.)
        target=np.linspace(-.2,.2,14)
        settle=MagicMock(return_value=target)
        solver=MagicMock()
        class Worker:
            def get_rest_q(self): return np.r_[self._rest_pose_left,self._rest_pose_right]
            _settle_rest_pose=staticmethod(settle)
        shared=MagicMock(side_effect=lambda cls,op,section,store: config if section=='teleop' else kin)
        modules={'almond_axol.settings':types.SimpleNamespace(load_store=lambda:{},shared_config=shared),
                 'almond_axol.teleop.config':types.SimpleNamespace(VRTeleopConfig=object),
                 'almond_axol.kinematics':types.SimpleNamespace(KinematicsConfig=object,KinematicsSolver=lambda cfg:solver),
                 'almond_axol.teleop.worker':types.SimpleNamespace(IKWorker=Worker)}
        with patch.dict(sys.modules,modules),patch.object(ap,'_vr_rest_baseline',None):
            first,threshold=ap.vr_rest_baseline(False)
            np.testing.assert_array_equal(first,target)
            first[:]=99
            second,_=ap.vr_rest_baseline(False)
            np.testing.assert_array_equal(second,target)
            self.assertEqual(6.,threshold)
            settle.assert_called_once()
            self.assertEqual(['teleop','kinematics'],[call.args[2] for call in shared.call_args_list])
            solver.set_posture_pose.assert_called_once()
            settle.return_value=np.full(14,np.nan)
            ap._vr_rest_baseline=None
            with self.assertRaises(ValueError): ap.vr_rest_baseline(False)
            self.assertIsNone(ap._vr_rest_baseline)


if __name__ == "__main__": unittest.main()




class ResetConfigurationTests(unittest.TestCase):
    def test_native_reset_rejects_disabled_contact_guard_and_unsupported_rate(self):
        from sdk_reset import validate_reset_config
        config=types.SimpleNamespace(frequency=120.,teleop_max_vel=6.28,teleop_max_accel=22.,reset_torque_threshold=6.,reset_gravity_comp_kd=.25)
        validate_reset_config(config)
        for key,value in [('frequency',240.),('reset_torque_threshold',0.),('teleop_max_vel',float('nan'))]:
            bad=types.SimpleNamespace(**vars(config)); setattr(bad,key,value)
            with self.assertRaises(ValueError):validate_reset_config(bad)
