"""Exercise the real F# worker and the adapter's independent acceptance checks."""
import asyncio
import json
import math
import os
import signal
import sys
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import AsyncMock, MagicMock, patch

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_planner import Model, mathnet_path, validate_mathnet_path, plan, RATE
from arm_server import ArmController, SimulatedArms


class MathNetValidationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = Model()
        cls.start = np.array([-.04086410999, -.2739132643, .1320786476, 0., .4081912041, .06568455696, -.1403121948,
                              -.1179007292, -.0163885057, .005143642426, -.07373118401, -.119107008, -.08132505417, .1460343599])
        cls.action = {"kind": "translate", "side": "left", "delta": [0, 0, .01]}
        cls.path, cls.tips = mathnet_path(cls.model, cls.start, cls.action)

    def test_fsharp_path_passes_independent_adapter_validation(self):
        np.testing.assert_array_equal(self.path[:, 7:], np.tile(self.start[7:], (len(self.path), 1)))
        np.testing.assert_allclose(self.tips[-1, 0] - self.tips[0, 0], [0, 0, .01], atol=.0001)
        self.assertLess((len(self.path)-1)/RATE, 150)
        # Exercise the complete planning branch and collision-independent checks.
        with patch("arm_planner.mathnet_path", return_value=(self.path, self.tips)):
            result = plan({"start": self.start.tolist(), "action": self.action, "planner": "mathnet"}, True)
        self.assertEqual("mathnet", result["planner"])
        self.assertEqual(self.model.id, result["model_id"])
        self.assertEqual(len(self.path), len(result["path"]))

    def test_continuous_both_arms_and_simulator_starts_pass_independent_checks(self):
        rest = np.array([-.2,-.4,0.,.7,0.,-.3,0., .2,.4,0.,-.7,0.,.3,0.])
        for start in (self.start, rest):
            for side in ("left", "right"):
                for distance in (.01, .0508):
                    with self.subTest(side=side, distance=distance, start=start[3]):
                        action = dict(kind="translate", side=side, delta=[0,0,distance])
                        path, tips = mathnet_path(self.model, start, action)
                        other = slice(7,14) if side == "left" else slice(0,7)
                        np.testing.assert_array_equal(path[:,other], np.tile(start[other], (len(path),1)))
                        self.assertLessEqual((len(path)-1)/RATE, 150.)


    def test_malformed_or_unbounded_paths_are_rejected(self):
        for raw in ([], [self.start.tolist()], [[0]*13]*2, [[float("nan")]*14]*2):
            with self.subTest(raw=str(raw)[:80]), self.assertRaises(ValueError):
                validate_mathnet_path(raw, self.model, self.start, self.action)
        altered = self.path.copy()
        altered[0, 0] += .001
        with self.assertRaisesRegex(ValueError, "planning start"):
            validate_mathnet_path(altered.tolist(), self.model, self.start, self.action)
        altered = self.path.copy()
        altered[-1, 3] = self.model.limits[3, 1] + .001
        with self.assertRaisesRegex(ValueError, "joint limits"):
            validate_mathnet_path(altered.tolist(), self.model, self.start, self.action)

    def test_other_arm_speed_and_wrong_endpoint_are_rejected(self):
        altered = self.path.copy()
        altered[-1, 7] += .00001
        with self.assertRaisesRegex(ValueError, "unrequested arm"):
            validate_mathnet_path(altered.tolist(), self.model, self.start, self.action)
        with self.assertRaisesRegex(ValueError, "speed/acceleration"):
            validate_mathnet_path(self.path[::30].tolist(), self.model, self.start, self.action)
        with self.assertRaisesRegex(ValueError, "did not reach"):
            validate_mathnet_path(self.path.tolist(), self.model, self.start, dict(self.action, delta=[0, 0, .02]))

    def test_unknown_planner_and_non_translation_do_not_call_solver(self):
        for request in ({"planner": "untrusted", "action": self.action},
                        {"planner": "mathnet", "action": {"kind": "hold"}}):
            with patch("arm_planner.mathnet_path") as worker, self.assertRaises(ValueError):
                plan(dict(request, start=self.start.tolist()), True)
            worker.assert_not_called()

    def test_optional_audit_does_not_remove_required_motion_checks(self):
        request = dict(self.action, delta=[0,0,.0102])
        with self.assertRaisesRegex(ValueError, "did not reach"):
            validate_mathnet_path(self.path.tolist(), self.model, self.start, request, True)
        validate_mathnet_path(self.path.tolist(), self.model, self.start, request, False)
        with self.assertRaisesRegex(ValueError, "speed/acceleration"):
            validate_mathnet_path(self.path[::30].tolist(), self.model, self.start, self.action, False)
        altered = self.path.copy()
        altered[-1,3] = self.model.limits[3,1] + .001
        with self.assertRaisesRegex(ValueError, "joint limits"):
            validate_mathnet_path(altered.tolist(), self.model, self.start, self.action, False)


class MathNetControllerTests(unittest.IsolatedAsyncioTestCase):
    async def test_cancel_terminates_worker_and_mathematical_descendants(self):
        process = MagicMock(pid=123456789, returncode=None)
        process.stdin.drain = AsyncMock()
        process.stdout.readline = AsyncMock(side_effect=asyncio.CancelledError())
        process.wait = AsyncMock()
        backend = SimulatedArms()
        controller = ArmController(backend, object())
        with patch("arm_server.asyncio.create_subprocess_exec", AsyncMock(return_value=process)) as spawn, \
             patch("arm_server.os.killpg", create=True) as kill_group:
            with self.assertRaises(asyncio.CancelledError):
                await controller.make_plan({"kind": "translate"}, 0, "mathnet")
            self.assertEqual(os.name != "nt", spawn.call_args_list[0].kwargs["start_new_session"])
            if os.name != "nt":
                kill_group.assert_called_once_with(process.pid, signal.SIGKILL)
            else:
                self.assertEqual(("taskkill", "/PID", str(process.pid), "/T", "/F"), spawn.call_args_list[1].args)
        process.wait.assert_awaited()

    async def test_mathnet_rejection_cannot_enable_or_start_motion(self):
        backend = SimulatedArms()
        interlock = type("InterlockStub", (), {"locked": False, "leave": lambda self: None, "publish_snapshot": lambda *args: None})()
        controller = ArmController(backend, interlock)
        await controller.claim()
        initial = backend.q.copy()
        message = {"version": 1, "generation": controller.state.generation,
                   "sequence": 1, "epoch": controller.state.epoch, "kind": "plan", "planner": "mathnet",
                   "action": {"kind": "translate", "side": "left", "delta": [0, 0, .01]}}
        result = await controller.handle(message)
        self.assertFalse(result["ok"])
        self.assertFalse(backend.enabled)
        np.testing.assert_array_equal(initial, backend.q)
        await controller.release()


    async def test_continuity_planning_failure_removes_plan_and_cannot_start(self):
        backend = SimulatedArms()
        interlock = type("InterlockStub", (), {"locked": False, "leave": lambda self: None, "publish_snapshot": lambda *args: None})()
        controller = ArmController(backend, interlock)
        await controller.claim()
        backend.enabled = True
        initial = backend.q.copy()
        controller.state = replace(controller.state, phase="planning", plan={"id": "old-plan"})
        reason = "Path continuity failed at interval 0.0..0.1 (joint-change bound 0.1 rad): Subdivision depth exhausted"
        with patch.object(controller.planning_session, "request", AsyncMock(return_value={"ok": False, "error": reason})):
            await controller.make_plan({"kind": "translate", "side": "left", "delta": [0, 0, .01]}, controller.state.epoch, "mathnet")
        self.assertEqual("holding", controller.state.phase)
        self.assertIsNone(controller.state.plan)
        self.assertIn(reason, controller.state.reason)
        np.testing.assert_array_equal(initial, backend.q)
        message = {"version": 1, "generation": controller.state.generation,
                   "sequence": 1, "epoch": controller.state.epoch, "kind": "start",
                   "plan_id": "old-plan", "age_ms": 0, "can_move": True}
        result = await controller.handle(message)
        self.assertFalse(result["ok"])
        self.assertNotEqual("moving", controller.state.phase)
        np.testing.assert_array_equal(initial, backend.q)
        await controller.release()

    async def test_wrong_request_id_discards_worker(self):
        process = MagicMock(pid=123456789, returncode=None)
        process.stdin.drain = AsyncMock()
        process.stdout.readline = AsyncMock(return_value=b'{"ok":true,"request_id":"old"}\n')
        process.wait = AsyncMock()
        controller = ArmController(SimulatedArms(), object())
        with patch("arm_server.asyncio.create_subprocess_exec", AsyncMock(return_value=process)), \
             patch("arm_server.os.killpg", create=True):
            with self.assertRaisesRegex(ValueError, "Stale/reordered"):
                await controller.planning_session.request({"planner":"mathnet"})
        self.assertIsNone(controller.planning_session.process)
        process.wait.assert_awaited()
