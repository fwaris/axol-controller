import asyncio
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch
from contextlib import contextmanager

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from adapter import Controller, Motion, Simulator, serve_controller
from session import idle_payloads
import session


class ControllerTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.now = 10.0
        self.driver = Simulator()
        self.core = Controller(self.driver, lambda: self.now)
        self.generation = self.core.claim()
        self.sequence = 0

    async def send(self, kind, **fields):
        self.sequence += 1
        payload = dict(version=1, kind=kind, generation=self.generation,
                       sequence=self.sequence, epoch=self.core.epoch)
        payload.update(fields)
        return await self.core.handle(payload)

    async def arm_and_move(self):
        self.assertTrue((await self.send("arm", neutral=True))["ok"])
        self.assertTrue((await self.send("sample", deadman=True, forward=.2, left=0, counterclockwise=0))["ok"])
        self.core.tick()

    async def test_connect_never_enables_motors(self):
        self.assertFalse(self.driver.enabled)
        self.assertFalse(self.core.armed)

    async def test_second_client_cannot_claim(self):
        self.assertIsNone(self.core.claim())
        self.assertEqual(self.generation, self.core.generation)

    async def test_deadman_and_limits_are_enforced(self):
        await self.send("arm", neutral=True)
        reply = await self.send("sample", deadman=False, forward=.2, left=0, counterclockwise=0)
        self.assertFalse(reply["ok"])
        self.assertFalse(self.core.armed)

    async def test_diagonal_and_nan_rejected(self):
        for forward, left in ((.2, .2), (float("nan"), 0)):
            await self.send("arm", neutral=True)
            self.assertFalse((await self.send("sample", deadman=True, forward=forward, left=left, counterclockwise=0))["ok"])
            self.assertEqual(Motion(), self.core.motion)

    async def test_timeout_invalidates_old_epoch_before_delayed_renewal(self):
        await self.arm_and_move()
        old_epoch = self.core.epoch
        self.now += .501
        reply = await self.send("sample", epoch=old_epoch, deadman=True, forward=.2, left=0, counterclockwise=0)
        self.assertFalse(reply["ok"])
        self.assertFalse(self.core.armed)
        self.assertEqual(Motion(), self.driver.requested)

    async def test_manual_input_tolerates_400ms_and_stops_at_500ms(self):
        await self.arm_and_move()
        started = self.now
        self.now = started+.400
        self.core.tick()
        self.assertTrue(self.core.armed)
        self.assertEqual(Motion(.2, 0, 0), self.driver.requested)
        self.now = started+.499
        self.core.tick()
        self.assertTrue(self.core.armed)
        epoch = self.core.epoch
        self.now = started+.500
        self.core.tick()
        self.assertFalse(self.core.armed)
        self.assertEqual(Motion(), self.driver.requested)
        self.assertNotEqual(epoch, self.core.epoch)
        reply = await self.send('sample', epoch=epoch, deadman=True,
                                forward=.2, left=0, counterclockwise=0)
        self.assertFalse(reply['ok'])
        self.assertFalse(self.core.armed)

    async def test_manual_sample_accepts_a_500ms_deadline(self):
        await self.send('arm', neutral=True)
        reply = await self.send('sample', input_deadline=self.now+.500, deadman=False,
                                forward=0, left=0, counterclockwise=0)
        self.assertTrue(reply['ok'], reply)
        self.now += .400
        self.core.tick()
        self.assertTrue(self.core.armed)

    async def test_queued_expired_input_cannot_renew_or_restart_motion(self):
        await self.arm_and_move()
        queued_deadline = self.now + .100
        self.now += .110  # The 500 ms receipt watchdog alone has not expired yet.
        reply = await self.send('sample', input_deadline=queued_deadline, deadman=True,
                                forward=.2, left=0, counterclockwise=0)
        self.assertFalse(reply['ok'])
        self.assertIn('Input deadline expired', reply['error'])
        self.assertFalse(self.core.armed)
        self.assertEqual(Motion(), self.driver.requested)
        # A subsequent held input with the current epoch cannot grant authority.
        reply = await self.send('sample', input_deadline=self.now+.100, deadman=True,
                                forward=.2, left=0, counterclockwise=0)
        self.assertFalse(reply['ok'])
        self.assertFalse(self.core.armed)
        self.assertEqual(Motion(), self.driver.requested)

    async def test_timed_input_expires_before_receipt_watchdog(self):
        await self.send('arm', neutral=True)
        reply = await self.send('sample', input_deadline=self.now+.075, deadman=True,
                                forward=.2, left=0, counterclockwise=0)
        self.assertTrue(reply['ok'])
        self.assertEqual(Motion(.2, 0, 0), self.core.motion)
        self.now += .076
        self.core.tick()
        self.assertFalse(self.core.armed)
        self.assertEqual(Motion(), self.driver.requested)

    async def test_input_deadline_cannot_extend_the_500ms_watchdog(self):
        for deadline in (self.now+.501, True, float('inf'), float('nan'), 'tomorrow'):
            with self.subTest(deadline=deadline):
                await self.send('arm', neutral=True)
                reply = await self.send('sample', input_deadline=deadline, deadman=True,
                                        forward=.2, left=0, counterclockwise=0)
                self.assertFalse(reply['ok'])
                self.assertFalse(self.core.armed)
                self.assertEqual(Motion(), self.driver.requested)

    async def test_reply_clock_is_monotonic_and_does_not_renew_authority(self):
        await self.arm_and_move()
        self.now += .501
        reply = await self.send('status')
        self.assertLessEqual(reply['server_time'], self.now)
        self.assertGreaterEqual(reply['server_time'], self.now-.020)
        self.assertFalse(reply['status']['armed'])

    async def test_status_does_not_renew_motion(self):
        await self.arm_and_move()
        self.now += .4
        await self.send("status")
        self.now += .101
        self.core.tick()
        self.assertFalse(self.core.armed)
        self.assertTrue(self.driver.parked)

    async def test_stop_and_reordered_motion(self):
        await self.arm_and_move()
        old_sequence = self.sequence
        await self.send("stop")
        reply = await self.send("sample", sequence=old_sequence, deadman=True, forward=.2, left=0, counterclockwise=0)
        self.assertFalse(reply["ok"])
        self.assertFalse(self.core.armed)

    async def test_disconnect_and_new_generation_cannot_reuse_old_motion(self):
        await self.arm_and_move()
        self.core.release(self.generation)
        new_generation = self.core.claim()
        self.assertNotEqual(self.generation, new_generation)
        self.assertFalse((await self.send("sample", deadman=True, forward=.2, left=0, counterclockwise=0))["ok"])
        self.assertEqual(Motion(), self.driver.requested)

    async def test_fault_remains_latched(self):
        await self.arm_and_move()
        self.driver.fault = "over-current"
        self.core.tick()
        self.driver.fault = None
        self.assertFalse((await self.send("arm", neutral=True))["ok"])
        self.assertEqual("over-current", self.core.fault)

    async def test_non_neutral_arm_is_rejected(self):
        self.assertFalse((await self.send("arm", neutral=False))["ok"])
        self.assertFalse(self.driver.enabled)


class SessionTests(unittest.TestCase):
    def test_active_session_and_lockout_refused(self):
        for operation, sessions in (({"running": True}, []),
                                    ({"running": False, "lockout": "fault"}, []),
                                    ({"running": False}, [{"status": "starting"}])):
            with self.assertRaises(RuntimeError):
                idle_payloads(operation, sessions)

    def test_idle_service_accepted(self):
        idle_payloads({"running": False, "lockout": None}, [{"status": "completed"}])

    def exercise_session(self, active=True, idle_error=None, child_error=None, diagnostic_pids=()):
        @contextmanager
        def fake_ownership():
            yield 42
        with tempfile.TemporaryDirectory() as directory:
            state = Path(directory) / "state.json"
            report = {"service": "active" if active else "inactive", "wheel_controllers": list(diagnostic_pids),
                      "service_pid": 100,
                      "interpreter": "/existing/sdk/python", "almond_home": "/existing/settings"}
            child = MagicMock()
            child.wait.return_value = 0
            child.poll.return_value = 0
            child.stdout.readline.side_effect = [b"ARM_READY 8768\n", b"VIDEO_READY port=8767\n"]
            with patch.object(session, "STATE", state), \
                 patch.object(session, "ownership", fake_ownership), \
                 patch.object(session, "inspect_runtime", return_value=report), \
                 patch.object(session, "check_idle", side_effect=idle_error) as idle, \
                 patch.object(session, "idle_service_proxy", side_effect=lambda pid, _service: pid in diagnostic_pids), \
                 patch.object(session, "command") as commands, \
                 patch.object(session, "wheel_processes", side_effect=[list(diagnostic_pids), [], []] if active and idle_error is None else None,
                              return_value=[]), \
                 patch.object(session, "session_workers", return_value=[]), \
                 patch("select.select", return_value=([child.stdout], [], [])), \
                 patch.object(session.signal, "SIGHUP", 1, create=True), \
                 patch.object(session.signal, "SIGKILL", 9, create=True), \
                 patch.object(session.signal, "signal"), \
                 patch.object(session.os, "killpg", create=True) as terminate, \
                 patch.object(session, "camera_group_alive", return_value=False), \
                 patch.object(session.subprocess, "Popen", return_value=child, side_effect=child_error) as spawn:
                args = MagicMock(port=8766, tracking_tenths=20, app_planning=None)
                if idle_error or child_error:
                    with self.assertRaises(RuntimeError):
                        session.run_session(args)
                else:
                    session.run_session(args)
                    self.assertEqual(3, spawn.call_count)
                    arm_spawn, video_spawn, base_spawn = spawn.call_args_list
                    self.assertIn("arm_server.py", arm_spawn.args[0][2])
                    self.assertIn("AXOL_CONTROLLER_ARM_TOKEN", arm_spawn.kwargs["env"])
                    self.assertEqual(arm_spawn.kwargs["env"]["AXOL_CONTROLLER_INTERLOCK"], base_spawn.kwargs["env"]["AXOL_CONTROLLER_INTERLOCK"])
                    self.assertIn("video_server.py", video_spawn.args[0][2])
                    self.assertIn("AXOL_CONTROLLER_VIDEO_TOKEN", video_spawn.kwargs["env"])
                    self.assertEqual((42,), video_spawn.kwargs["pass_fds"])
                    self.assertEqual(session.subprocess.PIPE, video_spawn.kwargs["stdout"])
                    self.assertEqual(session.subprocess.DEVNULL, video_spawn.kwargs["stderr"])
                    self.assertEqual(2, child.stdout.readline.call_count)
                    self.assertTrue(terminate.called, "Camera group must exit before restoration")
                self.assertFalse(state.exists())
                return commands.call_args_list, idle.call_count, spawn.call_args

    def test_active_service_is_restored_and_lock_inherited(self):
        calls, idle_count, spawn = self.exercise_session()
        self.assertEqual([("systemctl", "stop", "axol.service"), ("systemctl", "start", "axol.service")],
                         [call.args for call in calls])
        self.assertEqual(2, idle_count)
        self.assertEqual((42,), spawn.kwargs["pass_fds"])
        self.assertTrue(spawn.kwargs["start_new_session"])
        self.assertEqual("/existing/settings", spawn.kwargs["env"]["ALMOND_HOME"])

    def test_initially_inactive_service_remains_inactive(self):
        calls, idle_count, _ = self.exercise_session(active=False)
        self.assertEqual([], calls)
        self.assertEqual(0, idle_count)

    def test_idle_web_diagnostics_handover_and_restore_without_motor_authority(self):
        calls, idle_count, spawn = self.exercise_session(diagnostic_pids=(201, 202))
        self.assertEqual([("systemctl", "stop", "axol.service"), ("systemctl", "start", "axol.service")],
                         [call.args for call in calls])
        self.assertEqual(2, idle_count)
        self.assertNotIn("enable", spawn.args[0])

    def test_active_service_cannot_handover_diagnostics(self):
        calls, _, spawn = self.exercise_session(diagnostic_pids=(201,), idle_error=RuntimeError("active operation"))
        self.assertEqual([], calls)
        self.assertIsNone(spawn)

    def test_independent_controller_blocks_handoff_before_service_stop(self):
        with patch.object(session, "check_idle"), \
             patch.object(session, "idle_service_proxy", return_value=False):
            for state in ("active", "inactive"):
                with self.assertRaisesRegex(RuntimeError, "Another Axol Rust controller"):
                    session.check_handoff({"service": state, "service_pid": 100, "wheel_controllers": [201]})

    def test_service_proxy_identity_requires_mode_and_verified_ancestry(self):
        with tempfile.TemporaryDirectory() as directory:
            proc = Path(directory)
            def process(pid, parent, mode="proxy"):
                path = proc / str(pid)
                path.mkdir(exist_ok=True)
                (path / "cmdline").write_bytes(f"/sdk/axol-rt\0{mode}\0".encode())
                (path / "status").write_text(f"Name:\taxol-rt\nPPid:\t{parent}\n")
            process(201, 100)
            process(202, 201)
            process(203, 999)
            process(204, 100, "jelly")
            process(205, 100, "serve")
            process(206, 207)
            process(207, 206)
            for pid in (201, 202):
                self.assertTrue(session.idle_service_proxy(pid, 100, proc))
            for pid in (203, 204, 205, 206, 999):
                self.assertFalse(session.idle_service_proxy(pid, 100, proc))
            self.assertFalse(session.idle_service_proxy(201, 0, proc))

    def test_idle_refusal_never_stops_service(self):
        calls, _, spawn = self.exercise_session(idle_error=RuntimeError("active operation"))
        self.assertEqual([], calls)
        self.assertIsNone(spawn)

    def test_adapter_start_failure_restores_service(self):
        calls, _, _ = self.exercise_session(child_error=RuntimeError("spawn failure"))
        self.assertEqual("start", calls[-1].args[1])

    def test_recovery_refuses_a_live_rust_controller(self):
        with patch.object(session, "wheel_processes", return_value=[123]), \
             patch.object(session, "command") as commands:
            with self.assertRaises(RuntimeError):
                session.restore_saved_service()
            commands.assert_not_called()


if __name__ == "__main__":
    unittest.main()
