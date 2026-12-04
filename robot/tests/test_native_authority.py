"""No motors. Exercise the Jetson ARM64 binary and motor-side IPC on Linux."""
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import time
import unittest
import uuid
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from native_authority import NativeRemoteAuthority


@unittest.skipUnless(sys.platform == "linux" and Path(__file__).resolve().parents[1].joinpath("axol-jetson").is_file(),
                     "requires bundled Linux worker")
class NativeGrantTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.endpoint = str(Path(folder.name) / "authority")
        env = patch.dict(os.environ, AXOL_AUTHORITY_SOCKET=self.endpoint)
        env.start()
        self.addCleanup(env.stop)
        self.gate = NativeRemoteAuthority("test-session-token", 200)
        self.addCleanup(self.gate.close)
        self.generation = str(uuid.uuid4())
        self.gate.owner(self.generation)
        self.client = socket.socket(socket.AF_UNIX)
        self.client.settimeout(1)
        self.client.connect(self.endpoint)
        self.responses = self.client.makefile("rb")
        self.addCleanup(self.client.close)
        self.addCleanup(self.responses.close)
        self.id = str(uuid.uuid4())
        self.sequence = 0
        self.send(dict(kind="authority_hello", token="test-session-token"))
        self.assertEqual("authority_hello", self.response()["kind"])

    def send(self, value):
        self.client.sendall(json.dumps(dict(version=1, generation=self.generation, **value)).encode() + b"\n")

    def response(self):
        return json.loads(self.responses.readline())

    def grant(self):
        return dict(epoch=2, authority_epoch=2, authority_id=self.id, can_move=True, age_ms=0,
                    authority_deadline=time.monotonic()+.19)

    def pulse(self, **fields):
        self.sequence += 1
        self.send(dict(self.grant(), kind="authority", sequence=self.sequence) | fields)
        return self.response()["outcome"]

    def test_receipt_during_motor_loop_stall_expiry_and_fresh_start(self):
        self.gate.begin(self.grant())
        for _ in range(8):
            time.sleep(.04)
            self.assertEqual("renewed", self.pulse())
        self.assertFalse(self.gate.expired(None))
        self.assertEqual(8, self.gate.last_received["sequence"])
        time.sleep(.22)
        self.assertTrue(self.gate.expired(None))
        self.assertEqual("expired", self.pulse())
        with self.assertRaises(ValueError):
            self.gate.begin(self.grant())
        self.id = str(uuid.uuid4())
        self.gate.begin(self.grant())
        self.gate.revoke()
        self.assertEqual("inactive", self.pulse())

    def test_streaming_guard_cost_on_robot_clock(self):
        from statistics import median
        self.gate.begin(self.grant())
        q = [0.]*14
        times = []
        for step in range(1000):
            if step % 10 == 0:
                self.assertIn(self.pulse(), ("renewed", "superseded"))
            start = time.perf_counter_ns()
            self.assertEqual((None, None), self.gate.motion_tick(.008, .02, .1, False, 0.))
            self.assertEqual([None, False], self.gate.tracking(q, q, 2., ([0.,0.],[0.,0.])))
            times.append((time.perf_counter_ns() - start) / 1000)
        ordered = sorted(times)
        print(f"Jetson timing and tracking RPC pair: p50 {median(times):.0f} us, p95 {ordered[949]:.0f} us")

    def test_tracking_reports_first_worst_joint_and_jaw_limit(self):
        measured = [0.]*14
        target = measured.copy()
        self.assertEqual([None, False], self.gate.tracking(measured,target,2.,([0.,0.],[.03,0.])))
        target[2] = target[8] = .2
        self.assertEqual([2, True], self.gate.tracking(measured,target,2.,([0.,0.],[.031,0.])))
        with self.assertRaises(ValueError):
            self.gate.tracking(measured[:-1],target,2.)
        self.assertEqual([2, False], self.gate.tracking(measured,target,2.))

    def test_motor_tick_requires_fresh_timing_and_a_live_grant(self):
        self.gate.begin(self.grant())
        def tick(gap=.01, feedback_age=.02, elapsed=.1, native_reset=False):
            return self.gate.motion_tick(gap, feedback_age, elapsed, native_reset, 0)
        self.assertEqual((None, None), tick())
        self.assertIn("Control-loop gap", tick(gap=.06)[0])
        self.assertIn("telemetry age", tick(feedback_age=.11)[0])
        self.assertIn("30-second", tick(elapsed=30., native_reset=True)[0])
        self.gate.revoke("operator stop")
        reason, trace = tick()
        self.assertEqual("operator stop", reason)
        self.assertTrue(trace["channel_connected"])
        self.gate.process.kill()
        self.gate.process.wait(timeout=2)
        self.assertIn("hold retained", tick()[0])

    def test_arm_status_renews_active_grant_and_keeps_session(self):
        import asyncio
        from dataclasses import replace
        from arm_server import ArmController, SimulatedArms
        from arm_interlock import Interlock

        async def exercise():
            controller = ArmController(SimulatedArms(), Interlock(Path(self.endpoint).with_name("session")))
            await controller.claim()
            controller.state = replace(controller.state, generation=self.generation)
            controller.remote_authority = self.gate
            epoch = controller.state.epoch
            self.gate.begin(dict(self.grant(), epoch=epoch, authority_epoch=epoch))
            try:
                for sequence, active in enumerate((True, False, True), 1):
                    grant = dict(self.grant(), authority_epoch=epoch)
                    if not active:
                        grant["authority_id"] = str(uuid.uuid4())
                    reply = await controller.handle(dict(version=1, kind="status", epoch=epoch,
                        generation=self.generation, sequence=sequence, can_move=True, age_ms=0,
                        lease_renewal=grant))
                    self.assertTrue(reply["ok"], reply["error"])
                    self.assertEqual(active, reply["renewed_control"])
                    trace = self.gate.last_received
                    self.assertEqual("control", trace["renewal_source"])
                    self.assertEqual(sequence if active else sequence-1, trace["sequence"])
                    self.assertEqual(self.generation, reply["status"]["generation"])
            finally:
                await controller.release()

        asyncio.run(exercise())

    def test_transport_bridges_forward_reliable_renewals_to_rust(self):
        import asyncio
        from types import SimpleNamespace
        from livekit_bridge import Bridge
        from quic_bridge import Lane
        from rtc_wire import Reassembly, encode

        self.client.shutdown(socket.SHUT_RDWR)
        async def exercise(livekit):
            end = time.monotonic() + 1
            while self.gate.connected and time.monotonic() < end:
                await asyncio.sleep(.005)
            replies = asyncio.Queue()
            async def transmit(channel, frame):
                self.assertEqual(2, channel)
                await replies.put(frame)
            async def publish(frame, **options):
                self.assertTrue(options["reliable"])
                await replies.put(frame)
            lane = Lane("control", 8766, transmit, asyncio.Event())
            if livekit:
                lane.send = Bridge.send.__get__(lane)
                lane.send_lock = asyncio.Lock()
                lane.room = SimpleNamespace(local_participant=SimpleNamespace(publish_data=publish))
                lane.remote = "controller"
            stream = str(uuid.uuid4())
            reader = Reassembly()
            async def inject(seq, kind, payload):
                for frame in encode(stream, seq, kind, payload):
                    await lane.incoming.put(frame)
            async def reply():
                frame = await asyncio.wait_for(replies.get(), 1)
                return json.loads(reader.accept(frame)[3])
            dispatcher = asyncio.create_task(lane.dispatch())
            try:
                await inject(1, 1, b"/authority")
                hello = dict(version=1, kind="authority_hello", generation=self.generation, token="test-session-token")
                await inject(2, 2, json.dumps(hello).encode())
                self.assertEqual("authority_hello", (await reply())["kind"])
                self.id = str(uuid.uuid4())
                self.gate.begin(self.grant())
                pulse = dict(self.grant(), version=1, kind="authority", generation=self.generation, sequence=1)
                await inject(3, 2, json.dumps(pulse).encode())
                self.assertEqual("renewed", (await reply())["outcome"])
                trace = self.gate.last_received
                self.assertLessEqual(trace["bridge_received_s"], trace["rust_received_s"])
                await inject(4, 3, b"")
                await asyncio.wait_for(replies.get(), 1)
            finally:
                dispatcher.cancel()
                await asyncio.gather(dispatcher, return_exceptions=True)
                for task in list(lane.tasks):
                    task.cancel()
                await asyncio.gather(*lane.tasks, return_exceptions=True)
        asyncio.run(exercise(False))
        asyncio.run(exercise(True))

    def test_reordered_deadlines_revocation_and_receiver_loss(self):
        self.gate.begin(self.grant())
        self.assertEqual("superseded", self.pulse(authority_deadline=time.monotonic()+.08))
        self.assertEqual("expired_packet", self.pulse(authority_deadline=time.monotonic()-.1))
        self.assertEqual("stale", self.pulse(authority_epoch=1))
        self.assertEqual("revoked", self.pulse(can_move=False))
        self.assertTrue(self.gate.expired(None))
        self.id = str(uuid.uuid4())
        self.gate.begin(self.grant())
        self.client.shutdown(socket.SHUT_RDWR)
        end = time.monotonic()+1
        while self.gate.connected and time.monotonic()<end:
            time.sleep(.005)
        self.assertFalse(self.gate.connected)
        self.assertTrue(self.gate.expired(None))
        self.gate.process.kill()
        self.gate.process.wait(timeout=2)
        self.assertTrue(self.gate.expired(None))
        self.gate.revoke()


if __name__ == "__main__":
    unittest.main()
