import asyncio
import base64
import io
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import video_server
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed


class VideoTests(unittest.IsolatedAsyncioTestCase):
    def test_settings_keep_slots_serials_eye_and_disable(self):
        specs = video_server.camera_specs({"cameras": {"serials": {"overhead": "123", "left_arm": "456"},
                                                       "stream": {"overhead": "right", "left_arm": False}}})
        self.assertEqual("right", specs[0]["eye"])
        self.assertEqual("123", specs[0]["serial"])
        self.assertEqual("disabled", specs[1]["status"])
        self.assertEqual("unassigned", specs[2]["status"])
        duplicate = video_server.camera_specs({"cameras": {"serials": {"overhead": "1", "left_arm": "1"}}})
        self.assertEqual("fault", duplicate[1]["status"])

    def test_packet_limits(self):
        with self.assertRaises(ValueError):
            video_server.envelope({}, b"x" * (video_server.MAX_JPEG + 1))

    async def test_all_feeds_authentication_competing_viewer_and_reconnect(self):
        with socket.socket() as port_source:
            port_source.bind(("127.0.0.1", 0))
            port = port_source.getsockname()[1]
        process = subprocess.Popen([sys.executable, "-u", str(Path(video_server.__file__)), "--simulate", "--port", str(port)],
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=dict(os.environ, AXOL_CONTROLLER_VIDEO_TOKEN="video-test"))
        try:
            ready = await asyncio.wait_for(asyncio.to_thread(process.stdout.readline), 5)
            self.assertTrue(ready.startswith(b"VIDEO_READY"), ready)
            uri = f"ws://127.0.0.1:{port}/video"
            async with connect(uri) as wrong:
                await wrong.send(json.dumps(dict(version=1, kind="hello", token="wrong")))
                with self.assertRaises(ConnectionClosed):
                    await wrong.recv()
            for trial in range(2):
                async with connect(uri, max_size=video_server.MAX_JPEG + 8196) as viewer:
                    await viewer.send(json.dumps(dict(version=1, kind="hello", token="video-test")))
                    await viewer.send('{"kind":"next"}')
                    await viewer.recv()  # Claim before the competing viewer arrives.
                    async with connect(uri) as competitor:
                        await competitor.send(json.dumps(dict(version=1, kind="hello", token="video-test")))
                        with self.assertRaises(ConnectionClosed):
                            await competitor.recv()
                    sequences = {}
                    deadline = asyncio.get_running_loop().time() + 10
                    while len(sequences) < 3 and asyncio.get_running_loop().time() < deadline:
                        await viewer.send('{"kind":"next"}')
                        packet = await viewer.recv()
                        size = struct.unpack("<I", packet[:4])[0]
                        header = json.loads(packet[4:4 + size])
                        self.assertEqual(3, len(header["feeds"]))
                        if "frame" in header:
                            frame = header["frame"]
                            jpeg = packet[4 + size:]
                            self.assertTrue(jpeg.startswith(b"\xff\xd8"))
                            self.assertTrue(jpeg.endswith(b"\xff\xd9"))
                            self.assertGreater(frame["sequence"], sequences.get(frame["slot"], 0))
                            sequences[frame["slot"]] = frame["sequence"]
                        await asyncio.sleep(.03)
                    self.assertEqual(set(video_server.SLOTS), set(sequences))
                    async with connect(f"ws://127.0.0.1:{port}/policy",max_size=12*1024*1024) as snapshot:
                        await snapshot.send(json.dumps(dict(version=1,kind="hello",token="video-test")))
                        await snapshot.send('{"kind":"capture_policy"}')
                        captured=json.loads(await snapshot.recv())
                        self.assertTrue(captured["simulation"])
                        self.assertEqual(3,len(captured["cameras"]))
                        self.assertLessEqual(max(camera['latest_seen'] for camera in captured['cameras'])-
                                             min(camera['seen'] for camera in captured['cameras']),.15)
                        images={name:png for camera in captured["cameras"] for name,png in camera["images"].items()}
                        self.assertEqual({"head_left","head_right","left_wrist","right_wrist"},set(images))
                        from PIL import Image
                        for png in images.values():
                            image=Image.open(io.BytesIO(base64.b64decode(png)))
                            self.assertEqual((960,600),image.size);self.assertEqual("PNG",image.format)
                    # A policy snapshot never replaces the normal preview owner.
                    await viewer.send('{"kind":"next"}')
                    self.assertIsInstance(await viewer.recv(),bytes)
                await asyncio.sleep(.3)
        finally:
            process.terminate()
            try:
                await asyncio.wait_for(asyncio.to_thread(process.wait), 5)
            except asyncio.TimeoutError:
                process.kill()
                process.wait()
            process.stdout.close()
            process.stderr.close()





class NativeCaptureTests(unittest.TestCase):
    def test_native_exposures_are_frozen_before_encoding_and_pipe_delivery(self):
        raw=np.full((600,960,4),7,dtype=np.uint8)
        sources={name:Mock(read_latest_bgra_with_ts=Mock(return_value=(raw,0.,received)))
                 for name,received in [('head_left',99.98),('head_right',99.99)]}
        with patch('video_server.time.perf_counter',side_effect=[100.,100.01]),patch('video_server.time.monotonic',side_effect=[200.,200.01]):
            frames,seen,latest=video_server.read_policy_frames(sources)
        raw[:]=0
        self.assertAlmostEqual(199.98,seen)
        self.assertAlmostEqual(199.99,latest)
        for frame in frames.values():
            self.assertEqual((600,960,3),frame.shape)
            self.assertTrue(np.all(frame==7))

    def test_stale_future_and_wrong_size_native_frames_are_rejected(self):
        for received,shape in [(99.49,(600,960,4)),(100.01,(600,960,4)),(99.99,(480,640,4))]:
            source=Mock(read_latest_bgra_with_ts=Mock(return_value=(np.zeros(shape,dtype=np.uint8),0.,received)))
            with self.subTest(received=received,shape=shape),patch('video_server.time.perf_counter',return_value=100.),self.assertRaisesRegex(ValueError,'fresh native'):
                video_server.read_policy_frames({'head_left':source})

    def test_stereo_exposure_skew_is_not_hidden_by_encoding(self):
        raw=np.zeros((600,960,4),dtype=np.uint8)
        sources={name:Mock(read_latest_bgra_with_ts=Mock(return_value=(raw,0.,received)))
                 for name,received in [('head_left',99.8),('head_right',99.98)]}
        with patch('video_server.time.perf_counter',return_value=100.),patch('video_server.time.monotonic',return_value=200.),self.assertRaisesRegex(ValueError,'150 ms'):
            video_server.read_policy_frames(sources)


class CoordinatedCaptureTests(unittest.IsolatedAsyncioTestCase):
    async def test_misaligned_batch_is_recaptured_as_a_whole(self):
        captures=[]
        for first,second in [(100.,101.),(100.2,101.01),(100.01,101.02)]:
            captures.append(Mock(policy_snapshot=Mock(side_effect=[dict(seen=first),dict(seen=second)])))
        batch=await video_server.capture_policy_batch(captures)
        self.assertEqual([101.,101.01,101.02],[item['seen'] for item in batch])
        self.assertTrue(all(capture.policy_snapshot.call_count==2 for capture in captures))

    async def test_retries_remain_bounded_and_include_stereo_latest_time(self):
        captures=[Mock(policy_snapshot=Mock(return_value=value)) for value in
                  [dict(seen=100.,latest_seen=100.14),dict(seen=99.98),dict(seen=100.)]]
        with self.assertRaisesRegex(ValueError,'150 ms'):
            await video_server.capture_policy_batch(captures)
        self.assertTrue(all(capture.policy_snapshot.call_count==3 for capture in captures))


class NativeReceiptTests(unittest.TestCase):
    def test_only_locally_fresh_native_captures_mint_receipts(self):
        header=dict(sequence=12,policy_images={'left_wrist':'fixture'})
        self.assertEqual(dict(sequence=12,seen=100.,published=100.5),video_server.policy_receipt(header,100.,100.5))
        for captured,published in [(100.,100.501),(100.,99.99),(float('nan'),100.)]:
            self.assertIsNone(video_server.policy_receipt(header,captured,published))
        self.assertIsNone(video_server.policy_receipt(dict(sequence=12),100.,100.01))
        self.assertIsNone(video_server.policy_receipt(dict(sequence=12,policy_images={}),100.,100.01))


if __name__ == "__main__":
    unittest.main()
