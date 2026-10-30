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


if __name__ == "__main__":
    unittest.main()
