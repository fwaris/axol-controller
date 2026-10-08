"""Read-only, pull-based camera previews. Never imports Jelly or sends motor commands."""
from __future__ import annotations

import argparse
import asyncio
import io
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import threading
import time

SLOTS = ("overhead", "left_arm", "right_arm")
LABELS = {"overhead": "Head / downward stereo", "left_arm": "Left wrist", "right_arm": "Right wrist"}
MAX_JPEG = 512 * 1024
MAX_HEADER = 8192
PREVIEW_WIDTH = 480
PREVIEW_FPS = 5
JPEG_QUALITY = 55


def camera_specs(settings):
    cameras = settings.get("cameras", {})
    serials = cameras.get("serials", {})
    streams = cameras.get("stream", {})
    resolution = cameras.get("stream_resolution", "SVGA")
    dimensions = {"SVGA": (960, 600), "HD1080": (1920, 1080), "HD1200": (1920, 1200)}
    width, height = dimensions.get(resolution, (960, 600))
    specs = []
    assigned = set()
    for slot in SLOTS:
        raw = serials.get(slot, "")
        enabled = streams.get(slot, "both" if slot == "overhead" else True)
        serial = int(raw) if str(raw).isdigit() and int(raw) > 0 else 0
        status = "opening" if serial else "unassigned"
        detail = "Opening camera…" if serial else "No serial assigned in Axol settings"
        if enabled is False:
            status, detail = "disabled", "Streaming disabled in Axol settings"
        if serial and serial in assigned:
            status, detail = "fault", "Duplicate camera serial in Axol settings"
        assigned.add(serial)
        specs.append(dict(slot=slot, label=LABELS[slot], serial=str(serial) if serial else "",
                          width=width, height=height, eye="right" if enabled == "right" else "left",
                          status=status, detail=detail))
    return specs


def envelope(header, jpeg=b""):
    encoded = json.dumps(header, separators=(",", ":")).encode()
    if len(encoded) > MAX_HEADER or len(jpeg) > MAX_JPEG:
        raise ValueError("Camera packet exceeds preview limits")
    return struct.pack("<I", len(encoded)) + encoded + jpeg


def write_worker(output, header, jpeg=b""):
    output.write(json.dumps(header, separators=(",", ":")).encode() + b"\n")
    output.write(jpeg)
    output.flush()


def worker(spec, simulate):
    # Native camera open/grab is isolated from the base and the other cameras.
    # Keep SDK/native logs away from the binary frame pipe.
    output = os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=0)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    camera = None
    try:
        if simulate:
            from PIL import Image, ImageDraw
            def capture():
                image = Image.new("RGB", (480, 300), (25, 48, 65))
                draw = ImageDraw.Draw(image)
                x = int(time.monotonic() * 80) % 420
                draw.rectangle((x, 120, x + 60, 180), fill=(70, 220, 170))
                draw.text((24, 24), "SIMULATION / " + spec["label"], fill="white")
                stream = io.BytesIO()
                image.save(stream, format="JPEG", quality=JPEG_QUALITY)
                return stream.getvalue(), 480, 300, 0
        else:
            try:
                from almond_axol.utils.affinity import pin_background
                pin_background()
            except (ImportError, OSError):
                pass
            import cv2
            cv2.setNumThreads(1)
            from almond_axol.zed.devices import list_zed_devices_inproc
            from almond_axol.video.zed_sdk import ZedSdkCameraConfig, ZedSdkCamera, ZedSdkStereoCamera
            device = next((d for d in list_zed_devices_inproc() if str(d["serial"]) == spec["serial"]), None)
            if device is None:
                raise RuntimeError("Assigned camera is not detected")
            stereo = device["kind"] == "stereo"
            config = ZedSdkCameraConfig(serial=int(spec["serial"]), fps=None, width=spec["width"],
                                        height=spec["height"], color_mode="bgr", stereo=stereo)
            camera = (ZedSdkStereoCamera if stereo else ZedSdkCamera)(config)
            camera.connect()
            view = (camera.right_view if spec["eye"] == "right" else camera.left_view) if stereo else camera
            def capture():
                frame, _capture_ts, received = view.read_latest_bgra_with_ts()
                if time.perf_counter() - received > 0.5:
                    raise RuntimeError("Camera frame is stale")
                height, width = frame.shape[:2]
                scale = min(1.0, PREVIEW_WIDTH / width)
                resized = cv2.resize(frame, (int(width * scale), int(height * scale))) if scale < 1 else frame
                ok, encoded = cv2.imencode(".jpg", resized, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                if not ok:
                    raise RuntimeError("JPEG encoding failed")
                return encoded.tobytes(), resized.shape[1], resized.shape[0], max(0, (time.perf_counter()-received)*1000)
        write_worker(output, {"status": "ready", "length": 0})
        sequence = 0
        for line in sys.stdin.buffer:
            if line != b"GET\n":
                break
            try:
                jpeg, width, height, capture_age_ms = capture()
                if len(jpeg) > MAX_JPEG:
                    raise RuntimeError("JPEG exceeds preview size limit")
                sequence += 1
                write_worker(output, dict(status="live", sequence=sequence, width=width, height=height, capture_age_ms=capture_age_ms, length=len(jpeg)), jpeg)
            except Exception as error:
                write_worker(output, dict(status="fault", detail=str(error)[:200], length=0))
    except Exception as error:
        write_worker(output, dict(status="fault", detail=str(error)[:200], length=0))
    finally:
        if camera is not None:
            camera.disconnect()


class Capture:
    """Thin process/pipe boundary retaining exactly one latest JPEG."""
    def __init__(self, spec, simulate, lock_fd):
        self.spec = spec
        self.latest = None
        self.status = spec["status"]
        self.detail = spec["detail"]
        self.started = time.monotonic()
        self.gate = threading.Lock()
        self.process = None
        if self.status == "opening":
            args = [sys.executable, "-u", __file__, "--worker", json.dumps(spec)]
            if simulate:
                args.append("--simulate")
            self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=sys.stderr,
                                            pass_fds=(lock_fd,) if lock_fd is not None else ())
            threading.Thread(target=self.pump, daemon=True).start()

    def read_packet(self):
        line = self.process.stdout.readline(MAX_HEADER + 1)
        if not line or len(line) > MAX_HEADER or not line.endswith(b"\n"):
            raise RuntimeError("Camera worker ended or returned an invalid header")
        header = json.loads(line)
        length = header["length"]
        if not isinstance(length, int) or not 0 <= length <= MAX_JPEG:
            raise RuntimeError("Invalid camera worker frame length")
        jpeg = self.process.stdout.read(length)
        if len(jpeg) != length:
            raise RuntimeError("Camera worker ended during a frame")
        return header, jpeg

    def pump(self):
        import uuid
        from arm_interlock import Interlock
        health = Interlock()
        source = str(uuid.uuid4())
        history = []
        try:
            header, _ = self.read_packet()
            if header["status"] != "ready":
                raise RuntimeError(header.get("detail", "Camera startup failed"))
            while self.process.poll() is None:
                self.process.stdin.write(b"GET\n")
                self.process.stdin.flush()
                header, jpeg = self.read_packet()
                if jpeg:
                    # Worker reports capture age, so buffering cannot refresh an old frame.
                    captured = time.monotonic() - header.get('capture_age_ms', 60000) / 1000
                    header['source_id'] = source
                    history = (history + [{'sequence': header['sequence'], 'seen': captured}])[-32:]
                    health.publish_snapshot('.camera-' + self.spec['slot'],
                        {'live': True, 'seen': captured, 'source_id': source, 'history': history})
                else:
                    health.publish_snapshot('.camera-' + self.spec['slot'], {'live': False})
                with self.gate:
                    self.status = header["status"]
                    self.detail = header.get("detail", f"Preview only · {self.spec['eye']} eye" if self.spec["slot"] == "overhead" else "Preview only")
                    self.latest = (header, jpeg, time.monotonic()) if jpeg else None
                time.sleep(1 / PREVIEW_FPS)
        except Exception as error:
            health.publish_snapshot('.camera-' + self.spec['slot'], {'live': False})
            with self.gate:
                self.status, self.detail, self.latest = "fault", str(error)[:200], None

    def snapshot(self):
        with self.gate:
            status, detail, latest = self.status, self.detail, self.latest
        if status == "opening" and time.monotonic() - self.started > 25:
            status, detail = "fault", "Camera open timed out; reconnect to retry"
        if latest and time.monotonic() - latest[2] > 0.7:
            status, detail, latest = "stale", "No fresh camera frame", None
        return dict(slot=self.spec["slot"], label=self.spec["label"], serial=self.spec["serial"],
                    status=status, detail=detail), latest

    def stop(self):
        if self.process is not None:
            self.process.terminate() if self.process.poll() is None else None
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=3)
            self.process.stdin.close()
            self.process.stdout.close()


async def serve(args):
    if not args.simulate:
        try:
            from almond_axol.utils.affinity import pin_background
            pin_background()
        except ImportError:
            pass
    from websockets.asyncio.server import serve as websocket_server
    from websockets.exceptions import ConnectionClosed
    token = os.environ.get("AXOL_CONTROLLER_VIDEO_TOKEN", "simulation" if args.simulate else "")
    if not token:
        raise RuntimeError("Video must run inside the managed session")
    settings = ({"cameras": {"serials": dict(zip(SLOTS, ("1", "2", "3")))}} if args.simulate
                else json.loads((Path(os.environ.get("ALMOND_HOME", str(Path.home() / ".almond"))) / "settings.json").read_text()))
    specs = camera_specs(settings)
    owner = None
    captures = []
    stop = asyncio.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            asyncio.get_running_loop().add_signal_handler(sig, stop.set)
        except NotImplementedError:
            pass

    async def handle(socket):
        nonlocal owner, captures
        try:
            hello = json.loads(await asyncio.wait_for(socket.recv(), 5))
            if hello != {"version": 1, "kind": "hello", "token": token}:
                await socket.close(1008, "Invalid camera session")
                return
            if owner is not None:
                await socket.close(1008, "Camera viewer already connected")
                return
            owner = socket
            if not captures:
                captures = [Capture(spec, args.simulate, args.lock_fd) for spec in specs]
            sent = {slot: 0 for slot in SLOTS}
            cursor = 0
            while not stop.is_set():
                request = json.loads(await asyncio.wait_for(socket.recv(), 5))
                if request != {"kind": "next"}:
                    await socket.close(1008, "Expected next frame request")
                    break
                snapshots = [capture.snapshot() for capture in captures]
                header = {"version": 1, "feeds": [s[0] for s in snapshots]}
                jpeg = b""
                for offset in range(len(SLOTS)):
                    index = (cursor + offset) % len(SLOTS)
                    feed, latest = snapshots[index]
                    if latest and latest[0]["sequence"] > sent[feed["slot"]]:
                        frame, jpeg, timestamp = latest
                        header["frame"] = dict(slot=feed["slot"], sequence=frame["sequence"], width=frame["width"],
                                               height=frame["height"], source_id=frame['source_id'], age_ms=int((time.monotonic() - timestamp) * 1000 + frame.get('capture_age_ms', 60000)))
                        sent[feed["slot"]] = frame["sequence"]
                        cursor = (index + 1) % len(SLOTS)
                        break
                await socket.send(envelope(header, jpeg))
        except (ConnectionClosed, asyncio.TimeoutError, ValueError):
            pass
        finally:
            if owner is socket:
                for capture in captures:
                    capture.stop()
                captures = []
                owner = None

    async with websocket_server(handle, "127.0.0.1", args.port, max_size=4096, max_queue=1, compression=None):
        # Open the physical cameras before the motor adapter begins timed traffic.
        # Native camera initialization can stall the shared Jetson capture daemon.
        captures = [Capture(spec, args.simulate, args.lock_fd) for spec in specs]
        deadline = time.monotonic() + 26
        while any(capture.snapshot()[0]["status"] == "opening" for capture in captures) and time.monotonic() < deadline and not stop.is_set():
            await asyncio.sleep(.05)
        for capture in captures:
            if capture.snapshot()[0]["status"] in ("opening", "fault"):
                capture.stop()
        print(f"VIDEO_READY port={args.port}", flush=True)
        await stop.wait()
        for capture in captures:
            capture.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--simulate", action="store_true")
    parser.add_argument("--worker")
    parser.add_argument("--lock-fd", type=int)
    args = parser.parse_args()
    if args.worker:
        worker(json.loads(args.worker), args.simulate)
    else:
        asyncio.run(serve(args))


if __name__ == "__main__":
    main()
