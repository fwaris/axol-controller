"""Read-only, pull-based camera previews. Never imports Jelly or sends motor commands."""
from __future__ import annotations

import argparse
import base64
import asyncio
import io
import json
import math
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
MAX_WORKER_HEADER = 8 * 1024 * 1024
# Keep preview traffic small enough to coexist with timed controls over relays.
# Policy snapshots use their separate native 960x600 PNG capture path.
PREVIEW_WIDTH = 320
PREVIEW_FPS = 5
JPEG_QUALITY = 40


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


def policy_receipt(header, captured, published):
    """Robot-local proof of a fresh native capture; previews cannot mint one."""
    sequence=header.get('sequence')
    if (not header.get('policy_images') or type(sequence) is not int or sequence<1
        or not all(math.isfinite(value) for value in (captured,published))
        or not 0<=published-captured<=.5):
        return None
    receipt=dict(sequence=sequence,seen=captured,published=published)
    if 'policy_latest_at' in header:
        latest=header['policy_latest_at']
        if not math.isfinite(latest) or not captured<=latest<=published or latest-captured>.15:
            return None
        receipt['latest_seen']=latest
    return receipt


def read_policy_frames(selected):
    """Freeze native inputs before encoding; use SDK receive times, not pipe arrival."""
    frames={}
    times=[]
    for name,source in selected.items():
        raw,_,received=source.read_latest_bgra_with_ts()
        age=time.perf_counter()-received
        if raw.shape[:2]!=(600,960) or not math.isfinite(age) or not 0<=age<=.5:
            raise ValueError("Policy requires fresh native 960x600 camera frames")
        times.append(time.monotonic()-age)
        frames[name]=raw[:,:,:3].copy()
    if not times or max(times)-min(times)>.15:
        raise ValueError("Policy stereo views are not synchronized within 150 ms")
    return frames,min(times),max(times)


async def capture_policy_batch(captures):
    """Recapture a bounded number of times rather than accepting misaligned views."""
    spread=0.
    for _ in range(3):
        batch=await asyncio.gather(*(asyncio.to_thread(capture.policy_snapshot) for capture in captures))
        spread=max(item.get("latest_seen",item["seen"]) for item in batch)-min(item["seen"] for item in batch)
        if spread<=.15:
            return batch
    raise ValueError(f"Policy views are not synchronized within 150 ms ({spread*1000:.1f} ms); capture fresh views")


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
        def policy_images():
            if simulate:
                from PIL import Image
                seen=time.monotonic()
                jpeg, _, _, _ = capture()
                image = Image.open(io.BytesIO(jpeg)).convert("RGB").resize((960,600))
                out = io.BytesIO(); image.save(out,format="PNG")
                encoded = base64.b64encode(out.getvalue()).decode()
                images=({"head_left":encoded,"head_right":encoded} if spec["slot"]=="overhead"
                        else {("left_wrist" if spec["slot"]=="left_arm" else "right_wrist"):encoded})
                return images,seen,seen
            selected = ({"head_left":camera.left_view,"head_right":camera.right_view} if spec["slot"]=="overhead" and stereo
                        else {("left_wrist" if spec["slot"]=="left_arm" else "right_wrist"):view})
            if spec["slot"]=="overhead" and not stereo:
                raise ValueError("Policy requires the head stereo pair")
            frames,seen,latest=read_policy_frames(selected)
            result = {}
            for name,raw in frames.items():
                ok, encoded = cv2.imencode(".png",raw)
                if not ok: raise ValueError("Policy PNG encoding failed")
                result[name] = base64.b64encode(encoded).decode()
            return result,seen,latest
        sequence = 0
        for line in sys.stdin.buffer:
            if line not in (b"GET\n", b"POLICY\n"):
                break
            try:
                jpeg, width, height, capture_age_ms = capture()
                if len(jpeg) > MAX_JPEG:
                    raise RuntimeError("JPEG exceeds preview size limit")
                sequence += 1
                header = dict(status="live", sequence=sequence, width=width, height=height, capture_age_ms=capture_age_ms, length=len(jpeg))
                if line == b"POLICY\n":
                    images,seen,latest=policy_images()
                    header.update(policy_images=images,policy_captured_at=seen,policy_latest_at=latest)
                    header["capture_age_ms"]=(time.monotonic()-seen)*1000
                write_worker(output, header, jpeg)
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
        self.policy = None
        self.policy_request = threading.Event()
        self.policy_ready = threading.Event()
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
        line = self.process.stdout.readline(MAX_WORKER_HEADER + 1)
        if not line or len(line) > MAX_WORKER_HEADER or not line.endswith(b"\n"):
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
        policy_history = []
        try:
            header, _ = self.read_packet()
            if header["status"] != "ready":
                raise RuntimeError(header.get("detail", "Camera startup failed"))
            while self.process.poll() is None:
                want_policy = self.policy_request.is_set()
                if want_policy:self.policy_request.clear()
                self.process.stdin.write(b"POLICY\n" if want_policy else b"GET\n")
                self.process.stdin.flush()
                header, jpeg = self.read_packet()
                receipt=None
                if jpeg:
                    # Native exposure timestamps survive PNG encoding/pipe transfer.
                    # Preview-only frames retain their existing age-based timestamp.
                    published = time.monotonic()
                    captured = (header['policy_captured_at'] if 'policy_images' in header else
                                published-header.get('capture_age_ms',60000)/1000)
                    header['source_id'] = source
                    history = (history + [{'sequence': header['sequence'], 'seen': captured}])[-32:]
                    # Attest native policy frames locally, before their PNGs cross
                    # the remote link. Preview frames are never capture receipts.
                    receipt=policy_receipt(header,captured,published)
                    if receipt is not None:
                        policy_history = (policy_history + [receipt])[-8:]
                    health.publish_snapshot('.camera-' + self.spec['slot'],
                        {'live': True, 'seen': captured, 'source_id': source,
                         'history': history, 'policy_history': policy_history})
                else:
                    health.publish_snapshot('.camera-' + self.spec['slot'], {'live': False})
                if want_policy:
                    with self.gate:
                        self.policy = ({"slot":self.spec["slot"],"source_id":source,"sequence":header.get("sequence"),
                                        "seen":captured,"latest_seen":header.get("policy_latest_at",captured),
                                        "images":header.get("policy_images",{})} if receipt is not None else None)
                    self.policy_ready.set()
                with self.gate:
                    self.status = header["status"]
                    self.detail = header.get("detail", f"Preview only · {self.spec['eye']} eye" if self.spec["slot"] == "overhead" else "Preview only")
                    self.latest = (header, jpeg, time.monotonic()) if jpeg else None
                # Preview cadence must not stagger a requested multi-camera shot.
                self.policy_request.wait(1 / PREVIEW_FPS)
        except Exception as error:
            health.publish_snapshot('.camera-' + self.spec['slot'], {'live': False})
            with self.gate:
                self.status, self.detail, self.latest = "fault", str(error)[:200], None

    def policy_snapshot(self):
        self.policy_ready.clear()
        self.policy_request.set()
        if not self.policy_ready.wait(4): raise ValueError("Camera policy capture timed out")
        with self.gate:
            result = self.policy
        if result is None or not 0 <= time.monotonic()-result["seen"] <= .5:
            raise ValueError("Policy camera capture unavailable or stale")
        return result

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
    native_captures = []
    policy_gate=asyncio.Lock()
    stop = asyncio.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            asyncio.get_running_loop().add_signal_handler(sig, stop.set)
        except NotImplementedError:
            pass

    async def handle(socket):
        nonlocal owner, captures, native_captures
        try:
            hello = json.loads(await asyncio.wait_for(socket.recv(), 5))
            delivery=hello.pop('delivery','ordered')
            if delivery not in ('ordered','rtp','quic') or (delivery in ('rtp','quic') and socket.request.path!='/stream') or hello != {"version": 1, "kind": "hello", "token": token}:
                await socket.close(1008, "Invalid camera session")
                return
            if not args.simulate and socket.request.path not in ("/stream", "/policy"):
                await socket.close(1008, "This adapter requires the H.265 streaming app")
                return
            if socket.request.path == "/stream":
                if owner is not None:
                    raise ValueError("Camera viewer already connected")
                await socket.send(json.dumps(dict(supported=not args.simulate, version=2, clock_version=1, clock=time.monotonic())))
                if args.simulate:
                    return
                owner = socket
                from video_stream import stream
                try:
                    await stream(socket, specs, args.simulate, args.lock_fd, native_captures, rtp=delivery in ("rtp","quic"))
                except Exception as error:
                    await socket.close(1011, str(error)[:120])
                finally:
                    # Physical capture belongs to the exclusive robot session,
                    # so a transient viewer reconnect never reopens the cameras.
                    owner = None
                return
            if socket.request.path == "/policy":
                sources = captures if args.simulate else native_captures
                if {source.spec["slot"] for source in sources} != set(SLOTS):
                    raise ValueError("Inference requires head and both wrist camera sources")
                if json.loads(await asyncio.wait_for(socket.recv(),5)) != {"kind":"capture_policy"}:
                    raise ValueError("Expected policy snapshot request")
                if policy_gate.locked():
                    raise ValueError("A policy camera request is already in flight")
                try:
                    async with policy_gate:
                        captured=await asyncio.wait_for(capture_policy_batch(sources),3.)
                except (ValueError,asyncio.TimeoutError) as error:
                    reason=str(error) or "Native camera capture timed out; capture fresh views"
                    await socket.send(json.dumps(dict(version=1,kind="policy_capture_failed",error=reason[:200],simulation=args.simulate)))
                    return
                await socket.send(json.dumps({"version":1,"kind":"policy_observation","cameras":captured,
                    "simulation":args.simulate},allow_nan=False))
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
        if args.simulate:
            captures = [Capture(spec, args.simulate, args.lock_fd) for spec in specs]
        else:
            from video_stream import NativeCapture
            native_captures = [NativeCapture(spec, False, args.lock_fd) for spec in specs if spec["status"] == "opening"]
            deadline = time.monotonic() + 26
            while any(c.snapshot() is None and c.error is None for c in native_captures) and time.monotonic() < deadline:
                await asyncio.sleep(.05)
        deadline = time.monotonic() + 26
        while any(capture.snapshot()[0]["status"] == "opening" for capture in captures) and time.monotonic() < deadline and not stop.is_set():
            await asyncio.sleep(.05)
        for capture in captures:
            if capture.snapshot()[0]["status"] in ("opening", "fault"):
                capture.stop()
        depth_server = None
        prefix = os.environ.get("AXOL_CONTROLLER_INTERLOCK")
        if native_captures and prefix:
            from pose_depth import start_camera_service, socket_path
            try:
                depth_server = await start_camera_service(prefix, native_captures)
            except OSError as error:
                print("Set pose depth unavailable: " + str(error), file=sys.stderr)
        print(f"VIDEO_READY port={args.port}", flush=True)
        try:
            await stop.wait()
        finally:
            if depth_server is not None:
                depth_server.close()
                await depth_server.wait_closed()
                Path(socket_path(prefix)).unlink(missing_ok=True)
        for capture in captures + native_captures:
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
