"""Continuous native camera mosaic, hardware HEVC and capture provenance.
Camera ownership and encoding are isolated from the arm process.
"""
from collections import deque
import asyncio
import json
import math
import os
import struct
import subprocess
import sys
import threading
import time
import uuid

WIDTH, HEIGHT = 1920, 1200
NAMES = ("head_left", "head_right", "left_wrist", "right_wrist")
MAX_PACKET = 8 * 1024 * 1024


def camera_exposure_settings(zed, sdk):
    """Read only supported controls on the already-owned camera handle."""
    result = {}
    for name in ('AEC_AGC', 'EXPOSURE', 'GAIN', 'EXPOSURE_TIME', 'ANALOG_GAIN', 'DIGITAL_GAIN',
                 'EXPOSURE_COMPENSATION', 'GAMMA', 'SHARPNESS', 'DENOISING', 'SCENE_ILLUMINANCE'):
        setting = getattr(sdk.VIDEO_SETTINGS, name, None)
        if setting is None:
            continue
        try:
            status, value = zed.get_camera_settings(setting)
            if status == sdk.ERROR_CODE.SUCCESS:
                result[name] = int(value)
        except (AttributeError, RuntimeError, TypeError, ValueError):
            pass
    return result


def initialize_head_auto_exposure(zed, sdk):
    """Preserve an already automatic camera; redundant writes can darken ZED X.

    The installed ZED X Mini stack accepts AEC_AGC=1 but loses low-light
    amplification when it is reapplied after open. Do not reset its metering
    region or gamma, either. Only a positively reported manual mode needs a
    change; unsupported/unknown readback must not trigger speculative writes.
    """
    before = camera_exposure_settings(zed, sdk)
    issues = []
    action = 'preserved'
    if before.get('AEC_AGC') == 0:
        action = 'enable_auto'
        try:
            status = zed.set_camera_settings(sdk.VIDEO_SETTINGS.AEC_AGC, 1)
            if status != sdk.ERROR_CODE.SUCCESS:
                issues.append('Auto exposure/gain: ' + str(status))
        except (AttributeError, RuntimeError, TypeError, ValueError) as error:
            issues.append('Auto exposure/gain: ' + str(error))
    elif before.get('AEC_AGC') != 1:
        action = 'unavailable'
        issues.append('Auto exposure readback unavailable; camera settings preserved')
    return dict(action=action, before=before, after=camera_exposure_settings(zed, sdk), issues=issues)


def initialize_head_noise_reduction(zed, sdk, model):
    """Tested ZED X Mini ISP filtering, before the shared preview/inference stream.

    Do not change exposure, gain or gamma. This SDK reports -1 even after a
    successful DENOISING write; distinguish accepted commands from readback.
    Other camera models keep their defaults until independently qualified.
    """
    setting = getattr(sdk.VIDEO_SETTINGS, 'DENOISING', None)
    result = dict(action='preserved', requested=None, readback=None, issues=[])
    if str(model) != 'ZED X Mini':
        return result
    if setting is None:
        result['issues'].append('Head ISP denoising unavailable in this SDK')
        return result
    result['requested'] = 75
    try:
        status = zed.set_camera_settings(setting, 75)
        if status != sdk.ERROR_CODE.SUCCESS:
            result['issues'].append('Head ISP denoising: ' + str(status))
            return result
        result['action'] = 'accepted'
        status, value = zed.get_camera_settings(setting)
        if status == sdk.ERROR_CODE.SUCCESS and 0 <= value <= 100:
            result['readback'] = int(value)
            if value != 75:
                result['issues'].append('Head ISP denoising readback differs from request')
    except (AttributeError, RuntimeError, TypeError, ValueError) as error:
        result['issues'].append('Head ISP denoising: ' + str(error))
    return result


def camera_photometry(images):
    """Cheap native-pixel measurements, before color conversion or compression."""
    import numpy as np
    values = []
    for image in images:
        bgr = image[::8, ::8, :3].astype(np.float32)
        luma = bgr[:, :, 0] * .114 + bgr[:, :, 1] * .587 + bgr[:, :, 2] * .299
        values.append(dict(mean=round(float(luma.mean()), 2),
                           median=round(float(np.median(luma)), 2),
                           dark_percent=round(float((luma < 20).mean()) * 100, 2),
                           clipped_percent=round(float((luma > 250).mean()) * 100, 2)))
    return values


def save_camera_diagnostics(spec, sequence, settings, images, initialization, capture=None):
    """One bounded latest-state file per assigned slot; no frame/image logging."""
    from pathlib import Path
    path = Path(__file__).resolve().parent / ('camera-' + spec['slot'] + '-diagnostics.json')
    temporary = path.with_suffix('.new')
    value = dict(version=1, serial=spec['serial'], slot=spec['slot'], sequence=sequence,
                 robot_time=time.monotonic(), controls=settings,
                 native_luma=camera_photometry(images), initialization=initialization,
                 capture=capture)
    temporary.write_text(json.dumps(value, allow_nan=False), encoding='utf-8')
    temporary.replace(path)


def stereo_calibration(camera):
    """Rectified SDK parameters for these exact LEFT/RIGHT pixel buffers; no new camera open."""
    info=camera.zed.get_camera_information()
    parameters=info.camera_configuration.calibration_parameters
    baseline=abs(float(parameters.stereo_transform.get_translation().get()[0]))*.001
    def intrinsic(cam):return [float(cam.fx),float(cam.fy),float(cam.cx),float(cam.cy)]
    left,right=intrinsic(parameters.left_cam),intrinsic(parameters.right_cam)
    if not .02<=baseline<=.3 or not all(math.isfinite(x) for x in left+right) or min(left[:2]+right[:2])<=0:
        raise ValueError('Invalid rectified stereo calibration')
    return dict(version=1,serial=str(info.serial_number),width=960,height=600,rectified=True,
                baseline_m=baseline,left=left,right=right,coordinate_frame='left_optical_x_right_y_down_z_forward')


def raw_worker(spec, simulate):
    import numpy as np
    if not simulate:
        from almond_axol.utils.affinity import pin_background
        pin_background()
    output = os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=0)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    camera = None
    source_id = str(uuid.uuid4())
    initialization = None
    capture = None
    last_diagnostics = 0.
    try:
        if not simulate:
            from almond_axol.video.zed_sdk import ZedSdkCameraConfig, ZedSdkCamera, ZedSdkStereoCamera
            stereo = spec["slot"] == "overhead"
            config = ZedSdkCameraConfig(serial=int(spec["serial"]), fps=None,
                width=960, height=600, color_mode="bgr", stereo=stereo)
            camera = (ZedSdkStereoCamera if stereo else ZedSdkCamera)(config)
            camera.connect()
            info = camera.zed.get_camera_information()
            capture = dict(model=str(info.camera_model), fps=float(camera.fps),
                           width=int(camera.width), height=int(camera.height))
            if stereo:
                import pyzed.sl as sdk
                initialization = initialize_head_auto_exposure(camera.zed, sdk)
                initialization['noise_reduction'] = initialize_head_noise_reduction(camera.zed, sdk, info.camera_model)
                print('Head camera auto exposure: ' + json.dumps(initialization), file=sys.stderr)
            views = [camera.left_view, camera.right_view] if stereo else [camera]
        calibration=None
        if not simulate and spec['slot']=='overhead':
            try:calibration=stereo_calibration(camera)
            except Exception as error:print('Stereo calibration unavailable: '+str(error),file=sys.stderr)
        sequence = 0
        while True:
            began = time.monotonic()
            sequence += 1
            images, times = [], []
            count = 2 if spec["slot"] == "overhead" else 1
            for index in range(count):
                if simulate:
                    image = np.zeros((600, 960, 4), dtype=np.uint8)
                    image[:, :, 1] = 90
                    image[200:300, (sequence * 9) % 800: (sequence * 9) % 800 + 100, :3] = 180
                    image[:, :, 3] = 255
                    captured = time.monotonic()
                else:
                    deadline = time.monotonic() + 3.
                    while True:
                        try:
                            image, captured_perf, received = views[index].read_latest_bgra_with_ts()
                            break
                        except RuntimeError:
                            if time.monotonic() >= deadline:
                                raise
                            time.sleep(.02)
                    age = time.perf_counter() - received
                    if image.shape != (600, 960, 4) or not 0 <= age <= .5:
                        raise ValueError("Native camera frame stale or wrong resolution")
                    exposure_age = time.perf_counter() - captured_perf
                    if not math.isfinite(exposure_age) or not 0 <= exposure_age <= .5:
                        raise ValueError("Camera exposure timestamp stale or invalid")
                    captured = time.monotonic() - exposure_age
                images.append(np.array(image, copy=True, order="C"))
                times.append(captured)
            if not simulate and began - last_diagnostics >= 2.:
                try:
                    import pyzed.sl as sdk
                    save_camera_diagnostics(spec, sequence, camera_exposure_settings(camera.zed, sdk),
                                            images, initialization, capture)
                except (OSError, RuntimeError, ValueError, TypeError) as error:
                    print('Camera diagnostics unavailable: ' + str(error), file=sys.stderr)
                last_diagnostics = began
            payload = b"".join(image.tobytes() for image in images)
            header = dict(source_id=source_id, sequence=sequence, seen=min(times),
                latest_seen=max(times), exposure_times=times, timestamp_basis="sdk_capture_perf_robot_monotonic",
                stereo_calibration=calibration,length=len(payload))
            output.write(json.dumps(header).encode() + b"\n" + payload)
            output.flush()
            time.sleep(max(0, .1 - (time.monotonic() - began)))
    except Exception as error:
        output.write(json.dumps(dict(error=str(error)[:300], length=0)).encode() + b"\n")
        output.flush()
    finally:
        if camera is not None:
            camera.disconnect()


def save_native_inspection(header, image):
    """Explicit one-shot diagnostic cache, never a per-inference capture/transfer."""
    from pathlib import Path
    from PIL import Image
    root=Path(__file__).resolve().parent/'video-inspection'
    root.mkdir(exist_ok=True)
    for index,name in enumerate(NAMES):
        x,y=(index%2)*960,(index//2)*600
        Image.fromarray(image[y:y+600,x:x+960,:3][:,:,::-1]).save(root/(name+'.png'))
    (root/'frame.json').write_text(json.dumps(header,allow_nan=False),encoding='utf-8')


class NativeCapture:
    def __init__(self, spec, simulate, lock_fd):
        self.spec, self.latest, self.error = spec, None, None
        self.gate = threading.Lock()
        args = [sys.executable, "-u", __file__, "--worker", json.dumps(spec)]
        if simulate:
            args.append("--simulate")
        self.process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=sys.stderr,
            pass_fds=(lock_fd,) if lock_fd is not None else ())
        threading.Thread(target=self.pump, daemon=True).start()

    def pump(self):
        import numpy as np
        try:
            while True:
                line = self.process.stdout.readline(8193)
                if not line or len(line) > 8192:
                    raise ValueError("Camera worker ended")
                header = json.loads(line)
                if "error" in header:
                    raise ValueError(header["error"])
                expected = 600 * 960 * 4 * (2 if self.spec["slot"] == "overhead" else 1)
                if header["length"] != expected:
                    raise ValueError("Invalid raw camera packet")
                payload = bytearray(expected)
                offset = 0
                while offset < expected:
                    part = self.process.stdout.read(expected - offset)
                    if not part:
                        raise ValueError("Camera worker truncated frame")
                    payload[offset:offset + len(part)] = part
                    offset += len(part)
                images = np.frombuffer(payload, np.uint8).reshape((-1, 600, 960, 4))
                with self.gate:
                    self.latest = (header, images)
        except Exception as error:
            self.error = str(error)

    def policy_snapshot(self):
        """Encode the most recent exposure without opening or waiting on a camera."""
        import base64
        import cv2

        with self.gate:
            snapshot = getattr(self, "published_policy_frame", None)
        if snapshot is None:
            raise ValueError("No fresh native camera frame for inference")
        frame_id, generation, header, views = snapshot
        if not 0 <= time.monotonic() - header["seen"] <= .5:
            raise ValueError("Published camera frame is stale")
        slot = self.spec["slot"]
        names = {"overhead": NAMES[:2], "left_arm": NAMES[2:3], "right_arm": NAMES[3:]}[slot]
        if len(views) != len(names):
            raise ValueError("Inference camera layout changed")
        images = {}
        for name, view in zip(names, views):
            ok, encoded = cv2.imencode(".png", view[:, :, :3], [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if not ok:
                raise ValueError("Policy PNG encoding failed")
            images[name] = base64.b64encode(encoded).decode("ascii")
        return dict(slot=slot, images=images, source_id=header["source_id"], sequence=frame_id, stream_generation=generation, frame_id=frame_id,
                    seen=header["seen"], latest_seen=header["latest_seen"],
                    exposure_times=dict(zip(names, header["exposure_times"])))

    def snapshot(self):
        with self.gate:
            latest = self.latest
        if latest is None or not 0 <= time.monotonic() - latest[0]["seen"] <= .5:
            return None
        return latest

    def stop(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.process.stdout.close()


class Congestion:
    """Hysteresis uses robot-clock acknowledgment age, never PC wall time."""
    def __init__(self):
        self.fps, self.healthy_since = 10, None

    def update(self, age, now):
        if age > .6:
            self.fps, self.healthy_since = 5, None
        elif age < .3:
            if self.healthy_since is None:
                self.healthy_since = now
            if now - self.healthy_since >= 5:
                self.fps = 10
        else:
            self.healthy_since = None
        return self.fps


class Encoder:
    def __init__(self, deliver, simulate=False):
        import gi
        gi.require_version("Gst", "1.0")
        from gi.repository import Gst
        Gst.init(None)
        self.Gst = Gst
        self.deliver = deliver
        self.metadata = {}
        # Rate control must be able to meet the link budget; a tight QP ceiling
        # can force multi-megabyte frames regardless of the requested bitrate.
        codec = ("x265enc tune=zerolatency speed-preset=ultrafast key-int-max=5 qp=22" if simulate else
            "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! nvv4l2h265enc "
            "copy-timestamp=true bitrate=4000000 control-rate=1 vbv-size=800000 "
            "iframeinterval=5 idrinterval=5 insert-sps-pps=true num-B-Frames=0")
        self.pipeline = Gst.parse_launch(
            "appsrc name=input is-live=true format=time block=true max-bytes=18432000 "
            "caps=video/x-raw,format=BGRx,width=1920,height=1200,framerate=10/1 ! "
            + codec + " ! h265parse config-interval=-1 ! "
            "video/x-h265,stream-format=byte-stream,alignment=au ! "
            "appsink name=output emit-signals=true sync=false max-buffers=2 drop=false")
        self.source = self.pipeline.get_by_name("input")
        self.pipeline.get_by_name("output").connect("new-sample", self.sample)
        self.pipeline.set_state(Gst.State.PLAYING)

    def sample(self, sink):
        sample = sink.emit("pull-sample")
        buffer = sample.get_buffer()
        header = self.metadata.pop(buffer.pts, None)
        if header is not None:
            header["keyframe"] = not buffer.has_flags(self.Gst.BufferFlags.DELTA_UNIT)
            self.deliver(header, buffer.extract_dup(0, buffer.get_size()))
        return self.Gst.FlowReturn.OK

    def push(self, header, image):
        if len(self.metadata) >= 4:
            raise ValueError("Hardware encoder backlog exceeded")
        stamp = header["frame_id"] * 100000000
        self.metadata[stamp] = header
        buffer = self.Gst.Buffer.new_wrapped(image.tobytes())
        buffer.pts = buffer.dts = stamp
        buffer.duration = 100000000
        if self.source.emit("push-buffer", buffer) != self.Gst.FlowReturn.OK:
            raise ValueError("Hardware encoder rejected frame")
        message = self.pipeline.get_bus().pop_filtered(self.Gst.MessageType.ERROR)
        if message:
            error, detail = message.parse_error()
            raise ValueError(str(error) + " " + str(detail))

    def close(self):
        self.pipeline.set_state(self.Gst.State.NULL)


async def stream(socket, specs, simulate, lock_fd, existing=None, *, rtp=False):
    import numpy as np
    from arm_interlock import Interlock
    generation = str(uuid.uuid4())
    retained = bool(existing)
    captures = existing or [NativeCapture(spec, simulate, lock_fd) for spec in specs if spec["status"] == "opening"]
    health = Interlock()
    histories = {spec["slot"]: deque(maxlen=128) for spec in specs}
    loop = asyncio.get_running_loop()
    ready = asyncio.Queue(maxsize=2)
    waiting_keyframe = False

    def offer(header, payload):
        nonlocal waiting_keyframe
        if ready.full():
            while not ready.empty():
                ready.get_nowait()
            waiting_keyframe = True
        if waiting_keyframe and not header["keyframe"]:
            return
        waiting_keyframe = False
        ready.put_nowait((header, payload))

    try:
        encoder = Encoder(lambda header, payload: loop.call_soon_threadsafe(offer, header, payload), simulate)
    except Exception:
        if not retained:
            for capture in captures:
                await asyncio.to_thread(capture.stop)
        raise
    tuner = Congestion()
    emitted = {}
    latest_ack = time.monotonic()
    clock_proof = None
    acknowledged = asyncio.Event()
    inspection = None
    inspection_task = None

    async def acknowledgments():
        nonlocal latest_ack, clock_proof, inspection_task, inspection
        async for raw in socket:
            value = json.loads(raw)
            if value.get("kind") != "video_ack" or value.get("generation") != generation:
                raise ValueError("Invalid stream acknowledgment")
            stamp = emitted.pop(value.get("frame_id"), None)
            if stamp is not None:
                # A newer presented frame supersedes older frames that RTP may
                # have dropped. Never let obsolete receipt debt block recovery.
                for old in list(emitted):
                    if old < value['frame_id']:emitted.pop(old,None)
                latest_ack = time.monotonic()
                clock_proof=dict(frame_id=value['frame_id'],clock=latest_ack)
                acknowledged.set()
                tuner.update(latest_ack - stamp, latest_ack)
                if value.get('inspect_native') is True and inspection is not None and inspection_task is None:
                    inspection_task=asyncio.create_task(asyncio.to_thread(save_native_inspection,*inspection))
                inspection=None

    async def produce():
        nonlocal inspection
        frame_id = 0
        while True:
            began = time.monotonic()
            frame_id += 1
            image = np.zeros((HEIGHT, WIDTH, 4), np.uint8)
            image[:, :, 3] = 255
            cameras, feeds = [], []
            for spec in specs:
                capture = next((c for c in captures if c.spec["slot"] == spec["slot"]), None)
                latest = capture.snapshot() if capture else None
                feeds.append(dict(slot=spec["slot"], serial=spec["serial"],
                    status="live" if latest else "stale", detail=(capture.error if capture and capture.error else "H.265 continuous stream")))
                if latest:
                    header, images = latest
                    slot = spec["slot"]
                    camera = dict(slot=slot, source_id=header["source_id"], sequence=frame_id,
                        seen=header["seen"], latest_seen=header["latest_seen"],
                        native_sequence=header["sequence"], stream_generation=generation,
                        frame_id=frame_id, timestamp_basis=header["timestamp_basis"])
                    if slot=='overhead' and header.get('stereo_calibration') is not None:
                        camera['stereo_calibration']=header['stereo_calibration']
                    cameras.append(camera)
                    if slot == "overhead":
                        image[:600, :960] = images[0]
                        image[:600, 960:] = images[1]
                    else:
                        x = 0 if slot == "left_arm" else 960
                        image[600:, x:x + 960] = images[0]
                    published = time.monotonic()
                    histories[slot].append(dict(sequence=frame_id, seen=camera["seen"],
                        latest_seen=camera["latest_seen"], published=published,
                        stream_generation=generation, frame_id=frame_id))
                    with capture.gate:
                        capture.published_policy_frame = (frame_id, generation, header, images)
                    health.publish_snapshot(".camera-" + slot, dict(live=True,
                        source_id=camera["source_id"], seen=camera["seen"],
                        history=list(histories[slot]), policy_history=list(histories[slot])))
                else:
                    health.publish_snapshot(".camera-" + spec["slot"], dict(live=False))
            header = dict(version=2, codec="hevc", generation=generation,
                frame_id=frame_id, width=WIDTH, height=HEIGHT, fps=tuner.fps,
                cameras=cameras, feeds=feeds, simulation=simulate)
            if frame_id == 1:
                inspection=(dict(header),image)
            await asyncio.to_thread(encoder.push, header, image)
            if time.monotonic() - latest_ack > .6:
                tuner.update(1., time.monotonic())
            await asyncio.sleep(max(0, 1 / tuner.fps - (time.monotonic() - began)))

    async def transmit():
        while True:
            # A successful socket.send only reaches a TCP buffer, not the decoder.
            # Bound delivered-but-unacknowledged frames as well as the encode queue.
            # RTP must keep sending recovery keyframes after packet loss. The
            # local encoder queue and WebRTC pacing are bounded independently;
            # retain only 32 metadata receipts, never a video retransmit backlog.
            while not rtp and len(emitted) >= 2:
                acknowledged.clear()
                await asyncio.wait_for(acknowledged.wait(), 2.)
            header, payload = await ready.get()
            now = time.monotonic()
            header["sent_at"] = now
            header["clock_proof"] = clock_proof
            header["age_ms"] = int(1000 * max((now - c["seen"] for c in header["cameras"]), default=0))
            data = json.dumps(header, allow_nan=False, separators=(",", ":")).encode()
            if len(data) > 32768 or len(payload) > MAX_PACKET:
                raise ValueError("Encoded stream packet exceeds bounds")
            emitted[header["frame_id"]] = now
            while len(emitted) > 32:
                del emitted[next(iter(emitted))]
            await asyncio.wait_for(socket.send(struct.pack("<I", len(data)) + data + payload), 2.)

    jobs = [asyncio.create_task(work()) for work in (produce, transmit, acknowledgments)]
    try:
        done, _ = await asyncio.wait(jobs, return_when=asyncio.FIRST_COMPLETED)
        for job in done:
            job.result()
    finally:
        for job in jobs:
            job.cancel()
        await asyncio.gather(*jobs, return_exceptions=True)
        await asyncio.to_thread(encoder.close)
        if inspection_task is not None:
            result=await asyncio.gather(inspection_task,return_exceptions=True)
            if isinstance(result[0],Exception):print('Video inspection export failed: '+str(result[0]),file=sys.stderr)
        if not retained:
            for capture in captures:
                await asyncio.to_thread(capture.stop)
        for spec in specs:
            health.publish_snapshot(".camera-" + spec["slot"], dict(live=False))


if __name__ == "__main__":
    raw_worker(json.loads(sys.argv[2]), "--simulate" in sys.argv)
