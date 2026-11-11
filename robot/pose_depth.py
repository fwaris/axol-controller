"""Read-only Set pose stereo observations. No motor or planning interfaces."""

import asyncio
import json
import math
import os
from pathlib import Path
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np


def optical_transform(urdf):
    """Left optical coordinates (right/down/forward) to the arm model's root."""
    joints = {j.find("child").get("link"): j for j in ET.parse(urdf).findall("joint")}
    link = "head_camera_left_optical"
    pose = np.eye(4)
    visited = set()
    while link != "root":
        if link in visited or link not in joints or joints[link].get("type") != "fixed":
            raise ValueError("Missing fixed head camera frame in installed Jelly model")
        visited.add(link)
        joint = joints[link]
        origin = joint.find("origin")
        r, p, y = map(float, origin.get("rpy").split())
        sr, sp, sy = map(math.sin, (r, p, y))
        cr, cp, cy = map(math.cos, (r, p, y))
        step = np.eye(4)
        step[:3, :3] = ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                        (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
                        (-sp, cp*sr, cp*cr))
        step[:3, 3] = list(map(float, origin.get("xyz").split()))
        pose = step @ pose
        link = joint.find("parent").get("link")
    if not np.isfinite(pose).all():
        raise ValueError("Invalid head camera transform")
    return pose


def stereo_depth(images, cal):
    """Optical-axis metres. Zero denotes unknown, including occlusions."""
    import cv2
    if (not cal["rectified"] or cal["coordinate_frame"] != "left_optical_x_right_y_down_z_forward"
            or images.shape != (2, 600, 960, 4) or images.dtype != np.uint8
            or (cal["width"], cal["height"]) != (960, 600)):
        raise ValueError("Expected two rectified native BGRA head views")
    left, right = np.asarray([cal["left"], cal["right"]], dtype=float)
    baseline = float(cal["baseline_m"])
    if (not np.isfinite([*left, *right, baseline]).all() or min(left[:2]) <= 0
            or not .02 <= baseline <= .3 or not np.allclose(left[[0, 1, 3]], right[[0, 1, 3]], atol=1e-4)):
        raise ValueError("Invalid rectified projection parameters")
    gray = [cv2.cvtColor(view, cv2.COLOR_BGRA2GRAY) for view in images]
    def match(a, b, minimum):
        matcher = cv2.StereoSGBM_create(minimum, 128, 5, P1=200, P2=800, uniquenessRatio=10,
                                         speckleWindowSize=100, speckleRange=2, disp12MaxDiff=1)
        return matcher.compute(a, b).astype(np.float32) / 16
    dl = match(*gray, 0)
    dr = match(gray[1], gray[0], -128)
    x = np.rint(np.arange(960) - dl).astype(int)
    reverse = dr[np.arange(600)[:, None], x.clip(0, 959)]
    disparity = dl - (left[2] - right[2])
    valid = ((dl > 0) & (disparity > 0) & (x >= 0) & (x < 960)
             & (reverse >= -128) & (reverse < 0) & (np.abs(dl + reverse) <= 1))
    # Smoothness penalties can fill an entirely blank patch with plausible, mutually
    # consistent disparities. Require measurable local contrast in both eyes.
    def textured(image):
        value = image.astype(np.float32)
        mean = cv2.blur(value, (7,7))
        return cv2.blur(value * value, (7,7)) - mean * mean >= 25
    valid &= textured(gray[0]) & textured(gray[1])[np.arange(600)[:, None], x.clip(0, 959)]
    z = np.zeros(dl.shape, dtype=np.float32)
    np.divide(left[0] * baseline, disparity, out=z, where=valid)
    z[(z < .15) | (z > 3)] = 0
    return z


class PoseExposureUnavailable(ValueError):
    """A camera exposure could not be matched to fresh arm samples."""


def pose_at(history, exposure):
    """Interpolate only between real feedback samples bracketing this exposure."""
    before = [s for s in history if s[0] <= exposure]
    after = [s for s in history if s[0] >= exposure]
    if not before or not after:
        raise PoseExposureUnavailable("No measured arm pose bracketing head exposure")
    a, b = max(before, key=lambda s:s[0]), min(after, key=lambda s:s[0])
    if not 0 <= b[0] - a[0] <= .1:
        raise PoseExposureUnavailable("Arm feedback gap at head exposure")
    native = a[1] if b[0] == a[0] else a[1] + (b[1]-a[1])*((exposure-a[0])/(b[0]-a[0]))
    q = np.asarray(native)[[0,1,2,3,4,5,6,8,9,10,11,12,13,14]]
    if not np.isfinite(q).all():
        raise ValueError("Invalid measured pose at head exposure")
    return dict(measured=q.tolist(), before=a[0], after=b[0])


async def receive(reader):
    data = await asyncio.wait_for(reader.readline(), 3)
    if not data or len(data) > 8192:
        raise ValueError("Invalid Set pose snapshot response")
    value = json.loads(data)
    if "error" in value:
        raise ValueError(value["error"])
    return value


async def send(writer, data):
    writer.write(json.dumps(data, allow_nan=False).encode() + b"\n")
    await asyncio.wait_for(writer.drain(), 1)


def socket_path(prefix):
    return str(Path(prefix).with_suffix(".pose-depth.sock"))


async def record_pose(c, request, current, *, obstacles=False):
    start_base = c.interlock.read_snapshot(".base")
    reader, writer = await asyncio.wait_for(asyncio.open_unix_connection(socket_path(c.interlock.prefix), limit=16384), 1)
    try:
        await send(writer, dict(request=request, obstacle_grid=obstacles))
        capture = await receive(reader)
        seen = capture["seen"]
        if capture["request"] != request or not 0 <= c.clock()-seen < .5:
            raise ValueError("Set pose head snapshot expired")
        # Let the normal feedback loop publish the sample just after exposure.
        for _ in range(10):
            if c.tasks.pose_history and c.tasks.pose_history[-1][0] >= seen:
                break
            await asyncio.sleep(.01)
        if not current() or c.state.fault or c.interlock.stationary_error():
            raise ValueError("Set pose observation superseded")
        binding = pose_at(list(c.tasks.pose_history), seen)
        base = c.interlock.read_snapshot(".base")
        if (base["generation"], base["frame_epoch"]) != (start_base["generation"], start_base["frame_epoch"]):
            raise ValueError("Parked base frame changed during head exposure")
        await send(writer, dict(request=request, arm_generation=c.state.generation, arm_epoch=c.state.epoch,
                                model_id=c.backend.model.id, base_generation=base["generation"],
                                frame_epoch=base["frame_epoch"], **binding))
        done = await asyncio.wait_for(reader.readline(), 7)
        if not done:
            raise ValueError("Set pose depth snapshot unavailable")
        result = json.loads(done)
        if result.get("recorded") != request:
            raise ValueError(result.get("error", "Set pose depth snapshot mismatch"))
        if obstacles:
            from pose_obstacles import grid
            scene = result.get("grid")
            grid(scene, request)
            c.tasks.diagnostic('pose_depth_self_filter', request_id=request, **scene.get('self_filter', {}))
            return scene, seen, (base["generation"], base["frame_epoch"]), binding["measured"]
    finally:
        writer.close()
        await writer.wait_closed()


def save_observation(directory, images, header, binding, camera_pose, *, obstacles=False):
    # Bounded private commissioning cache. Readers only see complete archives.
    import cv2
    cv2.setNumThreads(1)
    z = stereo_depth(images, header["stereo_calibration"])
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    files = sorted(directory.glob("pose-*.npz"), key=lambda f:f.stat().st_mtime_ns)
    record = dict(version=1, depth_method="rectified_sgbm_lr", units="optical_z_metres", unknown=0,
                  diagnostic_only=True, camera_to_root=camera_pose.tolist(), **header, binding=binding)
    from pose_self_filter import filter_observation
    filtered, self_mask, self_report = filter_observation(z, record, images[0])
    record['self_filter'] = self_report
    destination = directory / ("pose-" + binding["request"] + ".npz")
    temporary = destination.with_suffix(".tmp")
    try:
        with temporary.open("xb") as f:
            np.savez_compressed(f, metadata=json.dumps(record, allow_nan=False), depth_m=z, self_mask=self_mask,
                                head_left=images[0,:,:,:3], head_right=images[1,:,:,:3])
        os.replace(temporary, destination)
        for old in files[:-11]:
            old.unlink(missing_ok=True)
    finally:
        temporary.unlink(missing_ok=True)
    if obstacles:
        from pose_obstacles import project
        scene = project(filtered, header["stereo_calibration"], camera_pose, binding["request"])
        scene['self_filter'] = self_report
        return scene


async def start_camera_service(prefix, captures):
    """Session-private local IPC. No capture or depth work before an explicit preview."""
    busy = asyncio.Lock()
    path = socket_path(prefix)
    async def handle(reader, writer):
        try:
            if busy.locked():
                raise ValueError("Another Set pose capture is in progress")
            async with busy:
                hello = await receive(reader)
                request = str(uuid.UUID(hello["request"]))
                head = next((v for v in captures if v.spec["slot"] == "overhead"), None)
                snap = head.snapshot() if head else None
                if snap is None:
                    raise ValueError("No fresh stereo pair")
                hdr, images = snap
                cal = hdr["stereo_calibration"]
                if (not cal or str(head.spec["serial"]) != cal["serial"] or
                        not 0 <= hdr["latest_seen"] - hdr["seen"] <= .001):
                    raise ValueError("Head stereo calibration or exposure mismatch")
                await send(writer, dict(request=request, seen=hdr["seen"]))
                binding = await receive(reader)
                if binding.get("request") != request:
                    raise ValueError("Set pose capture changed")
                def save():
                    import almond_axol
                    urdf = Path(almond_axol.__file__).parent/"kinematics/urdf/axol_jelly.urdf"
                    return save_observation(Path("/var/lib/axol-controller/pose-depth"), images, hdr, binding,
                                     optical_transform(urdf), obstacles=hello.get("obstacle_grid") is True)
                scene = await asyncio.to_thread(save)
                await send(writer, dict(recorded=request, grid=scene))
        except (ValueError, OSError, TimeoutError, KeyError, TypeError, ImportError, RuntimeError) as error:
            try:
                await send(writer, dict(error=str(error)[:200]))
            except OSError:
                pass
        finally:
            writer.close()
            await writer.wait_closed()
    server = await asyncio.start_unix_server(handle, path=path, limit=8192)
    os.chmod(path, 0o600)
    return server
