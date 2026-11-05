"""Read-only numerical check of the documented head mount against an existing capture.

Supply arm joints in SDK native order. Old snapshots have no joint exposure timestamp:
their residuals are useful diagnostics, never calibration or clearance certificates.
Only rigid gripper bodies are compared. Jaw positions may be unknown.
"""
import argparse
import itertools
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def rotation(axis, angle):
    x, y, z = axis / np.linalg.norm(axis)
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def transform(joints, ancestor, link, angles):
    result = np.eye(4)
    while link != ancestor:
        joint = joints[link]
        origin = joint.find("origin")
        local = np.eye(4)
        roll, pitch, yaw = np.fromstring(origin.get("rpy"), sep=" ")
        x, y, z = np.eye(3)
        local[:3, :3] = rotation(z, yaw) @ rotation(y, pitch) @ rotation(x, roll)
        local[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        if joint.get("type") != "fixed":
            angle = angles[joint.get("name")]
            local[:3, :3] = local[:3, :3] @ rotation(np.fromstring(joint.find("axis").get("xyz"), sep=" "), angle)
        result = local @ result
        link = joint.find("parent").get("link")
    return result


def joint_map(xml):
    return {j.find("child").get("link"): j for j in xml.findall("joint")}


def hull_planes(vertices):
    # Small SDK hulls. Retain supporting planes of the convex mesh and orient outward.
    triples = vertices[np.array(list(itertools.combinations(range(len(vertices)), 3)))]
    normals = np.cross(triples[:, 1] - triples[:, 0], triples[:, 2] - triples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-9
    normals = normals[valid] / lengths[valid, None]
    offsets = np.sum(normals * triples[valid, 0], axis=1)
    distances = normals @ vertices.T - offsets[:, None]
    positive, negative = distances.max(axis=1) <= 1e-7, distances.min(axis=1) >= -1e-7
    planes = np.column_stack((normals, offsets))
    return np.unique(np.round(np.vstack((planes[positive], -planes[negative])), 7), axis=0)


def audit_body(vertices, intrinsics, depth, valid):
    fx, fy, cx, cy = intrinsics
    pixel_bounds = vertices[:, :2] / vertices[:, 2:] * [fx, fy] + [cx, cy]
    lo = np.maximum(0, np.floor(pixel_bounds.min(axis=0)).astype(int))
    hi = np.minimum(depth.shape[::-1], np.ceil(pixel_bounds.max(axis=0)).astype(int) + 1)
    if np.any(vertices[:, 2] <= 0) or np.any(hi <= lo):
        return {"projected_pixels": 0}
    u, v = np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1]))
    directions = np.stack(((u - cx) / fx, (v - cy) / fy, np.ones_like(u)), axis=-1)
    near = np.zeros(u.shape)
    far = np.full(u.shape, np.inf)
    intersects = np.ones(u.shape, bool)
    for nx, ny, nz, d in hull_planes(vertices):
        dot = directions @ [nx, ny, nz]
        intersects &= (np.abs(dot) > 1e-10) | (d >= 0)
        crossing = np.divide(d, dot, out=np.zeros(u.shape), where=np.abs(dot) > 1e-10)
        near = np.maximum(near, np.where(dot < -1e-10, crossing, -np.inf))
        far = np.minimum(far, np.where(dot > 1e-10, crossing, np.inf))
    intersects &= (near <= far) & (near > 0)
    use = intersects & valid[v, u] & np.isfinite(depth[v, u]) & (depth[v, u] > 0)
    errors = 1000 * (depth[v, u][use] - near[use])
    result = {"projected_pixels": int(intersects.sum()), "valid_depth_pixels": int(use.sum())}
    if len(errors):
        result.update(median_signed_depth_difference_mm=float(np.median(errors)),
                      p95_absolute_depth_difference_mm=float(np.percentile(np.abs(errors), 95)),
                      fraction_within_10mm=float(np.mean(np.abs(errors) <= 10)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("jelly-urdf", "profile"):
        parser.add_argument("--" + name, required=True, type=Path)
    for name in ("measured", "frame", "stereo-npz", "capture"):
        parser.add_argument("--" + name, type=Path)
    args = parser.parse_args()
    model = json.loads(read_json(args.profile)["definition"])
    if args.capture:
        if args.frame or args.measured or args.stereo_npz:
            parser.error("Choose a Set pose archive or the three legacy inputs")
        with np.load(args.capture, allow_pickle=False) as data:
            head = json.loads(str(data["metadata"].item()))
            depth = data["depth_m"]
        binding = head["binding"]
        if (binding["model_id"] != model["model_id"] or not binding["before"] <= head["seen"] <= binding["after"]
                or binding["after"] - binding["before"] > .1 or head["units"] != "optical_z_metres"):
            raise ValueError("Head exposure/arm model binding mismatch")
        q = np.asarray(binding["measured"], dtype=float)
        identity = dict(source_id=head["source_id"], sequence=head["sequence"], request=binding["request"])
        valid = np.isfinite(depth) & (depth > 0)
    else:
        if not all((args.measured, args.frame, args.stereo_npz)):
            parser.error("Supply --capture or all of --measured, --frame and --stereo-npz")
        q = np.asarray(read_json(args.measured), dtype=float)
        frame = read_json(args.frame)
        head = next(c for c in frame["cameras"] if c["slot"] == "overhead")
        identity = dict(generation=frame["generation"], frame_id=frame["frame_id"], joint_timestamp_verified=False)
        with np.load(args.stereo_npz, allow_pickle=False) as data:
            depth = data["xyz"][:, :, 2]
            valid = data["valid"].astype(bool)
    if q.shape != (14,) or not np.isfinite(q).all():
        raise ValueError("Expected 14 measured arm joints in radians")
    cal = head["stereo_calibration"]
    if not cal["rectified"] or abs(head["seen"] - head["latest_seen"]) > .001:
        raise ValueError("Expected rectified, same-exposure head stereo")
    robot = joint_map(ET.fromstring(model["urdf"]))
    jelly = joint_map(ET.parse(args.jelly_urdf))
    if not np.allclose(transform(jelly, "root", "s1", {}), transform(robot, "root", "s1", {}), atol=1e-8):
        raise ValueError("Shoulder frames differ between arm model and Jelly assembly")
    camera = transform(jelly, "root", "head_camera_left_optical", {})
    angles = dict(zip(model["native_joints"], q, strict=True))
    if args.capture and not np.allclose(camera, head["camera_to_root"], atol=1e-8):
        raise ValueError("Installed head mount does not match audit URDF")
    if depth.shape != (cal["height"], cal["width"]) or valid.shape != depth.shape:
        raise ValueError("Depth grid does not match rectified left eye")
    bodies = {}
    for surface in model["envelope"]["gripper_surfaces"]["surfaces"]:
        if surface["name"] not in ("left_gripper", "right_gripper"):
            continue
        pose = transform(robot, "root", surface["link"], angles)
        root = np.asarray(surface["vertices"]) @ pose[:3, :3].T + pose[:3, 3]
        bodies[surface["name"]] = audit_body((root - camera[:3, 3]) @ camera[:3, :3], cal["left"], depth, valid)
    print(json.dumps(dict(serial=cal["serial"], **identity,
                          camera_position_m=camera[:3, 3].tolist(), bodies=bodies,
                          diagnostic_only=True), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
