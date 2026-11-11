"""Additive forward workspace obstacle observations for Table ready, in robot-root metres."""
import base64
import numpy as np

VERSION = 1
CELL = .04
ORIGIN = np.array([-.20, -.80, -.40])
SHAPE = (35, 40, 48)
MARGIN = .010
MAX_CAPTURE_AGE = 30.


def project(depth, calibration, optical_to_root, request):
    """Voxelize all valid returns in the arm workspace without filling depth gaps."""
    fx, fy, cx, cy = calibration["left"]
    if (not calibration.get("rectified") or depth.shape != (calibration["height"], calibration["width"])
            or not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0):
        raise ValueError("Invalid rectified depth intrinsics")
    transform = np.asarray(optical_to_root, dtype=float)
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1])
            or not np.allclose(transform[:3,:3].T @ transform[:3,:3], np.eye(3), atol=1e-6)
            or abs(np.linalg.det(transform[:3,:3])-1) > 1e-6):
        raise ValueError("Invalid optical-to-root transform")
    v, u = np.nonzero(np.isfinite(depth) & (depth >= .15) & (depth <= 3.))
    z = depth[v,u]
    local = np.column_stack(((u-cx)*z/fx, (v-cy)*z/fy, z))
    xyz = local @ transform[:3,:3].T + transform[:3,3]
    cells = np.floor((xyz-ORIGIN)/CELL).astype(int)
    cells = cells[np.all((cells >= 0) & (cells < SHAPE),axis=1)]
    occupied = np.zeros(SHAPE, dtype=bool)
    occupied[tuple(cells.T)] = True
    packed = np.packbits(occupied.ravel(), bitorder='little').tobytes()
    scene = dict(version=VERSION, request=request, occupied=base64.b64encode(packed).decode('ascii'))
    grid(scene, request)
    return scene


def grid(scene, request):
    if (not isinstance(scene, dict) or type(scene.get("version")) is not int or scene["version"] != VERSION
            or scene.get("request") != request or not isinstance(scene.get("occupied"), str)
            or len(scene["occupied"]) != 11200):
        raise ValueError("Invalid or mismatched Table ready depth map")
    data = base64.b64decode(scene["occupied"],validate=True)
    if len(data) != 8400:
        raise ValueError("Invalid depth occupancy lattice")
    values = np.unpackbits(np.frombuffer(data,dtype=np.uint8),bitorder='little').reshape(SHAPE)
    if np.count_nonzero(values.any(axis=2)) < 4:
        raise ValueError("Insufficient observed depth cells for Table ready")
    return values


def blocking_cell(scene, message):
    """Recover the marked occupied cell from a planner diagnostic for display only."""
    import re
    match = re.search(r"at voxel \((\d+), (\d+), (\d+)\)", message)
    if match is None:
        return None
    index = tuple(map(int, match.groups()))
    if all(0 <= i < n for i,n in zip(index,SHAPE)) and grid(scene,scene['request'])[index]:
        return (ORIGIN + (np.asarray(index) + .5)*CELL).tolist()
    return None


def depth_parts(model, envelope):
    """Keep arm boxes and separate mesh hulls for the body and both sliding fingers.

    Hull vertices include both jaw extremes. Never remove measured points or
    treat a point as self merely because it lies inside an arm/gripper envelope.
    """
    from tip_height import references
    arms = [(name, name, corners) for name, corners in envelope.boxes
            if name.startswith(("left_", "right_")) and not name.endswith("_gripper")]
    return arms + list(references(model.id))


def _swept_boxes(model, envelope, rows):
    from preparation_kinematics import transforms
    parts = depth_parts(model, envelope)
    radius = .5 + sum(np.linalg.norm(origin[:3,3]) for _, _, origin, _, _ in model.joints)
    samples = np.asarray(rows, dtype=float)
    if samples.ndim != 2 or samples.shape[1] != 14 or not len(samples) or not np.isfinite(samples).all():
        raise ValueError("Invalid Table ready joint samples")
    travel = radius*np.sum(np.abs(np.diff(samples, axis=0, append=samples[-1:])), axis=1)
    for offset in range(0,len(samples),512):
        frames = transforms(model, samples[offset:offset+512])
        pad = (MARGIN + travel[offset:offset+512])[:,None]
        for name, link, vertices in parts:
            rotation = frames[link][:,:3,:3]
            world = vertices @ np.swapaxes(rotation, 1, 2) + frames[link][:,None,:3,3]
            lo, hi = world.min(axis=1)-pad, world.max(axis=1)+pad
            first = np.maximum(0, np.ceil((lo-ORIGIN)/CELL).astype(int)-1)
            last = np.minimum(np.array(SHAPE)-1, np.floor((hi-ORIGIN)/CELL).astype(int))
            ranges, inverse = np.unique(np.c_[first,last], axis=0, return_inverse=True)
            yield name, offset, ranges, inverse.ravel()


def check_path(model, envelope, rows, scene, request):
    """Independent batched test of swept arm and full-open gripper boxes."""
    occupied = grid(scene, request)
    for name, offset, ranges, inverse in _swept_boxes(model,envelope,rows):
        intersects = np.array([x<=a and y<=b and z<=c and occupied[x:a+1,y:b+1,z:c+1].any()
                               for x,y,z,a,b,c in ranges])
        hit = np.flatnonzero(intersects[inverse])
        if len(hit):
            index = int(hit[0])
            x,y,z,a,b,c = ranges[inverse[index]]
            local = np.argwhere(occupied[x:a+1,y:b+1,z:c+1])[0]
            cell = tuple(map(int, local + [x,y,z]))
            raise ValueError(f"Depth return within clearance of {name} at voxel {cell}, sample {offset+index}")


def approach_report(model, joints, scene, request):
    """Observed height over the first 100 mm of straight approach in this parked frame."""
    from preparation_geometry import Envelope
    occupied = grid(scene, request)
    frames = model.transforms(np.asarray(joints))
    results = []
    # Match the validator's per-part SDK mesh bounds, including both jaw extremes.
    parts = depth_parts(model, Envelope(model))
    for side in ('left','right'):
        nearest = None
        finger_low = float('inf')
        unknown = False
        for name,link,points in parts:
            if not name.startswith(side+'_'): continue
            pose = frames[link]
            world = np.asarray(points) @ pose[:3,:3].T + pose[:3,3]
            lo, hi = world.min(axis=0), world.max(axis=0)
            if '_finger_' in name: finger_low = min(finger_low,lo[2])
            unknown |= lo[2]-.05 < ORIGIN[2] or hi[2]+.05 > ORIGIN[2]+SHAPE[2]*CELL
            # Closed cells, with a 10 mm lateral envelope and 50 mm vertical approach allowance.
            start = np.ceil((lo[:2] - .010 - ORIGIN[:2])/CELL).astype(int)-1
            end = np.floor((hi[:2] + [.110,.010] - ORIGIN[:2])/CELL).astype(int)
            if np.any(start<0) or np.any(end>=SHAPE[:2]): unknown=True
            x,y = np.maximum(start,0)
            a,b = np.minimum(end,np.array(SHAPE[:2])-1)
            if x>a or y>b: continue
            columns = occupied[x:a+1,y:b+1]
            observed_below = ORIGIN[2] + np.arange(SHAPE[2])*CELL <= lo[2]
            unknown |= not columns[:,:,observed_below].any(axis=2).all()
            # Include returns as high as the top of this swept link. Self returns are kept.
            z = np.nonzero(columns)[2]
            z = z[ORIGIN[2]+z*CELL <= hi[2]+.05]
            if len(z):
                gap = lo[2] - (ORIGIN[2] + (int(z.max())+1)*CELL)
                if nearest is None or gap<nearest[0]: nearest=(gap,name)
        part = f"{side} fingers {finger_low:.3f} m"
        if nearest is not None and nearest[0]<.05:
            results.append(f"{part}: stereo return within approach margin at {nearest[1]}")
        elif nearest is None or unknown:
            results.append(f"{part}: incomplete depth coverage")
        else:
            results.append(f"{part}: observed returns at least {nearest[0]*1000:.0f} mm below")
    return "First 10 cm forward · " + " · ".join(results) + ". Check cameras; hidden surfaces remain unknown."


def review_cells(model, measured, path, scene, request):
    """Occupied cells that intersect this exact swept route, including normalization."""
    from preparation_geometry import Envelope
    occupied = grid(scene, request)
    marked = np.zeros_like(occupied)
    for _, _, ranges, _ in _swept_boxes(model,Envelope(model),np.concatenate((np.linspace(measured,path[0],17),path))):
        for x,y,z,a,b,c in ranges:
            if x<=a and y<=b and z<=c:
                box = np.s_[x:a+1,y:b+1,z:c+1]
                marked[box] |= occupied[box]
    indices=np.flatnonzero(marked)
    if not 0 < len(indices) <= 2048:
        raise ValueError('Stereo override needs 1–2048 identifiable conflicting cells on the reviewed route')
    return indices.tolist()
