# Batched pure FK and clearance checks for complete 120 Hz preparation routes.
# This uses the same model.joints and limits as the ordinary planner.
from functools import lru_cache
import numpy as np

@lru_cache(maxsize=2)
def joint_order(model):
    pending=list(model.joints);known={"root"};ordered=[]
    while pending:
        ready=[joint for joint in pending if joint[0] in known]
        if not ready:raise ValueError("Invalid preparation URDF topology")
        for parent,child,origin,axis,index in ready:
            unit=np.asarray(axis,dtype=float);unit=unit/np.linalg.norm(unit)
            x,y,z=unit;cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
            ordered.append((parent,child,origin,cross,cross@cross,index))
            known.add(child)
            pending.remove(next(j for j in pending if j[1]==child))
    return tuple(ordered)

def transforms(model,rows):
    rows=np.asarray(rows);count=len(rows)
    frames={"root":np.broadcast_to(np.eye(4),(count,4,4))}
    for parent,child,origin,cross,squared,index in joint_order(model):
        frame=frames[parent]@origin
        if index is not None:
            angle=rows[:,index]
            turn=np.eye(3)+np.sin(angle)[:,None,None]*cross+(1-np.cos(angle))[:,None,None]*squared
            frame[:,:3,:3]=frame[:,:3,:3]@turn
        frames[child]=frame
    return frames

def tips(frames):
    return np.stack([frames[side+"_gripper"][:,:3,3]-.145*frames[side+"_gripper"][:,:3,2] for side in ("left","right")],axis=1)

def direct_pose_illustration(model, start, destination, action=None):
    """Display-space link points only. Never returns joint targets or an executable plan."""
    from native_actions import LINKS
    from preparation_geometry import DEFAULT_DESTINATIONS, scene_default_pose_target
    profile = DEFAULT_DESTINATIONS[destination]
    goal = scene_default_pose_target(profile, model, action or {})
    q = np.asarray(start, dtype=float)
    model.validate_vector(q)
    t = np.linspace(0., 1., 33)[:,None]
    phase = t**3 * (10. + t*(-15. + 6.*t))
    frames = transforms(model, q + phase*(goal-q))
    hand = tips(frames)
    points = ([frames[n][:,:3,3] for n in LINKS[:8]] + [hand[:,0]] +
              [frames[n][:,:3,3] for n in LINKS[8:]] + [hand[:,1]])
    return np.stack(points, axis=1).round(6).tolist()


def all_tips(model,path):
    return np.concatenate([tips(transforms(model,path[i:i+512])) for i in range(0,len(path),512)])

def arm_centerlines(frames, hand_tips):
    links = ("s2", "s3", "e1", "e2", "w0", "w1", "w2", "gripper")
    return tuple(
        np.stack([frames[f"{side}_{name}"][:, :3, 3] for name in links] + [hand_tips[:, index]], axis=1)
        for index, side in enumerate(("left", "right"))
    )


def check_sampled_cross_arm_path(model, path):
    """Certify clearly separated rows in batches, and check every ambiguous row as before."""
    for offset in range(0, len(path), 512):
        rows = path[offset:offset + 512]
        frames = transforms(model, rows)
        left, right = arm_centerlines(frames, tips(frames))
        left_low = np.minimum(left[:, :-1], left[:, 1:])[:, :, None]
        left_high = np.maximum(left[:, :-1], left[:, 1:])[:, :, None]
        right_low = np.minimum(right[:, :-1], right[:, 1:])[:, None, :]
        right_high = np.maximum(right[:, :-1], right[:, 1:])[:, None, :]
        gap = np.maximum(np.maximum(left_low - right_high, right_low - left_high), 0.)
        lower_bound_squared = np.sum(gap * gap, axis=-1).min(axis=(1, 2))
        # Every old sample lies inside its segment's box. Keep a 1 µm
        # rounding reserve here and use the original 100 mm check at the boundary.
        for row in rows[~(lower_bound_squared > .100001 ** 2)]:
            model.cross_arm_clearance(row)


def cross_arm_distances(frames,hand_tips):
    # Exact distances between all pairs of continuous centerline segments.
    # This is at least as conservative as the existing sampled 100 mm check.
    chains = arm_centerlines(frames, hand_tips)
    a=chains[0][:,:-1,None,:];b=chains[1][:,None,:-1,:]
    u=chains[0][:,1:,None,:]-a;v=chains[1][:,None,1:,:]-b;w=a-b
    dot=lambda x,y:np.sum(x*y,axis=-1)
    aa=dot(u,u);bb=dot(u,v);cc=dot(v,v);dd=dot(u,w);ee=dot(v,w)
    denominator=aa*cc-bb*bb
    safe=np.where(denominator>1e-15,denominator,1.)
    s=(bb*ee-cc*dd)/safe;t=(aa*ee-bb*dd)/safe
    interior=dot(w+s[...,None]*u-t[...,None]*v,w+s[...,None]*u-t[...,None]*v)
    interior=np.where((denominator>1e-15)&(s>=0)&(s<=1)&(t>=0)&(t<=1),interior,np.inf)
    aa=np.maximum(aa,1e-15);cc=np.maximum(cc,1e-15)
    distances=[interior]
    for point,projection in ((w,ee),(w+u,ee+bb)):
        delta=point-np.clip(projection/cc,0,1)[...,None]*v;distances.append(dot(delta,delta))
    for point,projection in ((w,-dd),(w-v,bb-dd)):
        delta=point+np.clip(projection/aa,0,1)[...,None]*u;distances.append(dot(delta,delta))
    return np.sqrt(np.minimum.reduce(distances).min(axis=(1,2)))


class ClearanceError(ValueError):
    """Expected geometric rejection, with a stable grouping key and useful detail."""
    def __init__(self, constraint, detail):
        self.constraint = constraint
        super().__init__(f"{constraint}: {detail}")


def _rows(value):
    rows = np.asarray(value, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 14 or not len(rows) or not np.isfinite(rows).all():
        raise ValueError("Invalid preparation joint rows")
    return rows


def validate(model, envelope, rows, limits, minimum_tips=None, table=None,
             deadline=None, minimum_grippers=None):
    rows = _rows(rows)
    invalid = np.argwhere((rows < model.limits[:, 0] - 1e-5) |
                          (rows > model.limits[:, 1] + 1e-5))
    if len(invalid):
        frame, joint = map(int, invalid[0])
        raise ClearanceError("Preparation joint limit", f"{model.names[joint]} at sample {frame}")
    return _validate_geometry(model, envelope, rows, limits, minimum_tips,
                              table, deadline, minimum_grippers)


def validate_measurement_span(model, envelope, rows, limits, minimum_tips=None,
                              table=None, deadline=None, minimum_grippers=None):
    # This is the measurement uncertainty span, never a commanded trajectory.
    # Only the existing encoder allowance applies. Executable paths always use
    # validate(), whose commanded joint limits remain strict.
    rows = _rows(rows)
    for row in rows:
        model.validate_measured(row)
    return _validate_geometry(model, envelope, rows, limits, minimum_tips,
                              table, deadline, minimum_grippers)


def _validate_geometry(model, envelope, rows, limits, minimum_tips, table,
                       deadline, minimum_grippers):
    import time
    low = np.full(3, np.inf)
    high = np.full(3, -np.inf)
    names = [name for name, _ in envelope.boxes]
    for offset in range(0, len(rows), 256):
        if deadline is not None and time.monotonic() > deadline:
            raise TimeoutError("Preparation search reached its 120-second numerical budget")
        frames = transforms(model, rows[offset:offset + 256])
        hand_tips = tips(frames)
        distances = cross_arm_distances(frames, hand_tips)
        if np.any(distances < .100 - 1e-10):
            i = int(np.argmin(distances))
            raise ClearanceError("Cross-arm clearance",
                                 f"left/right arm at sample {offset+i}: "
                                 f"{distances[i]*1000:.3f} mm; requires 100.000 mm")
        boxes = np.stack([corners @ np.swapaxes(frames[name][:, :3, :3], 1, 2)
                          + frames[name][:, None, :3, 3]
                          for name, corners in envelope.boxes], axis=1)
        lo, hi = boxes.min(axis=2), boxes.max(axis=2)
        if "floor" in limits:
            for index, name in enumerate(names):
                if name.startswith(("left_", "right_")) and not name.endswith("_gripper"):
                    invalid = np.flatnonzero(lo[:, index, 2] < limits["floor"] - 1e-6)
                    if len(invalid):
                        frame = int(invalid[0])
                        raise ClearanceError("Arm floor clearance",
                                             f"{name} at sample {offset+frame}: "
                                             f"{lo[frame,index,2]:.6f} m; floor {limits['floor']:.6f} m")
        for i, name in enumerate(names):
            if name not in ("left_gripper", "right_gripper"):
                continue
            opposite = "right_" if name.startswith("left_") else "left_"
            for j, other in enumerate(names):
                if not other.startswith(opposite):
                    continue
                overlap = (np.all(hi[:, i] + .005 >= lo[:, j], axis=1)
                           & np.all(hi[:, j] + .005 >= lo[:, i], axis=1))
                if np.any(overlap):
                    frame = offset + int(np.flatnonzero(overlap)[0])
                    raise ClearanceError("Open-gripper overlap",
                                         f"{name}/{other} at sample {frame} (5 mm margin)")
            if minimum_grippers is not None:
                invalid = np.flatnonzero(lo[:, i, 2] < minimum_grippers[name] - 1e-6)
                if len(invalid):
                    frame = int(invalid[0])
                    raise ClearanceError("Gripper envelope lowered",
                                         f"{name} at sample {offset+frame}: "
                                         f"{lo[frame,i,2]*1000:.6f} mm; "
                                         f"minimum {minimum_grippers[name]*1000:.6f} mm")
        low = np.minimum(low, lo.min(axis=(0, 1)))
        high = np.maximum(high, hi.max(axis=(0, 1)))
        measures = (("forward", hi[:, :, 0], limits["forward"]),
                    ("left", hi[:, :, 1], limits["side"]),
                    ("right", -lo[:, :, 1], limits["side"]),
                    ("rear", -lo[:, :, 0], limits["rear"]))
        for direction, values, limit in measures:
            if np.any(values > limit + 1e-7):
                frame, link = np.unravel_index(np.argmax(values), values.shape)
                raise ClearanceError("Swept clearance envelope",
                                     f"{names[link]} {direction} at sample {offset+frame}: "
                                     f"{values[frame,link]:.6f} m; limit {limit:.6f} m")
        if minimum_tips is not None:
            invalid = np.argwhere(hand_tips[:, :, 2] < minimum_tips - 1e-6)
            if len(invalid):
                frame, side = map(int, invalid[0])
                name = ("left", "right")[side]
                raise ClearanceError("Hand lowered",
                                     f"{name} at sample {offset+frame}: "
                                     f"{hand_tips[frame,side,2]*1000:.6f} mm; "
                                     f"minimum {minimum_tips[side]*1000:.6f} mm")
        if table is not None:
            overlap = ((hi[:, :, 0] >= table["near"] - .035)
                       & (lo[:, :, 0] <= table["far"] + .035)
                       & (hi[:, :, 1] >= table["right"] - .035)
                       & (lo[:, :, 1] <= table["left"] + .035)
                       & (lo[:, :, 2] <= table["height"] + .035))
            if np.any(overlap):
                frame, link = map(int, np.argwhere(overlap)[0])
                raise ClearanceError("Tabletop clearance",
                                     f"{names[link]} at sample {offset+frame} (35 mm margin)")
    return dict(forward=float(high[0]), rear=float(-low[0]),
                left=float(high[1]), right=float(-low[1]),
                width=float(high[1] - low[1]), minimum_z=float(low[2]))
