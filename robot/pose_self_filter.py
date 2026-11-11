"""Pixel-level robot depth rendering/filtering. No motion or obstacle overrides.

Only a separately validated, identity-bound alignment report may remove pixels.
Unmatched, silhouette, occluding, unknown-jaw and invalid-depth pixels are retained.
"""
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import hashlib
import json
import math
import xml.etree.ElementTree as ET
import numpy as np

POLICY = 'pixel_self_v1'
MATCH_METRES = .002
ALIGNMENT_P95_METRES = .003
ALIGNMENT_MEDIAN_METRES = .001
MIN_SAMPLES = 100
BORDER_PIXELS = 3
ALIGNMENT_EDGE_P95_PIXELS = 1.5
VALIDATION_PARTS = ('left_gripper', 'right_gripper')


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def camera_identity(calibration, camera_pose):
    return digest(dict(calibration=calibration, camera_to_root=np.asarray(camera_pose).tolist()))


def rigid(value):
    pose = np.asarray(value, dtype=float)
    if (pose.shape != (4, 4) or not np.isfinite(pose).all()
            or not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-10, rtol=0)
            or not np.allclose(pose[:3,:3].T @ pose[:3,:3], np.eye(3), atol=1e-6, rtol=0)
            or abs(np.linalg.det(pose[:3,:3])-1) > 1e-6):
        raise ValueError('Invalid self-filter rigid transform')
    return pose


def intrinsics(calibration):
    k = np.asarray(calibration['left'], dtype=float)
    h, w = calibration['height'], calibration['width']
    if (calibration.get('rectified') is not True or k.shape != (4,) or not np.isfinite(k).all()
            or min(k[:2]) <= 0 or type(h) is not int or type(w) is not int
            or not 1 <= h <= 1200 or not 1 <= w <= 1920):
        raise ValueError('Invalid self-filter intrinsics')
    return k, (h, w)


@dataclass(frozen=True)
class Mesh:
    name: str
    link: str
    triangles: np.ndarray

    def __post_init__(self):
        triangles = np.array(self.triangles, dtype=float, copy=True)
        if (triangles.ndim != 3 or triangles.shape[1:] != (3, 3) or not 1 <= len(triangles) <= 10000
                or not np.isfinite(triangles).all() or np.max(np.linalg.norm(triangles, axis=2)) > 2):
            raise ValueError('Invalid bounded self-filter mesh')
        triangles.flags.writeable = False
        object.__setattr__(self, 'triangles', triangles)


@dataclass(frozen=True)
class Render:
    depth: np.ndarray
    part: np.ndarray
    normal: np.ndarray
    names: tuple
    unknown_jaws: np.ndarray


def rasterize(meshes, frames, calibration, camera_pose, unknown_jaws=None):
    """Perspective-correct, two-sided triangle z-buffer at source image pixels."""
    k, shape = intrinsics(calibration)
    camera = rigid(camera_pose)
    depth = np.full(shape, np.inf)
    part = np.full(shape, -1, dtype=np.int16)
    normals = np.zeros((*shape, 3), dtype=float)
    if len(meshes) > 128:
        raise ValueError('Too many self-filter meshes')
    for index, mesh in enumerate(meshes):
        frame = rigid(frames[mesh.link])
        world = mesh.triangles @ frame[:3,:3].T + frame[:3,3]
        optical = (world-camera[:3,3]) @ camera[:3,:3]
        for triangle in optical:
            # Near-plane or degenerate faces never authorize filtering.
            if np.any(triangle[:,2] < .05):
                continue
            uv = triangle[:,:2] / triangle[:,2:] * k[:2] + k[2:]
            lo = np.maximum(0, np.ceil(uv.min(axis=0)).astype(int))
            hi = np.minimum(np.array(shape[::-1])-1, np.floor(uv.max(axis=0)).astype(int))
            if np.any(lo > hi):
                continue
            a, b, c = uv
            denominator = (b[1]-c[1])*(a[0]-c[0]) + (c[0]-b[0])*(a[1]-c[1])
            if abs(denominator) < 1e-10:
                continue
            u, v = np.meshgrid(np.arange(lo[0], hi[0]+1), np.arange(lo[1], hi[1]+1))
            first = ((b[1]-c[1])*(u-c[0]) + (c[0]-b[0])*(v-c[1]))/denominator
            second = ((c[1]-a[1])*(u-c[0]) + (a[0]-c[0])*(v-c[1]))/denominator
            third = 1-first-second
            inside = (first >= -1e-10) & (second >= -1e-10) & (third >= -1e-10)
            inverse = first/triangle[0,2]+second/triangle[1,2]+third/triangle[2,2]
            z = np.divide(1., inverse, out=np.full(inverse.shape, np.inf), where=inside & (inverse > 0))
            normal = np.cross(triangle[1]-triangle[0], triangle[2]-triangle[0])
            length = np.linalg.norm(normal)
            if length < 1e-12:
                continue
            select = inside & (z < depth[v,u])
            x, y = u[select], v[select]
            depth[y,x] = z[select]
            part[y,x] = index
            normals[y,x] = normal/length
    unknown = np.zeros(shape, bool) if unknown_jaws is None else np.asarray(unknown_jaws, dtype=bool)
    if unknown.shape != shape:
        raise ValueError('Unknown jaw mask shape mismatch')
    return Render(depth, part, normals, tuple(m.name for m in meshes), unknown.copy())


def interior(render, name):
    """Erode the visible part silhouette; retain depth/normal discontinuities."""
    import cv2
    if name not in render.names:
        return np.zeros(render.depth.shape, bool)
    mask = (render.part == render.names.index(name)) & ~render.unknown_jaws
    kernel = np.ones((2*BORDER_PIXELS+1,)*2, np.uint8)
    mask = cv2.erode(mask.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
    # Exclude geometry edges even when neighboring faces belong to the same link.
    for dy, dx in ((-1,0), (1,0), (0,-1), (0,1)):
        adjacent = np.roll(render.normal, (dy,dx), (0,1))
        mask &= np.abs(np.sum(adjacent*render.normal, axis=2)) >= .99
    return mask


def edge_evidence(image, render):
    """Check lateral reprojection separately: axial depth on a flat face is insufficient."""
    import cv2
    if image is None:
        raise ValueError('Native left image required for camera alignment')
    image = np.asarray(image)
    if image.shape[:2] != render.depth.shape or image.dtype != np.uint8:
        raise ValueError('Self-filter image/depth binding mismatch')
    if image.ndim == 3 and image.shape[2] in (3, 4):
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY if image.shape[2] == 3 else cv2.COLOR_BGRA2GRAY)
    elif image.ndim != 2:
        raise ValueError('Expected native left grayscale, BGR or BGRA image')
    edges = cv2.Canny(image, 35, 100, L2gradient=True)
    return cv2.distanceTransform(np.uint8(edges == 0), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)


def outline_metrics(render, name, distances):
    import cv2
    visible = np.uint8(render.part == render.names.index(name)) if name in render.names else np.zeros_like(render.part, np.uint8)
    outline = visible.astype(bool) & ~cv2.erode(visible, np.ones((3,3), np.uint8)).astype(bool)
    outline &= ~render.unknown_jaws
    outline[:BORDER_PIXELS] = outline[-BORDER_PIXELS:] = False
    outline[:,:BORDER_PIXELS] = outline[:,-BORDER_PIXELS:] = False
    v, u = np.nonzero(outline)
    if not len(v):
        return dict(outline_samples=0, outline_sectors=0, outline_p95_pixels=None)
    # Four spatially distinct sectors prevent one coincident edge from certifying a body.
    sectors = (v >= (v.min()+v.max())/2)*2 + (u >= (u.min()+u.max())/2)
    counts = np.bincount(sectors, minlength=4)
    per_sector = [np.percentile(distances[v[sectors==i],u[sectors==i]],95) for i in range(4) if counts[i]>=8]
    return dict(outline_samples=len(v), outline_sectors=len(per_sector),
                outline_p95_pixels=float(max(per_sector)) if per_sector else None)


def alignment_metrics(depth, render, image):
    measured = np.asarray(depth)
    if measured.shape != render.depth.shape:
        raise ValueError('Self-filter depth shape mismatch')
    valid = np.isfinite(measured) & (measured >= .15) & (measured <= 3.)
    distances = edge_evidence(image, render)
    results = {}
    for name in VALIDATION_PARTS:
        support = interior(render, name)
        use = support & valid
        residual = measured[use]-render.depth[use]
        results[name] = dict(**outline_metrics(render, name, distances), samples=int(use.sum()), projected_pixels=int(support.sum()),
            median_metres=float(np.median(residual)) if len(residual) else None,
            p95_absolute_metres=float(np.percentile(np.abs(residual), 95)) if len(residual) else None)
    return results


def metrics_pass(metrics):
    if not isinstance(metrics, dict) or set(metrics) != set(VALIDATION_PARTS):
        return False
    for value in metrics.values():
        if (not isinstance(value, dict) or type(value.get('samples')) is not int or value['samples'] < MIN_SAMPLES
                or type(value.get('projected_pixels')) is not int or value['projected_pixels'] < value['samples']
                or value['samples'] < .1*value['projected_pixels']):
            return False
        edge = value.get('outline_p95_pixels')
        if (type(value.get('outline_samples')) is not int or value['outline_samples'] < 32
                or value.get('outline_sectors') != 4 or type(edge) not in (int,float)
                or not math.isfinite(edge) or not 0 <= edge <= ALIGNMENT_EDGE_P95_PIXELS):
            return False
        median, p95 = value.get('median_metres'), value.get('p95_absolute_metres')
        if (type(median) not in (int,float) or type(p95) not in (int,float)
                or not math.isfinite(median) or not math.isfinite(p95) or p95 < 0
                or abs(median) > ALIGNMENT_MEDIAN_METRES or p95 > ALIGNMENT_P95_METRES):
            return False
    return True


def certificate_error(report, model_id, geometry_id, camera_id):
    if not isinstance(report, dict) or report.get('policy') != POLICY or report.get('status') != 'validated':
        return 'Camera alignment has not passed independent capture validation'
    if (report.get('model_id'), report.get('geometry_id'), report.get('camera_id')) != (model_id, geometry_id, camera_id):
        return 'Self-filter camera/model/mesh identity changed'
    captures = report.get('captures', [])
    if not isinstance(captures, list) or not 4 <= len(captures) <= 12 or any(not isinstance(c, dict) for c in captures):
        return 'Four distinct exposure-bound calibration/validation poses required'
    if any(not isinstance(c.get('sha256'), str) or len(c['sha256']) != 64
           or any(ch not in '0123456789abcdef' for ch in c['sha256']) for c in captures):
        return 'Invalid calibration capture digest'
    if len({c['sha256'] for c in captures}) != len(captures):
        return 'Repeated calibration capture'
    if any(c.get('camera_id') != camera_id for c in captures):
        return 'Captures have different camera intrinsics or mount identities; do not pool them'
    poses = []
    for capture in captures:
        if (capture.get('role') not in ('calibration','validation') or not metrics_pass(capture.get('metrics'))
                or not isinstance(capture.get('sha256'), str) or len(capture['sha256']) != 64):
            return 'Camera alignment residual or coverage failed'
        try:
            q = np.asarray(capture.get('measured'), dtype=float)
        except (TypeError,ValueError):
            return 'Invalid measured calibration pose'
        if q.shape != (14,) or not np.isfinite(q).all():
            return 'Missing measured calibration pose'
        poses.append(q)
    if not any(c['role']=='validation' for c in captures) or not any(c['role']=='calibration' for c in captures):
        return 'Separate held-out alignment validation required'
    if any(np.max(np.abs(a-b)) < math.radians(5) for i,a in enumerate(poses) for b in poses[i+1:]):
        return 'Calibration poses are not sufficiently distinct'
    return None


def filter_pixels(depth, render, report, image, *, model_id, geometry_id, camera_id):
    """Remove only matching pixels, before voxelization. Never remove whole cells."""
    original = np.asarray(depth)
    if original.shape != render.depth.shape:
        raise ValueError('Self-filter depth shape mismatch')
    metrics = alignment_metrics(original, render, image)
    reason = certificate_error(report, model_id, geometry_id, camera_id)
    if reason is None and not metrics_pass(metrics):
        reason = 'Current capture failed camera alignment/coverage validation'
    mask = np.zeros(original.shape, bool)
    if reason is None:
        for name in VALIDATION_PARTS:
            support = interior(render, name)
            use = support & np.isfinite(original) & (original >= .15) & (original <= 3.)
            # Keep foreground returns even within the match band, and retain
            # ambiguous neighbors. No interpolation into unobserved pixels.
            import cv2
            difference = original - render.depth
            matches = use & (difference >= 0.) & (difference <= MATCH_METRES)
            mask |= cv2.erode(matches.astype(np.uint8), np.ones((3,3), np.uint8),
                              borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
    result = original.copy()
    result[mask] = 0
    return result, mask, dict(policy=POLICY, enabled=reason is None, removed_pixels=int(mask.sum()),
        reason=reason or 'Validated rigid-body pixel matches only; jaw/ambiguous returns retained',
        model_id=model_id, geometry_id=geometry_id, camera_id=camera_id, metrics=metrics)

def _origin(node):
    from arm_model import rotation
    pose = np.eye(4)
    if node is not None:
        xyz = np.fromstring(node.get('xyz','0 0 0'), sep=' ')
        rpy = np.fromstring(node.get('rpy','0 0 0'), sep=' ')
        if xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite([xyz,rpy]).all():
            raise ValueError('Invalid self-filter mesh origin')
        pose[:3,:3] = rotation([0,0,1],rpy[2]) @ rotation([0,1,0],rpy[1]) @ rotation([1,0,0],rpy[0])
        pose[:3,3] = xyz
    return pose


def load_meshes(urdf, model):
    """Read SDK visual gripper triangles and conservative occluder triangles.

    Sliding finger meshes are not filterable without exposure-bound jaw data.
    Their entire possible projection is excluded separately instead.
    """
    path = Path(urdf).resolve()
    xml = ET.parse(path).getroot()
    joints = {j.find('child').get('link'):j for j in xml.findall('joint')}
    known = model.transforms(np.zeros(14))
    parts, sources = [], []
    for link in xml.findall('link'):
        name = link.get('name','')
        if not name.startswith(('left_','right_')) or '_finger_' in name:
            continue
        parent, attachment, visited = name, np.eye(4), set()
        while parent not in known:
            if parent in visited or parent not in joints or joints[parent].get('type') != 'fixed':
                raise ValueError('Unbound self-filter rigid link: '+name)
            visited.add(parent)
            joint = joints[parent]
            attachment = _origin(joint.find('origin')) @ attachment
            parent = joint.find('parent').get('link')
        triangles = []
        kind = 'visual' if name in VALIDATION_PARTS else 'collision'
        for collision in link.findall(kind):
            mesh = collision.find('geometry/mesh')
            if mesh is None:
                raise ValueError('SDK triangle mesh required for self filtering')
            file = (path.parent/mesh.get('filename')).resolve()
            if not file.is_relative_to(path.parent.parent):
                raise ValueError('Self-filter mesh outside SDK geometry directory')
            if not 84 <= file.stat().st_size <= 500084:
                raise ValueError('Self-filter mesh size exceeds bound')
            raw = file.read_bytes()
            if len(raw) < 84:
                raise ValueError('Truncated self-filter mesh')
            count = int.from_bytes(raw[80:84], 'little')
            if not 1 <= count <= 10000 or len(raw) != 84 + 50*count:
                raise ValueError('Invalid self-filter STL mesh')
            data = np.ndarray(count, dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')]), buffer=raw, offset=84)
            scale = np.fromstring(mesh.get('scale','1 1 1'), sep=' ')
            if scale.shape != (3,) or not np.isfinite(scale).all() or np.any(scale <= 0):
                raise ValueError('Invalid self-filter mesh scale')
            transform = attachment @ _origin(collision.find('origin'))
            points = data['vertices'].astype(float)*scale
            triangles.append(points @ transform[:3,:3].T + transform[:3,3])
            sources.append(dict(name=name, link=parent, kind=kind, mesh=hashlib.sha256(raw).hexdigest(), transform=transform.tolist(), scale=scale.tolist()))
        if triangles:
            parts.append(Mesh(name,parent,np.concatenate(triangles)))
    if not set(VALIDATION_PARTS).issubset(p.name for p in parts):
        raise ValueError('Missing rigid gripper self-filter meshes')
    geometry_id = digest(dict(model=model.id, urdf=hashlib.sha256(path.read_bytes()).hexdigest(), sources=sources))
    return tuple(parts), geometry_id


def jaw_exclusion(model, frames, calibration, camera_pose):
    """Unknown jaw opening never permits masking its swept silhouette or gaps."""
    import cv2
    from tip_height import references
    k, shape = intrinsics(calibration)
    camera = rigid(camera_pose)
    mask = np.zeros(shape,np.uint8)
    regions = {}
    for name, link, vertices in references(model.id):
        if '_finger_' not in name:
            continue
        frame = frames[link]
        world = vertices @ frame[:3,:3].T + frame[:3,3]
        optical = (world-camera[:3,3]) @ camera[:3,:3]
        if np.any(optical[:,2] < .05):
            # Cannot conservatively project a hull crossing the camera plane.
            return np.ones(shape,bool)
        uv = optical[:,:2]/optical[:,2:]*k[:2]+k[2:]
        # Outward half-pixel rounding plus dilation retains silhouette uncertainty.
        regions.setdefault(link, []).append(uv)
    for points in regions.values():
        # Both fingers of a hand and the unknown gap between them are protected.
        hull = cv2.convexHull(np.concatenate(points).astype(np.float32))
        cv2.fillConvexPoly(mask,np.rint(hull).astype(np.int32),1)
    return cv2.dilate(mask,np.ones((7,7),np.uint8)).astype(bool)


def render_capture(model, meshes, metadata):
    binding = metadata['binding']
    q = np.asarray(binding['measured'],dtype=float)
    if (binding.get('model_id') != model.id or q.shape != (14,) or not np.isfinite(q).all()
            or not binding['before'] <= metadata['seen'] <= binding['after']
            or not 0 <= binding['after']-binding['before'] <= .100
            or abs(metadata['seen']-metadata['latest_seen']) > .001):
        raise ValueError('Self-filter exposure/pose/model binding mismatch')
    model.validate_measured(q)
    frames = model.transforms(q)
    cal, camera = metadata['stereo_calibration'], metadata['camera_to_root']
    unknown = jaw_exclusion(model,frames,cal,camera)
    return rasterize(meshes,frames,cal,camera,unknown)



@lru_cache(maxsize=1)
def installed_geometry():
    # Camera-service process only; imports geometry, never robot motor resources.
    import almond_axol
    from almond_axol.constants import URDF_PATH
    from arm_model import Model
    model = Model(URDF_PATH)
    path = Path(almond_axol.__file__).parent / 'kinematics/urdf/axol_jelly.urdf'
    meshes, identity = load_meshes(path, model)
    return model, meshes, identity


def filter_observation(depth, metadata, image, report_path=None):
    """Fail closed on absent/failed calibration. Raw archive pixels stay intact."""
    report_path = Path(report_path) if report_path is not None else Path(__file__).with_name('pose_self_alignment.json')
    empty = np.zeros(np.asarray(depth).shape, bool)
    try:
        if report_path.stat().st_size > 262144:
            raise ValueError('Self-filter alignment report exceeds bound')
        report = json.loads(report_path.read_text(encoding='utf-8'))
        if not isinstance(report, dict) or report.get('status') != 'validated':
            raise ValueError('Camera alignment not validated; all depth returns retained')
        model, meshes, geometry = installed_geometry()
        camera = camera_identity(metadata['stereo_calibration'], metadata['camera_to_root'])
        error = certificate_error(report, model.id, geometry, camera)
        if error:
            raise ValueError(error)
        rendered = render_capture(model, meshes, metadata)
        return filter_pixels(depth, rendered, report, image, model_id=model.id, geometry_id=geometry, camera_id=camera)
    except (ValueError, KeyError, TypeError, OSError, ImportError, OverflowError) as error:
        return np.asarray(depth).copy(), empty, dict(policy=POLICY, enabled=False,
            removed_pixels=0, reason=str(error)[:240])
