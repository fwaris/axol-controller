"""Read-only, fingerprinted model export. Does not import or construct motor drivers."""
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import types
import xml.etree.ElementTree as ET
import numpy as np

_models = {}


def collision_context(simulate):
    if simulate in _models:
        return _models[simulate]
    from arm_planner import Model, SUFFIXES
    names = [f'{side}_{suffix}' for side in ('left', 'right') for suffix in SUFFIXES]
    if simulate:
        result = (Model(), None, None, names)
    else:
        # Reuse the SDK model factories without KinematicsSolver's IK warmup.
        from almond_axol.constants import URDF_PATH
        from almond_axol.kinematics import KinematicsConfig, KinematicsSolver
        from almond_axol.utils.affinity import core_groups
        groups=core_groups() or {}
        background=groups.get('ik',set())
        if not background or not background.isdisjoint(groups.get('realtime',set())):
            background=groups.get('background',set())
        if background and hasattr(os,'sched_setaffinity'):
            os.sched_setaffinity(0,background)
        g = KinematicsSolver.__init__.__globals__
        config = KinematicsConfig()
        kind = g['resolve_robot_model'](config.robot_model, mount=config.mount)
        gripper = g['resolve_gripper'](config.gripper) if kind is g['AxolModel'].MOBILE else 'parallel'
        robot = g['shared_robot'](kind, gripper=gripper)
        collision = g['shared_robot_collision'](kind, gripper=gripper)
        if collision is None:
            raise ValueError('App planning requires the installed SDK collision model')
        actuated = list(robot.joints.actuated_names)
        if set(actuated) != set(names):
            raise ValueError('Unsupported SDK joint layout for app planning')
        permutation = np.array([names.index(name) for name in actuated], dtype=int)
        solver = types.SimpleNamespace(robot=robot, robot_coll=collision,
                                       to_pyroki_order=lambda q: np.asarray(q)[permutation])
        xml = g['ik_urdf_xml'](g['urdf_path'](kind, gripper=gripper))
        result = (Model(URDF_PATH), solver, xml, names)
    _models[simulate] = result
    return result


_bundles = {}


def model_bundle(simulate):
    if simulate in _bundles:
        return _bundles[simulate]
    from preparation_planner import asset
    model, solver, sdk_xml, names = collision_context(simulate)
    shapes = []
    pairs = []
    fixtures = []
    sdk_version = 'simulation'
    if solver is not None:
        import jax.numpy as jnp
        from almond_axol.kinematics.model import collision_cost_params
        sdk_version = importlib.metadata.version('almond-axol')
        collision = solver.robot_coll
        mapping = np.asarray(collision._geom_to_link_idx, dtype=int)
        sdk_names = list(collision.link_names)
        parents = {j.find('child').get('link'): j.find('parent').get('link')
                   for j in ET.fromstring(sdk_xml).findall('joint')}
        home_frames = model.transforms(np.zeros(14))
        home = collision.at_config(solver.robot, jnp.zeros(14))
        matrices = np.asarray(home.pose.as_matrix(), dtype=float)
        sizes = np.asarray(home.size, dtype=float)
        if len(matrices) != len(mapping) or matrices.shape[1:] != (4, 4) or sizes.shape != (len(mapping), 2):
            raise ValueError('Unsupported SDK capsule geometry layout')
        for index, (matrix, size) in enumerate(zip(matrices, sizes)):
            name = sdk_names[mapping[index]]
            anchor = name
            visited = set()
            while anchor not in home_frames and anchor in parents:
                if anchor in visited:
                    raise ValueError('Cyclic SDK collision model')
                visited.add(anchor)
                anchor = parents[anchor]
            if anchor not in home_frames:
                anchor = 'root'  # SDK world/floor/locked virtual-base frames.
            radius, height = map(float, size)
            if not all(math.isfinite(x) and x >= 0 for x in (radius, height)):
                raise ValueError('Invalid SDK capsule size')
            local = np.linalg.inv(home_frames[anchor]) @ matrix
            a = (local @ [0., 0., -height/2., 1.])[:3]
            b = (local @ [0., 0., height/2., 1.])[:3]
            shapes.append(dict(name=name, link=anchor, a=a.tolist(), b=b.tolist(), radius=radius))
        home_distances = np.asarray(collision.compute_self_collision_distance(solver.robot, jnp.zeros(14)))
        floors, _ = collision_cost_params(solver.robot, collision, .025)
        floors = np.minimum(np.asarray(floors), home_distances)-.001
        for first, second, floor in zip(collision.active_idx_i, collision.active_idx_j, floors):
            pairs.append(dict(first=int(first), second=int(second), minimum_distance=float(floor)))
        # Verify all SDK additions follow the exported URDF anchors. Random
        # configurations are numerical fixtures, never commands or enabled poses.
        rng = np.random.default_rng(120314)
        samples = [np.zeros(14)] + list(rng.uniform(model.limits[:, 0], model.limits[:, 1], (20, 14)))
        for q in samples:
            world = collision.at_config(solver.robot, jnp.asarray(solver.to_pyroki_order(q)))
            world_frames = np.asarray(world.pose.as_matrix(), dtype=float)
            frames = model.transforms(q)
            for index, shape in enumerate(shapes):
                half = sizes[index, 1]/2.
                expected = [(world_frames[index] @ [0., 0., z, 1.])[:3] for z in (-half, half)]
                actual = [(frames[shape['link']] @ [*shape[key], 1.])[:3] for key in ('a', 'b')]
                if not np.allclose(actual, expected, atol=2e-6, rtol=0.):
                    raise ValueError(f"SDK geometry frame mismatch: {shape['name']}")
            distances = np.asarray(collision.compute_self_collision_distance(
                solver.robot, jnp.asarray(solver.to_pyroki_order(q))), dtype=float)
            fixtures.append(dict(q=q.tolist(), distances=distances.tolist()))
    if not shapes:
        shapes = [dict(name='root', link='root', a=[0., 0., 0.], b=[0., 0., 0.], radius=0.)]
    bundle = dict(version=1, simulation=simulate, model_id=model.id,
                  urdf=model.path.read_text(encoding='utf-8'), native_joints=names,
                  shapes=shapes, pairs=pairs, sdk_version=sdk_version,
                  envelope=asset('preparation_geometry.json'), training=asset('training_ready_pose.json'),
                  fixtures=fixtures)
    canonical = json.dumps(bundle, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    if len(canonical) > 1024*1024:
        raise ValueError('App collision model bundle exceeds its bounded size')
    envelope=dict(version=1,profile_id=hashlib.sha256(canonical).hexdigest(),definition=canonical.decode('utf-8'))
    _bundles[simulate] = envelope
    return envelope
