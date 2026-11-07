"""Read-only, fingerprinted model export. Does not import or construct motor drivers."""
import hashlib
import importlib.metadata
import json
import math
import os
import types
import xml.etree.ElementTree as ET
import numpy as np

_models = {}


def collision_context(simulate):
    if simulate in _models:
        return _models[simulate]
    from arm_model import Model, SUFFIXES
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


def export_collision(model, solver, sdk_xml):
    import jax.numpy as jnp
    import jaxlie
    from almond_axol.kinematics.model import collision_cost_params

    collision = solver.robot_coll
    sdk_names = list(collision.link_names)
    parents = {j.find('child').get('link'): j.find('parent').get('link')
               for j in ET.fromstring(sdk_xml).findall('joint')}
    home_frames = model.transforms(np.zeros(14))
    zero = jnp.zeros(14)

    if hasattr(collision, 'capsule_link'):
        capsule_links = collision.capsule_link
        box_links = collision.box_link
        capsule_pairs = collision.capsule_pairs
        box_pairs = collision.box_pairs

        def placed(q):
            return collision.shapes_at(solver.robot.forward_kinematics(q))
    else:
        capsule_links = collision._geom_to_link_idx
        box_links = ()
        capsule_pairs = list(zip(collision.active_idx_i, collision.active_idx_j))
        box_pairs = ()

        def placed(q):
            return collision.at_config(solver.robot, q), None

    def anchor(name):
        link = name
        visited = set()
        while link not in home_frames and link in parents:
            if link in visited:
                raise ValueError('Cyclic SDK collision model')
            visited.add(link)
            link = parents[link]
        return link if link in home_frames else 'root'

    def local_shapes(geometry, links):
        matrices = np.asarray(geometry.pose.as_matrix(), dtype=float)
        if matrices.shape != (len(links), 4, 4) or not np.isfinite(matrices).all():
            raise ValueError('Unsupported SDK shape pose layout')
        for matrix, index in zip(matrices, links):
            name = sdk_names[int(index)]
            link = anchor(name)
            yield name, link, np.linalg.inv(home_frames[link]) @ matrix

    home_capsules, home_boxes = placed(zero)
    sizes = np.asarray(home_capsules.size, dtype=float)
    if sizes.shape != (len(capsule_links), 2) or not np.isfinite(sizes).all() or (sizes < 0).any():
        raise ValueError('Unsupported SDK capsule geometry layout')
    shapes = []
    for (name, link, local), (radius, height) in zip(local_shapes(home_capsules, capsule_links), sizes):
        a = (local @ [0., 0., -height/2., 1.])[:3]
        b = (local @ [0., 0., height/2., 1.])[:3]
        shapes.append(dict(name=name, link=link, a=a.tolist(), b=b.tolist(), radius=float(radius)))

    boxes, local_boxes = [], []
    if home_boxes is not None:
        extents = np.asarray(home_boxes.half_extent, dtype=float)
        if extents.shape != (len(box_links), 3) or not np.isfinite(extents).all() or (extents <= 0).any():
            raise ValueError('Unsupported SDK box geometry layout')
        for (name, link, local), extent in zip(local_shapes(home_boxes, box_links), extents):
            rotation = jaxlie.SO3.from_matrix(jnp.asarray(local[:3, :3])).wxyz
            local_boxes.append(local)
            boxes.append(dict(name=name, link=link, position=local[:3, 3].tolist(),
                              orientation=np.asarray(rotation).tolist(), half_extent=extent.tolist()))
    elif box_links or box_pairs:
        raise ValueError('SDK collision policy references missing boxes')

    home_distances = np.asarray(collision.compute_self_collision_distance(solver.robot, zero))
    floors, _ = collision_cost_params(solver.robot, collision, .025)
    floors = np.minimum(np.asarray(floors), home_distances)-.001
    if floors.shape != (len(capsule_pairs)+len(box_pairs),) or not np.isfinite(floors).all():
        raise ValueError('SDK collision pair policy mismatch')

    def rules(indices, minima):
        return [dict(first=int(i), second=int(j), minimum_distance=float(floor))
                for (i, j), floor in zip(indices, minima)]

    # Each fixture verifies the exported anchors and carries the SDK distances.
    rng = np.random.default_rng(120314)
    samples = [np.zeros(14)] + list(rng.uniform(model.limits[:, 0], model.limits[:, 1], (20, 14)))
    fixtures = []
    for q in samples:
        native = jnp.asarray(solver.to_pyroki_order(q))
        caps, world_boxes = placed(native)
        matrices = np.asarray(caps.pose.as_matrix(), dtype=float)
        frames = model.transforms(q)
        for index, shape in enumerate(shapes):
            half = sizes[index, 1]/2.
            expected = [(matrices[index] @ [0., 0., z, 1.])[:3] for z in (-half, half)]
            actual = [(frames[shape['link']] @ [*shape[key], 1.])[:3] for key in ('a', 'b')]
            if not np.allclose(actual, expected, atol=2e-6, rtol=0.):
                raise ValueError(f"SDK geometry frame mismatch: {shape['name']}")
        if boxes:
            actual = [frames[box['link']] @ local for box, local in zip(boxes, local_boxes)]
            if not np.allclose(actual, np.asarray(world_boxes.pose.as_matrix()), atol=2e-6, rtol=0.):
                raise ValueError('SDK box frame mismatch')
        distances = np.asarray(collision.compute_self_collision_distance(solver.robot, native))
        if distances.shape != floors.shape or not np.isfinite(distances).all():
            raise ValueError('Invalid SDK fixture distances')
        fixtures.append(dict(q=q.tolist(), distances=distances.tolist()))

    result = dict(shapes=shapes, pairs=rules(capsule_pairs, floors[:len(capsule_pairs)]),
                  fixtures=fixtures)
    if boxes:
        result.update(boxes=boxes, box_pairs=rules(box_pairs, floors[len(capsule_pairs):]))
    return result


_bundles = {}


def model_bundle(simulate):
    if simulate in _bundles:
        return _bundles[simulate]
    from preparation_geometry import asset
    model, solver, sdk_xml, names = collision_context(simulate)
    if solver is None:
        collision = dict(shapes=[dict(name='root', link='root', a=[0., 0., 0.], b=[0., 0., 0.], radius=0.)],
                         pairs=[], fixtures=[])
        sdk_version = 'simulation'
    else:
        collision = export_collision(model, solver, sdk_xml)
        sdk_version = importlib.metadata.version('almond-axol')
    bundle = dict(version=2 if 'boxes' in collision else 1, simulation=simulate, model_id=model.id,
                  urdf=model.path.read_text(encoding='utf-8'), native_joints=names,
                  sdk_version=sdk_version, envelope=asset('preparation_geometry.json', model.id),
                  training=asset('training_ready_pose.json', model.id), **collision)
    canonical = json.dumps(bundle, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    if len(canonical) > 1024*1024:
        raise ValueError('App collision model bundle exceeds its bounded size')
    envelope = dict(version=1, profile_id=hashlib.sha256(canonical).hexdigest(), definition=canonical.decode('utf-8'))
    _bundles[simulate] = envelope
    return envelope
