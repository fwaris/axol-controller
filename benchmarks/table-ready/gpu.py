"""GPU candidate generation. SDK validation remains independent of the sphere approximation."""

import argparse
import json
import math
from pathlib import Path
import sys
from time import perf_counter
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import torch
from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo._src.state.state_joint import JointState

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from arm_model import Model


def config(definition, model, directory, speed, home):
    names = definition["native_joints"]
    tree = ET.fromstring(definition["urdf"])
    for link in tree.findall("link"):
        for tag in ("visual", "collision"):
            for element in link.findall(tag):
                link.remove(element)
    for joint in tree.findall("joint"):
        if joint.get("name") in names:
            elbow = names.index(joint.get("name")) in (3, 10)
            joint.find("limit").set("velocity", str(speed if elbow else 0.05))
    path = directory / f"gpu-{speed}.urdf"
    ET.ElementTree(tree).write(path)
    spheres = {}
    margins = {}
    for i, shape in enumerate(definition["shapes"]):
        # The SDK excludes both shoulders from ALL body boxes. A world-box check
        # on those attached links reports a fictitious 22 mm collision at rest.
        pairs = [p for p in definition["box_pairs"] if p["first"] == i]
        if not pairs:
            continue
        if len(pairs) != len(definition["boxes"]):
            raise ValueError("Per-box mask requires another GPU representation")
        margin = min(p["minimum_distance"] for p in pairs)
        margins[i] = margin
        a, b = np.asarray(shape["a"]), np.asarray(shape["b"])
        n = max(1, math.ceil(np.linalg.norm(b - a) / 0.012))
        radius = math.hypot(shape["radius"] + margin, np.linalg.norm(b - a) / (2 * n))
        spheres.setdefault(shape["link"], []).extend(
            dict(center=x.tolist(), radius=radius) for x in np.linspace(a, b, n + 1)
        )
    kin = dict(
        format_version=2.0,
        base_link="root",
        tool_frames=["left_gripper", "right_gripper"],
        urdf_path=str(path.resolve()),
        collision_link_names=list(spheres),
        collision_spheres=spheres,
        collision_sphere_buffer=0.0,
        mesh_link_names=[],
        self_collision_buffer={},
        self_collision_ignore={
            a: [b for b in spheres if b.split("_")[0] == a.split("_")[0] and b != a]
            for a in spheres
        },
        cspace=dict(
            joint_names=names,
            default_joint_position=home,
            null_space_weight=[1.0] * 14,
            cspace_distance_weight=[1.0] * 14,
            max_acceleration=0.05,
            max_jerk=0.05,
        ),
    )
    boxes = {}
    frames = model.transforms(np.zeros(14))
    for j, box in enumerate(definition["boxes"]):
        extra = max(
            p["minimum_distance"] - margins[p["first"]]
            for p in definition["box_pairs"]
            if p["second"] == j
        )
        base = frames[box["link"]]
        rot = Rotation.from_matrix(base[:3, :3]) * Rotation.from_quat(
            box["orientation"], scalar_first=True
        )
        xyz = base[:3, :3] @ box["position"] + base[:3, 3]
        boxes[box["name"]] = dict(
            dims=(2 * (np.array(box["half_extent"]) + extra)).tolist(),
            pose=[*xyz.tolist(), *rot.as_quat(scalar_first=True).tolist()],
        )
    return dict(robot_cfg=dict(kinematics=kin)), dict(cuboid=boxes)


def run(args):
    root = args.output
    data = json.loads(args.profile.read_text())
    definition = json.loads(data["definition"])
    template = json.loads(Path(__file__).with_name("fixture.json").read_text())[
        "template"
    ]
    model = Model(root / "model.urdf")
    assert model.id == definition["model_id"] == template["model_id"]
    print(torch.cuda.get_device_name(), torch.ones(1, device="cuda").item(), flush=True)
    for speed in (0.015, 0.020):
        robot, scene = config(definition, model, root, speed, template["start"])
        for seed in range(1, 31):
            begin = perf_counter()
            cfg = MotionPlannerCfg.create(
                robot=robot,
                scene_model=scene,
                random_seed=seed,
                num_ik_seeds=4,
                num_trajopt_seeds=4,
                use_cuda_graph=False,
                interpolation_dt=1 / 120,
                interpolation_buffer_size=72001,
                enable_inverse_dynamics=False,
            )
            planner = MotionPlanner(cfg)
            names = list(planner.kinematics.joint_names)
            native = definition["native_joints"]
            assert set(names) == set(native)

            def state(q):
                t = torch.tensor(
                    [[q[native.index(n)] for n in names]],
                    device="cuda",
                    dtype=torch.float32,
                )
                return JointState.from_position(t, joint_names=names)

            for fraction in np.linspace(0, 1, 9):
                q = (1 - fraction) * np.array(template["start"]) + fraction * np.array(
                    template["target"]
                )
                poses = planner.compute_kinematics(state(q)).tool_poses.to_dict()
                frames = model.transforms(q)
                for name in ("left_gripper", "right_gripper"):
                    pos = poses[name].position.detach().cpu().numpy().reshape(3)
                    rot = Rotation.from_quat(
                        poses[name].quaternion.detach().cpu().numpy().reshape(4),
                        scalar_first=True,
                    )
                    if (
                        max(abs(pos - frames[name][:3, 3])) > 1e-5
                        or np.max(abs(rot.as_matrix() - frames[name][:3, :3])) > 1e-5
                    ):
                        raise ValueError("GPU FK differs from controller at " + name)
            torch.cuda.synchronize()
            init = perf_counter() - begin
            start, goal = state(template["start"]), state(template["target"])
            begin = perf_counter()
            res = planner.plan_cspace(goal, start, max_attempts=2)
            torch.cuda.synchronize()
            ok = res is not None and bool(res.success.any())
            row = dict(
                seed=seed,
                speed=speed,
                setup_s=init,
                search_s=perf_counter() - begin,
                solution=ok,
            )
            if ok:
                traj = res.get_interpolated_plan()
                path = (
                    traj.position.detach()
                    .cpu()
                    .numpy()
                    .reshape(-1, len(names))[:, [names.index(n) for n in native]]
                )
                np.save(root / f"gpu-{speed}-{seed}.npy", path)
                row.update(samples=len(path), native_s=(len(path) - 1) / 120)
            print(json.dumps(row), flush=True)
            with (root / "gpu.jsonl").open("a") as stream:
                stream.write(json.dumps(row) + "\n")
            planner.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--profile", required=True, type=Path)
    run(parser.parse_args())
