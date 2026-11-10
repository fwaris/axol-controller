import unittest
from pathlib import Path
import numpy as np

from policy.cartesian_contract import absolute, relative, pack, unpack, rotation6d, matrix6d, normalize, denormalize
from training.kinematics import ForwardKinematics, axis_rotation
from training.convert_dataset import scene_split


class CartesianTests(unittest.TestCase):
    def test_physical_metrics_are_separate_from_ik_and_keep_side_order(self):
        from training.metrics import summarize
        poses = np.broadcast_to(np.eye(4), (2, 4, 4)).copy()
        expected = pack(poses, [.2, .8])[None]
        poses[0, 0, 3] = .012
        poses[1, :3, :3] = axis_rotation([0, 0, 1], np.pi / 6)
        predicted = pack(poses, [.3, .6])[None]
        result = summarize(predicted, expected)
        self.assertAlmostEqual(.012, result["position_m"]["left"]["mean"])
        self.assertAlmostEqual(0., result["position_m"]["right"]["mean"])
        self.assertAlmostEqual(30., result["orientation_deg"]["right"]["mean"])
        self.assertAlmostEqual(.2, result["jaw_absolute_error"]["right"]["mean"])

    def test_rotation_columns_and_roundtrip(self):
        r = axis_rotation([1, 2, 3], 1.3)
        np.testing.assert_allclose(matrix6d(rotation6d(r)), r, atol=1e-12)
        np.testing.assert_allclose(rotation6d(r)[:3], r[:, 0])
        with self.assertRaises(ValueError):
            matrix6d([0] * 6)

    def test_anchor_is_measured_and_fixed_for_all_rows(self):
        transforms = np.broadcast_to(np.eye(4), (2, 4, 4)).copy()
        transforms[0, :3, :3] = axis_rotation([0, 0, 1], np.pi / 2)
        transforms[:, :3, 3] = [[.2, .3, .4], [-.5, .6, .7]]
        anchor = pack(transforms, [.2, .8])
        targets = np.broadcast_to(transforms, (32, 2, 4, 4)).copy()
        targets[:, 0, 0, 3] += np.arange(32) * .01
        jaws = np.column_stack((np.linspace(0, 1, 32), np.linspace(1, 0, 32)))
        expected = pack(targets, jaws)
        chunk = relative(anchor, expected)
        np.testing.assert_allclose(chunk[10, :3], [0, -.1, 0], atol=1e-12)
        np.testing.assert_allclose(absolute(anchor, chunk), expected, atol=1e-12)
        np.testing.assert_array_equal(chunk[:, [9, 19]], jaws)

    def test_fk_uses_each_side_and_measured_state_separately(self):
        model = ForwardKinematics(Path(__file__).parents[2] / "robot/axol_arms.urdf")
        state = np.zeros((2, 16))
        action = state.copy()
        action[0, 0] = .4
        action[1, 8] = -.4
        old, changed = model.poses(state), model.poses(action)
        np.testing.assert_allclose(old[0, 1], changed[0, 1])
        np.testing.assert_allclose(old[1, 0], changed[1, 0])
        self.assertGreater(np.linalg.norm(old[0, 0] - changed[0, 0]), .1)
        self.assertGreater(np.linalg.norm(old[1, 1] - changed[1, 1]), .1)

    def test_scene_variants_cannot_leak_between_splits(self):
        rows = [{"episode_index": 2 * i + side, "scene_id": f"scene-{i:03d}{'AB'[side]}"}
                for i in range(50) for side in range(2)]
        split = scene_split(rows)
        self.assertEqual([len(split[name]) for name in ("train", "validation", "test")], [80, 10, 10])
        for ids in split.values():
            for episode in ids:
                self.assertIn(episode ^ 1, ids)

    def test_normalization_does_not_clip(self):
        values = np.arange(20, dtype=float) * 3
        stats = {"mean": list(np.arange(20)), "scale": [.2] * 20}
        np.testing.assert_allclose(denormalize(normalize(values, stats), stats), values)

    def test_recording_fk_matches_independent_adapter_model(self):
        from robot.arm_model import Model
        urdf = Path(__file__).parents[1] / "geometry/axol-recording-v1.urdf"
        converter, oracle = ForwardKinematics(urdf), Model(urdf)
        rng = np.random.default_rng(42)
        q = rng.uniform(oracle.limits[:, 0], oracle.limits[:, 1], (30, 14))
        native = np.column_stack((q[:, :7], np.zeros(30), q[:, 7:], np.ones(30)))
        actual = converter.poses(native)
        for index, joints in enumerate(q):
            frames = oracle.transforms(joints)
            expected = np.stack([frames[side + "_gripper"] for side in ("left", "right")])
            np.testing.assert_allclose(actual[index], expected, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
