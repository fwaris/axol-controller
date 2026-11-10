import unittest
import numpy as np
from training.evaluate import metrics, prompt, pad_image
from policy.cartesian_contract import pack, joint_contract, identity
from training.convert_diffusers import edge_metadata


class EvaluationTests(unittest.TestCase):
    def test_mosaic_padding_matches_desktop_right_only_reflection(self):
        pixels = np.broadcast_to(np.arange(307)[None, :, None], (192, 307, 3))
        padded = pad_image(pixels)
        np.testing.assert_array_equal(padded[:, :307], pixels)
        np.testing.assert_array_equal(padded[0, 307:, 0], np.arange(305, 292, -1))
    def test_conversion_retains_edge_dispatch_without_changing_layers(self):
        base = dict(backbone_type='cosmos3_edge_nemotron_dense', temporal_compression_factor=4,
                    rope_scaling={'mrope_section': [24, 20, 20]}, hidden_act='relu2', qk_norm_for_text=False)
        output = edge_metadata(base, dict(hidden_act='relu2', qk_norm_for_text=False, num_embodiment_domains=34))
        self.assertEqual(base['backbone_type'], output['backbone_type'])
        self.assertFalse(output['qk_norm_for_text'])
        self.assertEqual(34, output['num_embodiment_domains'])
        with self.assertRaises(ValueError): edge_metadata(base, dict(hidden_act='relu2', qk_norm_for_text=True))
    def test_metrics_measure_pose_rotation_and_jaw_independently(self):
        poses = np.broadcast_to(np.eye(4), (32, 2, 4, 4)).copy()
        jaws = np.zeros((32, 2))
        target = pack(poses, jaws)
        poses[..., 0, 3] += .01
        result = metrics(pack(poses, jaws + .2), target)
        self.assertAlmostEqual(10., result['position_mae_mm'])
        self.assertAlmostEqual(0., result['orientation_mae_deg'])
        self.assertAlmostEqual(.2, result['jaw_mae'])

    def test_matched_joint_contract_uses_its_own_statistics(self):
        original = {'normalization': {'state': {'mean': [9]}, 'action': {'mean': [8]},
                                     'joint_state': {'mean': [1]}, 'joint_action': {'mean': [2]}}}
        value = joint_contract(original)
        self.assertEqual({'mean': [1]}, value['normalization']['state'])
        self.assertEqual({'mean': [2]}, value['normalization']['action'])
        self.assertEqual(16, value['raw_action_dim'])
        self.assertEqual(value['contract_id'], identity({k: v for k, v in value.items() if k != 'contract_id'}))

    def test_prompts_distinguish_representations_but_keep_instruction(self):
        self.assertIn('pick cup', prompt('pick cup', 'cartesian'))
        self.assertIn('relative to each observed tool frame', prompt('pick cup', 'cartesian'))
        self.assertIn('seven absolute joints', prompt('pick cup', 'joint'))
