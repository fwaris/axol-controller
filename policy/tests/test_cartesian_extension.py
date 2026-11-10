"""Exercise the actual extension boundary without a GPU or vLLM server."""
import json
import os
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import torch

from cartesian_contract import identity
from axol_extension import patch as install


class CartesianExtensionTests(unittest.TestCase):
    def test_strict_contract_conditioning_and_physical_output(self):
        contract = {"representation": "axol_cartesian_tools_v1", "raw_action_dim": 20,
                    "action_chunk_size": 32, "fps": 15,
                    "tool_frames": ["left_gripper", "right_gripper"],
                    "action_frame": "observation_tool_anchored", "rotation": "rot6d_columns",
                    "state_frame": "robot_root_absolute", "root_frame": "root", "position_unit": "metre",
                    "gripper": "0_closed_1_open", "domain_id": 33, "action_start_offset_seconds": 0.,
                    "geometry": {"model_id": "a" * 64},
                    "normalization": {"state": {"mean": [.1] * 20, "scale": [.2] * 20},
                                      "action": {"mean": [.3] * 20, "scale": [.4] * 20}}}
        contract["contract_id"] = identity(contract)
        state = [0., .1, .2, 1., 0., 0., 0., 1., 0., .5] * 2

        class Pipeline:
            def _build_robolab_policy_inputs(self, *args):
                raise AssertionError("Cartesian requests cannot fall back to RoboLab")

            def _forward_robolab_policy(self, sp, inputs, pipeline_start, session_id=None):
                result = torch.zeros(1, 33, inputs.raw_action_dim)
                result[0, 0] = inputs.action_tensor[0, :inputs.raw_action_dim]
                return SimpleNamespace(output={"payload": {"actions": result},
                                               "metadata": {"actions": {}, "internal": {}}})

            def diffuse(self, *args, **kwargs):
                pass

        utils = ModuleType("vllm_omni.diffusion.models.cosmos3.utils")
        utils.RoboLabPolicyInputs = lambda **kwargs: SimpleNamespace(**kwargs)
        utils.extract_robolab_prompt_image = lambda _: np.zeros((192, 320, 3), np.uint8)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "contract.json")
            path.write_text(json.dumps(contract))
            with patch.dict(sys.modules, {utils.__name__: utils}), patch.dict(os.environ, {
                    "AXOL_ACTION_CONTRACT": str(path)}):
                install(SimpleNamespace(Cosmos3OmniDiffusersPipeline=Pipeline))
                pipeline = Pipeline()
                extra = {"axol_state": state, "axol_contract_id": contract["contract_id"],
                         "axol_observation_id": "capture-123", "raw_action_dim": 20,
                         "axol_geometry_id": "a" * 64, "axol_capture_time_s": 123.4}
                sp = SimpleNamespace(extra_args=extra)
                inputs = pipeline._build_robolab_policy_inputs(sp, {"prompt": "unchanged prompt"})
                expected = (np.array(state) - .1) / .2
                np.testing.assert_allclose(inputs.action_tensor[0, :20], expected, atol=1e-6)
                self.assertEqual([0], inputs.action_condition_indexes)
                result = pipeline._forward_robolab_policy(sp, inputs, 0)
                self.assertEqual((1, 32, 20), tuple(result.output["payload"]["actions"].shape))
                torch.testing.assert_close(result.output["payload"]["actions"], torch.full((1, 32, 20), .3))
                self.assertEqual("capture-123", result.output["metadata"]["actions"]["observation_id"])
                for invalid in ({"axol_contract_id": "wrong"}, {"axol_observation_id": ""},
                                {"axol_state": [0.] * 16}, {"raw_action_dim": 16},
                                {"axol_geometry_id": "wrong"}, {"axol_capture_time_s": float("nan")},
                                {"image_size": [192, 320, 192, 320]}):
                    with self.assertRaises(ValueError):
                        pipeline._build_robolab_policy_inputs(SimpleNamespace(extra_args=extra | invalid),
                                                              {"prompt": "unchanged prompt"})


if __name__ == "__main__":
    unittest.main()
