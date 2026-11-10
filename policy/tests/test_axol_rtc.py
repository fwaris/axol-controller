import unittest
from types import SimpleNamespace

import torch

from axol_rtc import RtcPrefix, RtcScheduler, flow_gain


class FlowUniPCMultistepScheduler:
    def __init__(self):
        self.config = SimpleNamespace(prediction_type="flow_prediction")
        self.sigmas = torch.tensor([.5, 0.])
        self.step_index = None

    def index_for_timestep(self, timestep):
        return 0

    def step(self, velocity, timestep, sample, *, return_dict):
        assert not return_dict
        return velocity, sample


class AxolRtcTests(unittest.TestCase):
    def test_cartesian_contract_normalizes_twenty_channels_and_rejects_mismatch(self):
        row = [0., .1, .2, 1., 0., 0., 0., 1., 0., .4] * 2
        contract = {"contract_id": "verified-model", "raw_action_dim": 20, "normalization": {
            "action": {"mean": [.2] * 20, "scale": [.1] * 20}}}
        value = dict(version=2, reference=[row] * 3, committed_steps=1,
                     contract_id="verified-model")
        prefix = RtcPrefix.parse(value, contract)
        self.assertEqual(20, len(prefix.rows[0]))
        self.assertAlmostEqual(8., prefix.rows[0][3])
        scheduler = RtcScheduler(FlowUniPCMultistepScheduler(), prefix,
                                 torch.zeros(1, 2), torch.zeros(1, 33, 64))
        sample = torch.zeros(1, 2 + 33 * 64)
        guided, _ = scheduler.step(torch.zeros_like(sample), 500, sample, return_dict=False)
        actions = guided[:, 2:].reshape(1, 33, 64)
        self.assertTrue(torch.all(actions[:, :, 20:] == 0))
        self.assertTrue(torch.all(actions[:, 0] == 0))
        self.assertNotEqual(0., float(actions[0, 1, 19]))
        for replacement in ({"version": 1}, {"contract_id": "different"},
                            {"reference": [[0.] * 20] * 3}):
            with self.assertRaises(ValueError):
                RtcPrefix.parse(value | replacement, contract)
        with self.assertRaises(ValueError):
            RtcPrefix.parse(value)

    def test_reference_validation_and_exp_taper(self):
        valid = {"version": 1, "reference": [[0.] * 16 for _ in range(5)], "committed_steps": 2}
        weights = RtcPrefix.parse(valid).weights()
        self.assertEqual([1., 1.], weights[:2])
        self.assertTrue(1 > weights[2] > weights[3] > weights[4] > 0)
        for invalid in (
            {"version": True}, {"reference": [[float("nan")] * 16] * 3},
            {"reference": [[-1.] * 16] * 3}, {"reference": [[0.] * 16] * 33},
            {"reference": [[0.] * 15] * 3}, {"committed_steps": 5},
            {"max_guidance": float("inf")}, {"max_guidance": 0}, {"unknown": 1},
        ):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                RtcPrefix.parse(valid | invalid)

    def test_guides_only_aligned_action_slice_and_preserves_scheduler_input(self):
        scheduler = FlowUniPCMultistepScheduler()
        reference = [[.5] * 16 for _ in range(3)]
        prefix = RtcPrefix.parse(dict(version=1, reference=reference, committed_steps=1))
        video = torch.zeros(1, 2, 3, 4, 5)
        action = torch.zeros(1, 33, 64)
        rtc = RtcScheduler(scheduler, prefix, video, action)
        sample = torch.zeros(1, video.numel() + action.numel())
        velocity = torch.ones_like(sample)
        guided, original_sample = rtc.step(velocity, 500, sample, return_dict=False)

        torch.testing.assert_close(velocity, torch.ones_like(velocity))
        self.assertIs(original_sample, sample)
        self.assertEqual(1, rtc.steps)
        torch.testing.assert_close(guided[:, :video.numel()], velocity[:, :video.numel()])
        guided_action = guided[:, video.numel():].reshape(action.shape)
        expected = torch.ones_like(action)
        # x0=0-.5*1=-.5. Subtracting the correction steers toward +.5
        # when the scheduler steps toward lower sigma.
        for i, weight in enumerate(prefix.weights(), 1):
            expected[:, i, :16] = 1. - flow_gain(.5, prefix.max_guidance) * weight
        torch.testing.assert_close(guided_action, expected)

    def test_rejects_incompatible_scheduler_layout(self):
        scheduler = FlowUniPCMultistepScheduler()
        prefix = RtcPrefix.parse(dict(version=1, reference=[[0.] * 16] * 2, committed_steps=1))
        with self.assertRaisesRegex(ValueError, "pinned single-sample"):
            RtcScheduler(scheduler, prefix, torch.zeros(1, 2), torch.zeros(1, 32, 64))


if __name__ == "__main__":
    unittest.main()
