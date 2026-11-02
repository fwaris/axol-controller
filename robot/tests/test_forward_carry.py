"""Independent forward-fold endpoint semantics; no hardware imports."""
import itertools
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_model import Model
from preparation_geometry import Envelope, validate_forward_carry, require_carry_policy

def pair(angles):
    left=np.radians(angles)
    return np.r_[left,-left]

class ForwardCarryTests(unittest.TestCase):
    def setUp(self):
        self.model=Model()
        self.forward=pair([-45,-40,30,140,0,0,0])
    def test_old_rear_targets_rejected(self):
        for a in itertools.product((-75,-60,-45),(-70,-55),(-120,-90),(100,120,140)):
            with self.subTest(angles=a),self.assertRaisesRegex(ValueError,'Forward carry'):
                validate_forward_carry(self.model,pair([*a,0,0,0]))
    def test_forward_hands_and_local_negative_z_axis(self):
        validate_forward_carry(self.model,self.forward)
        frames=self.model.transforms(self.forward)
        env=Envelope(self.model);boxes=dict(zip((n for n,_ in env.boxes),env.boxes_at(self.forward)))
        for index,side in enumerate(('left','right')):
            self.assertGreaterEqual(boxes[side+'_gripper'][:,0].min(),.08-1e-8)
            tip=np.asarray(self.model.tips(self.forward)[index])
            palm=frames[side+'_gripper'][:3,3]
            np.testing.assert_allclose((tip-palm)/.145,-frames[side+'_gripper'][:3,2],atol=1e-12)
            self.assertGreaterEqual((tip-palm)[0]/.145,np.sqrt(.5))
    def test_reversed_side_channels_and_low_pose_rejected(self):
        for q in (np.r_[self.forward[7:],self.forward[:7]],np.zeros(14)):
            with self.assertRaises(ValueError):validate_forward_carry(self.model,q)
    def test_version_required(self):
        require_carry_policy('forward_fold_v1')
        for value in (None,'rear_fold_v0','',1):
            with self.assertRaisesRegex(ValueError,'Forward-fold'):require_carry_policy(value)
