import unittest
import numpy as np
from pose_history import at_exposure, PoseHistoryUnavailable


class PoseHistoryTests(unittest.TestCase):
    def test_nearest_sensor_times_are_used_even_when_packets_arrive_out_of_order(self):
        history=[(.98,np.zeros(16)),(1.02,np.ones(16)),(.8,np.full(16,5.)),(1.2,np.full(16,9.))]
        np.testing.assert_allclose(at_exposure(history,1.),.5,atol=1e-12)

    def test_interpolation_preserves_distinct_arm_and_jaw_channels(self):
        left=np.arange(16,dtype=float)/20
        right=left+.1
        np.testing.assert_allclose(at_exposure([(2.,left),(2.08,right)],2.02),left+.025,atol=1e-12)
        np.testing.assert_array_equal(at_exposure([(2.,left),(2.,left.copy())],2.),left)

    def test_real_gaps_and_missing_history_remain_ineligible(self):
        for history,seen,code in [([],1.,'history_empty'),
                ([(.8,np.zeros(16)),(1.1,np.ones(16))],1.,'history_gap'),
                ([(.94,np.zeros(16))],1.,'history_unbracketed')]:
            with self.subTest(code=code),self.assertRaises(PoseHistoryUnavailable) as error:
                at_exposure(history,seen)
            self.assertEqual(code,error.exception.code)
        np.testing.assert_array_equal(at_exposure([(1.04,np.ones(16))],1.),np.ones(16))


if __name__=='__main__': unittest.main()
