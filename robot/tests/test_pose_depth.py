import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import uuid

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pose_depth

try:
    import cv2
except ImportError:
    cv2 = None


def calibration():
    return dict(rectified=True, width=960, height=600, baseline_m=.05, serial="59646110",
                coordinate_frame="left_optical_x_right_y_down_z_forward",
                left=[360., 360., 460., 300.], right=[360., 360., 460., 300.])


class PoseDepthTests(unittest.TestCase):
    def test_metric_voxels_preserve_gaps_orientation_and_request(self):
        from pose_obstacles import project, grid, blocking_cell, ORIGIN, CELL
        request=str(uuid.uuid4())
        depth=np.zeros((4,6),np.float32)
        depth[1,1:5]=.5
        depth[2,2]=.75
        transform=np.array([[0,0,1,.02],[-1,0,0,.01],[0,-1,0,.61],[0,0,0,1.]])
        cal=dict(rectified=True,width=6,height=4,left=[5.,5.,2.,1.])
        result=project(depth,cal,transform,request)
        occupied=grid(result,request)
        self.assertEqual(5,int(occupied.sum()))
        cell=tuple(np.floor((np.array([.52,.11,.61])-ORIGIN)/CELL).astype(int))
        self.assertTrue(occupied[cell])
        self.assertFalse(occupied[cell[:2]+(cell[2]-1,)])
        label='at voxel (%d, %d, %d)' % cell
        np.testing.assert_allclose(blocking_cell(result,label), ORIGIN+(np.array(cell)+.5)*CELL)
        with self.assertRaisesRegex(ValueError,'mismatched'):grid(result,str(uuid.uuid4()))
        with self.assertRaisesRegex(ValueError,'Insufficient'):project(depth*0,cal,transform,request)

    def test_interpolation_preserves_arm_order_and_requires_bracket(self):
        start = np.arange(16, dtype=float)
        state = pose_depth.pose_at([(10., start), (10.05, start + 2)], 10.025)
        np.testing.assert_allclose(state["measured"], np.delete(start+1, [7,15]))
        for times in ((8.,9.), (11.,12.), (9.,11.)):
            with self.assertRaises(ValueError):
                pose_depth.pose_at([(times[0], start), (times[1], start)], 10.)

    def test_documented_mount_axes_and_height(self):
        with tempfile.TemporaryDirectory() as folder:
            urdf = Path(folder)/"camera.urdf"
            urdf.write_text("""<robot>
            <joint type="fixed"><origin xyz="0 0 .80" rpy="0 0 1.57079632679"/><parent link="root"/><child link="head"/></joint>
            <joint type="fixed"><origin xyz=".0250102 -.104017 .138461" rpy="-2.61799 -.00000203277 -3.14159"/>
            <parent link="head"/><child link="head_camera_left_optical"/></joint></robot>""", encoding="utf-8")
            pose = pose_depth.optical_transform(urdf)
            np.testing.assert_allclose(pose[:3,3], [.104017,.0250102,.938461], atol=1e-7)
            np.testing.assert_allclose(pose[:3,2], [.5,0,-np.sqrt(.75)], atol=5e-6)

    @unittest.skipIf(cv2 is None, "requires deployed OpenCV stereo runtime")
    def test_known_metric_depth_and_no_claim_for_textureless_region(self):
        rng = np.random.default_rng(27)
        pair = np.empty((2,600,960,4), dtype=np.uint8)
        pair[0] = rng.integers(0,256,pair[0].shape,dtype=np.uint8)
        pair[1] = np.roll(pair[0], -24, axis=1)
        pair[:,80:210,310:610,:] = 30
        depth = pose_depth.stereo_depth(pair,calibration())
        self.assertAlmostEqual(.75, float(np.median(depth[260:450,300:710])), places=3)
        self.assertEqual(0, np.count_nonzero(depth[130:155,390:465]))
        bad = dict(calibration(),rectified=False)
        with self.assertRaises(ValueError):
            pose_depth.stereo_depth(pair,bad)

    @unittest.skipIf(cv2 is None, "requires deployed OpenCV stereo runtime")
    def test_archive_is_bounded_and_contains_paired_data(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)/"poses"
            root.mkdir()
            for i in range(12):
                (root/f"pose-{uuid.uuid4()}.npz").touch()
            req = str(uuid.uuid4())
            images = np.zeros((2,3,4,4), dtype=np.uint8)
            depth = np.ones((3,4), dtype=np.float32)
            with patch.object(pose_depth,"stereo_depth",return_value=depth):
                pose_depth.save_observation(root,images,dict(stereo_calibration=calibration(),seen=10),
                                            dict(request=req,measured=[0.]*14),np.eye(4))
            self.assertEqual(12,len(list(root.glob("*.npz"))))
            with np.load(root/("pose-"+req+".npz"),allow_pickle=False) as data:
                meta=json.loads(str(data["metadata"].item()))
                self.assertTrue(meta["diagnostic_only"])
                self.assertEqual(req,meta["binding"]["request"])
                np.testing.assert_equal(depth,data["depth_m"])


if __name__ == "__main__":
    unittest.main()
