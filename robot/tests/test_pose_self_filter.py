"""Pixel masks never grant authority; uncertain points remain obstacle returns."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import uuid

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pose_self_filter as sf
import pose_depth
from pose_obstacles import project, grid, ORIGIN, CELL
try:
    import cv2
except ImportError:
    cv2 = None


def calibration():
    return dict(rectified=True, height=96, width=128, left=[180.,180.,64.,48.])


def square(name, x0, x1, z=.6):
    a,b,c,d = ([x0,-.08,z],[x1,-.08,z],[x1,.08,z],[x0,.08,z])
    return sf.Mesh(name,name,[ [a,b,c], [a,c,d] ])


def fixture(unknown=None, extra=()):
    meshes=(square('left_gripper',-.16,-.02),square('right_gripper',.02,.16))+extra
    frames={m.link:np.eye(4) for m in meshes}
    rendered=sf.rasterize(meshes,frames,calibration(),np.eye(4),unknown)
    depth=np.where(np.isfinite(rendered.depth),rendered.depth,.85)
    return rendered,depth


def left_image(rendered):
    return np.where(rendered.part>=0, 25, 230).astype(np.uint8)


def certificate(metrics):
    return dict(policy=sf.POLICY,status='validated',model_id='model',geometry_id='mesh',camera_id='camera',
        captures=[dict(sha256=f'{i:064x}',camera_id='camera',role='calibration' if i<2 else 'validation',
            measured=[i*.2]+[0.]*13,metrics=copy.deepcopy(metrics)) for i in range(4)])


def filtered(depth,rendered,report):
    return sf.filter_pixels(depth,rendered,report,left_image(rendered),model_id='model',geometry_id='mesh',camera_id='camera')


@unittest.skipIf(cv2 is None, 'requires deployed OpenCV runtime')
class PixelSelfFilterTests(unittest.TestCase):
    def setUp(self):
        self.render,self.depth=fixture()
        self.report=certificate(sf.alignment_metrics(self.depth,self.render,left_image(self.render)))
        self.assertIsNone(sf.certificate_error(self.report,'model','mesh','camera'))

    def test_matching_rigid_pixels_removed_only_from_copy(self):
        original=self.depth.copy()
        result,mask,info=filtered(self.depth,self.render,self.report)
        self.assertTrue(info['enabled'])
        self.assertGreater(mask.sum(),100)
        self.assertTrue(np.all(result[mask]==0))
        np.testing.assert_array_equal(result[~mask],original[~mask])
        np.testing.assert_array_equal(self.depth,original)

    def test_foreground_background_invalid_and_border_are_retained(self):
        use=np.argwhere(sf.interior(self.render,'left_gripper'))
        points=[tuple(p) for p in use[::len(use)//6][:5]]
        for point,depth in zip(points,[.58,.62,0.,np.nan,np.inf]):self.depth[point]=depth
        result,mask,info=filtered(self.depth,self.render,self.report)
        self.assertTrue(info['enabled'])
        for point in points:self.assertFalse(mask[point])
        outline=(self.render.part==0)&~sf.interior(self.render,'left_gripper')
        self.assertGreater(outline.sum(),0)
        self.assertFalse(mask[outline].any())
        np.testing.assert_array_equal(result[~mask],self.depth[~mask])

    def test_unknown_jaws_and_gaps_never_removed(self):
        unknown=np.zeros(self.depth.shape,bool);unknown[45:52,30:38]=True
        rendered,depth=fixture(unknown)
        result,mask,info=filtered(depth,rendered,self.report)
        self.assertTrue(info['enabled'])
        self.assertFalse(mask[unknown].any())
        np.testing.assert_array_equal(result[unknown],depth[unknown])

    def test_front_mesh_occludes_gripper(self):
        obstacle=square('wrist_camera',-.12,-.06,.55)
        rendered,depth=fixture(extra=(obstacle,))
        self.assertTrue((rendered.part==2).any())
        result,mask,info=filtered(depth,rendered,self.report)
        self.assertFalse(mask[rendered.part==2].any())
        np.testing.assert_array_equal(result[rendered.part==2],depth[rendered.part==2])

    def test_perspective_interpolation_matches_ray_plane_intersection(self):
        triangle=np.array([[-.15,-.1,.5],[.2,-.1,.9],[0,.15,.7]])
        mesh=sf.Mesh('triangle','root',[triangle])
        rendered=sf.rasterize([mesh],{'root':np.eye(4)},calibration(),np.eye(4))
        v,u=np.nonzero(rendered.part==0)
        rays=np.c_[(u-64)/180,(v-48)/180,np.ones(len(u))]
        normal=np.cross(triangle[1]-triangle[0],triangle[2]-triangle[0])
        expected=np.dot(normal,triangle[0])/(rays@normal)
        np.testing.assert_allclose(rendered.depth[v,u],expected,atol=1e-12)

    def test_current_alignment_drift_disables_entire_filter(self):
        depth=self.depth.copy();depth[self.render.part>=0]+=.004
        result,mask,info=filtered(depth,self.render,self.report)
        self.assertFalse(info['enabled']);self.assertFalse(mask.any())
        np.testing.assert_array_equal(result,depth)

    def test_translated_flat_faces_fail_lateral_alignment_despite_matching_depth(self):
        wrong = np.roll(left_image(self.render), 6, axis=1)
        depth, mask, info = sf.filter_pixels(self.depth,self.render,self.report,wrong,
            model_id='model',geometry_id='mesh',camera_id='camera')
        self.assertFalse(info['enabled']);self.assertFalse(mask.any())
        np.testing.assert_array_equal(depth,self.depth)

    def test_near_foreground_and_neighbor_of_unmatched_pixel_remain(self):
        v,u = np.argwhere(sf.interior(self.render,'left_gripper'))[400]
        self.depth[v,u]-=.0005
        _,mask,info=filtered(self.depth,self.render,self.report)
        self.assertTrue(info['enabled']);self.assertFalse(mask[v,u]);self.assertFalse(mask[v,u+1])

    def test_no_coverage_is_not_validation(self):
        depth=self.depth.copy();depth[self.render.part==0]=0
        result,mask,info=filtered(depth,self.render,self.report)
        self.assertFalse(info['enabled']);self.assertFalse(mask.any())
        np.testing.assert_array_equal(result,depth)

    def test_bad_reports_and_identity_changes_fail_closed(self):
        variants=[None,{},[],dict(self.report,status='rejected'),dict(self.report,policy='old'),
                  dict(self.report,model_id='new'),dict(self.report,geometry_id='new'),dict(self.report,camera_id='new')]
        for change in ('sha256','measured','role','metrics','camera_id'):
            report=copy.deepcopy(self.report);report['captures'][0][change]=[];variants.append(report)
        report=copy.deepcopy(self.report);report['captures'][1]['sha256']=report['captures'][0]['sha256'];variants.append(report)
        report=copy.deepcopy(self.report);report['captures'][1]['measured']=report['captures'][0]['measured'];variants.append(report)
        report=copy.deepcopy(self.report)
        for capture in report['captures']:capture['role']='calibration'
        variants.append(report)
        for report in variants:
            with self.subTest(report=report):
                result,mask,info=filtered(self.depth,self.render,report)
                self.assertFalse(info['enabled']);self.assertFalse(mask.any())
                np.testing.assert_array_equal(result,self.depth)

    def test_mixed_voxel_keeps_environment_pixel(self):
        point=tuple(np.argwhere(sf.interior(self.render,'left_gripper'))[400])
        self.depth[point]=.61
        result,mask,info=filtered(self.depth,self.render,self.report)
        self.assertTrue(info['enabled']);self.assertFalse(mask[point])
        request=str(uuid.uuid4())
        after=grid(project(result,calibration(),np.eye(4),request),request)
        v,u=point;z=self.depth[point]
        xyz=np.array([(u-64)*z/180,(v-48)*z/180,z]);cell=tuple(np.floor((xyz-ORIGIN)/CELL).astype(int))
        self.assertTrue(after[cell])
        self.assertTrue(mask.any())

    def test_missing_corrupt_oversized_or_failed_report_preserves_pixels(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'report.json'
            for content in (None,'{',' '*262145,json.dumps(dict(status='rejected'))):
                if content is not None:path.write_text(content)
                result,mask,info=sf.filter_observation(self.depth,{},left_image(self.render),path)
                self.assertFalse(info['enabled']);self.assertFalse(mask.any())
                np.testing.assert_array_equal(result,self.depth)

    def test_exposure_binding_must_be_fresh_and_model_bound(self):
        class Model:
            id='model'
            def transforms(self,q):raise AssertionError('Invalid input reached FK')
        meta=dict(binding=dict(model_id='model',measured=[0.]*14,before=10.,after=10.05),seen=10.02,latest_seen=10.02)
        for change in ('model','gap','outside','stereo','joints'):
            m=copy.deepcopy(meta)
            if change=='model':m['binding']['model_id']='other'
            if change=='gap':m['binding']['after']=10.2
            if change=='outside':m['seen']=9.
            if change=='stereo':m['latest_seen']=10.1
            if change=='joints':m['binding']['measured']=[0.]*13
            with self.subTest(change=change),self.assertRaises(ValueError):sf.render_capture(Model(),(),m)

    def test_invalid_geometry_rejected(self):
        with self.assertRaises(ValueError):sf.Mesh('part','root',[[[np.nan,0,0]]*3])
        with self.assertRaises(ValueError):sf.rigid(np.zeros((4,4)))
        with self.assertRaises(ValueError):sf.intrinsics(dict(calibration(),rectified=False))
        with self.assertRaises(ValueError):fixture(np.zeros((2,2)))

    def test_archive_retains_original_depth_and_pixel_mask(self):
        with tempfile.TemporaryDirectory() as directory:
            images=np.zeros((2,96,128,4),np.uint8)
            result,mask,info=filtered(self.depth,self.render,self.report)
            request=str(uuid.uuid4())
            with patch.object(pose_depth,'stereo_depth',return_value=self.depth),patch.object(sf,'filter_observation',return_value=(result,mask,info)):
                scene=pose_depth.save_observation(Path(directory),images,dict(stereo_calibration=calibration()),dict(request=request),np.eye(4),obstacles=True)
            with np.load(Path(directory)/('pose-'+request+'.npz'),allow_pickle=False) as archive:
                np.testing.assert_array_equal(archive['depth_m'],self.depth)
                np.testing.assert_array_equal(archive['self_mask'],mask)
                self.assertTrue(json.loads(str(archive['metadata']))['self_filter']['enabled'])
            expected=project(result,calibration(),np.eye(4),request)
            self.assertEqual(expected['occupied'],scene['occupied'])


if __name__=='__main__':unittest.main()
