"""Independent numerical default-pose acceptance; no hardware interfaces."""
import copy
import json
import unittest
import numpy as np
from app_planner_fixture import plan
from arm_model import Model
from preparation_geometry import DEFAULT_POSE_POLICY,SDK_0237_MODEL_ID,default_pose_target,Envelope,asset

class DefaultPoseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=Model();cls.results=[]
        for start,profile in [(np.zeros(14),'preparation_default_vr'),(default_pose_target('preparation_default_vr'),'preparation_default_table'),(default_pose_target('preparation_default_table'),'preparation_default_vr')]:
            request=dict(start=start.tolist(),action=dict(kind=profile,model_id=cls.model.id,default_pose_policy=DEFAULT_POSE_POLICY,preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='away_from_table')))
            cls.results.append((start,profile,plan(request,True)))
    def test_targets_order_values_and_unchanged_grippers(self):
        for start,profile,result in self.results:
            np.testing.assert_allclose(result['target'],default_pose_target(profile),atol=1e-12,rtol=0)
            self.assertEqual(14,len(result['path'][0]));self.assertNotIn('path16',result);self.assertNotIn('native_reset',result)
            self.assertLessEqual(result['duration'],600.)
            bounds=Envelope(self.model)
            self.assertLessEqual(result['preparation_preview']['bounds']['forward'],max(bounds.bounds(start)[3],bounds.bounds(np.array(result['target']))[3])+.0200001)
            if profile.endswith('_vr'):self.assertEqual(6.,result['rest_contact_threshold'])
    def test_preview_retains_motion_stage_times_and_validation_timings(self):
        for _,profile,result in self.results:
            with self.subTest(profile=profile):
                self.assertAlmostEqual(result['duration'], result['preparation_preview']['stages'][-1], delta=1e-8)
                timings = result['_planner_timings']['validation_stages']
                self.assertGreaterEqual(timings['action_and_trajectory_checks_seconds'], 0.)
                self.assertGreaterEqual(timings['sdk_collision_seconds'], 0.)

    def test_table_target_raises_gripper_geometry_for_each_model(self):
        state = asset('training_ready_pose.json')['native_state']
        recorded = np.asarray(state[:7] + state[8:15])
        before = self.model.transforms(recorded)
        for model_id, rise in ((self.model.id, .0254), (SDK_0237_MODEL_ID, .1016)):
            with self.subTest(model_id=model_id):
                raised = default_pose_target('preparation_default_table', model_id)
                after = self.model.transforms(raised)
                for side in ('right',):
                    link = f'{side}_gripper'
                    np.testing.assert_allclose(after[link][:3, 3] - before[link][:3, 3],
                                               [0., 0., rise], atol=1e-6, rtol=0)
                    np.testing.assert_allclose(after[link][:3, :3], before[link][:3, :3], atol=1e-5, rtol=0)

    def test_sdk_0237_uses_its_own_bound_elbow_calibration(self):
        profile = 'preparation_default_table'
        legacy = default_pose_target(profile, self.model.id)
        raised = default_pose_target(profile, SDK_0237_MODEL_ID)
        self.assertGreater(np.linalg.norm(raised[7:] - legacy[7:]), .1)
        self.assertEqual(SDK_0237_MODEL_ID, asset('preparation_geometry.json', SDK_0237_MODEL_ID)['model_id'])
        with self.assertRaisesRegex(ValueError, 'different arm model'):
            default_pose_target(profile, 'unknown-model')

    def test_splayed_preset_preserves_wrist_targets_and_raises_both_elbows(self):
        from tip_height import elbow_lows
        standard = 'preparation_default_table'
        splayed = 'preparation_default_table_splayed'
        for model_id in (self.model.id, SDK_0237_MODEL_ID):
            with self.subTest(model_id=model_id):
                start = default_pose_target(standard, model_id)
                goal = default_pose_target(splayed, model_id)
                before = self.model.transforms(start)
                after = self.model.transforms(goal)
                for side, sign in (('left', 1), ('right', -1)):
                    for link in (f'{side}_w2', f'{side}_gripper'):
                        np.testing.assert_allclose(after[link][:3, 3], before[link][:3, 3], atol=3e-6, rtol=0)
                        np.testing.assert_allclose(after[link][:3, :3], before[link][:3, :3], atol=2e-5, rtol=0)
                    outward = sign * (after[f'{side}_e2'][1, 3] - before[f'{side}_e2'][1, 3])
                    self.assertGreater(outward, .055)
                before_lows = dict(elbow_lows(self.model, before))
                after_lows = dict(elbow_lows(self.model, after))
                self.assertTrue(all(after_lows[name] > value for name, value in before_lows.items()))
        request = dict(start=default_pose_target(standard).tolist(), action=dict(
            kind=splayed, model_id=self.model.id, default_pose_policy=DEFAULT_POSE_POLICY,
            preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY, location='away_from_table')))
        result = plan(request, True)
        np.testing.assert_allclose(result['path'][-1], default_pose_target(splayed), atol=1e-12, rtol=0)
        self.assertEqual(splayed, result['preparation_profile'])
        self.assertNotIn('path16', result)

    def test_missing_policy_or_unconfirmed_location_has_no_fallback(self):
        for binding in ({'location':'away_from_table'}, {'default_pose_policy':DEFAULT_POSE_POLICY,'location':'unknown'}):
            with self.assertRaises(ValueError):plan(dict(start=[0.]*14,action=dict(kind='preparation_default_vr',model_id=self.model.id,default_pose_policy=DEFAULT_POSE_POLICY,preparation_binding=binding)),True)
    def test_table_depth_is_checked_by_both_planners(self):
        import base64, uuid
        from pose_obstacles import grid, check_path, ORIGIN, CELL, SHAPE
        start,profile,_=self.results[1]
        req=str(uuid.uuid4())
        cells=np.zeros(SHAPE,dtype=bool)
        cells[:4,0,0]=True
        def scene():
            return dict(version=1,request=req,occupied=base64.b64encode(np.packbits(cells,bitorder='little')).decode())
        def request():
            return dict(start=start.tolist(),action=dict(kind=profile,request_id=req,model_id=self.model.id,
                default_pose_policy=DEFAULT_POSE_POLICY,preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,
                location='away_from_table'),pose_depth_grid=scene()))
        accepted=plan(request(),True)
        self.assertEqual(req,accepted['depth_request'])
        np.testing.assert_allclose(accepted['target'],default_pose_target(profile),atol=1e-12,rtol=0)
        # A mid-sweep obstruction can be avoided without changing either endpoint.
        # A cell on the physical left-finger sweep, not empty legacy box volume.
        obstacle = (9, 24, 16)
        cells[obstacle]=True
        goal=default_pose_target(profile)
        with self.assertRaisesRegex(ValueError,'Depth return within clearance'):
            check_path(self.model,Envelope(self.model),np.linspace(start,goal,12001),scene(),req)
        detour=plan(request(),True)
        self.assertGreater(len(detour['preparation_preview']['stages']),1)
        np.testing.assert_allclose(detour['path'][-1],goal,rtol=0,atol=1e-12)
        check_path(self.model,Envelope(self.model),detour['path'],scene(),req)
        from pose_obstacles import review_cells
        marked=review_cells(self.model,start,np.linspace(start,goal,12001),scene(),req)
        self.assertEqual([np.ravel_multi_index(obstacle,SHAPE)],marked)
        cells[obstacle]=False
        cell=tuple(np.floor((self.model.tips(start)[0]-ORIGIN)/CELL).astype(int))
        cells[cell]=True
        self.assertTrue(grid(scene(),req)[cell])
        with self.assertRaisesRegex(ValueError,'Depth return within clearance'):
            check_path(self.model,Envelope(self.model),[start],scene(),req)
        with self.assertRaisesRegex(ValueError,'Depth return within clearance'):
            plan(request(),True)

    def test_table_context_is_checked_over_complete_path(self):
        request=dict(start=[0.]*14,action=dict(kind='preparation_default_table',model_id=self.model.id,default_pose_policy=DEFAULT_POSE_POLICY,preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='at_table'),workspace=dict(height=.7,near=.25,far=.6,left=.8,right=-.8)))
        with self.assertRaises(ValueError):plan(request,True)

    def test_table_variants_mirror_right_arm_and_gripper_direction_independently(self):
        from pathlib import Path
        history=json.loads((Path(__file__).resolve().parents[2]/'tests/Axol.Motion.Tests/table-ready-asymmetric-starts.json').read_text(encoding='utf-8'))
        S=np.diag([1.,-1.,1.]); local=np.diag([-1.,1.,1.])
        for mid in (self.model.id,SDK_0237_MODEL_ID):
            data=asset('training_ready_pose.json',mid)
            for name,key in [('table','table_ready_joints'),('splayed','table_ready_splayed_joints')]:
                np.testing.assert_array_equal(data[key][7:],history[mid][name][7:])
            for q in [data['table_ready_joints'],data['table_ready_splayed_joints']]+data['table_ready_splayed_levels']:
                q=np.array(q);self.model.validate(q)
                np.testing.assert_array_equal(q[:7],-q[7:])
                frames=self.model.transforms(q);l,r=frames['left_gripper'],frames['right_gripper']
                np.testing.assert_allclose(l[:3,3],S@r[:3,3],atol=1e-6,rtol=0)
                np.testing.assert_allclose(l[:3,:3],S@r[:3,:3]@local,atol=1e-5,rtol=0)
                a,b=self.model.tips(q)
                np.testing.assert_allclose(a,S@b,atol=1e-6,rtol=0)
