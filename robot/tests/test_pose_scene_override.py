"""Scene-only Set pose exception; independent acceptance still checks the robot."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import unittest
import numpy as np
from pose_scene_override import POLICY, source, validate_action, validate_plan
from tip_height import VERSION, MARGIN, GEOMETRY_ID

class PoseSceneOverrideTests(unittest.TestCase):
    def test_source_is_scoped_preserves_identity_and_uses_stored_destinations(self):
        for destination in ('vr_ready','table_ready','table_ready_splayed'):
            message=dict(kind='task_operator_pose',destination=destination,pose_scene_override_policy=POLICY,
                minimum_tip_height=.58,tip_height_version=VERSION,gripper_surface_margin=MARGIN,
                gripper_surface_geometry=GEOMETRY_ID,table_mode='measured',workspace={'old':'frame'},
                pose_depth_version=1,pose_depth_observation=True,pose_retraction_policy='old',table_ready_goal_height=1.5,operator_token='identity')
            effective=source(message)
            self.assertIsNone(effective['minimum_tip_height'])
            self.assertIsNone(effective['workspace'])
            self.assertFalse(effective['pose_depth_observation'])
            self.assertEqual('model_led',effective['table_mode'])
            if destination in ('table_ready','table_ready_splayed'):self.assertEqual(.58,effective['table_ready_goal_height'])
            else:self.assertNotIn('table_ready_goal_height',effective)
            self.assertEqual('identity',effective['operator_token'])
            self.assertEqual(.58,message['minimum_tip_height'])
        for kind,destination,policy in [('task_start','table_ready',POLICY),('task_operator_pose','fold',POLICY),('task_operator_pose','table_ready','old')]:
            with self.assertRaises(ValueError):source(dict(kind=kind,destination=destination,pose_scene_override_policy=policy))
        ordinary=dict(kind='task_start',minimum_tip_height=.58)
        self.assertIs(ordinary,source(ordinary))

    def test_independent_acceptance_rejects_mismatched_or_weakened_bindings(self):
        action=dict(kind='preparation_default_table',operator_direct=True,pose_scene_override_policy=POLICY)
        plan=dict(pose_scene_override_policy=POLICY,preparation_preview=dict(pose_scene_override_policy=POLICY),rest_contact_threshold=6.)
        validate_plan(action,plan,dict(default_contact_threshold=6.))
        for modified in [dict(plan,pose_scene_override_policy=None),dict(plan,preparation_preview={}),dict(plan,rest_contact_threshold=None),None]:
            with self.assertRaises(ValueError):validate_plan(action,modified,dict(default_contact_threshold=6.))
        for modified in [dict(action,kind='task_policy'),dict(action,operator_direct=False),dict(action,minimum_tip_height=.58),dict(action,pose_depth_grid={}),dict(action,kind='preparation_default_vr',table_ready_goal_height=.58)]:
            with self.assertRaises(ValueError):validate_action(modified)
        with self.assertRaises(ValueError):validate_plan({},plan,dict(default_contact_threshold=6.))

    def test_independent_full_path_acceptance_keeps_pose_targets_and_grippers(self):
        from app_planner_fixture import plan
        from preparation_geometry import DEFAULT_POSE_POLICY, default_pose_target
        from arm_model import Model
        model=Model()
        for destination,start in [('vr',default_pose_target('preparation_default_table')),('table',default_pose_target('preparation_default_vr')),('table_splayed',default_pose_target('preparation_default_table'))]:
            profile='preparation_default_'+destination
            action=dict(kind=profile,model_id=model.id,operator_direct=True,pose_scene_override_policy=POLICY,
                default_pose_policy=DEFAULT_POSE_POLICY,preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='unmodeled_scene'))
            result=plan(dict(start=start.tolist(),action=action),True)
            np.testing.assert_allclose(result['target'],default_pose_target(profile),atol=1e-12,rtol=0)
            self.assertEqual(6.,result['rest_contact_threshold'])
            self.assertEqual(POLICY,result['pose_scene_override_policy'])
            self.assertNotIn('path16',result)
            self.assertIsNone(result.get('minimum_tip_height'))


    def test_workstation_table_goal_clears_reported_right_e1_at_task_start(self):
        import tempfile
        from test_raised_ready import sdk_fixture, plan_sdk
        from preparation_geometry import DEFAULT_POSE_POLICY
        from tip_height import arm_surface_lows
        measured = [-.5509054661,-.8533661962,-.7077639103,2.586739302,-.1421165466,.8522871733,-.1204754114,
                    .542468667,.8380267024,.7073132992,-2.591341257,.1408989429,-.8572463393,.1113200188]
        with tempfile.TemporaryDirectory() as folder:
            model, bundle = sdk_fixture(folder)
            def lowest(q):
                return min(arm_surface_lows(model, model.transforms(np.asarray(q))), key=lambda item: item[1])
            self.assertAlmostEqual(.577077, lowest(measured)[1], places=5)
            for profile in ("preparation_default_table", "preparation_default_table_splayed"):
                action = dict(kind=profile, model_id=model.id, operator_direct=True,
                              table_ready_goal_height=.570, pose_scene_override_policy=POLICY,
                              default_pose_policy=DEFAULT_POSE_POLICY,
                              preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location="unmodeled_scene"))
                plan = plan_sdk(model,bundle,dict(start=measured,action=action))
                self.assertEqual(.570, plan["table_ready_goal_height"])
                self.assertGreaterEqual(lowest(plan["target"])[1], .595)

    def test_high_splayed_start_and_successive_predictions_pass_independent_validation(self):
        import json, tempfile
        from test_raised_ready import sdk_fixture, plan_sdk
        from preparation_geometry import scene_default_pose_target, DEFAULT_POSE_POLICY
        from tip_height import check_path, lows
        request=json.loads((Path(__file__).resolve().parents[2]/'tests/Axol.Motion.Tests/splayed-task-entry-request.json').read_text())
        with tempfile.TemporaryDirectory() as folder:
            model,bundle=sdk_fixture(folder)
            action=dict(model_id=model.id,kind='preparation_default_table_splayed',operator_direct=True,table_ready_goal_height=.570,
                pose_scene_override_policy=POLICY,default_pose_policy=DEFAULT_POSE_POLICY,
                preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='unmodeled_scene'))
            high=scene_default_pose_target(action['kind'],model,action)
            self.assertGreaterEqual(min(z for _,z in lows(model,model.transforms(high))),.595)
            with self.assertRaises(ValueError):check_path(model,[request['start']],.570)
            pose=plan_sdk(model,bundle,dict(start=request['start'],action=action))
            np.testing.assert_allclose(pose['target'],high,atol=1e-10,rtol=0)
            self.assertNotIn('path16',pose)
            q=high
            for _ in range(3):
                request['start']=q.tolist()
                request['action']['state']=q[:7].tolist()+[1.]+q[7:].tolist()+[1.]
                result=plan_sdk(model,bundle,request)
                check_path(model,np.asarray(result['path']),.570)
                self.assertGreater(np.max(np.abs(np.asarray(result['target'])-q)),.001)
                q=np.asarray(result['target'])
            for marker in (None,'set_pose_scene_override_v1'):
                with self.assertRaises(ValueError):scene_default_pose_target(action['kind'],model,dict(action,pose_scene_override_policy=marker))

    def test_override_from_clear_reported_pose_includes_contact_guard(self):
        import tempfile
        from test_raised_ready import sdk_fixture, plan_sdk
        from preparation_geometry import DEFAULT_POSE_POLICY
        measured = [-.5290465355, -.9285302758, -.7089142799, 2.570249319,
                    -.1118206978, .8564833999, -.1376419067, .4857121706,
                    .8456963897, .7126822472, -2.581753969, .1642918587,
                    -.8271098137, .1921929121]
        with tempfile.TemporaryDirectory() as folder:
            model, bundle = sdk_fixture(folder)
            action = dict(kind='preparation_default_table_splayed', model_id=model.id,
                          operator_direct=True, table_ready_goal_height=.570,
                          pose_scene_override_policy=POLICY,
                          default_pose_policy=DEFAULT_POSE_POLICY,
                          preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,
                                                   location='unmodeled_scene'))
            route = plan_sdk(model, bundle, dict(start=measured, action=action))
            self.assertEqual(.570, route['preferred_scene_height'])
            self.assertEqual(6., route['rest_contact_threshold'])
            self.assertEqual(POLICY, route['pose_scene_override_policy'])
    def test_override_prefers_height_clear_lift_first_route_from_reported_hold(self):
        import tempfile
        from test_raised_ready import sdk_fixture, plan_sdk
        from preparation_geometry import DEFAULT_POSE_POLICY, scene_default_pose_target
        from tip_height import check_path
        from surface_recovery import _validate_path
        from pose_retraction import POLICY as RETRACTION, ENTRY_MARGIN
        start=[-.4542659521,-1.083460093,-.7165840864,2.470541954,-.01211357117,.8438947201,-.2852729559,
               -.4856673479,.8886472583,1.638809919,-2.454818964,.7322402,-1.32150209,1.047842622]
        with tempfile.TemporaryDirectory() as folder:
            model,bundle=sdk_fixture(folder)
            action=dict(kind='preparation_default_table_splayed',model_id=model.id,operator_direct=True,
                table_ready_goal_height=.570,pose_scene_override_policy=POLICY,default_pose_policy=DEFAULT_POSE_POLICY,
                preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='unmodeled_scene'))
            route=plan_sdk(model,bundle,dict(start=start,action=action))
            self.assertEqual(.570,route['preferred_scene_height'])
            rows=np.asarray(route['path'])
            count=round(route['preparation_preview']['stages'][0]*120)+1
            source=dict(minimum_tip_height=.570,tip_height_version=VERSION,gripper_surface_margin=MARGIN,
                        gripper_surface_geometry=GEOMETRY_ID,surface_recovery_policy=RETRACTION)
            _validate_path(model,rows[:count],source,RETRACTION,ENTRY_MARGIN,.030)
            check_path(model,rows[count-1:],.570)
            np.testing.assert_allclose(rows[-1],scene_default_pose_target(action['kind'],model,action),atol=1e-10,rtol=0)
            self.assertNotIn('pose_retraction',route)
            self.assertNotIn('minimum_tip_height',route)
            self.assertEqual(POLICY,route['pose_scene_override_policy'])


    def test_route_override_omits_only_inferred_entry_limits(self):
        from pose_scene_override import route_constraints
        limits=dict(forward=.3,side=.98,rear=.88,floor=-.05)
        bottoms=dict(left_gripper=-.009466,right_gripper=-.00824)
        unchanged,reference=route_constraints({},limits,bottoms)
        self.assertIs(limits,unchanged)
        self.assertIs(bottoms,reference)
        action=dict(kind='preparation_default_table_splayed',operator_direct=True,pose_scene_override_policy=POLICY)
        expanded,reference=route_constraints(action,limits,bottoms)
        self.assertTrue(np.isinf(expanded['forward']))
        self.assertIsNone(reference)
        self.assertEqual({k:v for k,v in limits.items() if k!='forward'}, {k:v for k,v in expanded.items() if k!='forward'})
        self.assertEqual(.3,limits['forward'])
        with self.assertRaises(ValueError):route_constraints(dict(action,pose_scene_override_policy='set_pose_scene_override_v2'),limits,bottoms)

    def test_recorded_vr_to_splayed_table_ready_passes_independent_acceptance(self):
        import tempfile,math
        from test_raised_ready import sdk_fixture,plan_sdk
        from preparation_geometry import DEFAULT_POSE_POLICY,scene_default_pose_target
        start=[-.1643477678,-.1101631224,-.0002253055573,.3011405468,-.00214266777,-.0006921291351,-.1593859196,
               .1459403038,.08331882954,-.002820253372,-.3164801598,.0006310939789,-.002359628677,.1548082829]
        for start in (start, [-0.7487860918, -0.2512873411, -0.06235051155, 2.025310516, -0.003676652908, 0.001215219498, -0.1616748571, 0.7591403127, 0.2428505421, 0.06352329254, -2.01457262, 0.001014471054, -0.0008337497711, 0.1574785709]):
            with tempfile.TemporaryDirectory() as folder:
                model,bundle=sdk_fixture(folder)
                action=dict(kind='preparation_default_table_splayed',model_id=model.id,operator_direct=True,
                    table_ready_goal_height=.570,pose_scene_override_policy=POLICY,default_pose_policy=DEFAULT_POSE_POLICY,
                    preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='unmodeled_scene'))
                result=plan_sdk(model,bundle,dict(start=start,action=action))
                np.testing.assert_allclose(result['target'],scene_default_pose_target(action['kind'],model,action),atol=1e-10,rtol=0.)
                self.assertEqual(6.,result['rest_contact_threshold'])
                self.assertEqual({},result['preparation_preview']['minimum_gripper_heights'])
                self.assertTrue(all(math.isfinite(v) for v in result['preparation_preview']['limits'].values()))
                self.assertNotIn('path16',result)
