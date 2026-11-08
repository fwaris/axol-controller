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
            self.assertNotIn('table_ready_goal_height',effective)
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
        for modified in [dict(action,kind='task_policy'),dict(action,operator_direct=False),dict(action,minimum_tip_height=.58),dict(action,pose_depth_grid={}),dict(action,table_ready_goal_height=.58)]:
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
