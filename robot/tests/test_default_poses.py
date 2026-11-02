"""Independent numerical default-pose acceptance; no hardware interfaces."""
import copy
import json
import unittest
import numpy as np
from app_planner_fixture import plan
from arm_model import Model
from preparation_geometry import DEFAULT_POSE_POLICY,default_pose_target,Envelope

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
    def test_missing_policy_or_unconfirmed_location_has_no_fallback(self):
        for binding in ({'location':'away_from_table'}, {'default_pose_policy':DEFAULT_POSE_POLICY,'location':'unknown'}):
            with self.assertRaises(ValueError):plan(dict(start=[0.]*14,action=dict(kind='preparation_default_vr',model_id=self.model.id,default_pose_policy=DEFAULT_POSE_POLICY,preparation_binding=binding)),True)
    def test_table_context_is_checked_over_complete_path(self):
        request=dict(start=[0.]*14,action=dict(kind='preparation_default_table',model_id=self.model.id,default_pose_policy=DEFAULT_POSE_POLICY,preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='at_table'),workspace=dict(height=.7,near=.25,far=.6,left=.8,right=-.8)))
        with self.assertRaises(ValueError):plan(request,True)
