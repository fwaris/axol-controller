import copy
import unittest
import numpy as np
from arm_model import Model
from cartesian_preview import bind, audit, audit_rows, execution_mode, poses


class CartesianPreviewTests(unittest.TestCase):
    def test_continuity_negotiation_is_explicit_and_preserves_single_chunk(self):
        request=dict(cartesian_execution_version=1)
        self.assertEqual('single_chunk_v1',execution_mode(request))
        request.update(continuity_version=1,cartesian_continuity_version=1)
        self.assertEqual('continuous_v1',execution_mode(request))
        for key,value in [('continuity_version',None),('cartesian_continuity_version',None),
                          ('cartesian_execution_version',True),('cartesian_continuity_version',2)]:
            with self.assertRaises(ValueError): execution_mode(request | {key:value})
        with self.assertRaises(ValueError): execution_mode(dict(cartesian_execution_version=1,splice={}))

    def setUp(self):
        self.model = Model()
        state = [0., 0., 0., .2, 0., 0., 0., .4, 0., 0., 0., -.2, 0., 0., 0., .7]
        frames = self.model.transforms(np.r_[state[:7], state[8:15]])
        anchor = []
        for name, jaw in [('left', .4), ('right', .7)]:
            t = frames[name + '_gripper']
            anchor.extend([*t[:3, 3], *t[:3, 0], *t[:3, 1], jaw])
        relative = [0., 0., 0., 1., 0., 0., 0., 1., 0., .4,
                    0., 0., 0., 1., 0., 0., 0., 1., 0., .7]
        self.obs = dict(id='snapshot', seen=12., state=state)
        self.binding = dict(version=1, representation='axol_cartesian_tools_v1',
                            geometry_id=self.model.id, observation_id='snapshot', capture_time_s=12.,
                            contract_id='a'*64, anchor=anchor, actions=[relative]*32)
        self.result = dict(version=1, binding=self.binding, resolved_actions=[state]*32, execution='preview_only')

    def test_independent_fk_accepts_unchanged_target_and_distinct_jaws(self):
        bind(self.binding, self.obs, self.model)
        audit(self.result, self.binding, self.obs, self.model)

    def test_rejects_wrong_observation_anchor_and_nonfinite_values(self):
        for key, value in [('geometry_id', 'b'*64), ('observation_id', 'late'), ('capture_time_s', 13.)]:
            with self.assertRaises(ValueError): bind(self.binding | {key: value}, self.obs, self.model)
        changed = copy.deepcopy(self.binding)
        changed['anchor'][0] += .01
        with self.assertRaises(ValueError): bind(changed, self.obs, self.model)
        changed = copy.deepcopy(self.binding)
        changed['actions'][0][2] = float('nan')
        with self.assertRaises(ValueError): bind(changed, self.obs, self.model)

    def test_rejects_changed_jaws_and_outside_ik_bounds(self):
        for index, delta in [(7, .2), (0, .2)]:
            result = copy.deepcopy(self.result)
            result['resolved_actions'][0][index] += delta
            with self.assertRaises(ValueError): audit(result, self.binding, self.obs, self.model)
        with self.assertRaises(ValueError): audit(self.result | {'execution': 'move'}, self.binding, self.obs, self.model)

    def test_execution_is_explicit_and_final_retargeting_is_reaudited(self):
        executable = self.result | {'execution': 'single_chunk_v1'}
        audit(executable, self.binding, self.obs, self.model, 'single_chunk_v1')
        with self.assertRaises(ValueError): audit(self.result,self.binding,self.obs,self.model,'single_chunk_v1')
        with self.assertRaises(ValueError): audit(executable,self.binding,self.obs,self.model)
        audit_rows(executable['resolved_actions'][:3],self.binding,self.model)
        changed=copy.deepcopy(executable['resolved_actions'])
        changed[1][8]+=.1
        with self.assertRaises(ValueError): audit_rows(changed,self.binding,self.model)

    def test_partial_approach_holds_jaws_and_caps_cumulative_lift_from_raw_target(self):
        binding=copy.deepcopy(self.binding)
        frame=self.model.transforms(np.r_[self.obs['state'][:7],self.obs['state'][8:15]])['left_gripper']
        for row in binding['actions']:
            row[:3]=(frame[:3,:3].T @ np.array([0.,0.,-.3])).tolist()
            row[9]=0.
        held=[self.obs['state']]
        audit_rows(held,binding,self.model,.5) # 150 mm above the partial raw target.
        with self.assertRaises(ValueError): audit_rows(held,binding,self.model,.75) # 225 mm exceeds cap.
        with self.assertRaises(ValueError): audit_rows(held,binding,self.model,.3)
        closed=copy.deepcopy(held);closed[0][7]=0.
        with self.assertRaises(ValueError): audit_rows(closed,binding,self.model,.5)

    def test_moving_approach_uses_committed_jaws_and_pose_without_changing_observation_anchor(self):
        binding=copy.deepcopy(self.binding)
        committed=self.obs['state'].copy()
        committed[6]+=.12
        committed[7]=.2
        frame=self.model.transforms(np.r_[committed[:7],committed[8:15]])['left_gripper']
        anchor=poses(binding['anchor'])[0]
        desired=frame.copy();desired[2,3]-=.3
        relative=np.linalg.inv(anchor)@desired
        for row in binding['actions']:
            row[:9]=[*relative[:3,3],*relative[:3,0],*relative[:3,1]]
        audit_rows([committed],binding,self.model,.5,approach_origin=committed)
        with self.assertRaises(ValueError): audit_rows([committed],binding,self.model,.5)
        with self.assertRaises(ValueError): audit_rows([committed],binding,self.model,.75,approach_origin=committed)

    def test_resolved_prefix_holds_last_target_without_skipping_or_changing_jaws(self):
        binding=copy.deepcopy(self.binding)
        binding['actions']=[list(row) for row in binding['actions']]
        for row in binding['actions'][2:]:
            row[0]=100.
            row[9]=0.
        result=self.result | dict(binding=binding,resolved_steps=2)
        audit(result,binding,self.obs,self.model)
        with self.assertRaises(ValueError): audit(result | {'resolved_steps':32},binding,self.obs,self.model)
        changed=copy.deepcopy(result)
        changed['resolved_actions'][3][7]=0.
        with self.assertRaises(ValueError): audit(changed,binding,self.obs,self.model)
        for count in (0,33,True):
            with self.assertRaises(ValueError): audit(result | {'resolved_steps':count},binding,self.obs,self.model)


if __name__ == '__main__': unittest.main()
