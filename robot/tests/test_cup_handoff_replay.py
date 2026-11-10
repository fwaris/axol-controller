"""Numeric cup captures replayed offline; no camera or motor-driver access."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from test_raised_ready import sdk_fixture, plan_sdk
from task_trajectory import sample
from native_actions import ARM_SLOTS
from continuous_trajectory import accept
from tip_height import RETARGET_POLICY, verify_repair, check_path
from preparation_kinematics import transforms

ROOT=Path(__file__).resolve().parents[2]

class CupHandoffReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder=tempfile.TemporaryDirectory()
        cls.model,cls.bundle=sdk_fixture(cls.folder.name)
        cls.captures=json.loads((ROOT/'tests/Axol.Motion.Tests/cup-handoff-predictions.json').read_text())
        cls.template=json.loads((ROOT/'tests/Axol.Motion.Tests/retarget-task-request.json').read_text())

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def test_cartesian_fk_replay_keeps_clearance_and_c2_boundaries_for_all_eight_captures(self):
        # Numeric conversion exercises the new contract, not model/image quality.
        parent=None
        def frames(row):
            value=self.model.transforms(np.asarray(row)[ARM_SLOTS])
            return [value[name+'_gripper'] for name in ('left','right')]
        def encode(poses,row):
            return [float(x) for t,j in zip(poses,(row[7],row[15])) for x in [*t[:3,3],*t[:3,0],*t[:3,1],j]]
        for index,capture in enumerate(self.captures):
            request=copy.deepcopy(self.template);action=request['action']
            state=capture['state']
            if parent is not None:
                at=min(2.,parent['duration']-3.)
                state,_,_=sample(parent,at)
                q,v,a=sample(parent,at+1.)
                action['splice']=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=124.,
                    parent_plan_id='00000000-0000-0000-0000-000000000041',handoff_delay=1.,elapsed=1.)
            else:action.pop('splice',None)
            state=[float(x) for x in state]
            anchor=frames(state)
            rows=[encode([np.linalg.inv(a)@b for a,b in zip(anchor,frames(row))],row) for row in capture['actions']]
            binding=dict(version=1,representation='axol_cartesian_tools_v1',contract_id='a'*64,
                geometry_id=self.model.id,observation_id=action['observation_id'],capture_time_s=123.,
                anchor=encode(anchor,state),actions=rows)
            action.update(state=state,actions=rows,cartesian=binding,cartesian_execution_version=1,cartesian_continuity_version=1)
            request['start']=np.asarray(state)[ARM_SLOTS].tolist()
            result=plan_sdk(self.model,self.bundle,request)
            with self.subTest(capture=index):
                check_path(self.model,result['path'],.575)
                self.assertEqual('continuous_v1',result['cartesian_ik']['execution'])
                self.assertEqual(0.,result['task_trajectory']['smoothing_weight'])
                for key in ('velocity16','acceleration16'):
                    np.testing.assert_allclose(result[key][-1],0.,atol=1e-10)
                if parent is not None:
                    for key,expected in zip(('path16','velocity16','acceleration16'),(q,v,a)):
                        np.testing.assert_allclose(result[key][0],expected,atol=1e-10,rtol=0.)
            parent=result

    def test_eight_recorded_predictions_advance_without_rewinding_the_approach(self):
        parent=None;accepted=[];moving_boundaries=0
        for index,capture in enumerate(self.captures):
            request=copy.deepcopy(self.template);action=request['action']
            action.update(state=capture['state'],actions=capture['actions'])
            action.pop('splice',None)
            if parent is not None:
                state,_,_=sample(parent,min(2.,parent['duration']-3.))
                at=parent['duration']-2.;q,v,a=sample(parent,at)
                action['state']=state.tolist()
                action['splice']=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=100.+10*index,
                    parent_plan_id='00000000-0000-0000-0000-000000000041',handoff_delay=1.,elapsed=at-min(2.,parent['duration']-3.))
                moving_boundaries+=int(np.abs(v).max()>1e-6)
            request['start']=np.asarray(action['state'])[ARM_SLOTS].tolist()
            result=plan_sdk(self.model,self.bundle,request)
            with self.subTest(capture=index):
                check_path(self.model,result['path'],.575)
                self.assertIsNotNone(result['surface_repair']['approach_scale'])
                progress=result['approach_progress']
                self.assertFalse(progress['limited_progress'])
                self.assertGreater(min(progress['horizontal_advance_m']),.0001)
                np.testing.assert_allclose(np.asarray(result['path16'])[:,[7,15]],np.broadcast_to(result['path16'][0][7::8],(len(result['path16']),2)),atol=1e-9)
                for key in ('velocity16','acceleration16'):
                    np.testing.assert_allclose(result[key][-1],0.,atol=1e-10)
                if parent is not None:
                    self.assertEqual('handoff_approach',result['task_trajectory']['reference_origin'])
                    self.assertEqual(0.,result['task_trajectory']['offset_seconds'])
                    for key,expected in zip(('path16','velocity16','acceleration16'),(q,v,a)):
                        np.testing.assert_allclose(result[key][0],expected,atol=1e-10,rtol=0.)
            accepted.append((request,result));parent=result
        self.assertGreater(moving_boundaries,0)
        frames=transforms(self.model,np.asarray([accepted[0][1]['path'][0],parent['path'][-1]]))
        self.assertGreater(frames['left_gripper'][1,0,3]-frames['left_gripper'][0,0,3],.025)
        request,result=accepted[1];action=request['action']
        predictions=np.asarray(action['actions']);predictions[:,[7,15]]=np.clip(predictions[:,[7,15]],0,1)
        repaired=verify_repair(self.model,predictions,result,.57,action=action)
        for field,value in (('reference_origin','observation'),('reference_origin',None),('offset_seconds',action['splice']['elapsed']),('parent_plan_id','00000000-0000-0000-0000-000000000099')):
            forged=copy.deepcopy(result);forged['task_trajectory'][field]=value
            with self.subTest(field=field),self.assertRaises(ValueError):
                accept(self.model,np.asarray(action['state']),repaired,action,forged)
        for elapsed in (-1.,30.,float('nan'),True):
            forged_action=copy.deepcopy(action);forged_action['splice']['elapsed']=elapsed
            with self.subTest(elapsed=elapsed),self.assertRaisesRegex(ValueError,'observation-to-handoff'):
                accept(self.model,np.asarray(action['state']),repaired,forged_action,result)
        legacy=copy.deepcopy(action);legacy['surface_retarget_policy']='cartesian_table_retarget_v5'
        with self.assertRaisesRegex(ValueError,'Matching explicit'):
            verify_repair(self.model,predictions,result,.57,action=legacy)
