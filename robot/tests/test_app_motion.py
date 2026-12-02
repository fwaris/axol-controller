"""App planner transport and independent acceptance; no motor interfaces."""
import base64
import copy
import gzip
import io
import json
import os
from pathlib import Path
import socket
import struct
import sys
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import app_motion_bridge as bridge
from app_planner_fixture import plan
from arm_model import Model
from session import authorize_stdin


class AppMotionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=Model()

    def proposal(self):
        request=dict(start=[0.]*14,action=dict(kind='joint',side='left',joint='wrist_3',delta_rad=.005))
        result=plan(request,simulate=True)
        text=json.dumps(request,separators=(',',':'))
        result.update(planner='fsharp',collision_profile='fixture-profile')
        result['digest']=bridge.digest(text,'fixture-profile',result)
        return request,text,result

    def accept(self,request,text,result):
        return bridge.accept_plan(self.model,None,request,text,'fixture-profile',result,{})

    def test_compressed_protocol_round_trip_and_finite_numbers(self):
        left,right=socket.socketpair()
        with left,right:
            bridge.send_frame(left,dict(version=1,values=[-1.25,0.,2.5]))
            self.assertEqual(bridge.receive_frame(right),dict(version=1,values=[-1.25,0.,2.5]))
        left,right=socket.socketpair()
        with left,right:
            payload=gzip.compress(b'{"value":NaN}')
            left.sendall(struct.pack('>I',len(payload))+payload)
            with self.assertRaisesRegex(ValueError,'Non-finite'):bridge.receive_frame(right)

    def test_packed_path_preserves_float_bits_and_rejects_invalid_dimensions(self):
        path = np.tile(np.array([-0., 0., -1.234, np.nextafter(0., 1.)]), (14, 1))
        encoded = path.view("<u8")
        for _ in range(3):
            encoded = np.diff(encoded, axis=1, prepend=np.zeros((14, 1), dtype="<u8"))
        planes = encoded.view(np.uint8).reshape(14, 4, 8).transpose(0, 2, 1)
        packed = dict(encoding=bridge.PATH_ENCODING, rows=4, data=base64.b64encode(planes.tobytes()).decode())
        plan = dict(packed_path=packed)
        bridge.unpack_table_path(plan)
        np.testing.assert_array_equal(np.asarray(plan["path"]).view("<u8"), path.T.view("<u8"))
        for fields in [dict(rows=3), dict(rows=72002), dict(data=""), dict(encoding="unknown")]:
            with self.assertRaises(ValueError):
                bridge.unpack_table_path(dict(packed_path={**packed, **fields}))

    def test_compressed_and_decoded_resource_limits(self):
        left,right=socket.socketpair()
        with left,right:
            left.sendall(struct.pack('>I',bridge.MAX_COMPRESSED+1))
            with self.assertRaisesRegex(ValueError,'size bound'):bridge.receive_frame(right)
        left,right=socket.socketpair()
        with left,right,patch.object(bridge,'MAX_DECODED',64):
            payload=gzip.compress(b' '*1000)
            left.sendall(struct.pack('>I',len(payload))+payload)
            with self.assertRaisesRegex(ValueError,'decoded size'):bridge.receive_frame(right)

    def test_signed_zero_has_stable_dataset_digest(self):
        a=dict(path=[[0.,-0.],[1.,2.]])
        b=dict(path=[[-0.,0.],[1.,2.]])
        self.assertEqual(bridge.digest('request','profile',a),bridge.digest('request','profile',b))
        self.assertNotEqual(bridge.digest('other','profile',a),bridge.digest('request','profile',a))

    def test_independent_joint_acceptance_and_stale_request_rejection(self):
        request,text,result=self.proposal()
        self.assertIs(self.accept(request,text,result),result)
        with self.assertRaisesRegex(ValueError,'integrity'):self.accept(request,text+' ',result)
        changed=copy.deepcopy(result)
        changed['path'][len(changed['path'])//2][0]+=1e-7
        changed['digest']=bridge.digest(text,'fixture-profile',changed)
        with self.assertRaisesRegex(ValueError,'another joint'):self.accept(request,text,changed)

    def test_changed_collision_profile_and_model_are_rejected(self):
        request,text,result=self.proposal()
        changed=dict(result,collision_profile='old-profile')
        with self.assertRaisesRegex(ValueError,'profile'):self.accept(request,text,changed)
        changed=dict(result,model_id='old-model')
        with self.assertRaisesRegex(ValueError,'identity'):self.accept(request,text,changed)

    def test_configured_transport_failure_never_falls_back_to_robot_planning(self):
        import app_motion_model
        request=dict(start=[0.]*14,action=dict(kind='hold'))
        with patch.dict(os.environ,AXOL_APP_PLANNER_PORT='12345',AXOL_APP_PLANNER_TOKEN='a'*64), \
             patch.object(app_motion_model,'collision_context',return_value=(self.model,None,None,None)), \
             patch.object(app_motion_model,'model_bundle',return_value=dict(profile_id='profile')), \
             patch.object(bridge.socket,'create_connection',side_effect=ConnectionRefusedError('fixture unavailable')):
            with self.assertRaisesRegex(ConnectionRefusedError,'fixture unavailable'):plan(request,simulate=True)

    def test_absent_optional_task_clock_retains_executor_contract(self):
        import test_tasks
        result=plan(test_tasks.request(True),True)
        self.assertIn('start_at',result)
        self.assertIsNone(result['start_at'])

    def test_model_led_environment_metadata_cannot_be_substituted(self):
        import test_tasks
        request=test_tasks.request();request['action'].update(table_mode='model_led',supervised=True,workspace=None)
        result=plan(request,True);text=json.dumps(request,separators=(',',':'))
        result['collision_profile']='fixture-profile';result['digest']=bridge.digest(text,'fixture-profile',result)
        self.assertIs(result,self.accept(request,text,result))
        for changes in [dict(table_mode='measured'),dict(workspace=test_tasks.TABLE)]:
            changed=dict(result,**changes)
            with self.subTest(changes=changes),self.assertRaisesRegex(ValueError,'environment binding'):
                self.accept(request,text,changed)

    def test_planning_configuration_is_authenticated_stdin_only(self):
        config=dict(port=12345,token='a'*64)
        stream=io.StringIO('AXOL_APP_PLANNER '+json.dumps(config)+'\nAXOL_START\n')
        output=io.StringIO();received={}
        self.assertTrue(authorize_stdin(stream,output,received))
        self.assertEqual(received,config)
        self.assertNotIn(config['token'],output.getvalue())
        self.assertEqual(output.getvalue(),'SESSION_AUTHENTICATED\n')
        for invalid in (dict(port=True,token='a'*64),dict(port=0,token='a'*64),dict(port=123,token='invalid'),dict(config,host='public')):
            with self.assertRaises(ValueError):authorize_stdin(io.StringIO('AXOL_APP_PLANNER '+json.dumps(invalid)+'\nAXOL_START\n'),io.StringIO(),{})


if __name__=='__main__':unittest.main()
