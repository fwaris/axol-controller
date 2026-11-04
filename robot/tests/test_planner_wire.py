import asyncio
import copy
import json
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from planner_wire import DATASETS, MAX_ROWS, encode_response, read_response


class PlannerWireTests(unittest.IsolatedAsyncioTestCase):
    def fixture(self):
        plan=dict(continuity_version=1,id='validated',native_start=[0.]*16)
        for index,(name,width) in enumerate(DATASETS):
            plan[name]=(np.arange(17*width).reshape(17,width)*.001-index).tolist()
        return dict(ok=True,request_id='bound-request',plan=plan)

    async def decode(self,header,buffers):
        reader=asyncio.StreamReader(limit=8*1024*1024)
        reader.feed_data(header+b''.join(buffers));reader.feed_eof()
        return await read_response(reader,8*1024*1024)

    async def test_binary_preserves_all_validated_values_and_request_identity(self):
        response=self.fixture();header,buffers=encode_response(response)
        decoded=await self.decode(header,buffers)
        self.assertEqual(response['request_id'],decoded['request_id'])
        self.assertLess(len(header),2048)
        for name,_ in DATASETS:
            np.testing.assert_array_equal(response['plan'][name],decoded['plan'][name])
            self.assertFalse(decoded['plan'][name].flags.writeable)
        self.assertGreaterEqual(decoded['wire_decode_seconds'],0.)
        self.assertIsInstance(response['plan']['path'],list)

    async def test_legacy_and_error_responses_keep_their_protocol(self):
        for response in [dict(ok=False,error='rejected',request_id='one'),dict(ok=True,plan=dict(path=[[0.]*14]*2))]:
            header,buffers=encode_response(response)
            self.assertEqual((),buffers)
            self.assertEqual(response,await self.decode(header,buffers))

    async def test_wrong_dimensions_lengths_versions_and_extra_datasets_fail(self):
        response=self.fixture();header,buffers=encode_response(response)
        original=json.loads(header)
        for mutate in [lambda x:x['sample_arrays'].update(version=2),
            lambda x:x['sample_arrays']['datasets'][0].update(columns=16),
            lambda x:x['sample_arrays']['datasets'][0].update(rows=18),
            lambda x:x['sample_arrays']['datasets'][0].update(rows=True),
            lambda x:x['sample_arrays']['datasets'].append(dict(name='extra'))]:
            altered=copy.deepcopy(original);mutate(altered)
            with self.subTest(altered=altered['sample_arrays']),self.assertRaises(ValueError):
                await self.decode(json.dumps(altered).encode()+b'\n',buffers)

    async def test_truncation_and_nonfinite_samples_fail_closed(self):
        header,buffers=encode_response(self.fixture())
        with self.assertRaises(asyncio.IncompleteReadError):
            await self.decode(header,[b''.join(buffers)[:-1]])
        corrupted=bytearray(buffers[0]);corrupted[:8]=np.asarray([np.nan],dtype='<f8').tobytes()
        with self.assertRaisesRegex(ValueError,'Non-finite'):
            await self.decode(header,(bytes(corrupted),)+buffers[1:])
        response=self.fixture();response['plan']['path'][0][0]=float('nan')
        with self.assertRaises(ValueError):encode_response(response)

    async def test_full_execution_window_is_bounded_and_remains_binary(self):
        response=self.fixture()
        for name,width in DATASETS:response['plan'][name]=np.zeros((MAX_ROWS,width))
        header,buffers=encode_response(response);decoded=await self.decode(header,buffers)
        self.assertLess(sum(map(len,buffers)),1500000)
        self.assertEqual((MAX_ROWS,16),decoded['plan']['path16'].shape)
        response['plan']['path']=np.zeros((MAX_ROWS+1,14))
        with self.assertRaises(ValueError):encode_response(response)
