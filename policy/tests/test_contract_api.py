"""Discover executable contracts without loading a model or granting authority."""
import asyncio
import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from axol_contract_api import patch as install


class ContractApiTests(unittest.TestCase):
    def discover(self, execution, representation='axol_cartesian_tools_v1'):
        routes=[]
        router=SimpleNamespace(add_api_route=lambda path, endpoint, **kw: routes.append((path,endpoint)))
        contract={'representation':representation}
        with patch.dict(os.environ, {'AXOL_ACTION_CONTRACT':'unused', 'AXOL_SERVED_MODEL':'axol-test',
                                     'AXOL_EXECUTION':execution}), \
             patch('cartesian_contract.load_contract',return_value=contract):
            install(SimpleNamespace(router=router))
        self.assertEqual('/v1/axol/contract',routes[0][0])
        return asyncio.run(routes[0][1]())

    def test_continuous_and_legacy_contracts_keep_the_same_model_and_geometry(self):
        for execution in ('preview_only','single_chunk_v1','continuous_v1'):
            result=self.discover(execution)
            self.assertEqual(execution,result['execution'])
            self.assertEqual('axol-test',result['model'])
            self.assertEqual('axol_cartesian_tools_v1',result['contract']['representation'])

    def test_unsupported_execution_and_joint_contracts_fail_closed(self):
        for execution,representation in [('continuous_v2','axol_cartesian_tools_v1'),
                ('single_chunk_v1','axol_joint_positions_v1'),('continuous_v1','axol_joint_positions_v1')]:
            with self.assertRaises(ValueError): self.discover(execution,representation)


if __name__=='__main__': unittest.main()
