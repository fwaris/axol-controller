"""Load the Axol embodiment adapter in vLLM worker subprocesses."""
import importlib.abc
import importlib.machinery
import os
import sys

if os.environ.get('AXOL_POLICY_EXTENSION') == '1':
    class AxolLoader(importlib.abc.Loader):
        def __init__(self, original): self.original = original
        def create_module(self, spec):
            return self.original.create_module(spec) if hasattr(self.original, 'create_module') else None
        def exec_module(self, module):
            self.original.exec_module(module)
            if module.__name__.endswith('pipeline_cosmos3'):
                from axol_extension import patch
                patch(module)
            else:
                from axol_contract_api import patch
                patch(module)

    class AxolFinder(importlib.abc.MetaPathFinder):
        def find_spec(self, fullname, path=None, target=None):
            if fullname not in ('vllm_omni.diffusion.models.cosmos3.pipeline_cosmos3',
                                'vllm_omni.entrypoints.openai.api_server'): return None
            spec = importlib.machinery.PathFinder.find_spec(fullname, path)
            if spec is not None and spec.loader is not None: spec.loader = AxolLoader(spec.loader)
            return spec
    sys.meta_path.insert(0, AxolFinder())
