"""Read-only contract discovery inside the existing vLLM server, not a gateway."""
import os


def patch(module):
    path = os.environ.get('AXOL_ACTION_CONTRACT')
    if not path:
        return
    from cartesian_contract import load_contract
    contract = load_contract(path)
    model = os.environ.get('AXOL_SERVED_MODEL')
    if not model:
        raise ValueError('Versioned Axol model requires AXOL_SERVED_MODEL')
    execution = os.environ.get('AXOL_EXECUTION', 'preview_only')
    if execution not in ('preview_only', 'single_chunk_v1', 'continuous_v1'):
        raise ValueError('Unsupported Axol execution mode')
    if execution != 'preview_only' and contract['representation'] != 'axol_cartesian_tools_v1':
        raise ValueError('Executable contract requires Cartesian actions')

    async def action_contract():
        return {'version': 1, 'model': model, 'contract': contract,
                'execution': execution, 'cartesian_rtc_version': 2 if contract['representation']=='axol_cartesian_tools_v1' else 0}

    module.router.add_api_route('/v1/axol/contract', action_contract, methods=['GET'])
