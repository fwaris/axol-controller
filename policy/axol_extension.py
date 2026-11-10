"""Axol input adapter for vLLM-Omni's existing action-only policy pipeline.

The upstream RoboLab adapter assumes one 7-joint arm and inverts its gripper.
Axol instead supplies 16 native channels and an already transformed mosaic.
Optional RTC guides the action latents within the existing sampler.
"""
from contextvars import ContextVar
import os
import math
def patch(module):
    import numpy as np
    import torch
    from vllm_omni.diffusion.models.cosmos3.utils import RoboLabPolicyInputs, extract_robolab_prompt_image

    cls = module.Cosmos3OmniDiffusersPipeline
    original_build = cls._build_robolab_policy_inputs
    original_forward = cls._forward_robolab_policy
    original_diffuse = cls.diffuse
    rtc_request = ContextVar("axol_rtc_request", default=None)
    contract_path = os.environ.get("AXOL_ACTION_CONTRACT")
    if contract_path:
        from cartesian_contract import load_contract
        contract = load_contract(contract_path)
    else:
        contract = None
    channels = contract['raw_action_dim'] if contract else 16

    def diffuse(self, *args, **kwargs):
        prefix = rtc_request.get()
        if prefix is None:
            return original_diffuse(self, *args, **kwargs)
        if args or kwargs.get("sound_latents") is not None or kwargs.get("raw_action_dim") != channels:
            raise ValueError("Unexpected Cosmos diffusion layout for Axol RTC")
        from axol_rtc import RtcScheduler
        scheduler = RtcScheduler(kwargs["scheduler"], prefix, kwargs["latents"], kwargs["action_latents"])
        result = original_diffuse(self, **{**kwargs, "scheduler": scheduler})
        if scheduler.steps != len(kwargs["timesteps"]):
            raise RuntimeError("Axol RTC did not guide every Cosmos scheduler step")
        return result

    def build(self, sp, prompt_data=None, request_id=None):
        extra = sp.extra_args if isinstance(sp.extra_args, dict) else {}
        if 'axol_state' not in extra:
            if contract:
                # Upstream startup warms the video transformer before any HTTP
                # request exists. Only its reserved internal request identity may
                # omit measured conditioning; ordinary user requests still fail.
                internal = False
                if request_id is not None:
                    from vllm_omni.diffusion.request import OmniDiffusionRequest
                    internal = OmniDiffusionRequest.is_dummy_run_request_id(request_id)
                if not internal:
                    raise ValueError("Versioned checkpoint requires explicit measured state conditioning")
            return original_build(self, sp, prompt_data, request_id)
        state = np.asarray(extra['axol_state'], dtype=np.float32)
        if state.shape != (channels,) or not np.isfinite(state).all():
            raise ValueError(f'axol_state must contain {channels} finite measured values')
        if contract:
            from cartesian_contract import normalize, unpack
            if extra.get('axol_contract_id') != contract['contract_id']:
                raise ValueError('Action contract does not match the loaded Cartesian checkpoint')
            if not isinstance(extra.get('axol_observation_id'), str) or not extra['axol_observation_id']:
                raise ValueError('Cartesian predictions require a measured observation anchor identity')
            if extra.get('axol_geometry_id') != contract['geometry']['model_id']:
                raise ValueError('Observation geometry is incompatible with the Cartesian checkpoint')
            capture = extra.get('axol_capture_time_s')
            if type(capture) not in (int, float) or not math.isfinite(capture) or capture <= 0:
                raise ValueError('Cartesian predictions require the robot-clock observation capture time')
            if channels == 20:
                unpack(state)
            state = normalize(state, contract['normalization']['state']).astype(np.float32)
        elif extra.get('axol_contract_id'):
            raise ValueError('A Cartesian request cannot use the legacy joint checkpoint')
        if extra.get('raw_action_dim', channels) != channels:
            raise ValueError('Action width does not match the loaded checkpoint')
        if int(extra.get('domain_id', 33)) != 33:
            raise ValueError('This checkpoint requires the Axol embodiment domain 33')
        image = extract_robolab_prompt_image(prompt_data)
        if image is None or image.shape != (192, 320, 3):
            raise ValueError('Provide the canonical 320x192 training-preprocessed Axol camera mosaic')
        prompt = prompt_data.get('prompt')
        if not isinstance(prompt, str):
            raise ValueError('Provide the same structured task prompt used during training')
        video = torch.zeros((1, 3, 33, 192, 320), dtype=torch.float32)
        video[:, :, 0] = torch.from_numpy(image.copy()).permute(2, 0, 1).float() / 127.5 - 1
        video[:, :, 1:] = -1
        actions = torch.zeros((33, 64), dtype=torch.float32)
        actions[0, :channels] = torch.from_numpy(state)
        image_size = extra.get('image_size', [192, 320, 192, 307])
        if image_size != [192, 320, 192, 307] or extra.get('action_start_frame_offset', 0) != 0:
            raise ValueError('Axol image padding and action alignment must match training')
        return RoboLabPolicyInputs(
            prompt=prompt, video_tensor=video, action_tensor=actions,
            action_condition_indexes=[0], action_start_frame_offset=int(extra.get('action_start_frame_offset', 0)),
            raw_action_dim=channels, domain_id=33, fps=15., height=192, width=320,
            image_size=torch.tensor(image_size, dtype=torch.float32), num_frames=33,
            num_inference_steps=int(extra.get('num_inference_steps', extra.get('num_steps', getattr(sp, 'num_inference_steps', 16) or 16))),
            guidance_scale=float(extra.get('guidance_scale', getattr(sp, 'guidance_scale', 1.5) or 1.5)),
            flow_shift=float(extra.get('flow_shift', 5.)), seed=int(extra.get('seed', 42)),
            history_length=1, action_space='joint_pos', observation={'axol_state': state.tolist()})

    def forward(self, sp, inputs, pipeline_start, session_id=None):
        extra = sp.extra_args if isinstance(sp.extra_args, dict) else {}
        axol = inputs.domain_id == 33 and 'axol_state' in inputs.observation
        prefix = None
        if "axol_rtc" in extra:
            if not axol:
                raise ValueError("Axol RTC requires Axol measured-state conditioning")
            from axol_rtc import RtcPrefix
            prefix = RtcPrefix.parse(extra["axol_rtc"], contract)
        token = rtc_request.set(prefix)
        try:
            result = original_forward(self, sp, inputs, pipeline_start, session_id=session_id)
        finally:
            rtc_request.reset(token)
        if axol:
            actions = result.output['payload']['actions']
            measured = torch.tensor(inputs.observation['axol_state'], dtype=actions.dtype)
            error = float((actions[0, 0] - measured).abs().max())
            if error > .01 or not torch.isfinite(actions).all():
                raise ValueError(f'Invalid Axol output or lost measured-state conditioning: {error}')
            predicted = actions[:, 1:, :]
            if contract:
                stats = contract['normalization']['action']
                predicted = (predicted * predicted.new_tensor(stats['scale'])
                             + predicted.new_tensor(stats['mean']))
                result.output['metadata']['actions']['contract_id'] = contract['contract_id']
                result.output['metadata']['actions']['representation'] = contract['representation']
                result.output['metadata']['actions']['observation_id'] = extra['axol_observation_id']
                result.output['metadata']['actions']['geometry_id'] = extra['axol_geometry_id']
                result.output['metadata']['actions']['capture_time_s'] = extra['axol_capture_time_s']
            result.output['payload']['actions'] = predicted
            result.output['metadata']['internal'] = {}
            result.output['metadata']['actions']['measured_state_max_error'] = error
            print(f'AXOL_POLICY_OUTPUT shape={tuple(actions[:, 1:, :].shape)} state_error={error}'
                  f' rtc_version={(2 if contract else 1) if prefix else 0}', flush=True)
        return result

    cls._build_robolab_policy_inputs = build
    cls._forward_robolab_policy = forward
    cls.diffuse = diffuse
    print(f'AXOL_POLICY_EXTENSION_READY: {channels} channels, domain 33, measured state conditioned'
          f' contract={contract["contract_id"] if contract else "native-joint-v1"}', flush=True)
