"""Matched open-loop evaluation. Never contacts the robot or changes authority."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import urllib.request
import uuid
import numpy as np
from policy.cartesian_contract import absolute, pack, unpack, load_contract
from training.kinematics import ForwardKinematics


def prompt(instruction, representation):
    description = ('Actions: left tool position, orientation and gripper, then right tool position, orientation and gripper; poses relative to each observed tool frame.'
                   if representation == 'cartesian' else 'Actions: left seven absolute joints and gripper, then right seven joints and gripper.')
    caption = 'Axol dual-arm robot: ' + instruction.strip() + ' View: overhead stereo left/right above left/right wrist cameras. ' + description
    return json.dumps({'cinematography': {'framing': 'This video contains concatenated views from multiple camera perspectives.'},
                       'actions': [{'time': '0:00-0:02', 'description': caption,
                                    'idle_frame': '0 out of 33.'}], 'duration': '2s', 'fps': 15.,
                       'resolution': {'H': 192, 'W': 320}, 'aspect_ratio': '16,9'})


def prepare(data, output):
    from training.dataset import AxolDataset, balanced_indices
    from PIL import Image
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    dataset = AxolDataset(data, split='test')
    indices = balanced_indices(dataset.blocks, split='test')
    cases = []
    for index in range(16):
        selected = next(indices)
        ep, frame = dataset.windows[selected]
        item = dataset[selected]
        pixels = item['video'][:, 0].numpy().transpose(1, 2, 0)
        pixels = pad_image(pixels)
        image = f'{index:02d}.png'
        Image.fromarray(pixels).save(output / image)
        numeric = dataset.numeric(ep)
        selection = frame + np.arange(32) * 4
        cases.append({'id': f'episode-{ep}-frame-{frame}', 'episode': ep, 'frame': frame,
                      'split': 'test', 'image': image,
                      'image_sha256': hashlib.sha256((output / image).read_bytes()).hexdigest(),
                      'instruction': dataset.episodes[ep]['tasks'][0],
                      'capture_time_s': float(numeric['timestamp'][frame]) + 1,
                      'state': numeric['joint_state'][frame].tolist(),
                      'tool_state': numeric['state'][frame].tolist(),
                      'expected_tools': numeric['action'][selection].tolist(),
                      'expected_joints': numeric['joint_action'][selection].tolist()})
    (output / 'cases.json').write_text(json.dumps(cases, indent=2))


def pad_image(pixels):
    """Training and desktop pad on the RIGHT only; never centre the mosaic."""
    if pixels.shape != (192, 307, 3): raise ValueError('Expected the prepared content rectangle')
    return np.pad(pixels, ((0, 0), (0, 13), (0, 0)), mode='reflect')


def get(url):
    with urllib.request.urlopen(url, timeout=20) as reply:
        return json.load(reply)


def predict(endpoint, model, contract, case, picture, seed=42):
    cartesian = contract['raw_action_dim'] == 20
    extra = dict(axol_state=case['tool_state'] if cartesian else case['state'],
                 domain_id=33, raw_action_dim=contract['raw_action_dim'], action_chunk_size=32,
                 action_mode='policy', image_size=[192, 320, 192, 307], action_start_frame_offset=0,
                 use_system_prompt=False, use_resolution_template=False, use_duration_template=False,
                 guardrails=False, num_inference_steps=16, guidance_scale=1.5, flow_shift=5., seed=seed,
                 axol_contract_id=contract['contract_id'], axol_observation_id=case['id'],
                 axol_geometry_id=contract['geometry']['model_id'], axol_capture_time_s=case['capture_time_s'])
    fields = dict(model=model, prompt=prompt(case['instruction'], 'cartesian' if cartesian else 'joint'),
                  num_frames='33', fps='15', size='320x192', num_inference_steps='16',
                  guidance_scale='1.5', flow_shift='5', seed=str(seed), extra_params=json.dumps(extra))
    boundary = uuid.uuid4().hex
    body = bytearray()
    for key, value in fields.items():
        body.extend(f'--{boundary}\r\nContent-Disposition: form-data; name="{key}"\r\n\r\n{value}\r\n'.encode())
    body.extend(f'--{boundary}\r\nContent-Disposition: form-data; name="input_reference"; filename="observation.png"\r\nContent-Type: image/png\r\n\r\n'.encode())
    body.extend(picture)
    body.extend(f'\r\n--{boundary}--\r\n'.encode())
    began = time.perf_counter()
    request = urllib.request.Request(endpoint + '/v1/videos', data=body,
                                    headers={'Content-Type': 'multipart/form-data; boundary=' + boundary})
    with urllib.request.urlopen(request, timeout=120) as reply:
        job = json.load(reply)
    job_id = job['id']
    while job['status'] in ('queued', 'running', 'in_progress', 'pending'):
        if time.perf_counter() - began > 120:
            raise TimeoutError(job_id)
        time.sleep(.05)
        job = get(endpoint + '/v1/videos/' + job_id)
    if job['status'] != 'completed' or job['model'] != model or job['id'] != job_id:
        raise ValueError(job)
    value = job['action']
    actions = np.asarray(value['data'] if isinstance(value, dict) else value).reshape(32, -1)
    if actions.shape != (32, contract['raw_action_dim']) or not np.isfinite(actions).all():
        raise ValueError('Invalid model output')
    return actions, time.perf_counter() - began, job


def metrics(predicted, expected):
    poses, jaws = unpack(predicted)
    targets, target_jaws = unpack(expected)
    position = np.linalg.norm(poses[..., :3, 3] - targets[..., :3, 3], axis=-1) * 1000
    rotations = np.swapaxes(poses[..., :3, :3], -1, -2) @ targets[..., :3, :3]
    angles = np.degrees(np.arccos(np.clip((np.trace(rotations, axis1=-2, axis2=-1) - 1) / 2, -1, 1)))
    return {'position_mae_mm': float(position.mean()), 'position_p95_mm': float(np.percentile(position, 95)),
            'orientation_mae_deg': float(angles.mean()), 'jaw_mae': float(np.abs(jaws - target_jaws).mean()),
            'jaw_decision_agreement': float(((jaws >= .5) == (target_jaws >= .5)).mean())}


def evaluate(cases_dir, export, endpoint):
    cases_dir, export = Path(cases_dir), Path(export)
    info = json.loads((export / 'export.json').read_text())
    contract = load_contract(export / 'axol-action-contract.json')
    advertised = get(endpoint + '/v1/axol/contract')
    if advertised['contract'] != contract or advertised['model'] != info['served_model_name']:
        raise ValueError('Served checkpoint/contract mismatch')
    fk = ForwardKinematics(Path(__file__).parent / 'geometry/axol-recording-v1.urdf')
    results = []
    for case in json.loads((cases_dir / 'cases.json').read_text()):
        picture = (cases_dir / case['image']).read_bytes()
        if hashlib.sha256(picture).hexdigest() != case['image_sha256']:
            raise ValueError('Replay pixels changed')
        values, seconds, job = predict(endpoint, info['served_model_name'], contract, case, picture)
        tools = (absolute(case['tool_state'], values) if contract['raw_action_dim'] == 20
                 else pack(fk.poses(values), values[:, [7, 15]]))
        result = {'id': case['id'], 'seconds': seconds, 'actions': values.tolist(),
                  'absolute_tools': tools.tolist(), 'metrics': metrics(tools, case['expected_tools']),
                  'job': job}
        results.append(result)
        print(json.dumps({key: result[key] for key in ('id', 'seconds', 'metrics')}), flush=True)
        (cases_dir / (info['representation'] + '-results.json')).write_text(json.dumps({
            'export': info, 'hardware_execution': False, 'cases': results,
            'mean_metrics': {key: float(np.mean([r['metrics'][key] for r in results]))
                             for key in result['metrics']}}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', required=True)
    parser.add_argument('--prepare-data')
    parser.add_argument('--export')
    parser.add_argument('--endpoint', default='http://127.0.0.1:8010')
    args = parser.parse_args()
    if args.prepare_data:
        prepare(args.prepare_data, args.cases)
    else:
        evaluate(args.cases, args.export, args.endpoint)
