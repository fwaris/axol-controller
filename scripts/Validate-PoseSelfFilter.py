"""Validate the documented head-camera pose on existing paired captures, without motors.

Use distinct --calibration and held-out --validation captures chosen before inspection.
This evaluates the documented transform; it never fits a new transform or deploys a report.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'robot'))
import pose_self_filter as sf


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for role in ('calibration', 'validation'):
        parser.add_argument('--'+role, type=Path, nargs='+', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--overlays', type=Path)
    parser.add_argument('--mesh-export', type=Path, help='Offline export from pose_self_filter.load_meshes on the same SDK')
    parser.add_argument('--arm-urdf', type=Path, help='Matching installed arm URDF for offline FK')
    args = parser.parse_args()
    captures = [(role, path) for role in ('calibration','validation') for path in getattr(args, role)]
    if not 4 <= len(captures) <= 12 or len({p.resolve() for _,p in captures}) != len(captures):
        parser.error('Supply four to twelve distinct archives')
    if bool(args.mesh_export) != bool(args.arm_urdf):
        parser.error('Offline replay needs both --mesh-export and --arm-urdf')
    if args.mesh_export:
        from arm_model import Model
        model = Model(args.arm_urdf)
        data = json.loads(args.mesh_export.read_text(encoding='utf-8'))
        if data['model_id'] != model.id:
            raise ValueError('Mesh export does not match FK model')
        geometry = data['geometry_id']
        meshes = tuple(sf.Mesh(m['name'],m['link'],m['triangles']) for m in data['parts'])
    else:
        model,meshes,geometry = sf.installed_geometry()
    report = dict(policy=sf.POLICY, status='rejected', model_id=model.id, geometry_id=geometry, captures=[])
    if args.overlays:args.overlays.mkdir(parents=True,exist_ok=True)
    for index,(role,path) in enumerate(captures):
        with np.load(path,allow_pickle=False) as archive:
            metadata = json.loads(str(archive['metadata']))
            raw, image = archive['depth_m'],archive['head_left']
        camera = sf.camera_identity(metadata['stereo_calibration'], metadata['camera_to_root'])
        report['camera_id'] = camera  # Every entry must match before certification.
        started = time.perf_counter()
        rendered = sf.render_capture(model,meshes,metadata)
        metrics = sf.alignment_metrics(raw,rendered,image)
        report['captures'].append(dict(capture=path.name,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            role=role,camera_id=camera,measured=metadata['binding']['measured'],metrics=metrics))
        print(f'{role} {path.name}: {json.dumps(metrics)} ({time.perf_counter()-started:.2f}s)')
        if args.overlays:
            import cv2
            annotated=image.copy()
            for name in sf.VALIDATION_PARTS:
                projected=np.uint8(rendered.part==rendered.names.index(name))
                contours,_=cv2.findContours(projected,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(annotated,contours,-1,(0,255,255),1)
                samples=sf.interior(rendered,name)&np.isfinite(raw)&(raw>=.15)&(raw<=3.)
                annotated[samples]=(0,0,255)
                annotated[samples&(np.abs(raw-rendered.depth)<=sf.MATCH_METRES)]=(0,255,0)
            cv2.putText(annotated,'Yellow: model outline | colored: stereo samples | green: within 2 mm',(8,24),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
            cv2.imwrite(str(args.overlays/f'capture-{index}.png'),annotated)
    report['reason']=sf.certificate_error(dict(report,status='validated'),model.id,geometry,report['camera_id'])
    report['camera_identities'] = sorted({c['camera_id'] for c in report['captures']})
    report['failed_capture_metrics'] = [c['capture'] for c in report['captures'] if not sf.metrics_pass(c['metrics'])]
    if report['reason'] is None:report['status']='validated'
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(report['status'], report['reason'] or '')
    return 0 if report['status']=='validated' else 2


if __name__=='__main__':sys.exit(main())
