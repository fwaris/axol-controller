"""Loopback-only kinematic replay of an offline FsMotion Axol plan. No SDK/motors."""
from pathlib import Path
import json
import time
import threading
import numpy as np
import viser
import yourdfpy
import trimesh
from viser.extras import ViserUrdf

data=json.loads(Path(__file__).with_name('box-motion.json').read_text())
names=data['names']
frames=np.asarray(data['frames'],dtype=float)
urdf_path=Path(data['urdf'])
urdf=yourdfpy.URDF.load(str(urdf_path),filename_handler=lambda fname: str(urdf_path.parent/'meshes'/Path(fname).name))
bounds=np.asarray([[urdf.joint_map[n].limit.lower,urdf.joint_map[n].limit.upper] for n in names])
assert np.isfinite(frames).all() and frames.shape[1]==14
assert np.all(frames>=bounds[:,0]-1e-12) and np.all(frames<=bounds[:,1]+1e-12)
if data['other_arm_fixed']: assert np.all(frames[:,7:]==frames[0,7:])
velocity=np.diff(frames,axis=0)*data['rate']
acceleration=np.diff(np.vstack([np.zeros((1,14)),velocity,np.zeros((1,14))]),axis=0)*data['rate']
assert np.abs(velocity).max()<=.100001 and np.abs(acceleration).max()<=.200001
box_positions=np.asarray(data['box_positions'])
attached=np.asarray(data['box_attached'])
max_contact_error=0.
max_tip_speed=0.
previous_tips=None
for index,q in enumerate(frames):
    urdf.update_cfg(dict(zip(names,q)))
    tips=np.asarray([(urdf.get_transform(side+'_gripper')@np.array([0.,0.,-.145,1.]))[:3] for side in ['left','right']])
    if previous_tips is not None:
        max_tip_speed=max(max_tip_speed,float(np.linalg.norm(tips-previous_tips,axis=1).max()*data['rate']))
    previous_tips=tips
    if attached[index]:
        expected=box_positions[index]+np.array([[0.,.20,0.],[0.,-.20,0.]])
        max_contact_error=max(max_contact_error,float(np.linalg.norm(tips-expected,axis=1).max()))
assert max_contact_error<.0005, max_contact_error
print(f'BOX_VALIDATED contact_error={max_contact_error*1000:.3f}mm max_tip_speed={max_tip_speed:.4f}m/s joint_speed={np.abs(velocity).max():.4f}rad/s joint_accel={np.abs(acceleration).max():.4f}rad/s2',flush=True)
server=viser.ViserServer(host='127.0.0.1',port=8004)
robot=ViserUrdf(server,urdf_or_path=urdf,root_node_name='/robot')
order=robot.get_actuated_joint_names()
indices=[names.index(name) for name in order]
server.scene.add_grid('/floor',width=2.,height=2.)
server.gui.configure_theme(control_layout='collapsible',control_width='medium')
server.gui.add_markdown('## Axol · two-arm box lift\nApproach → grasp → lift 10 cm → lower → release.')
server.gui.add_markdown(f"**Planner:** {data['planner']}\n\n**Planning + retiming:** {data['planning_ms']/1000:.2f} s\n\n**Full motion:** {(len(frames)-1)/data['rate']:.1f} s at 1× speed.")
server.gui.add_markdown(f'**Simulation only.** Shared clock; both hands stay on opposite box faces during lifting. Grip forces/contact physics are not modeled. Maximum contact error: {max_contact_error*1000:.3f} mm. No hardware connected.')
play=server.gui.add_button('Play / replay')
stop=server.gui.add_button('Pause / hold')
reset=server.gui.add_button('Reset to start')
speed=server.gui.add_slider('Playback speed',min=1.,max=12.,step=1.,initial_value=4.)
loop=server.gui.add_checkbox('Loop replay',initial_value=True)
progress=server.gui.add_slider('Progress (%)',min=0.,max=100.,step=.1,initial_value=0.,disabled=True)
status=server.gui.add_markdown('**Ready · starts when browser connects.**')
lock=threading.Lock()
state={'frame':0.,'running':False,'started':False}
box_mesh=trimesh.creation.box(extents=data['box_size'])
box_mesh.visual.vertex_colors=(177,125,72,255)
box_handle=server.scene.add_mesh_trimesh('/cardboard-box',box_mesh,position=box_positions[0])
support=trimesh.creation.box(extents=(.38,.60,.035))
support.visual.vertex_colors=(95,110,120,255)
server.scene.add_mesh_trimesh('/box-support',support,position=(.35,0.,.3325))

def show(index):
    robot.update_cfg(frames[index,indices])
    box_handle.position=box_positions[index]

@play.on_click
def play_clicked(event):
    with lock:
        if state['frame']>=len(frames)-1: state['frame']=0.
        state['running']=True
@stop.on_click
def stop_clicked(event):
    with lock: state['running']=False
    status.content='**Paused · pose held.** Click Play to continue.'
@reset.on_click
def reset_clicked(event):
    with lock: state['frame']=0.; state['running']=False
    show(0)
    progress.value=0.
    status.content='**At starting pose.** Click Play.'

@server.on_client_connect
def connected(client):
    client.camera.look_at=(0.,0.,.5)
    client.camera.position=(1.4,1.6,1.1)
    with lock:
        if not state['started']:
            state['started']=True
            state['running']=True

# Static path markers are derived from the exact replay; they are not control targets.
tips=[]
for index in range(0,len(frames),20):
    urdf.update_cfg(dict(zip(names,frames[index])))
    transform=urdf.get_transform('left_gripper')
    tips.append((transform@np.array([0.,0.,-.145,1.]))[:3])
points=np.asarray(tips)
server.scene.add_line_segments('/left-hand-path',points=np.stack([points[:-1],points[1:]],axis=1),colors=(70,190,255),line_width=3.)
for i,segment in enumerate(data['segments']):
    urdf.update_cfg(dict(zip(names,frames[segment['end_frame']])))
    position=(urdf.get_transform('left_gripper')@np.array([0.,0.,-.145,1.]))[:3]
    server.scene.add_icosphere(f'/target-{i}',radius=.014,color=(80,240,140),position=position)
    # Dense coordinated waypoints intentionally have no text labels.
show(0)
print('ARM_DEMO_READY http://127.0.0.1:8004',flush=True)
last=time.monotonic()
try:
    while True:
        now=time.monotonic()
        elapsed=now-last
        last=now
        with lock:
            if state['running']:
                state['frame']+=elapsed*data['rate']*speed.value
                if state['frame']>=len(frames)-1:
                    if loop.value: state['frame']=0.
                    else: state['frame']=len(frames)-1;state['running']=False
            index=min(int(state['frame']),len(frames)-1)
            running=state['running']
        show(index)
        progress.value=100.*index/(len(frames)-1)
        if running:
            segment=next((s for s in data['segments'] if index<=s['end_frame']),data['segments'][-1])
            status.content=f"**Playing · {segment['title']}**\n\nBoth arms coordinated · {speed.value:.0f}× preview speed"
        time.sleep(1/30.)
finally:
    server.stop()
