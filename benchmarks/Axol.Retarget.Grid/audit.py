"""Reconstruct both wrist frames independently from the capture URDF and accepted angles."""
import csv,json,math,sys
from pathlib import Path
from xml.etree import ElementTree as ET
root=Path(__file__).resolve().parent
I=[[1,0,0],[0,1,0],[0,0,1]]
dot=lambda a,b:sum(x*y for x,y in zip(a,b))
unit=lambda a:[x/math.sqrt(dot(a,a)) for x in a]
def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def apply(m,v):return [dot(row,v) for row in m]
def mat(a,b):return [[dot(row,col) for col in zip(*b)] for row in a]
def compose(a,b):
    p,r=a
    t,s=b
    return [x+y for x,y in zip(p,apply(r,t))],mat(r,s)
def rot(axis,angle):
    a,b,c=unit(axis); co=math.cos(angle); sn=math.sin(angle); k=1-co
    return [[co+a*a*k,a*b*k-c*sn,a*c*k+b*sn],[b*a*k+c*sn,co+b*b*k,b*c*k-a*sn],[c*a*k-b*sn,c*b*k+a*sn,co+c*c*k]]
def vector(node,key,default):
    return [float(a) for a in (node.get(key,default) if node is not None else default).split()]
def fk(model,side,angles):
    links={n.find('child').get('link'):n for n in model.findall('joint')}
    chain=[]; link=side+'_gripper'
    while link in links:
        j=links[link]; chain.append(j); link=j.find('parent').get('link')
    pose=([0,0,0],I)
    it=iter(angles)
    for j in reversed(chain):
        o=j.find('origin')
        x,y,z=vector(o,'rpy','0 0 0')
        r=mat(rot([0,0,1],z),mat(rot([0,1,0],y),rot([1,0,0],x)))
        pose=compose(pose,(vector(o,'xyz','0 0 0'),r))
        if j.get('type')=='revolute':pose=compose(pose,([0,0,0],rot(vector(j.find('axis'),'xyz','1 0 0'),next(it))))
        else:assert j.get('type')=='fixed'
    assert next(it,None) is None
    return pose
def decode(s):
    x=unit(s[3:6]); y=s[6:9]; d=dot(x,y); y=unit([b-d*a for a,b in zip(x,y)])
    return s[:3],list(zip(x,y,cross(x,y)))
def distance(a,b):return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))
def angle(a,b):
    cosine=(sum(dot(x,y) for x,y in zip(a,b))-1)/2
    return math.degrees(math.acos(max(-1,min(1,cosine))))
out=Path(sys.argv[1]); captures=Path(sys.argv[2]); seen=set()
closes=[]
with (out/'wrist-audit.csv').open('w',newline='') as f:
    w=csv.writer(f); w.writerow(['capture','implementation','source_row_zero_based','arm','vertical_delta_mm','horizontal_error_mm','rotation_error_deg','absolute_jaw_error'])
    for line in (out/'trials.jsonl').read_text().splitlines():
        row=json.loads(line); key=(row['capture'],row['mode'])
        if key in seen or not row['accepted_rows']:continue
        seen.add(key); d=captures/key[0]
        profile=json.loads((d/'planning-profile.json').read_text())
        model=ET.fromstring(json.loads(profile['definition'])['urdf'])
        pred=json.loads((d/'prediction.json').read_text())['cartesian']
        start=json.loads((d/'planning-request.json').read_text())['action']['state']
        for side,k,off in [('left',0,0),('right',10,8)]:
            anchor=decode(pred['anchor'][k:k+10])
            measured=fk(model,side,start[off:off+7])
            assert distance(anchor[0],measured[0])<1e-6 and angle(anchor[1],measured[1])<1e-4
            for i,joints in enumerate(row['accepted_rows']):
                action=pred['actions'][i][k:k+10]
                p,r=compose(anchor,decode(action)); q,s=fk(model,side,joints[off:off+7])
                w.writerow([*key,i,side,1000*(q[2]-p[2]),1000*distance(p[:2],q[:2]),angle(r,s),abs(joints[off+7]-min(1,max(0,action[9])))])

                previous=start[off+7] if i==0 else row["accepted_rows"][i-1][off+7]
                if joints[off+7]<previous:
                    closes.append(dict(capture=key[0],implementation=key[1],source_index=i,arm=side,
                        prior_jaw=previous,accepted_jaw=joints[off+7],requested_position_m=json.dumps(p),
                        requested_rotation=json.dumps(r),accepted_position_m=json.dumps(q),accepted_rotation=json.dumps(s),
                        vertical_correction_mm=1000*(q[2]-p[2]),executed_source_index=None))
if closes:
    with (out/"grasp-audit.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(closes[0]));w.writeheader();w.writerows(closes)
