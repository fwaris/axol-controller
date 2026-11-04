"""Export SDK collision mesh convex hulls, including the full prismatic jaw travel.
Usage (SDK Python, numpy/scipy): python Export-GripperSurfaces.py /path/to/axol_jelly.urdf
The JSON fragment is reviewed and installed in preparation_geometry.json; no motors are used.
"""
from pathlib import Path
import json,hashlib,sys,xml.etree.ElementTree as E
import numpy as np
from scipy.spatial import ConvexHull
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'robot'))
from arm_model import rotation
path=Path(sys.argv[1])
root=E.parse(path).getroot()
def origin(node):
 if node is None:return np.eye(4)
 xyz=np.fromstring(node.get('xyz','0 0 0'),sep=' ');rpy=np.fromstring(node.get('rpy','0 0 0'),sep=' ')
 f=np.eye(4);f[:3,:3]=rotation([0,0,1],rpy[2])@rotation([0,1,0],rpy[1])@rotation([1,0,0],rpy[0]);f[:3,3]=xyz;return f
surfaces=[]
for side in ('left','right'):
 for suffix in ('gripper','finger_1','finger_2'):
  name=side+'_'+suffix;link=next(x for x in root.findall('link') if x.get('name')==name)
  vertices=[];sources=[]
  for collision in link.findall('collision'):
   mesh=collision.find('geometry/mesh')
   if mesh is None:raise ValueError('Mesh collision required '+name)
   data=(path.parent/mesh.get('filename')).read_bytes();sources.append(hashlib.sha256(data).hexdigest());count=int.from_bytes(data[80:84],'little')
   triangles=np.ndarray(count,dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]),buffer=data,offset=84)
   points=triangles['vertices'].reshape(-1,3).astype(float)*np.fromstring(mesh.get('scale','1 1 1'),sep=' ')
   f=origin(collision.find('origin'));vertices.append(points@f[:3,:3].T+f[:3,3])
  points=np.unique(np.concatenate(vertices),axis=0)
  if suffix!='gripper':
   j=next(x for x in root.findall('joint') if x.find('child').get('link')==name)
   assert j.find('parent').get('link')==side+'_gripper' and j.get('type')=='prismatic'
   f=origin(j.find('origin'));axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
   points=np.concatenate([(points+axis*float(j.find('limit').get(end)))@f[:3,:3].T+f[:3,3] for end in ('lower','upper')])
  points=np.unique(points,axis=0);hull=points[ConvexHull(points).vertices]
  ordered=sorted(hull.tolist())
  surfaces.append(dict(name=name,link=side+'_gripper',vertices=ordered,mesh_sha256=sources))
canonical=json.dumps(surfaces,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
print(json.dumps(dict(version=2,geometry_id=hashlib.sha256(canonical).hexdigest(),surfaces=surfaces)))
