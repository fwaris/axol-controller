"""Run integration cases through the real F# service; never imports motor drivers."""
import atexit
import json
import os
from pathlib import Path
import queue
import subprocess
import threading

ROOT=Path(__file__).resolve().parents[2]
PROJECT=ROOT/'tests/Axol.Motion.TestHost/Axol.Motion.TestHost.fsproj'
DLL=ROOT/'tests/Axol.Motion.TestHost/bin/Release/net11.0/Axol.Motion.TestHost.dll'
_host=None

def configure():
    global _host
    if _host is not None:return
    built=subprocess.run(['dotnet','build',str(PROJECT),'-c','Release','--nologo'],capture_output=True,text=True,cwd=ROOT)
    if built.returncode:raise RuntimeError('F# planning test host build failed: '+built.stdout+built.stderr)
    _host=subprocess.Popen(['dotnet',str(DLL)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True,cwd=ROOT)
    ready=queue.Queue(maxsize=1)
    threading.Thread(target=lambda:ready.put(_host.stdout.readline()),daemon=True).start()
    try:config=json.loads(ready.get(timeout=15))
    except Exception:
        close();raise RuntimeError('F# planning test host did not start')
    os.environ['AXOL_APP_PLANNER_PORT']=str(config['port'])
    os.environ['AXOL_APP_PLANNER_TOKEN']=config['token']

def close():
    global _host
    child,_host=_host,None
    if child is not None:
        try:
            child.stdin.close();child.wait(timeout=10)
        except (OSError,subprocess.TimeoutExpired):
            child.kill();child.wait()
        child.stdout.close()

def plan(request,simulate=False):
    from planning_worker import plan as request_plan
    action=dict(request["action"])
    if action.get("kind", "").startswith("preparation_"):
        action.setdefault("request_id","00000000-0000-0000-0000-000000000001")
        action.setdefault("preparation_binding",{})
        action["preparation_binding"].setdefault("carry_policy","forward_fold_v1")
        action.setdefault("carry_policy","forward_fold_v1")
    return request_plan(dict(request,action=action),simulate)


def numerical_plan(request,simulate=True):
    """Math/executor unit fixture only; deliberately separate from robot acceptance."""
    if simulate is not True:raise ValueError('Numerical test fixtures require simulation')
    import socket
    import app_motion_bridge as wire
    from app_motion_model import model_bundle
    with socket.create_connection(('127.0.0.1',int(os.environ['AXOL_APP_PLANNER_PORT'])),timeout=5) as stream:
        stream.settimeout(300)
        stream.sendall(wire.MAGIC+os.environ['AXOL_APP_PLANNER_TOKEN'].encode('ascii'))
        if wire.read_exact(stream,1)!=b'\1':raise ValueError('Numerical fixture authentication failed')
        wire.send_frame(stream,dict(version=1,model=model_bundle(True),request=json.dumps(request,separators=(',',':'),allow_nan=False),context={},simulate=True))
        response=wire.receive_frame(stream)
    if response.get('ok') is not True:raise ValueError(response.get('error','Numerical fixture failed'))
    result=response['plan']
    result.setdefault('start_at',None)
    return result

atexit.register(close)
configure()
