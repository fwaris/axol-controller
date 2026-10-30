"""Loopback kinematic preview, no motor SDK, SSH, or robot command channel."""
import argparse, hashlib, json, secrets, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HTML = r"""<!doctype html><meta charset="utf-8"><title>Axol policy motion preview</title>
<style>body{margin:0;background:#101825;color:#edf3ff;font:16px system-ui}header{padding:18px;background:#192638}button{padding:10px 20px;margin:8px}details{padding:16px}table{border-collapse:collapse;width:100%;font-size:13px}td,th{text-align:left;padding:5px;border-bottom:1px solid #294057}canvas{width:100%;height:65vh;background:#111d2b}p{padding:0 20px}#status{color:#7fd9c1}</style>
<header><b>AXOL · SIMULATOR FIRST</b><span id="label"></span></header><p id="status">Waiting for the Windows app…</p>
<canvas id="c"></canvas><button id="play">Play entire segment (4× slower)</button><button id="pause">Pause</button>
<p id="task"></p><details><summary>Exact native start → target values</summary><table id="joints"></table></details><p>Kinematic preview only. Table, arms and jaw state are shown; cup contact, friction and grip success are not simulated.
Finishing playback never starts the robot. Return to the Windows app to approve this exact segment.</p>
<script>
const token=location.hash.slice(1),c=document.getElementById('c'),ctx=c.getContext('2d');
let plan=null,key='',frame=0,running=false,started=0,elapsed=0,nonce='',yaw=.8;
let scale=1,offsetX=0,offsetY=0;
function raw(p){const a=Math.cos(yaw),b=Math.sin(yaw);return [a*p[0]-b*p[1],-(p[2]+.28*(b*p[0]+a*p[1]))]}
function project(p){let q=raw(p);return [offsetX+scale*q[0],offsetY+scale*q[1]]}
function fit(points){let q=points.map(raw),xs=q.map(p=>p[0]),ys=q.map(p=>p[1]),xmin=Math.min(...xs),xmax=Math.max(...xs),ymin=Math.min(...ys),ymax=Math.max(...ys);
scale=Math.min((c.width-90)/Math.max(.2,xmax-xmin),(c.height-130)/Math.max(.2,ymax-ymin));
offsetX=c.width/2-scale*(xmin+xmax)/2;offsetY=(c.height+45)/2-scale*(ymin+ymax)/2}
function line(points,color,width=5){ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();points.forEach((p,i)=>{let q=project(p);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.stroke()}
function draw(){c.width=c.clientWidth;c.height=c.clientHeight;ctx.clearRect(0,0,c.width,c.height);
if(!plan)return;const w=plan.workspace,z=w.height;
const table=[[w.near,w.right,z],[w.far,w.right,z],[w.far,w.left,z],[w.near,w.left,z],[w.near,w.right,z]];
fit([...plan.links[0],...plan.links[plan.links.length-1],...table,[0,0,0],[.15,0,0],[0,.15,0],[0,0,.15]]);
ctx.font='14px system-ui';
line([[0,0,0],[.15,0,0]],'#d87373',2);line([[0,0,0],[0,.15,0]],'#89b978',2);line([[0,0,0],[0,0,.15]],'#839fe8',2);
ctx.fillStyle='#aab8ca';ctx.fillText('Robot root · x forward / y left / z up',20,c.height-18);
line([[w.near,w.right,z],[w.far,w.right,z],[w.far,w.left,z],[w.near,w.left,z],[w.near,w.right,z]],'#526d85',2);
let index=Math.min(plan.links.length-1,Math.floor(frame)),poses=plan.links[index];
line([poses[0],poses[9]],'#61768c',4);line(poses.slice(0,9),'#65d8cf');line(poses.slice(9,18),'#e3af71');
ctx.fillStyle='#edf3ff';ctx.fillText('Left jaw '+plan.path16[index][7].toFixed(2)+' · Right jaw '+plan.path16[index][15].toFixed(2),20,30);
ctx.fillText('0 closed / 1 open · '+Math.round(index/(plan.links.length-1)*100)+'%',20,53);
}
window.onresize=draw;c.onwheel=e=>{yaw+=e.deltaY*.002;draw();e.preventDefault()};
document.getElementById('play').onclick=async()=>{if(!plan)return;let r=await fetch('/begin',{method:'POST',headers:{Authorization:token},body:JSON.stringify({id:plan.id,digest:plan.digest})});let v=await r.json();if(!r.ok)return;nonce=v.nonce;frame=0;elapsed=0;started=performance.now();running=true;document.getElementById('status').textContent='Playing the exact validated segment…'};
document.getElementById('pause').onclick=()=>{running=false;document.getElementById('status').textContent='Paused. Replay the complete segment to finish review.'};
async function poll(){try{let r=await fetch('/plan',{headers:{Authorization:token}});let p=await r.json();if(p.id&&p.id+p.digest!==key){plan=p;key=p.id+p.digest;running=false;frame=0;draw();document.getElementById('status').textContent='New prediction: inspect and Play entire segment.';document.getElementById('label').textContent=' · '+p.id.slice(0,8);document.getElementById('task').textContent='Task: '+p.task+' · Segment '+p.duration+' s';
const jt=document.getElementById('joints');jt.replaceChildren();
const head=document.createElement('tr');for(const label of ['Channel','Start','Target','Change']){let th=document.createElement('th');th.textContent=label;head.appendChild(th)}jt.appendChild(head);
for(let i=0;i<16;i++){const grip=i===7||i===15,unit=grip?' jaw':'°',factor=grip?1:180/Math.PI,a=p.path16[0][i]*factor,b=p.path16[p.path16.length-1][i]*factor;
let row=document.createElement('tr');for(const value of [(p.native_names||[])[i]||('Channel '+i),a.toFixed(3)+unit,b.toFixed(3)+unit,(b-a).toFixed(3)+unit]){let cell=document.createElement('td');cell.textContent=value;row.appendChild(cell)}jt.appendChild(row)}}}catch{}setTimeout(poll,400)}poll();
async function animate(now){if(running&&plan){elapsed=(now-started)/4000;frame=Math.min(plan.links.length-1,elapsed*plan.rate);draw();if(elapsed>=plan.duration){running=false;let r=await fetch('/complete',{method:'POST',headers:{Authorization:token},body:JSON.stringify({id:plan.id,digest:plan.digest,nonce})});document.getElementById('status').textContent=r.ok?'Preview finished. Return to the app; approve only if the live workspace is still clear.':'Review invalidated. Replay this segment.'}}requestAnimationFrame(animate)}requestAnimationFrame(animate);
</script>"""

class Preview:
    def __init__(self, clock=time.monotonic):
        self.clock=clock; self.lock=threading.Lock(); self.plan={}; self.review=None
    def load(self,plan):
        if not isinstance(plan,dict) or len(plan.get("path16",[]))<2 or len(plan["path16"])!=len(plan.get("links",[])):
            raise ValueError("Invalid preview")
        if not isinstance(plan.get("digest"),str) or len(plan["digest"])!=64 or plan.get("duration")!=.5 or plan.get("rate")!=120:
            raise ValueError("Unsupported policy segment")
        import math
        from uuid import UUID
        UUID(plan["id"])
        if len(plan["path16"])!=61: raise ValueError("Expected 61 simulator frames")
        for row in plan["path16"]:
            if len(row)!=16 or not all(type(x) in (int,float) and math.isfinite(x) for x in row): raise ValueError("Invalid native preview frame")
        for frame in plan["links"]:
            if len(frame)!=18 or any(len(point)!=3 or not all(type(x) in (int,float) and math.isfinite(x) for x in point) for point in frame): raise ValueError("Invalid FK preview frame")
        if set(plan["workspace"])!={"height","near","far","right","left"}: raise ValueError("Missing measured tabletop")
        with self.lock: self.plan=json.loads(json.dumps(plan,allow_nan=False)); self.review=None
    def begin(self,identity):
        with self.lock:
            self.match(identity)
            self.review={"id":self.plan["id"],"digest":self.plan["digest"],"nonce":secrets.token_hex(24),
                         "started":self.clock(),"completed":False}
            return {"nonce":self.review["nonce"]}
    def match(self,value):
        if any(value.get(k)!=self.plan.get(k) for k in ("id","digest")): raise ValueError("Preview changed")
    def complete(self,value):
        with self.lock:
            self.match(value)
            if not self.review or value.get("nonce")!=self.review["nonce"] or self.clock()-self.review["started"]<self.plan["duration"]:
                raise ValueError("Entire current segment must play first")
            self.review["completed"]=True
    def status(self):
        with self.lock: return dict(self.review or {},completed=bool(self.review and self.review["completed"]))

def serve(port,token):
    state=Preview()
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def reply(self,value,code=200,kind="application/json"):
            raw=value.encode() if isinstance(value,str) else json.dumps(value,allow_nan=False).encode()
            self.send_response(code); self.send_header("Content-Type",kind); self.send_header("Cache-Control","no-store"); self.end_headers(); self.wfile.write(raw)
        def do_GET(self):
            if self.path=="/": return self.reply(HTML,kind="text/html")
            if self.headers.get("Authorization")!=token: return self.reply({"error":"Unauthorized"},403)
            if self.path=="/plan": return self.reply(state.plan)
            if self.path=="/status": return self.reply(state.status())
            return self.reply({"error":"Not found"},404)
        def do_POST(self):
            if self.headers.get("Authorization")!=token: return self.reply({"error":"Unauthorized"},403)
            try:
                length=int(self.headers.get("Content-Length","0"))
                if not 0<length<1024*1024: raise ValueError("Preview payload too large")
                value=json.loads(self.rfile.read(length))
                if self.path=="/plan": state.load(value); result={"ok":True}
                elif self.path=="/begin": result=state.begin(value)
                elif self.path=="/complete": state.complete(value); result=state.status()
                else: return self.reply({"error":"Not found"},404)
                self.reply(result)
            except (ValueError,KeyError,TypeError) as e: self.reply({"error":str(e)},400)
    server=ThreadingHTTPServer(("127.0.0.1",port),Handler)
    print("POLICY_PREVIEW_READY",flush=True);server.serve_forever()
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--port",type=int,default=8012);p.add_argument("--token",required=True)
    a=p.parse_args();serve(a.port,a.token)
