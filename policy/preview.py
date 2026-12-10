"""Loopback kinematic preview, no motor SDK, SSH, or robot command channel."""
import argparse, hashlib, json, secrets, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HTML = Path(__file__).with_name("preview.html").read_text(encoding="utf-8")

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
