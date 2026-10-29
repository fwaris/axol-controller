"""Loopback-only inference. No SDK, robot credentials or motor authority."""
import base64, io, json, threading, time, urllib.request, uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np
from PIL import Image

def infer(value):
    from preprocess import prepare
    state=np.asarray(value["state"],dtype=np.float32)
    if state.shape!=(16,) or not np.isfinite(state).all(): raise ValueError("16 finite measured channels required")
    task=value["task"]
    if not isinstance(task,str) or not 1<=len(task.strip())<=1000: raise ValueError("Task required")
    images=value["images"]
    if set(images)!={"head_left","head_right","left_wrist","right_wrist"}: raise ValueError("All four views required")
    views=[]
    for name in ("head_left","head_right","left_wrist","right_wrist"):
        im=Image.open(io.BytesIO(base64.b64decode(images[name],validate=True)))
        if im.format!="PNG" or im.size!=(960,600): raise ValueError("Four native 960x600 PNG views required")
        views.append(np.asarray(im.convert("RGB")))
    frame,prompt,image_size=prepare(views,task)
    png=io.BytesIO();Image.fromarray(frame).save(png,format="PNG")
    prompt=json.dumps(prompt)
    extra=dict(axol_state=state.tolist(),domain_id=33,raw_action_dim=16,action_chunk_size=32,
        action_mode="policy",image_size=image_size,action_start_frame_offset=0,
        use_system_prompt=False,use_resolution_template=False,use_duration_template=False,guardrails=False,
        num_inference_steps=16,guidance_scale=1.5,flow_shift=5.,seed=42)
    fields=dict(model="axol-cosmos-edge",prompt=prompt,num_frames=33,fps=15,size="320x192",
                num_inference_steps=16,guidance_scale=1.5,flow_shift=5.,seed=42,extra_params=json.dumps(extra))
    boundary="axol-"+uuid.uuid4().hex;chunks=[]
    for key,item in fields.items():
        chunks.append(f'--{boundary}\r\nContent-Disposition: form-data; name="{key}"\r\n\r\n{item}\r\n'.encode())
    chunks.extend([f'--{boundary}\r\nContent-Disposition: form-data; name="input_reference"; filename="observation.png"\r\nContent-Type: image/png\r\n\r\n'.encode(),
                   png.getvalue(),f"\r\n--{boundary}--\r\n".encode()])
    req=urllib.request.Request("http://127.0.0.1:8000/v1/videos",data=b"".join(chunks),
            headers={"Content-Type":"multipart/form-data; boundary="+boundary})
    with urllib.request.urlopen(req,timeout=45) as r: job=json.load(r)
    deadline=time.monotonic()+45
    while job.get("status") not in ("completed","failed","cancelled"):
        if time.monotonic()>deadline: raise TimeoutError("Inference expired")
        time.sleep(.2)
        with urllib.request.urlopen("http://127.0.0.1:8000/v1/videos/"+job["id"],timeout=5) as r: job=json.load(r)
    if job["status"]!="completed": raise ValueError("Inference failed: "+str(job.get("error",job["status"])))
    raw=job.get("action")
    data=np.asarray(raw["data"] if isinstance(raw,dict) else raw,dtype=np.float32).reshape(-1,16)
    if data.shape!=(32,16) or not np.isfinite(data).all(): raise ValueError("Invalid policy output")
    return dict(actions=data.tolist(),model="local-v1/iter_000001000",hardware_execution=False)

if __name__=="__main__":
    gate=threading.Lock()
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def reply(self,value,status=200):
            raw=json.dumps(value,allow_nan=False).encode();self.send_response(status);self.send_header("Content-Type","application/json");self.end_headers();self.wfile.write(raw)
        def do_GET(self):
            if self.path!="/health": return self.reply({"error":"Not found"},404)
            try:
                with urllib.request.urlopen("http://127.0.0.1:8000/health",timeout=2): pass
                self.reply({"ready":True,"checkpoint":"local-v1/iter_000001000"})
            except Exception: self.reply({"ready":False},503)
        def do_POST(self):
            if self.path!="/predict": return self.reply({"error":"Not found"},404)
            if not gate.acquire(blocking=False): return self.reply({"error":"Inference busy"},409)
            try:
                count=int(self.headers.get("Content-Length","0"))
                if not 0<count<=16*1024*1024: raise ValueError("Observation too large")
                self.reply(infer(json.loads(self.rfile.read(count))))
            except Exception as e: self.reply({"error":str(e)},400)
            finally: gate.release()
    ThreadingHTTPServer(("0.0.0.0",8011),Handler).serve_forever()
