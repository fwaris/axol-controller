"""Route a supervised pinned QUIC peer to the existing authenticated local adapters."""
import argparse
from contextlib import contextmanager
import tempfile
import asyncio
from collections import deque
import json
import os
from pathlib import Path
import struct
import sys

from livekit_bridge import Bridge
from rtc_wire import Reassembly, encode

HEADER = struct.Struct("<BHBI")


class Lane(Bridge):
    def __init__(self, purpose, base_port, transmit, stopped):
        self.purpose = purpose
        self.base_port = base_port
        self.transmit = transmit
        self.stopped = stopped
        self.assembler = Reassembly()
        self.incoming = asyncio.Queue(maxsize=128)
        self.streams = {}
        self.sequences = {}
        self.plan_streams = set()
        self.closed = deque(maxlen=64)
        self.tasks = set()
        self.video_transport = "quic_v1"
        self.frame_count = 0

    async def next_fragment(self):
        packet = await self.incoming.get()
        if self.purpose == "bulk":
            # Reliable receipt for local dequeue, not trajectory acceptance.
            await self.transmit(10, bytes([0xAC]))
        return packet

    def status(self, stage, code=None):
        if code:
            print(f"QUIC {self.purpose} {stage} {code}", file=sys.stderr, flush=True)

    async def send(self, stream, kind, payload=b"", binary=False, lossy=False):
        channel = {"control": 2, "bulk": 10, "media": 12}[self.purpose]
        path=self.streams.get(stream,(None,None))[0]
        if path=="/task-plan":
            self.plan_streams.add(stream)
        if stream in self.plan_streams:
            channel=8
            if kind==3:self.plan_streams.discard(stream)
        if self.purpose=="control" and path=="/arms" and kind==2 and not binary and len(payload)<=8000:
            try:
                reply = json.loads(payload)
                event = reply.get("policy") if isinstance(reply, dict) else None
                if isinstance(event, dict) and event.get("kind") == "task_observation":
                    channel = 5
            except (ValueError,AttributeError):
                pass
        if self.purpose == "media" and kind == 2 and binary:
            channel = 6
        if self.purpose == "control" and lossy:
            channel = 4
        seq = self.sequences.get(stream, 0) + 1
        self.sequences[stream] = seq
        for part in encode(stream, seq, kind, payload, binary):
            await self.transmit(channel, part)


@contextmanager
def session_profile(path, controller_port):
    if controller_port is None:
        yield path
        return
    if type(controller_port) is not int or not 1 <= controller_port <= 65535:
        raise ValueError("Invalid QUIC controller source port")
    document = json.loads(path.read_bytes())
    peer = document["peer"]
    address, _, _ = peer["peer"].rpartition(":")
    peer["peer"] = f"{address}:{controller_port}"
    with tempfile.TemporaryDirectory(dir=path.parent) as directory:
        session = Path(directory) / "peer.json"
        session.write_text(json.dumps(document))
        yield session


async def serve(base_port, controller_port=None):
    root = Path(__file__).resolve().parent / "quic"
    profile = root / "peer.json"
    config = json.loads(profile.read_text())["peer"]
    if config.get("robot") is not True or config["authentication"].get("mode") != "mutual-tls":
        raise ValueError("Jetson requires a pinned robot profile")
    nonce = (await asyncio.to_thread(sys.stdin.buffer.readline, 128)).strip()
    if len(nonce) != 32 or any(c not in b"0123456789abcdef" for c in nonce):
        raise ValueError("invalid session binding")
    binding = b"AXOL-QUIC-2 " + nonce
    with session_profile(profile, controller_port) as selected:
        await serve_peer(root, selected, base_port, binding)


async def serve_peer(root, profile, base_port, binding):
    native = await asyncio.create_subprocess_exec(str(root/"axol_peer"),str(profile),
        stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
        env=dict(os.environ,LD_LIBRARY_PATH=str(root)))
    stopped = asyncio.Event()
    gate = asyncio.Lock()
    async def transmit(channel, data):
        async with gate:
            native.stdin.write(HEADER.pack(1,channel,0,len(data))+data)
            await native.stdin.drain()
    async def receive():
        while True:
            kind,channel,_,length = HEADER.unpack(await native.stdout.readexactly(8))
            if length>524288: raise ValueError("oversized peer record")
            data = await native.stdout.readexactly(length)
            if kind != 3: return kind,channel,data

    lanes = {p: Lane(p,base_port,transmit,stopped) for p in ("control","media","bulk")}
    async def pump():
        while True:
            kind,ch,data = await receive()
            if kind != 1: raise ValueError("unexpected QUIC pipe message")
            lane = {1:"control",3:"control",7:"bulk",9:"bulk",11:"media"}[ch]
            lanes[lane].incoming.put_nowait(data)
    listener = None
    workers = []
    try:
        if await asyncio.wait_for(receive(),20) != (2,0,b""):
            raise ValueError("QUIC startup failed")
        if await asyncio.wait_for(receive(),10) != (1,1,binding):
            raise ValueError("QUIC session binding mismatch")
        await transmit(2,binding)
        bulk = lanes["bulk"]
        listener = await asyncio.start_server(lambda r,w:bulk.spawn(bulk.planner(r,w)), "127.0.0.1",0)
        workers = [asyncio.create_task(l.dispatch()) for l in lanes.values()]
        workers += [asyncio.create_task(pump()), asyncio.create_task(stopped.wait())]
        print("QUIC_READY "+str(listener.sockets[0].getsockname()[1]), flush=True)
        done,_ = await asyncio.wait(workers,return_when=asyncio.FIRST_COMPLETED)
        for task in done: task.result()
    finally:
        if listener:
            listener.close()
            await listener.wait_closed()
        for lane in lanes.values(): workers.extend(lane.tasks)
        for task in workers: task.cancel()
        await asyncio.gather(*workers,return_exceptions=True)
        native.stdin.close()
        try: await asyncio.wait_for(native.wait(),2)
        except asyncio.TimeoutError:
            native.kill()
            await native.wait()


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--base-port",type=int,required=True)
    parser.add_argument("--controller-port", type=int)
    args = parser.parse_args()
    try:
        asyncio.run(serve(args.base_port, args.controller_port))
    except asyncio.IncompleteReadError:
        sys.exit("QUIC peer connection ended")

