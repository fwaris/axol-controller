"""Recorded, real HEVC access units with capture-time metadata."""
import asyncio,json,struct,sys,time
from pathlib import Path
from websockets.asyncio.server import serve
ROOT=Path(__file__).resolve().parents[2]/"tests/Axol.Client.Tests/Assets/Video"
DATA=(ROOT/"stream.hevc").read_bytes()
PACKETS=json.loads((ROOT/"packets.json").read_text())
GEN="00000000-0000-0000-0000-000000000010"
DROPPED=False
REPEATED_DROPS=0
async def handle(socket):
    global DROPPED,REPEATED_DROPS
    hello=json.loads(await socket.recv())
    skip=hello.get("token")=="skip"
    clock_proof=None
    await socket.send(json.dumps(dict(supported=True,version=2,clock_version=1,clock=time.monotonic()-(10. if hello.get('token')=='clock_drift' else 0.))))
    async def drain():
        nonlocal clock_proof
        async for raw in socket:
            ack=json.loads(raw)
            clock_proof=dict(frame_id=ack['frame_id'],clock=time.monotonic())
    receiver=asyncio.create_task(drain())
    frame_id=0
    while True:
        for packet in PACKETS:
            frame_id+=1
            if hello.get('token')=='disconnect_once' and not DROPPED and frame_id==3:
                DROPPED=True
                receiver.cancel()
                await socket.close(1011,'Fixture transient link loss')
                return
            if hello.get('token')=='disconnect_repeated' and REPEATED_DROPS<5 and frame_id==35:
                REPEATED_DROPS+=1
                receiver.cancel()
                await socket.close(1011,'Fixture recovered link hiccup')
                return
            if skip and frame_id==3:
                frame_id+=1
            seen=time.monotonic()-(1.2 if hello.get('token')=='inspection_late_first' and frame_id==1 else 0.)
            cameras=[dict(slot=slot,source_id=f"00000000-0000-0000-0000-{index:012d}",sequence=frame_id,seen=seen,latest_seen=seen,stream_generation=GEN,frame_id=frame_id,native_sequence=frame_id) for index,slot in enumerate(("overhead","left_arm","right_arm"),1)]
            header=json.dumps(dict(version=2,codec="hevc",width=1920,height=1200,generation=GEN,frame_id=frame_id,keyframe="K" in packet['flags'],sent_at=time.monotonic(),clock_proof=clock_proof,cameras=cameras,feeds=[dict(slot=c['slot'],serial=str(i),status="live") for i,c in enumerate(cameras)],age_ms=int((time.monotonic()-seen)*1000))).encode()
            await socket.send(struct.pack('<I',len(header))+header+DATA[int(packet['pos']):int(packet['pos'])+int(packet['size'])])
            await asyncio.sleep(.1)
async def main():
    async with serve(handle,"127.0.0.1",int(sys.argv[1])):
        print("VIDEO_READY HEVC fixture",flush=True)
        await asyncio.Future()
asyncio.run(main())
