"""Loopback-only test fixture requiring exactly one bounded three-camera burst."""
import asyncio
import json
import struct
import sys

from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

SLOTS = ("overhead", "left_arm", "right_arm")


async def handle(socket):
    try:
        hello = json.loads(await asyncio.wait_for(socket.recv(), 2))
        if hello != {"version": 1, "kind": "hello", "token": "simulation"}:
            await socket.close(1008, "Invalid test handshake")
            return
        if socket.request.path == "/stream":
            await socket.send(json.dumps(dict(supported=False)))
            return
        sequence = 0
        while True:
            # A sequential client stalls here. No fourth request is allowed
            # before the three replies, so an unbounded sender also fails.
            for _ in SLOTS:
                if json.loads(await asyncio.wait_for(socket.recv(), 1)) != {"kind": "next"}:
                    raise ValueError("Expected camera request")
            try:
                await asyncio.wait_for(socket.recv(), .03)
            except asyncio.TimeoutError:
                pass
            else:
                await socket.close(1008, "More than three requests in flight")
                return
            await asyncio.sleep(.25)
            sequence += 1
            for slot in SLOTS:
                header = json.dumps({
                    "version": 1,
                    "feeds": [dict(slot=name, serial=str(index), status="live", detail="Test feed")
                              for index, name in enumerate(SLOTS)],
                    "frame": dict(slot=slot, sequence=sequence, width=480, height=300, age_ms=0),
                }).encode()
                await socket.send(struct.pack("<I", len(header)) + header + b"\xff\xd8\xff\xd9")
    except (ConnectionClosed, asyncio.TimeoutError, ValueError):
        pass


async def main():
    async with serve(handle, "127.0.0.1", int(sys.argv[1]), max_size=4096, max_queue=4):
        print("VIDEO_READY pipeline fixture", flush=True)
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
