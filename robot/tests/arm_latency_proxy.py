"""Test-only bounded websocket delay; authority/control paths stay separate."""
import argparse
import asyncio
import json
from websockets.asyncio.client import connect
from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

async def main(args):
    async def peer(downstream):
        path=downstream.request.path
        if path not in ('/arms','/authority'):
            await downstream.close(1008);return
        authority=path=='/authority'
        status_sequences=set()
        async with connect(f'ws://127.0.0.1:{args.upstream}{path}',max_size=2**20,max_queue=1) as upstream:
            async def delayed(source,target,delay):
                pending=asyncio.Queue(maxsize=32)
                async def reader():
                    async for data in source:
                        packet_delay=delay
                        if not authority and args.status_reply_delay is not None:
                            value=json.loads(data)
                            sequence=value.get('sequence')
                            if source is downstream and value.get('kind')=='status':status_sequences.add(sequence)
                            elif source is upstream and sequence in status_sequences:
                                status_sequences.discard(sequence)
                                if value.get('status',{}).get('phase')=='moving':packet_delay=args.status_reply_delay
                        await pending.put((asyncio.get_running_loop().time()+packet_delay,data))
                async def writer():
                    while True:
                        deadline,data=await pending.get()
                        await asyncio.sleep(max(0,deadline-asyncio.get_running_loop().time()))
                        await target.send(data)
                tasks=[asyncio.create_task(reader()),asyncio.create_task(writer())]
                try:
                    done,_=await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
                    for task in done:await task
                finally:
                    for task in tasks:task.cancel()
                    await asyncio.gather(*tasks,return_exceptions=True)
            tasks=[asyncio.create_task(delayed(downstream,upstream,args.authority_delay if authority else 0.)),
                   asyncio.create_task(delayed(upstream,downstream,args.authority_delay if authority else args.reply_delay))]
            try:await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
            except ConnectionClosed:pass
            finally:
                for task in tasks:task.cancel()
                await asyncio.gather(*tasks,return_exceptions=True)
    async with serve(peer,'127.0.0.1',args.port,max_size=2**20,max_queue=1):
        print('READY delayed arm proxy',flush=True)
        await asyncio.Future()

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,required=True)
    parser.add_argument('--upstream',type=int,required=True)
    parser.add_argument('--reply-delay',type=float,default=.35)
    parser.add_argument('--authority-delay',type=float,default=.14)
    parser.add_argument('--status-reply-delay',type=float)
    asyncio.run(main(parser.parse_args()))
