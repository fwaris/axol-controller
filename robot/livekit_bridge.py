"""Isolated LiveKit transport worker. Never imports motor drivers or mints authority.

Existing loopback controllers still authenticate and validate every command.
Configuration and participant tokens arrive on stdin, not command-line arguments.
"""
import os
import argparse,asyncio,json,signal,struct,sys,time,uuid,threading
from pathlib import Path
from collections import deque
from urllib.parse import urlparse
from rtc_wire import Reassembly,encode,MAX_MESSAGE

_ERROR_CODES={message:code for code,message in (
    ('route','Unexpected LiveKit stream route'),('capacity','LiveKit stream capacity exceeded'),
    ('unknown_stream','Unknown LiveKit stream'),('closed_open','LiveKit stream closed while opening'),
    ('open_timeout','LiveKit local stream did not open'),('planner_binary','Binary planning stream required'),
    ('authority_size','Oversized authority packet'),('video_truncated','Truncated HEVC frame'),
    ('video_envelope','Invalid HEVC frame envelope'),('video_contract','Incompatible HEVC frame'),
    ('video_codec','H.265 publication negotiated a different codec; install the pinned FFI runtime'),
    ('fragment','Invalid LiveKit fragment'),('fragment_fields','Invalid LiveKit fragment fields'),
    ('fragment_sequence','LiveKit fragment sequence changed'),('fragment_capacity','Too many LiveKit streams'),
    ('reassembly_capacity','LiveKit reassembly capacity exceeded'))}

def failure_code(error):
    # Never print arbitrary exception text: SDK errors may contain bearer URLs.
    return _ERROR_CODES.get(str(error),type(error).__name__)

def require_hevc_publication(mime_type):
    # LocalTrackPublication is returned from AddTrack before SDP negotiation.
    # For a non-simulcast track its initial MIME may be empty. That is not a
    # negotiated VP8 fallback. The pinned pre-encoded source requests H.265 and
    # the desktop peer accepts H.265 only; decoded frames verify the media path.
    if mime_type and mime_type.lower()!='video/h265':
        raise ValueError('H.265 publication negotiated a different codec; install the pinned FFI runtime')

TOPOLOGY='single_room_separate_links_v1'

def validate_bootstrap(config):
    port = config.get('ice_udp_port')
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('Invalid controller ICE port')
    # Reject old multi-room launchers before joining or taking loopback ownership.
    if (config.get('version')!=2 or config.get('topology')!=TOPOLOGY
        or not isinstance(config.get('room'),str) or not config['room']
        or config['room']!=config.get('room_prefix')):
        raise ValueError('Matching single-room LiveKit bootstrap required')


def route(path,purpose,base_port):
    routes={
        '/control':('control',base_port),'/arms':('control',base_port+2),
        '/authority':('control',base_port+2),'/task-plan':('bulk',base_port+2),
        '/stream':('media',base_port+1),'/policy':('bulk',base_port+1),'/depth':('bulk',base_port+1)}
    expected,port=routes.get(path,(None,None))
    if expected!=purpose:raise ValueError('Unexpected LiveKit stream route')
    return f'ws://127.0.0.1:{port}{path}'

class Bridge:
    def __init__(self,config,purpose,base_port):
        from livekit import rtc
        self.rtc=rtc;self.room=rtc.Room();self.config=config;self.purpose=purpose;self.base_port=base_port
        self.video_transport=config.get('encoded_video_transport','rtp_v1')
        if self.video_transport not in ('data_v1','rtp_v1'):raise ValueError('Unsupported encoded video transport')
        self.assembler=Reassembly();self.streams={};self.sequences={};self.tasks=set()
        self.incoming=asyncio.Queue(maxsize=64);self.stopped=asyncio.Event();self.send_lock=asyncio.Lock()
        self.remote=config['desktop_identity']+'-'+purpose
        self.source=None;self.video_track=None;self.listener=None
        self.frame_count=0
        self.closed=deque(maxlen=64)
        self.peer_ready=asyncio.Event()
        self.room.on('data_received',self.received)
        self.room.on('reconnecting',lambda *args:self.ended('reconnecting',*args))
        self.room.on('disconnected',lambda *args:self.ended('disconnected',*args))
        self.room.on('participant_disconnected',lambda participant:self.stopped.set() if participant.identity==self.remote else None)

    def status(self,stage,code=None):
        # One bounded numeric/status file per worker, never pixels or credentials.
        path=Path(__file__).with_name('livekit-'+self.purpose+'-status.json')
        value=dict(stage=stage,code=code,frames=self.frame_count,at=time.monotonic())
        try:
            temporary=path.with_suffix('.tmp')
            temporary.write_text(json.dumps(value),encoding='utf-8');temporary.replace(path)
        except OSError:pass

    def ended(self,event,*args):
        code=args[0] if args and type(args[0]) is int else None
        if not self.stopped.is_set():self.status(event,code)
        self.stopped.set()

    def spawn(self,coro):
        task=asyncio.create_task(coro);self.tasks.add(task)
        def finished(task):
            self.tasks.discard(task)
            if not task.cancelled() and task.exception() is not None:
                self.status('operation_failed',failure_code(task.exception()))
                print(f'LiveKit bridge operation failed: purpose={self.purpose} operation={coro.cr_code.co_name} code={failure_code(task.exception())}',file=sys.stderr,flush=True)
                self.stopped.set()
        task.add_done_callback(finished)
        return task

    def received(self,packet):
        if packet.topic not in ('axol.stream.v1','axol.ready.v1'):return
        if not packet.participant or packet.participant.identity!=self.remote:
            self.stopped.set();return
        if packet.topic=='axol.ready.v1':
            if bytes(packet.data)!=b'axol-ready-v1':self.stopped.set();return
            self.peer_ready.set();return
        try:self.incoming.put_nowait(bytes(packet.data))
        except asyncio.QueueFull:self.stopped.set()

    async def send(self,stream,kind,payload=b'',binary=False,lossy=False):
        sequence=self.sequences.get(stream,0)+1;self.sequences[stream]=sequence
        packets=list(encode(stream,sequence,kind,payload,binary))
        if lossy and (len(packets)!=1 or len(packets[0])>1200):raise ValueError('Oversized authority packet')
        async def publish():
            for packet in packets:
                await self.room.local_participant.publish_data(packet,reliable=not lossy,destination_identities=[self.remote],topic='axol.stream.v1')
        if lossy:await publish()
        else:
            async with self.send_lock:await publish()

    async def forward_video(self,packet):
        import hashlib
        if len(packet)<5:raise ValueError('Truncated HEVC frame')
        length=struct.unpack_from('<I',packet)[0]
        if not 1<=length<=32768 or len(packet)<=4+length:raise ValueError('Invalid HEVC frame envelope')
        header=packet[4:4+length];value=json.loads(header)
        if (value.get('version')!=2 or value.get('codec')!='hevc' or value.get('width')!=1920 or value.get('height')!=1200):
            raise ValueError('Incompatible HEVC frame')
        if self.source is None:
            self.source=self.rtc.EncodedVideoSource(1920,1200)
            track=self.rtc.LocalVideoTrack.create_video_track('axol-mosaic-h265',self.source)
            self.video_track=await self.room.local_participant.publish_track(track,self.rtc.TrackPublishOptions(
                video_codec=self.rtc.VideoCodec.H265,video_encoder=self.rtc.VideoEncoderBackend.ENCODER_BACKEND_PRE_ENCODED,simulcast=False,frame_metadata_features=[self.rtc.FrameMetadataFeature.FMF_USER_TIMESTAMP,self.rtc.FrameMetadataFeature.FMF_FRAME_ID,self.rtc.FrameMetadataFeature.FMF_USER_DATA]))
            require_hevc_publication(self.video_track.mime_type)
            self.status('video_published','pending' if not self.video_track.mime_type else 'h265')
        sequence=value['frame_id']
        if not isinstance(sequence,int) or not 1<=sequence<=0xffffffff:raise ValueError('Native frame identity outside bounds')
        binding=uuid.UUID(value['generation']).bytes_le+hashlib.sha256(header).digest()
        metadata=self.rtc.FrameMetadata(frame_id=sequence,user_timestamp=int(value['sent_at']*1_000_000),user_data=binding)
        await self.room.local_participant.publish_data(header,reliable=True,
            destination_identities=[self.config['desktop_identity']+'-video'],topic='axol.video.frame.v1')
        data=packet[4+length:]
        frame=self.rtc.EncodedVideoFrame(data,1920,1200,self.rtc.VideoCodec.H265,
            self.rtc.EncodedFrameType.ENCODED_FRAME_KEY if value['keyframe'] else self.rtc.EncodedFrameType.ENCODED_FRAME_DELTA,
            int(value['sent_at']*1_000_000),metadata=metadata)
        if self.frame_count==0:self.status('first_frame_submit')
        if not self.source.capture_frame(frame):raise ValueError('Native H.265 source rejected frame')
        self.frame_count+=1
        if self.frame_count==1 or self.frame_count%100==0:self.status('frames_sent')

    async def websocket(self,stream,path):
        from websockets.asyncio.client import connect
        from websockets.exceptions import ConnectionClosed
        try:
            if path == '/authority' and os.environ.get('AXOL_AUTHORITY_SOCKET'):
                reader, writer = await asyncio.open_unix_connection(os.environ['AXOL_AUTHORITY_SOCKET'], limit=8192)
                self.streams[stream] = (path, writer)
                try:
                    while reply := await reader.readline():
                        await self.send(stream, 2, reply.rstrip(b'\n'), False, False)
                finally:
                    writer.close()
                    await writer.wait_closed()
                return
            async with connect(route(path,self.purpose,self.base_port),max_size=MAX_MESSAGE,max_queue=2,compression=None) as socket:
                self.streams[stream]=(path,socket)
                first=True
                async for payload in socket:
                    await self.forward_payload(stream,path,payload,first)
                    first=False
        except ConnectionClosed as error:
            if path == '/stream':
                received = getattr(error, 'rcvd', None)
                self.status('viewer_closed', getattr(received, 'code', None))
            elif path != '/task-plan':
                raise
        finally:
            self.streams.pop(stream,None)
            self.closed.append(stream)
            await self.send(stream,3)
            self.sequences.pop(stream,None)

    async def forward_payload(self,stream,path,payload,first):
        binary=isinstance(payload,bytes)
        if path=='/stream' and binary and self.video_transport=='rtp_v1':
            await self.forward_video(payload)
        else:
            # Preserve the exact length-prefixed HEVC access unit and metadata.
            # Its existing camera-server receipt window bounds frames in flight.
            await self.send(stream,2,payload if binary else payload.encode(),binary,False)
            if path=='/stream' and binary:
                self.frame_count+=1
                if self.frame_count==1 or self.frame_count%100==0:self.status('frames_sent')

    async def planner(self,reader,writer):
        stream=str(uuid.uuid4());self.streams[stream]=('/planner',writer)
        try:
            await self.send(stream,1,b'/planner')
            while data:=await reader.read(8192):await self.send(stream,2,data,True)
        finally:
            self.streams.pop(stream,None);writer.close();await writer.wait_closed()
            await self.send(stream,3);self.sequences.pop(stream,None)

    async def next_fragment(self):
        return await self.incoming.get()

    async def dispatch(self):
        from websockets.exceptions import ConnectionClosed
        while not self.stopped.is_set():
            completed=self.assembler.accept(await self.next_fragment())
            if completed is None:continue
            stream,kind,binary,data=completed
            arrived=time.monotonic()
            if kind==1:
                path=data.decode('utf-8');route(path,self.purpose,self.base_port)
                if len(self.streams)>=16 or stream in self.streams:raise ValueError('LiveKit stream capacity exceeded')
                self.streams[stream]=(path,None)
                self.spawn(self.websocket(stream,path))
            elif kind==2:
                current=self.streams.get(stream)
                if current is None and stream in self.closed:continue
                if current is None:raise ValueError('Unknown LiveKit stream')
                path,socket=current
                # Open and its first data may arrive in one event-loop turn.
                began=time.monotonic()
                while socket is None and time.monotonic()-began<3:
                    await asyncio.sleep(.001)
                    current=self.streams.get(stream)
                    if current is None:
                        if path in ('/task-plan','/stream') and stream in self.closed:
                            break
                        raise ValueError('LiveKit stream closed while opening')
                    path,socket=current
                if current is None:
                    continue
                if socket is None:raise ValueError('LiveKit local stream did not open')
                if path == '/authority' and os.environ.get('AXOL_AUTHORITY_SOCKET'):
                    if binary or len(data) > 2048:
                        raise ValueError('Invalid authority frame')
                    packet = json.loads(data)
                    packet['bridge_received_s'] = arrived
                    socket.write(json.dumps(packet, allow_nan=False).encode() + b'\n')
                    await socket.drain()
                elif path=='/planner':
                    if not binary:raise ValueError('Binary planning stream required')
                    socket.write(data);await socket.drain()
                else:
                    if path=='/stream' and not binary and self.video_transport in ('rtp_v1','quic_v1'):
                        hello=json.loads(data)
                        if hello.get('kind')=='hello':
                            hello['delivery']='rtp' if self.video_transport=='rtp_v1' else 'quic'
                            data=json.dumps(hello,separators=(',',':')).encode()
                    try:
                        await socket.send(data if binary else data.decode('utf-8'))
                    except ConnectionClosed:
                        # A rejected upload may close locally while its final data
                        # is in flight. The websocket worker owns stream teardown.
                        if path not in ('/task-plan','/stream'):
                            raise
            elif kind==3:
                current=self.streams.pop(stream,None)
                if current:
                    path,socket=current
                    if socket is not None:
                        if isinstance(socket, asyncio.StreamWriter):socket.close()
                        else:await socket.close()

    async def run(self):
        identity=self.config['robot_identity']+'-'+self.purpose
        # Keep discovery on the existing private SFU listener. No public STUN
        # defaults or separate TURN/STUN deployment are needed for host ICE.
        host=urlparse(self.config['server']).hostname
        port=self.config['ice_udp_port']

        rtc_config=self.rtc.RtcConfiguration(ice_servers=[self.rtc.IceServer(urls=[f'stun:{host}:{port}'])])
        await self.room.connect(self.config['server'],self.config['robot_tokens'][self.purpose],self.rtc.RoomOptions(auto_subscribe=False,rtc_config=rtc_config))
        if self.room.local_participant.identity!=identity or self.room.name!=self.config['room']:
            raise ValueError('LiveKit room or participant identity changed')
        # Signaling and data travel independently. Wait for the desktop to
        # acknowledge our authenticated participant before publishing data.
        await asyncio.wait_for(self.peer_ready.wait(),10)
        port=0
        if self.purpose=='bulk':
            self.listener=await asyncio.start_server(lambda r,w:self.spawn(self.planner(r,w)),'127.0.0.1',0)
            port=self.listener.sockets[0].getsockname()[1]
        print('LIVEKIT_READY '+json.dumps(dict(purpose=self.purpose,planner_port=port,room=self.config['room'])),flush=True)
        self.status('ready')
        self.spawn(self.dispatch())
        try:await self.stopped.wait()
        finally:
            if self.listener:self.listener.close();await self.listener.wait_closed()
            for task in list(self.tasks):task.cancel()
            await asyncio.gather(*self.tasks,return_exceptions=True)
            for path,socket in list(self.streams.values()):
                if socket is not None:
                    if isinstance(socket, asyncio.StreamWriter):socket.close()
                    else:await socket.close()
            await self.room.disconnect()

async def main():
    parser=argparse.ArgumentParser();parser.add_argument('--purpose',choices=['control','media','bulk'],required=True);parser.add_argument('--base-port',type=int,required=True)
    args=parser.parse_args();line=sys.stdin.readline(32768)
    config=json.loads(line)
    if len(line)>32767:raise ValueError('Invalid LiveKit bootstrap')
    validate_bootstrap(config)
    bridge=Bridge(config,args.purpose,args.base_port)
    loop=asyncio.get_running_loop()
    def parent_closed():
        sys.stdin.buffer.raw.read(1)
        loop.call_soon_threadsafe(bridge.stopped.set)
    threading.Thread(target=parent_closed,daemon=True).start()
    for sig in (signal.SIGTERM,signal.SIGINT):
        try:loop.add_signal_handler(sig,bridge.stopped.set)
        except NotImplementedError:pass
    await bridge.run()

if __name__=='__main__':asyncio.run(main())
