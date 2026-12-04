import unittest,uuid,struct,sys,types,tempfile,json
from unittest.mock import patch,AsyncMock
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rtc_wire import encode,Reassembly,HEADER
from rtc_hevc import attach,MARKER
from livekit_bridge import route,Bridge,failure_code,require_hevc_publication

class LiveKitTransportTests(unittest.TestCase):
    def test_latest_worker_status_is_bounded_and_contains_only_machine_fields(self):
        bridge=self.make_bridge();bridge.frame_count=100
        with tempfile.TemporaryDirectory() as folder,patch('livekit_bridge.__file__',str(Path(folder)/'bridge.py')):
            for stage in ('ready','first_frame_submit','frames_sent'):
                bridge.status(stage)
            files=list(Path(folder).iterdir());self.assertEqual(1,len(files))
            value=json.loads(files[0].read_text())
            self.assertEqual({'stage','code','frames','at'},set(value))
            self.assertEqual('frames_sent',value['stage'])
            self.assertEqual(100,value['frames'])
    def test_initial_empty_track_metadata_is_not_a_negotiated_codec_mismatch(self):
        for mime in ('','video/h265','video/H265'):require_hevc_publication(mime)
        for mime in ('video/VP8','video/H264','video/AV1'):
            with self.subTest(mime=mime),self.assertRaisesRegex(ValueError,'different codec'):
                require_hevc_publication(mime)
    def test_diagnostics_identify_known_failures_without_bearer_urls_or_payloads(self):
        self.assertEqual('unknown_stream',failure_code(ValueError('Unknown LiveKit stream')))
        self.assertEqual('video_codec',failure_code(ValueError('H.265 publication negotiated a different codec; install the pinned FFI runtime')))
        self.assertEqual('ValueError',failure_code(ValueError('https://private/?access_token=secret image=private')))

    def test_binary_fragments_preserve_payload_and_cross_language_uuid_order(self):
        identity=uuid.UUID('12345678-1234-1234-1234-123456789abc')
        payload=bytes(i%251 for i in range(100000));packets=list(encode(identity,42,2,payload,True))
        self.assertEqual(0x78,packets[0][4]);reader=Reassembly()
        for packet in packets:
            self.assertLessEqual(len(packet),8224);result=reader.accept(packet)
        self.assertEqual((str(identity),2,True,payload),result)
        self.assertEqual({},reader.parts)

    def test_reordered_changed_and_truncated_fragments_are_rejected(self):
        packets=list(encode(uuid.uuid4(),10,2,b'x'*20000,True))
        with self.assertRaises(ValueError):Reassembly().accept(packets[1])
        reader=Reassembly();reader.accept(packets[0]);bad=bytearray(packets[1]);bad[20]=11
        with self.assertRaises(ValueError):reader.accept(bytes(bad))
        with self.assertRaises(ValueError):Reassembly().accept(packets[0][:-1])
        with self.assertRaises(ValueError):Reassembly().accept(b'\x01')

    def test_routes_cannot_cross_control_media_or_bulk_isolation(self):
        self.assertEqual('ws://127.0.0.1:8768/authority',route('/authority','control',8766))
        self.assertEqual('ws://127.0.0.1:8768/task-plan',route('/task-plan','bulk',8766))
        for path,purpose in [('/authority','bulk'),('/task-plan','control'),('/stream','control'),('/anything','bulk')]:
            with self.assertRaises(ValueError):route(path,purpose,8766)

    def test_sei_keeps_coded_pixels_and_escapes_start_code_patterns(self):
        image=b'\x00\x00\x00\x01\x26\x01\xff'
        metadata=b'{"frame_id":42,"binary":"\x00\x00\x01"}'
        result=attach(image,metadata)
        self.assertTrue(result.endswith(image))
        self.assertIn(b'\x00\x00\x03\x01',result)
        self.assertIn(MARKER,result)
        with self.assertRaises(ValueError):attach(image,b'x'*32769)

    def make_bridge(self):
        room=types.SimpleNamespace(on=lambda *_:None)
        rtc=types.SimpleNamespace(Room=lambda:room)
        with patch.dict(sys.modules,{'livekit':types.SimpleNamespace(rtc=rtc)}):
            return Bridge({'desktop_identity':'desktop-session'},'bulk',8766)

    def test_peer_ready_requires_the_authenticated_desktop_and_exact_version(self):
        bridge=self.make_bridge()
        packet=types.SimpleNamespace(topic='axol.ready.v1',data=b'axol-ready-v1',
            participant=types.SimpleNamespace(identity='desktop-session-bulk'))
        bridge.received(packet)
        self.assertTrue(bridge.peer_ready.is_set())
        self.assertFalse(bridge.stopped.is_set())
        self.assertTrue(bridge.incoming.empty(),'Readiness is not an application/motion message')
        for identity,payload in [('other',b'axol-ready-v1'),('desktop-session-bulk',b'old-version')]:
            bridge=self.make_bridge();packet.participant.identity=identity;packet.data=payload
            bridge.received(packet)
            self.assertTrue(bridge.stopped.is_set())
            self.assertFalse(bridge.peer_ready.is_set())

    def test_control_ingress_is_bounded_and_foreign_data_revokes_the_link(self):
        bridge=self.make_bridge()
        packet=types.SimpleNamespace(topic='axol.stream.v1',data=b'x',
            participant=types.SimpleNamespace(identity='desktop-session-bulk'))
        for _ in range(64):bridge.received(packet)
        self.assertFalse(bridge.stopped.is_set())
        bridge.received(packet)
        self.assertTrue(bridge.stopped.is_set())
        bridge=self.make_bridge();packet.participant.identity='other'
        bridge.received(packet)
        self.assertTrue(bridge.stopped.is_set())
        self.assertTrue(bridge.incoming.empty())

class EncodedMediaDataTests(unittest.IsolatedAsyncioTestCase):
    def bridge(self):
        room=types.SimpleNamespace(on=lambda *_:None)
        rtc=types.SimpleNamespace(Room=lambda:room)
        with patch.dict(sys.modules,{'livekit':types.SimpleNamespace(rtc=rtc)}):
            return Bridge({'desktop_identity':'desktop-session','encoded_video_transport':'data_v1'},'media',8766)

    async def test_encoded_media_preserves_pixels_metadata_and_uses_isolated_reliable_fragments(self):
        bridge=self.bridge();bridge.send=AsyncMock();bridge.status=lambda *_:None
        bridge.forward_video=AsyncMock(side_effect=AssertionError('RTP publication must not run'))
        packet=struct.pack('<I',12)+b'{"frame":42}'+b'\0\0\0\1\x26\x01'+b'x'*100000
        stream=str(uuid.uuid4())
        await bridge.forward_payload(stream,'/stream',packet,False)
        bridge.send.assert_awaited_once_with(stream,2,packet,True,False)
        bridge.forward_video.assert_not_called()
        self.assertEqual(1,bridge.frame_count)
        reader=Reassembly()
        for fragment in encode(stream,1,2,packet,True):result=reader.accept(fragment)
        self.assertEqual((stream,2,True,packet),result)

    async def test_video_data_does_not_change_reliable_handshake_or_reliable_authority(self):
        bridge=self.bridge();bridge.send=AsyncMock()
        stream=str(uuid.uuid4())
        await bridge.forward_payload(stream,'/authority','hello',True)
        await bridge.forward_payload(stream,'/authority','renew',False)
        self.assertEqual((stream,2,b'hello',False,False),bridge.send.await_args_list[0].args)
        self.assertEqual((stream,2,b'renew',False,False),bridge.send.await_args_list[1].args)


class NativeMediaTests(unittest.IsolatedAsyncioTestCase):
    def make(self,accepted=True):
        from types import SimpleNamespace as N
        room=N(on=lambda *_:None,local_participant=N(publish_data=AsyncMock()))
        rtc=N(Room=lambda:room,VideoCodec=N(H265=3),EncodedFrameType=N(ENCODED_FRAME_KEY=0,ENCODED_FRAME_DELTA=1),
            FrameMetadata=lambda **kw:N(**kw),EncodedVideoFrame=lambda *args,**kw:N(args=args,**kw))
        with patch.dict(sys.modules,{'livekit':N(rtc=rtc)}):
            bridge=Bridge({'desktop_identity':'desktop-session','encoded_video_transport':'rtp_v1'},'media',8766)
        bridge.source=N(capture_frame=lambda frame:accepted)
        bridge.status=lambda *_:None
        return bridge,room

    async def test_native_video_uses_rtp_pixels_and_exact_hashed_capture_header(self):
        import hashlib
        bridge,room=self.make()
        seen=[]
        bridge.source.capture_frame=lambda frame:seen.append(frame) or True
        generation=uuid.uuid4()
        header=json.dumps(dict(version=2,codec='hevc',width=1920,height=1200,generation=str(generation),frame_id=42,keyframe=True,sent_at=123.)).encode()
        pixels=b'\0\0\0\1\x26\1example'
        await bridge.forward_video(struct.pack('<I',len(header))+header+pixels)
        room.local_participant.publish_data.assert_awaited_once_with(header,reliable=True,destination_identities=['desktop-session-video'],topic='axol.video.frame.v1')
        self.assertEqual(pixels,seen[0].args[0])
        self.assertEqual(42,seen[0].metadata.frame_id)
        self.assertEqual(generation.bytes_le+hashlib.sha256(header).digest(),seen[0].metadata.user_data)
        self.assertEqual(1,bridge.frame_count)

    async def test_native_source_rejection_is_not_reported_as_sent(self):
        bridge,_=self.make(False)
        header=json.dumps(dict(version=2,codec='hevc',width=1920,height=1200,generation=str(uuid.uuid4()),frame_id=1,keyframe=True,sent_at=1.)).encode()
        with self.assertRaisesRegex(ValueError,'source rejected'):
            await bridge.forward_video(struct.pack('<I',len(header))+header+b'hevc')
        self.assertEqual(0,bridge.frame_count)



class SingleRoomBootstrapTests(unittest.TestCase):
    def test_all_participants_require_the_matching_single_room_contract(self):
        from livekit_bridge import validate_bootstrap
        valid=dict(version=2,ice_udp_port=17882,topology='single_room_separate_links_v1',room='axol-scoped',room_prefix='axol-scoped')
        validate_bootstrap(valid)
        for changes in (dict(ice_udp_port=None),dict(ice_udp_port=True),dict(ice_udp_port=65536),dict(version=1),dict(topology='multi_room'),dict(room='other'),dict(room=''),dict(room_prefix='other')):
            with self.subTest(changes=changes),self.assertRaises(ValueError):validate_bootstrap(dict(valid,**changes))

    def test_supervisor_binds_the_room_to_the_session_before_claiming_hardware(self):
        import io,session
        identity=uuid.uuid4().hex
        valid=dict(version=2,ice_udp_port=17882,topology='single_room_separate_links_v1',room='axol-'+identity,room_prefix='axol-'+identity,
            session=identity,server='ws://100.64.0.1:7880',robot_tokens=dict(control='c',media='m',bulk='b'))
        def authorize(config,tail='AXOL_START\n'):
            target={}
            result=session.authorize_stdin(io.StringIO('AXOL_LIVEKIT '+json.dumps(config)+'\n'+tail),io.StringIO(),livekit=target)
            return result,target
        result,target=authorize(valid)
        self.assertTrue(result);self.assertEqual(valid,target)
        self.assertFalse(authorize(valid,'AXOL_STOP\n')[0])
        for changes in (dict(version=1),dict(room='axol-old'),dict(room_prefix='axol-other'),dict(topology='multi_room')):
            with self.subTest(changes=changes),self.assertRaises(ValueError):authorize(dict(valid,**changes))

if __name__=='__main__':unittest.main()
