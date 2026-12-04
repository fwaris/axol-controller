import unittest
import threading
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from video_stream import Congestion
class CongestionTests(unittest.TestCase):
    def test_drops_cadence_and_requires_sustained_recovery(self):
        tuner=Congestion()
        self.assertEqual(10,tuner.fps)
        self.assertEqual(5,tuner.update(.7,0))
        self.assertEqual(5,tuner.update(.1,1))
        self.assertEqual(5,tuner.update(.1,5))
        self.assertEqual(10,tuner.update(.1,6))
        self.assertEqual(5,tuner.update(.8,7))


class CalibrationTests(unittest.TestCase):
    def test_rectified_calibration_uses_mm_baseline_and_exact_capture_resolution(self):
        from types import SimpleNamespace as N
        from video_stream import stereo_calibration
        cam=N(fx=400.,fy=401.,cx=480.,cy=300.)
        params=N(left_cam=cam,right_cam=cam,stereo_transform=N(get_translation=lambda:N(get=lambda:[-50.,0.,0.])))
        camera=N(zed=N(get_camera_information=lambda:N(serial_number=123,camera_configuration=N(calibration_parameters=params))))
        value=stereo_calibration(camera)
        self.assertEqual(.05,value['baseline_m']);self.assertTrue(value['rectified'])
        self.assertEqual([400.,401.,480.,300.],value['left'])
        params.left_cam=N(fx=float('nan'),fy=401.,cx=480.,cy=300.)
        with self.assertRaises(ValueError):stereo_calibration(camera)


class ExposureTests(unittest.TestCase):
    def test_head_noise_reduction_only_writes_qualified_isp_control(self):
        from types import SimpleNamespace as N
        from unittest.mock import Mock
        from video_stream import initialize_head_noise_reduction
        sdk=N(VIDEO_SETTINGS=N(DENOISING='noise'),ERROR_CODE=N(SUCCESS=0))
        camera=Mock()
        camera.set_camera_settings.return_value=0
        camera.get_camera_settings.return_value=(0,-1)
        result=initialize_head_noise_reduction(camera,sdk,'ZED X Mini')
        camera.set_camera_settings.assert_called_once_with('noise',75)
        self.assertEqual('accepted',result['action'])
        self.assertIsNone(result['readback'])
        self.assertEqual([],result['issues'])
        camera.set_camera_settings.reset_mock()
        self.assertEqual('preserved',initialize_head_noise_reduction(camera,sdk,'ZED XOne GS')['action'])
        camera.set_camera_settings.assert_not_called()

    def test_head_noise_reduction_failure_is_diagnostic_and_keeps_capture_alive(self):
        from types import SimpleNamespace as N
        from unittest.mock import Mock
        from video_stream import initialize_head_noise_reduction
        camera=Mock()
        sdk=N(VIDEO_SETTINGS=N(),ERROR_CODE=N(SUCCESS=0))
        self.assertTrue(initialize_head_noise_reduction(camera,sdk,'ZED X Mini')['issues'])
        camera.set_camera_settings.assert_not_called()
        sdk.VIDEO_SETTINGS.DENOISING='noise'
        camera.set_camera_settings.return_value=1
        self.assertTrue(initialize_head_noise_reduction(camera,sdk,'ZED X Mini')['issues'])
        camera.close.assert_not_called()
        camera.set_camera_settings.side_effect=RuntimeError('Unsupported')
        self.assertTrue(initialize_head_noise_reduction(camera,sdk,'ZED X Mini')['issues'])

    def test_noise_controls_are_read_without_changing_sensor_settings(self):
        from types import SimpleNamespace as N
        from unittest.mock import Mock
        from video_stream import camera_exposure_settings
        sdk=N(VIDEO_SETTINGS=N(SHARPNESS='sharp',DENOISING='noise',SCENE_ILLUMINANCE='light'),ERROR_CODE=N(SUCCESS=0))
        camera=Mock()
        camera.get_camera_settings.side_effect=lambda setting:(0,{'sharp':1,'noise':-1,'light':80}[setting])
        self.assertEqual({'SHARPNESS':1,'DENOISING':-1,'SCENE_ILLUMINANCE':80},camera_exposure_settings(camera,sdk))
        camera.set_camera_settings.assert_not_called()

    def test_automatic_head_camera_receives_no_reset_or_metering_writes(self):
        from types import SimpleNamespace as N
        from unittest.mock import Mock
        from video_stream import initialize_head_auto_exposure
        settings=N(AEC_AGC='auto',AEC_AGC_ROI='roi',EXPOSURE_TIME='exposure')
        sdk=N(VIDEO_SETTINGS=settings,ERROR_CODE=N(SUCCESS=0),Rect=lambda:'full',SIDE=N(BOTH='both'))
        camera=Mock()
        camera.get_camera_settings.side_effect=lambda setting:(0,1 if setting=='auto' else 100)
        camera.set_camera_settings.return_value=0
        camera.set_camera_settings_roi.return_value=0
        value=initialize_head_auto_exposure(camera,sdk)
        camera.set_camera_settings.assert_not_called()
        camera.set_camera_settings_roi.assert_not_called()
        self.assertEqual('preserved',value['action'])
        self.assertEqual([],value['issues'])
        self.assertEqual(100,value['before']['EXPOSURE_TIME'])

    def test_unsupported_controls_are_reported_without_closing_the_camera(self):
        from types import SimpleNamespace as N
        from unittest.mock import Mock
        from video_stream import initialize_head_auto_exposure
        sdk=N(VIDEO_SETTINGS=N(AEC_AGC=1),ERROR_CODE=N(SUCCESS=0))
        camera=Mock()
        camera.get_camera_settings.return_value=(1,0)
        camera.set_camera_settings.return_value=1
        result=initialize_head_auto_exposure(camera,sdk)
        self.assertEqual({},result['before']);self.assertEqual(1,len(result['issues']))
        self.assertEqual('unavailable',result['action'])
        camera.set_camera_settings.assert_not_called()
        camera.set_camera_settings_roi.assert_not_called()
        camera.close.assert_not_called()

    def test_explicit_manual_mode_enables_auto_without_changing_roi_or_gamma(self):
        from types import SimpleNamespace as N
        from unittest.mock import Mock
        from video_stream import initialize_head_auto_exposure
        sdk=N(VIDEO_SETTINGS=N(AEC_AGC='auto'),ERROR_CODE=N(SUCCESS=0))
        camera=Mock()
        camera.get_camera_settings.side_effect=[(0,0),(0,1)]
        camera.set_camera_settings.return_value=0
        result=initialize_head_auto_exposure(camera,sdk)
        camera.set_camera_settings.assert_called_once_with('auto',1)
        camera.set_camera_settings_roi.assert_not_called()
        self.assertEqual('enable_auto',result['action'])
        self.assertEqual(1,result['after']['AEC_AGC'])
        self.assertEqual([],result['issues'])

    def test_manual_mode_control_failure_is_visible_without_dropping_video(self):
        from types import SimpleNamespace as N
        from unittest.mock import Mock
        from video_stream import initialize_head_auto_exposure
        sdk=N(VIDEO_SETTINGS=N(AEC_AGC='auto'),ERROR_CODE=N(SUCCESS=0))
        camera=Mock()
        camera.get_camera_settings.return_value=(0,0)
        camera.set_camera_settings.side_effect=RuntimeError('Camera rejected control')
        result=initialize_head_auto_exposure(camera,sdk)
        self.assertIn('Camera rejected control',result['issues'][0])
        camera.close.assert_not_called()

    def test_native_photometry_ignores_alpha_and_does_not_modify_inference_pixels(self):
        import numpy as np
        from video_stream import camera_photometry
        image=np.zeros((600,960,4),np.uint8);image[:,:,:3]=100
        before=image.copy();value=camera_photometry([image])[0]
        self.assertEqual(100.,value['mean']);self.assertEqual(0.,value['dark_percent'])
        np.testing.assert_array_equal(before,image)


class StreamOwnershipTests(unittest.IsolatedAsyncioTestCase):
    async def test_transport_failure_retains_session_owned_capture(self):
        import asyncio,time,numpy as np
        from unittest.mock import patch
        import video_stream as video
        specs=[dict(slot=s,status='opening',serial=str(i)) for i,s in enumerate(('overhead','left_arm','right_arm'))]
        class Capture:
            def __init__(self,spec):self.spec=spec;self.gate=threading.Lock();self.error=None;self.stops=0
            def snapshot(self):
                now=time.monotonic()
                return dict(source_id='source',sequence=1,seen=now,latest_seen=now,timestamp_basis='fixture'),np.zeros((2 if self.spec['slot']=='overhead' else 1,600,960,4),np.uint8)
            def stop(self):self.stops+=1
        class Socket:
            def __init__(self):self.sent=asyncio.Event()
            async def send(self,value):self.sent.set()
            def __aiter__(self):return self
            async def __anext__(self):await self.sent.wait();raise ConnectionError('Fixture link loss')
        class Encoder:
            def __init__(self,deliver,simulate):self.deliver=deliver
            def push(self,header,image):self.deliver(dict(header,keyframe=True),b'encoded')
            def close(self):pass
        captures=[Capture(spec) for spec in specs]
        with patch.object(video,'Encoder',Encoder):
            with self.assertRaises(ConnectionError):await asyncio.wait_for(video.stream(Socket(),specs,True,None,captures),5.)
        self.assertEqual([0,0,0],[c.stops for c in captures])


class DeliveryWindowTests(unittest.IsolatedAsyncioTestCase):
    async def test_slow_receiver_bounds_inflight_frames_and_resumes_at_keyframe(self):
        import asyncio,json,struct,time,numpy as np
        from unittest.mock import patch
        import video_stream as video
        specs=[dict(slot=s,status='opening',serial=str(i)) for i,s in enumerate(('overhead','left_arm','right_arm'))]
        class Capture:
            def __init__(self,spec):self.spec=spec;self.gate=threading.Lock();self.error=None
            def snapshot(self):
                now=time.monotonic()
                return dict(source_id='source',sequence=1,seen=now,latest_seen=now,timestamp_basis='fixture'),np.zeros((2 if self.spec['slot']=='overhead' else 1,600,960,4),np.uint8)
            def stop(self):raise AssertionError('Session capture must stay open')
        class Encoder:
            def __init__(self,deliver,simulate):self.deliver=deliver
            def push(self,header,image):self.deliver(dict(header,keyframe=header['frame_id']%5==1),b'encoded')
            def close(self):pass
        class Socket:
            def __init__(self):self.queue=asyncio.Queue();self.pending=0;self.maximum=0;self.headers=[];self.count=0
            async def send(self,value):
                size=struct.unpack('<I',value[:4])[0];header=json.loads(value[4:4+size])
                self.headers.append(header);self.pending+=1;self.maximum=max(self.maximum,self.pending)
                self.queue.put_nowait(header)
            def __aiter__(self):return self
            async def __anext__(self):
                header=await self.queue.get();await asyncio.sleep(.35);self.pending-=1;self.count+=1
                if self.count==8:raise ConnectionError('Fixture complete')
                return json.dumps(dict(kind='video_ack',generation=header['generation'],frame_id=header['frame_id']))
        socket=Socket()
        with patch.object(video,'Encoder',Encoder):
            with self.assertRaises(ConnectionError):
                await asyncio.wait_for(video.stream(socket,specs,True,None,[Capture(s) for s in specs]),6.)
        self.assertLessEqual(socket.maximum,2)
        self.assertTrue(any(h.get('clock_proof') for h in socket.headers))
        gaps=[h for a,h in zip(socket.headers,socket.headers[1:]) if h['frame_id']!=a['frame_id']+1]
        self.assertTrue(gaps)
        self.assertTrue(all(h['keyframe'] for h in gaps))


class NativeInspectionTests(unittest.TestCase):
    def test_explicit_cache_preserves_exact_view_order_and_rgb_pixels(self):
        import json,tempfile,numpy as np
        from PIL import Image
        from unittest.mock import patch
        import video_stream as video
        image=np.zeros((1200,1920,4),np.uint8)
        colors=[(10,20,30),(40,50,60),(70,80,90),(100,110,120)]
        for index,color in enumerate(colors):
            x,y=(index%2)*960,(index//2)*600;image[y:y+600,x:x+960,:3]=color
        header=dict(generation='fixture',frame_id=1)
        with tempfile.TemporaryDirectory() as directory,patch.object(video,'__file__',str(Path(directory)/'video_stream.py')):
            video.save_native_inspection(header,image)
            root=Path(directory)/'video-inspection'
            self.assertEqual(header,json.loads((root/'frame.json').read_text(encoding='utf-8')))
            for name,color in zip(video.NAMES,colors):
                with Image.open(root/(name+'.png')) as png:
                    self.assertEqual((960,600),png.size);self.assertEqual(color[::-1],png.getpixel((400,300)))
