import asyncio
from dataclasses import replace
from pathlib import Path
import sys,tempfile,unittest,uuid,json
from unittest.mock import AsyncMock,patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from adapter import Controller,Simulator,Motion
from arm_interlock import Interlock
from arm_server import ArmController,HardwareArms,SimulatedArms
from preparation_geometry import ReleasedWristClearance
from app_planner_fixture import plan

class OperatorTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp=tempfile.TemporaryDirectory();self.now=100.;self.seq=0;self.bseq=0
        self.interlock=Interlock(Path(self.temp.name)/'session',clock=lambda:self.now)
        self.base=Controller(Simulator(),clock=lambda:self.now);self.base.interlock=self.interlock;self.base.claim();self.base.tick()
        self.backend=SimulatedArms();self.c=ArmController(self.backend,self.interlock,clock=lambda:self.now)
        await self.c.claim()
    async def asyncTearDown(self):
        await self.c.release();self.temp.cleanup()
    async def send(self,kind,**values):
        self.seq+=1
        return await self.c.handle(dict(version=1,generation=self.c.state.generation,epoch=self.c.state.epoch,sequence=self.seq,kind=kind,age_ms=0,can_move=True,**values))
    async def base_send(self,kind,**values):
        self.bseq+=1
        return await self.base.handle(dict(version=1,generation=self.base.generation,epoch=self.base.epoch,sequence=self.bseq,kind=kind,**values))
    async def prepare(self,mode,grippers=False):
        self.base.tick()
        reply=await self.send('task_operator_prepare',mode=mode,token=str(uuid.uuid4()),initialize_grippers=grippers)
        self.assertTrue(reply['ok'],reply['error']);await self.c.operation
        self.assertEqual('ready',self.c.policy_delivery['stage'],self.c.policy_delivery)
        return self.c.operator.token
    async def tick(self,dt=.01):
        self.now+=dt;await self.c.read_state();await self.c.tick();self.base.tick()
    async def lift_setup(self):
        token=await self.prepare('lift')
        binding=self.c.operator.binding
        result=await self.base_send('lift_prepare',**binding)
        self.assertTrue(result['ok'],result['error'])
        self.assertTrue(self.base.driver.parked)
        self.assertFalse(self.base.armed)
        return token,binding

    async def lift_sample(self,binding,held):
        return await self.base_send('lift_sample',**binding,held=held,input_deadline=self.now+.20)

    def test_released_wrist_clearance_bounds_full_rotation_on_both_sides(self):
        model = self.backend.model
        for active in ("left", "right"):
            guard = ReleasedWristClearance(model, active)
            start = np.zeros(7)
            upstream = np.zeros(6)
            lower, upper = guard._passive_bounds(guard._frames(start, upstream))[0]
            for angle in np.linspace(-np.pi, np.pi, 73):
                q = np.zeros(14)
                q[guard.passive_offset + 6] = angle
                actual = model.transforms(q)
                for part in guard.distal:
                    lo, hi = guard._bounds(actual[part], guard.boxes[part])
                    self.assertTrue(np.all(lo >= lower - 1e-9))
                    self.assertTrue(np.all(hi <= upper + 1e-9))
            target = start.copy()
            target[4] = .01
            guard.verify([start, target], upstream, [0., .001])
            guard.verify([target], upstream, [0.])
            with self.assertRaisesRegex(ValueError, "stopping sweep"):
                guard.verify([start, target], upstream, [0., .05])
            target[4] = .06
            guard.verify([start], upstream, [0.])
            guard.verify([target], upstream, [0.])
            with self.assertRaisesRegex(ValueError, "trajectory or stopping sweep"):
                guard.verify([start, target], upstream, [0., 0.])
            with self.assertRaisesRegex(ValueError, "Invalid independent-arm"):
                guard.verify([start, target], np.full(6, np.nan), [0., .001])

    def test_uncertain_wrist_covers_sdk_finger_edges_at_every_sampled_roll(self):
        from tip_height import references
        model = self.backend.model
        for side in ("left", "right"):
            guard = ReleasedWristClearance(model, side)
            active = np.zeros(7)
            upstream = np.array([0., 0., .1, 0., -.1, .2])
            lower, upper = guard._passive_bounds(guard._frames(active, upstream))[0]
            for angle in np.linspace(-np.pi, np.pi, 73):
                q = np.zeros(14)
                q[guard.passive_offset:guard.passive_offset + 7] = [*upstream, angle]
                frames = model.transforms(q)
                for _, link, points in references(model.id):
                    if link.startswith(guard.passive):
                        lo, hi = guard._bounds(frames[link], points)
                        self.assertTrue(np.all(lo >= lower - 1e-9))
                        self.assertTrue(np.all(hi <= upper + 1e-9))
                    else:
                        lo, hi = guard._bounds(frames[link], points)
                        a, b = guard._bounds(frames[link], guard.boxes[link])
                        self.assertTrue(np.all(lo >= a - 1e-9))
                        self.assertTrue(np.all(hi <= b + 1e-9))

    async def test_wrist_diagnostic_accepts_disabled_position_feedback_and_names_faults(self):
        from enum import Enum
        from types import SimpleNamespace, ModuleType
        joint = Enum("Joint", "SHOULDER_1 SHOULDER_2 SHOULDER_3 ELBOW WRIST_1 WRIST_2 WRIST_3")
        status = Enum("MotorStatus", "OK DISABLED SENSOR_ERROR")
        constants = ModuleType("almond_axol.constants")
        constants.ARM_JOINTS, constants.Joint = set(joint), joint
        motor_api = ModuleType("almond_axol.motor")
        motor_api.MotorStatus = status
        motors = {j: SimpleNamespace(get_position=AsyncMock(return_value=0.),
                                     get_error_code=AsyncMock(return_value=status.DISABLED)) for j in joint}
        passive = SimpleNamespace(_unresolved_offsets={joint.WRIST_3}, _joint_offsets=np.zeros(8),
                                  resolve_joint_offsets=AsyncMock(), motors=motors)
        active = SimpleNamespace(get_positions=AsyncMock(return_value=np.zeros(7)))
        with patch.dict(sys.modules, {"almond_axol.constants": constants, "almond_axol.motor": motor_api}), \
                patch("importlib.metadata.version", return_value="0.2.48"):
            for bad in (False, True):
                if bad:
                    motors[joint.ELBOW].get_error_code.return_value = status.SENSOR_ERROR
                message = await HardwareArms.released_wrist_diagnostics(self.backend, passive, "left", active)
                self.assertIn("ELBOW feedback reports MotorStatus.SENSOR_ERROR" if bad
                              else "clear for the full wrist range", message)
        motors[joint.WRIST_3].get_position.assert_not_awaited()

    def test_wrist_step_checks_enabled_scene_through_the_stop(self):
        guard = ReleasedWristClearance(self.backend.model, "left")
        start = np.zeros(7)
        upstream = np.zeros(6)
        end = start.copy()
        end[4] = .01
        with self.assertRaisesRegex(ValueError, "Scene height"):
            guard.verify([start, end], upstream, [0., .001], minimum_height=1.9)
        with self.assertRaisesRegex(ValueError, "Measured table blocks"):
            guard.verify([start, end], upstream, [0., .001],
                         table=dict(near=-.5, far=2., right=-2., left=2., height=1.9))

    async def test_single_arm_mode_blocks_other_controls_and_retains_wheel_interlock(self):
        self.backend.released_arm = "right"
        self.interlock.enter()
        for mode, grippers in (("wheels", False), ("lift", False), ("arms", True)):
            reply = await self.send("task_operator_prepare", mode=mode, token=str(uuid.uuid4()),
                                    initialize_grippers=grippers)
            self.assertFalse(reply["ok"])
        self.assertFalse((await self.send("task_begin"))["ok"])
        token = await self.prepare("arms")
        reply = await self.send("plan", operator_direct=True, operator_token=token, table_mode="model_led",
                                action=dict(kind="joint", side="right", joint="wrist_1", delta_rad=.01))
        self.assertFalse(reply["ok"])
        token = await self.prepare("arms")
        reply = await self.send("plan", operator_direct=True, operator_token=token, table_mode="model_led",
                                action=dict(kind="joint", side="left", joint="wrist_1", delta_rad=.01))
        self.assertTrue(reply["ok"], reply["error"])
        await self.c.operation
        self.assertEqual("ready", self.c.state.phase, self.c.state.reason)
        route = np.asarray(self.c.state.plan["path"])
        np.testing.assert_array_equal(route[:, 7:], np.tile(self.backend.q[7:], (len(route), 1)))
        initial = self.backend.q.copy()
        planned = self.c.state.plan
        reply = await self.send("start", plan_id=planned["id"])
        self.assertTrue(reply["ok"], reply["error"])
        for _ in range(int(planned["duration"] * 100) + 10):
            await self.send("pulse")
            await self.tick()
            np.testing.assert_array_equal(self.backend.q[7:], initial[7:])
        self.assertEqual("holding", self.c.state.phase, self.c.state.reason)
        self.assertAlmostEqual(self.backend.q[4], initial[4] + .01)
        await self.c.release()
        self.assertTrue(self.interlock.locked)

    def test_single_arm_requires_exclusive_sdk_channel(self):
        from types import SimpleNamespace
        for side, other in (("left", "right"), ("right", "left")):
            channel = object()
            robot = SimpleNamespace(**{side: channel, other: None})
            self.assertIs(channel, HardwareArms.isolated_channel(robot, side))
            setattr(robot, other, object())
            with self.assertRaisesRegex(RuntimeError, "did not isolate"):
                HardwareArms.isolated_channel(robot, side)
            setattr(robot, side, None)
            with self.assertRaisesRegex(RuntimeError, "did not isolate"):
                HardwareArms.isolated_channel(robot, side)

    async def test_single_arm_release_never_disables_an_unexpected_channel(self):
        from types import ModuleType
        for released in ("left", "right"):
            backend = HardwareArms.__new__(HardwareArms)
            backend.gate = asyncio.Lock()
            backend.released_arm = None
            backend.feedback_seen = {}
            owner = AsyncMock()
            module = ModuleType("almond_axol.robot")
            module.Axol = lambda **channels: owner
            with patch.dict(sys.modules, {"almond_axol.robot": module}):
                with self.assertRaisesRegex(RuntimeError, "did not isolate"):
                    await backend.release_torque(released)
            owner.disable.assert_not_awaited()
            owner.disconnect.assert_awaited_once()
            self.assertFalse(backend.release_confirmed)

    async def test_single_arm_command_omits_released_side(self):
        for released in ("left", "right"):
            backend = HardwareArms.__new__(HardwareArms)
            backend.released_arm = released
            backend.model = self.backend.model
            backend.enabled = backend.release_confirmed = True
            backend.policy_enabled = False
            backend.robot = AsyncMock()
            setattr(backend.robot, released, None)
            side = "right" if released == "left" else "left"
            q = np.arange(14) / 100.
            await backend.command(q)
            sent = backend.robot.motion_control.await_args.kwargs
            self.assertIsNone(sent[released])
            np.testing.assert_allclose(sent[side], np.r_[q[:7] if side == "left" else q[7:], 0.])
            backend.robot.motion_control.reset_mock()
            for wrong in (np.zeros(14), np.full(7, np.nan)):
                with self.assertRaises(ValueError):
                    await backend.command_selected_arm(side, wrong)
            with self.assertRaises(RuntimeError):
                await backend.command_selected_arm(released, np.zeros(7))
            backend.robot.motion_control.assert_not_awaited()

    async def test_single_arm_reports_healthy_snapshot_when_released_wrist_is_unresolved(self):
        for released in ("left", "right"):
            powered = "right" if released == "left" else "left"
            backend = HardwareArms.__new__(HardwareArms)
            backend.released_arm = released
            backend.release_confirmed = True
            backend.robot = AsyncMock()
            active = AsyncMock()
            active.get_positions.return_value = np.zeros(8)
            setattr(backend.robot, powered, active)
            setattr(backend.robot, released, None)
            passive_robot = AsyncMock()
            passive = AsyncMock()
            passive.resolve_joint_offsets.side_effect = ValueError("WRIST_3 angle unresolved")
            setattr(passive_robot, released, passive)
            setattr(passive_robot, powered, None)
            backend.pose_robot = lambda side: passive_robot

            with self.assertRaisesRegex(RuntimeError, powered.capitalize() + " arm read-only snapshot"):
                await backend.open()

            active.get_positions.assert_awaited_once()
            backend.robot.enable.assert_not_called()
            backend.robot.motion_control.assert_not_called()

    async def test_single_arm_read_rejects_movement_or_loss_of_the_released_arm(self):
        backend = HardwareArms.__new__(HardwareArms)
        backend.gate = asyncio.Lock()
        backend.released_arm = "right"
        backend.enabled = False
        backend.policy_enabled = False
        backend.passive_origin = None
        backend.robot = AsyncMock()
        backend.robot.get_positions.return_value = (np.zeros(8), None)
        backend.passive_robot = AsyncMock()
        backend.passive_robot.get_positions.return_value = (None, np.zeros(8))
        measured, _ = await backend.read()
        np.testing.assert_array_equal(measured, np.zeros(14))
        changed = np.zeros(8)
        changed[2] = np.deg2rad(.5)
        backend.passive_robot.get_positions.return_value = (None, changed)
        with self.assertRaisesRegex(RuntimeError, "Released arm moved"):
            await backend.read()
        backend.passive_robot.get_positions.return_value = (None, None)
        with self.assertRaisesRegex(RuntimeError, "Fresh released-arm feedback"):
            await backend.read()

    def test_approach_detects_predicted_finger_path_and_reports_missing_coverage(self):
        import base64
        from pose_obstacles import CELL,ORIGIN,SHAPE,approach_report
        from preparation_geometry import default_pose_target
        from tip_height import references
        model=self.backend.model
        q=default_pose_target('preparation_default_table')
        request=str(uuid.uuid4())
        bits=np.zeros(SHAPE,dtype=bool);bits[:4,0,0]=True
        def report():
            scene=dict(version=1,request=request,occupied=base64.b64encode(np.packbits(bits,bitorder='little')).decode())
            return approach_report(model,q,scene,request)
        self.assertIn("incomplete depth coverage",report())
        frames=model.transforms(q)
        _,name,hull=next(p for p in references(model.id) if p[0]=='left_finger_1')
        points=hull @ frames[name][:3,:3].T+frames[name][:3,3]
        low=points[np.argmin(points[:,2])]+[.085,0,0]
        bits[tuple(np.floor((low-ORIGIN)/CELL).astype(int))]=True
        self.assertIn("stereo return within approach margin",report())

    async def test_column_hold_release_and_post_lift_scan(self):
        token,binding=await self.lift_setup()
        original=self.backend.q.copy()
        self.assertTrue((await self.lift_sample(binding,True))['ok'])
        self.assertFalse(self.base.column.fake.moving)
        await self.lift_sample(binding,False)
        await self.lift_sample(binding,True)
        self.assertTrue(self.base.column.fake.moving)
        await self.tick(.025)
        released=await self.lift_sample(binding,False)
        self.assertTrue(released['ok'],released['error'])
        self.assertFalse(self.base.column.fake.moving)
        self.assertFalse(self.base.armed)
        for _ in range(23): await self.tick(.025)
        self.assertGreater(self.base.column.fake.height_percent,75.)
        self.assertEqual(self.base.status()['lift']['last_raise'],token)
        req=dict(request_id=str(uuid.uuid4()),operator_token=token,frame=self.base.frame_epoch)
        self.assertTrue((await self.send('task_operator_lift_check',**req))['ok'])
        await self.c.operation
        self.assertEqual(self.c.policy_delivery['stage'],'lift_checked', self.c.policy_delivery)
        np.testing.assert_array_equal(self.backend.q,original)
        self.assertFalse((await self.lift_sample(binding,True))['ok'])

    async def test_late_held_sample_after_time_cap_returns_the_stopped_receipt(self):
        self.base.column.jog_speed = 100  # retained three-second regression
        token, binding = await self.lift_setup()
        epoch = self.base.epoch
        board = self.base.column.fake
        with (patch.object(self.base.column, 'fake', None),
              patch.object(self.base.column, 'reading', return_value=board),
              patch.object(self.base.column, 'raise_held') as jog):
            await self.lift_sample(binding, False)
            await self.lift_sample(binding, True)
            board.jog = True
            for _ in range(149):
                await self.tick(.020)
                await self.lift_sample(binding, True)
            await self.tick(.025)
            stopped_epoch = self.base.epoch
            self.assertEqual(stopped_epoch, epoch + 1)
            self.bseq += 1
            late = await self.base.handle(dict(version=1,generation=self.base.generation,epoch=epoch,
                sequence=self.bseq,kind='lift_sample',held=True,input_deadline=self.now+.2,**binding))
            self.assertTrue(late['ok'], late['error'])
            self.assertEqual('Bounded raise complete', late['status']['reason'])
            self.assertIsNone(late['status']['lift']['token'])
            self.assertFalse(late['status']['lift']['commanded'])
            self.assertEqual(stopped_epoch, self.base.epoch)
            for _ in range(27): await self.tick(.020)
            report = self.base.status()['lift']
            self.assertEqual(report['last_raise'], token)
            self.assertTrue(report['jog_seen'])
            self.assertIn('measured start 75.0%, at stop 75.0%',report['last_attempt']['summary'])
            self.assertIn('board jog True, moving False',report['last_attempt']['summary'])
            self.assertEqual(report['start_percent'],report['percent'])
            self.assertEqual(jog.call_count,1)

    async def test_configured_speed_stays_bounded_with_fresh_input(self):
        _, binding = await self.lift_setup()
        self.assertEqual(self.base.status()['lift']['hold_seconds'],3.)
        board = self.base.column.fake
        with (patch.object(self.base.column,'fake',None),
              patch.object(self.base.column,'reading',return_value=board),
              patch.object(self.base.column,'raise_held') as jog):
            await self.lift_sample(binding,False)
            await self.lift_sample(binding,True)
            started = self.now
            while self.base.lift_binding is not None:
                await self.tick(.020)
                if self.base.lift_binding is not None:
                    await self.lift_sample(binding,True)
                self.assertLess(self.now-started,3.05)
            self.assertGreaterEqual(self.now-started,3.)
            self.assertLessEqual(self.now-started,3.025)
            self.assertEqual(self.base.reason,'Bounded raise complete')
            self.assertIn('650 counts/s',self.base.status()['lift']['last_attempt']['summary'])
            jog.assert_called_once()

    async def test_revoked_lift_sample_reports_original_fault_without_success_receipt(self):
        _,binding = await self.lift_setup()
        epoch = self.base.epoch
        await self.lift_sample(binding,False)
        await self.lift_sample(binding,True)
        self.base.driver.parked = False
        self.base.tick()
        reason = self.base.reason
        self.assertIn('parked',reason)
        self.bseq += 1
        reply = await self.base.handle(dict(version=1,generation=self.base.generation,epoch=epoch,
            sequence=self.bseq,kind='lift_sample',held=True,input_deadline=self.now+.2,**binding))
        self.assertFalse(reply['ok'])
        self.assertEqual(reply['error'],reason)
        self.assertEqual(self.base.epoch, epoch+1)
        self.assertIsNone(reply['status']['lift']['last_raise'])
        self.assertFalse(self.base.column.fake.moving)

    async def test_idle_lift_expiry_is_reported_without_a_completed_raise(self):
        _,binding = await self.lift_setup()
        await self.lift_sample(binding,False)
        for _ in range(11): await self.tick(.020)
        status = self.base.status()['lift']
        self.assertEqual(status['idle_end'],binding['token'])
        self.assertIsNone(status['token'])
        self.assertIsNone(status['last_raise'])
        self.assertFalse(status['moving'])

    async def test_lift_deadline_expires_with_fresh_local_hold(self):
        _,binding=await self.lift_setup()
        await self.lift_sample(binding,False)
        await self.lift_sample(binding,True)
        for _ in range(11):await self.tick(.020)
        self.assertFalse(self.base.column.fake.moving)
        self.assertIn('expired',self.base.reason)
        self.assertFalse((await self.lift_sample(binding,True))['ok'])

    async def test_lift_stops_on_revocation_fault_or_lost_parking(self):
        for problem in ['upper','arms','unhomed','base_fault','driver_fault','no_feedback','wheel_command','loop_gap','parking_lost']:
            with self.subTest(problem=problem):
                _,binding=await self.lift_setup()
                await self.lift_sample(binding,False)
                await self.lift_sample(binding,True)
                self.assertTrue(self.base.column.fake.moving)
                board=self.base.column.fake
                if problem=='upper':board.at_upper=True
                elif problem=='arms':self.c.stop('Freeze')
                elif problem=='unhomed':board.homed=False
                elif problem=='base_fault':self.base.driver.fault='parking fault'
                elif problem=='driver_fault':board.driver_fault_mask=1
                elif problem=='no_feedback':
                    with patch.object(self.base.column,'reading',return_value=None):self.base.tick()
                elif problem=='wheel_command':self.assertFalse((await self.base_send('arm',neutral=True))['ok'])
                elif problem=='loop_gap':self.now+=.06
                elif problem=='parking_lost':self.base.driver.parked=False
                self.base.tick()
                self.assertFalse(board.moving)
                self.assertFalse(self.base.armed)
                board.at_upper=False;board.homed=True;board.driver_fault_mask=0
                self.base.driver.fault=self.base.fault=None
                for _ in range(28): await self.tick(.02)

    async def test_lift_hold_cannot_arm_wheels_and_wheel_hold_cannot_raise(self):
        await self.prepare('lift')
        self.assertFalse((await self.base_send('operator_prepare',**self.c.operator.binding))['ok'])
        await self.prepare('wheels')
        self.assertFalse((await self.base_send('lift_prepare',**self.c.operator.binding))['ok'])

    async def test_height_floor_rejects_gripper_initialization_before_enabling(self):
        before=self.backend.q.copy();jaws=self.backend.grippers.copy()
        result=await self.send('task_operator_prepare',mode='arms',token=str(uuid.uuid4()),initialize_grippers=True,
            minimum_tip_height=.9,tip_height_version=__import__("tip_height").VERSION,gripper_surface_margin=.010,gripper_surface_geometry=__import__("tip_height").GEOMETRY_ID)
        self.assertFalse(result['ok']);self.assertIn('Scene height clearance',result['error'])
        self.assertFalse(self.backend.enabled);self.assertFalse(self.c.policy_initialized)
        np.testing.assert_array_equal(before,self.backend.q);np.testing.assert_array_equal(jaws,self.backend.grippers)

    async def test_live_height_floor_violation_stops_without_sending_new_motion(self):
        plan=await self.tracking_fixture();plan.update(minimum_tip_height=.9,tip_height_version=__import__("tip_height").VERSION,gripper_surface_margin=.010,gripper_surface_geometry=__import__("tip_height").GEOMETRY_ID)
        self.backend.command=AsyncMock();before=self.backend.q.copy()
        await self.tick()
        self.assertEqual('holding',self.c.state.phase);self.assertIn('Scene height clearance',self.c.state.reason)
        self.assertIsNone(self.c.state.plan)
        np.testing.assert_array_equal(before,self.c.target)
        for call in self.backend.command.call_args_list:np.testing.assert_array_equal(before,call.args[0])

    async def test_current_pose_hold_can_switch_without_carry_or_gripper_initialization(self):
        before=self.backend.q.copy();jaws=self.backend.grippers.copy()
        token=await self.prepare('wheels');binding=self.c.operator.binding
        self.assertFalse(self.c.policy_initialized);self.assertEqual('operator_wheels',self.c.state.phase)
        np.testing.assert_array_equal(before,self.backend.q);np.testing.assert_array_equal(jaws,self.backend.grippers)
        self.assertTrue((await self.base_send('operator_prepare',**binding))['ok'])
        self.assertTrue((await self.base_send('operator_arm',neutral=True,**binding))['ok'])
        reply=await self.base_send('operator_sample',deadman=True,forward=.05,left=0.,counterclockwise=0.,input_deadline=self.now+.5,**binding)
        self.assertTrue(reply['ok'],reply['error']);self.assertTrue(self.base.armed)
        reply=await self.base_send('operator_sample',deadman=False,forward=0.,left=0.,counterclockwise=0.,input_deadline=self.now+.5,**binding)
        self.assertTrue(reply['ok']);self.assertTrue(self.base.armed);self.assertEqual(Motion(),self.base.motion)
        await self.base_send('stop');self.base.tick();await self.prepare('arms')
        self.assertEqual('holding',self.c.state.phase);self.assertFalse(self.base.armed)
        self.assertFalse(self.c.policy_initialized);np.testing.assert_array_equal(jaws,self.backend.grippers)
    async def test_policy_resources_are_reused_when_switching_to_wheels(self):
        await self.prepare('arms',True);self.assertTrue(self.c.policy_initialized)
        jaws=self.backend.grippers.copy();await self.prepare('wheels')
        self.assertTrue(self.c.policy_initialized);np.testing.assert_array_equal(jaws,self.backend.grippers)
    async def tracking_fixture(self):
        token=await self.prepare('arms')
        start=self.backend.q.copy();target=start.copy();target[13]+=.06
        phase=np.linspace(0.,1.,241)
        blend=10*phase**3-15*phase**4+6*phase**5
        path=start[None,:]+blend[:,None]*(target-start)[None,:]
        plan=dict(id=str(uuid.uuid4()),request_id=str(uuid.uuid4()),rate=120,duration=2.,
            start=start.tolist(),target=target.tolist(),path=path.tolist(),
            preparation_profile='preparation_default_table',preparation_preview=dict(stages=[2.]),
            preparation_binding=dict(operator_token=token,base_generation=self.base.generation,
                base_epoch=self.base.epoch,base_frame_epoch=self.base.frame_epoch))
        self.c.state=replace(self.c.state,phase='moving',plan=plan,started=self.now,last_authority=self.now)
        prep=self.c.preparation;prep.motion_started=self.now;prep.motion_stage=0;prep.motion_wait=None
        return plan

    async def test_pose_tracking_failure_keeps_trigger_joint_and_target_before_hold(self):
        plan=await self.tracking_fixture();self.backend.command=AsyncMock()
        for _ in range(240):
            self.now+=1/120;self.base.tick();await self.c.read_state()
            self.c.state=replace(self.c.state,last_authority=self.now)
            await self.c.tick()
            if self.c.state.phase!='moving':break
        self.assertEqual('holding',self.c.state.phase)
        self.assertIn('right_wrist_3',self.c.state.reason)
        self.assertIn('exceeds 2 degrees',self.c.state.reason)
        self.assertIsNone(self.c.state.plan)
        np.testing.assert_array_equal(self.backend.q,self.c.target)
        event=self.c.policy_delivery
        self.assertEqual('task_motion_diagnostics',event['kind'])
        self.assertLessEqual(len(event['diagnostics']),24)
        self.assertGreaterEqual(sum(x['kind']=='joint_tracking_sample' for x in event['diagnostics']),2)
        detail=next(x for x in event['diagnostics'] if x['kind']=='joint_tracking_failure')
        self.assertEqual(plan['id'],detail['plan_id']);self.assertEqual(13,detail['joint_index'])
        self.assertGreater(detail['error_deg'],2.)
        self.assertLess(detail['command_step_deg'],.04)
        self.assertEqual(0.,detail['feedback_age_ms'])
        self.assertAlmostEqual(np.rad2deg(self.backend.q[13]),detail['measured_deg'])
        self.assertAlmostEqual(np.rad2deg(plan['path'][detail['path_index']][13]),detail['target_deg'])
        self.assertIsNone(self.c.operator.token)

    async def test_pose_start_refreshes_feedback_after_a_delayed_plan_receipt(self):
        plan=await self.tracking_fixture()
        plan.update(digest='d'*64,model_id=self.backend.model.id)
        token=self.c.operator.token;epoch=self.c.state.epoch;generation=self.c.state.generation
        self.c.state=replace(self.c.state,phase='holding',plan=None,last_authority=self.now)
        async def delayed_plan(_):
            self.now+=.140
            self.base.tick()
            return dict(ok=True,plan=plan)
        self.c.planning_session.request=AsyncMock(side_effect=delayed_plan)
        self.backend.command=AsyncMock()
        async def fresh_read():
            self.now+=.030;self.base.tick()
            return self.backend.q.copy(),.025
        with patch.object(self.backend,'read',AsyncMock(side_effect=fresh_read)) as read:
            await self.c.operator.plan_pose(dict(operator_token=token,table_mode='model_led',workspace=None),
                plan['request_id'],'vr_ready',None,True,(token,epoch,generation))
            read.assert_awaited_once()
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.assertLess(self.now-self.c.state.seen,.100)
        event=next(x for x in self.c.tasks.trace if x['kind']=='pose_feedback_refreshed')
        self.assertGreater(event['before_ms'],100.)
        self.assertAlmostEqual(event['after_ms'],25.)
        self.backend.command.assert_not_awaited()
        self.now+=.010;self.base.tick();await self.c.read_state()
        await self.c.tick()
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.now+=.060;self.base.tick();await self.c.read_state()
        await self.c.tick()
        self.assertEqual('holding',self.c.state.phase)
        self.assertIn('Control-loop gap',self.c.state.reason)
        self.assertEqual('task_motion_diagnostics',self.c.policy_delivery['kind'])
        self.assertEqual(plan['request_id'],self.c.policy_delivery['request_id'])
        self.assertIn('Control-loop gap',self.c.policy_delivery['reason'])

    async def test_pose_feedback_refresh_preserves_start_interlocks_and_cancellation(self):
        for case in ('stale','future','fault','disabled','changed_posture','cancelled','changed_mode','no_new_packet'):
            with self.subTest(case=case):
                self.c.state=replace(self.c.state,fault=None)
                self.backend.enabled=True
                await self.c.read_state()
                plan=await self.tracking_fixture()
                plan.update(digest='d'*64,model_id=self.backend.model.id)
                token=self.c.operator.token;epoch=self.c.state.epoch;generation=self.c.state.generation
                self.c.state=replace(self.c.state,phase='holding',plan=None,last_authority=self.now)
                async def delayed_plan(_):
                    self.now+=.140;self.base.tick()
                    return dict(ok=True,plan=plan)
                self.c.planning_session.request=AsyncMock(side_effect=delayed_plan)
                async def measured():
                    if case!='no_new_packet':self.now+=.030;self.base.tick()
                    q=self.backend.q.copy()
                    if case=='fault':self.c.state=replace(self.c.state,fault='fixture fault')
                    if case=='disabled':self.backend.enabled=False
                    if case=='changed_posture':q[13]+=.05
                    if case=='cancelled':self.c.stop('Operator cancelled while refreshing feedback')
                    if case=='changed_mode':self.c.operator.mode='wheels'
                    return q, .120 if case=='stale' else -.020 if case=='future' else .025
                with patch.object(self.backend,'read',AsyncMock(side_effect=measured)):
                    await self.c.operator.plan_pose(dict(operator_token=token,table_mode='model_led',workspace=None),
                        plan['request_id'],'vr_ready',None,True,(token,epoch,generation))
                self.assertNotEqual('moving',self.c.state.phase)
                self.assertIsNone(self.c.state.plan)
                if case=='stale':self.assertIn('120.0 ms',self.c.state.reason)
                if case=='future':self.assertIn('-20.0 ms',self.c.state.reason)
                if case=='fault':self.assertIn('fixture fault',self.c.state.reason)
                if case=='disabled':self.assertIn('disabled',self.c.state.reason)
                if case=='changed_posture':self.assertIn('Measured pose changed',self.c.state.reason)
                if case=='no_new_packet':self.assertIn('No arm feedback captured after planning',self.c.state.reason)

    async def test_pose_authority_error_reports_configured_timeout_without_moving(self):
        from arm_authority import RemoteAuthority
        plan=await self.tracking_fixture()
        plan.update(digest='d'*64,model_id=self.backend.model.id)
        token=self.c.operator.token;epoch=self.c.state.epoch;generation=self.c.state.generation
        self.c.state=replace(self.c.state,phase='holding',plan=None,last_authority=self.now-1.1)
        self.c.remote_authority=RemoteAuthority(lambda:self.now,False,1000)
        self.c.planning_session.request=AsyncMock(return_value=dict(ok=True,plan=plan))
        message=dict(operator_token=token,table_mode='model_led',workspace=None)
        await self.c.operator.plan_pose(message,plan['request_id'],'table_ready',None,True,(token,epoch,generation))
        self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.state.plan)
        self.assertIn('1000 ms budget',self.c.state.reason)
        self.assertEqual('failed',self.c.policy_delivery['stage'])
        detail=self.c.policy_delivery['diagnostics'][-1]
        self.assertEqual('pose_plan_failed',detail['kind'])
        self.assertIn('1000 ms budget',detail['reason'])
        self.assertAlmostEqual(1100.,detail['last_authority_age_ms'])
        self.assertLessEqual(len(self.c.policy_delivery['diagnostics']),24)

    async def test_pose_timing_with_40ms_feedback_reaches_without_tracking_failure(self):
        await self.tracking_fixture()
        for index in range(260):
            self.now+=1/120;self.base.tick()
            if index%5==0:await self.c.read_state()
            self.c.state=replace(self.c.state,last_authority=self.now)
            await self.c.tick()
            if self.c.state.phase!='moving':break
        self.assertEqual('holding',self.c.state.phase)
        self.assertIn('Target reached',self.c.state.reason)
        self.assertEqual('pose_complete',self.c.policy_delivery['stage'])
        self.assertFalse(any(x['kind']=='joint_tracking_failure' for x in self.c.tasks.trace))

    async def test_wheels_require_neutral_and_exact_binding_and_keep_500ms_deadline(self):
        await self.prepare('wheels');binding=self.c.operator.binding
        self.assertTrue((await self.base_send('operator_prepare',**binding))['ok'])
        self.assertFalse((await self.base_send('operator_arm',neutral=False,**binding))['ok'])
        await self.prepare('wheels');binding=self.c.operator.binding
        await self.base_send('operator_prepare',**binding);await self.base_send('operator_arm',neutral=True,**binding)
        for _ in range(49):await self.tick()
        self.assertTrue(self.base.armed)
        await self.tick(.02);self.assertFalse(self.base.armed)
    async def test_stale_arm_feedback_and_tracking_fault_stop_wheels(self):
        for failure in ('stale','tracking'):
            await self.base_send('stop');self.base.tick();await self.c.read_state()
            await self.prepare('wheels');binding=self.c.operator.binding
            await self.base_send('operator_prepare',**binding);await self.base_send('operator_arm',neutral=True,**binding)
            if failure=='stale':self.c.state=replace(self.c.state,seen=self.now-.101)
            else:self.c.target[0]+=.04
            self.c.operator.publish();self.base.tick();self.assertFalse(self.base.armed)
    async def test_hold_target_or_gripper_binding_change_disarms(self):
        await self.prepare('arms',True);await self.prepare('wheels');binding=self.c.operator.binding
        await self.base_send('operator_prepare',**binding);await self.base_send('operator_arm',neutral=True,**binding)
        self.backend.gripper_target[0]-=.01
        self.c.operator.publish();self.base.tick()
        self.assertFalse(self.base.armed)

    async def test_mode_selection_does_not_clear_or_enable_through_fault(self):
        self.c.state=replace(self.c.state,fault='Fixture latched fault')
        self.backend.enable=AsyncMock()
        reply=await self.send('task_operator_prepare',mode='arms',token=str(uuid.uuid4()),initialize_grippers=False)
        self.assertFalse(reply['ok']);self.backend.enable.assert_not_awaited()
        self.assertEqual('Fixture latched fault',self.c.state.fault)

    async def test_sdk_initialization_failure_returns_bounded_diagnostics_without_task_start(self):
        await self.prepare('arms')
        failure = "Fixture SDK initialization failure"
        self.backend.enable_policy = AsyncMock(side_effect=RuntimeError(failure))
        for i in range(40):self.c.tasks.diagnostic('fixture', index=i)
        reply = await self.send('task_operator_prepare', mode='arms', token=str(uuid.uuid4()), initialize_grippers=True)
        self.assertTrue(reply['ok'], reply['error'])
        await self.c.operation
        receipt = self.c.policy_delivery
        self.assertEqual('failed', receipt['stage'])
        self.assertEqual(failure, receipt['reason'])
        self.assertLessEqual(len(receipt['diagnostics']), 24)
        event = receipt['diagnostics'][-1]
        self.assertEqual('sdk_enable_failed', event['kind'])
        self.assertEqual('initialize_grippers', event['operation'])
        self.assertEqual(failure, event['reason'])
        self.assertEqual(failure, self.c.state.fault)
        self.assertFalse(self.c.policy_initialized)
        self.assertIsNone(self.c.tasks.run)

    async def test_removed_standalone_fold_is_not_an_operator_pose(self):
        self.c.planning_session.request=AsyncMock()
        reply=await self.send('task_operator_preview',request_id=str(uuid.uuid4()),destination='fold',
                              table_mode='model_led',workspace=None)
        self.assertFalse(reply['ok'])
        self.assertIn('Unknown pose destination',reply['error'])
        self.c.planning_session.request.assert_not_awaited()

    async def test_preview_does_not_enable_or_initialize_and_failure_is_reported(self):
        self.c.planning_session.request=AsyncMock(return_value=dict(ok=False,error='Fixture geometry rejection'))
        reply=await self.send('task_operator_preview',request_id=str(uuid.uuid4()),destination='vr_ready',table_mode='model_led',workspace=None)
        self.assertTrue(reply['ok']);await self.c.operation
        self.assertFalse(self.backend.enabled);self.assertFalse(self.c.policy_initialized)
        self.assertEqual('failed',self.c.policy_delivery['stage'])
        self.assertEqual('vr_ready',self.c.policy_delivery['illustration']['destination'])
        self.assertIsNone(self.c.state.plan)

    async def test_rejected_move_never_installs_illustration_or_a_plan(self):
        token=await self.prepare('arms')
        self.c.planning_session.request=AsyncMock(return_value=dict(ok=False,error='Collision fixture'))
        with patch('preparation_kinematics.direct_pose_illustration') as illustrate:
            reply=await self.send('task_operator_pose',operator_token=token,request_id=str(uuid.uuid4()),
                                  destination='table_ready',table_mode='model_led',workspace=None)
            self.assertTrue(reply['ok'],reply['error'])
            await self.c.operation
            illustrate.assert_not_called()
        self.assertNotIn('illustration',self.c.policy_delivery)
        self.assertIsNone(self.c.state.plan)
        self.assertEqual('holding',self.c.state.phase)

    async def depth_fixture(self, c, request, current, *, obstacles):
        import base64
        self.assertTrue(current() and obstacles)
        bits=bytearray(8400)
        for i in range(4):bits[6*i]=1
        base=self.interlock.read_snapshot('.base')
        return (dict(version=1,request=request,occupied=base64.b64encode(bits).decode()),
                self.now,(base['generation'],base['frame_epoch']),list(c.state.measured))

    async def test_table_depth_is_bound_to_authorized_pose_not_background_operation(self):
        self.backend.simulation=False
        self.c.planning_session.request=AsyncMock(return_value=dict(ok=False,error='fixture plan rejected'))
        self.backend.enable=AsyncMock()
        req=dict(request_id=str(uuid.uuid4()),destination='table_ready',table_mode='model_led',
                 workspace=None,pose_depth_observation=True,pose_depth_version=1)
        with patch('pose_depth.record_pose',side_effect=self.depth_fixture) as capture:
            reply=await self.send('task_operator_preview',**req)
            self.assertTrue(reply['ok'],reply['error'])
            await self.c.operation
            capture.assert_awaited_once()
            self.backend.enable.assert_not_awaited()
            self.assertIsNone(self.c.state.plan)
            self.assertEqual(req['request_id'],self.c.planning_session.request.await_args.args[0]['action']['pose_depth_grid']['request'])
            self.assertEqual(18,len(self.c.policy_delivery['depth_pose']))
            view=self.c.policy_delivery['illustration']
            self.assertEqual({'model_id','generation','epoch','destination','links'},set(view))
            self.assertEqual('table_ready',view['destination'])
            frames=np.asarray(view['links'])
            self.assertEqual((33,18,3),frames.shape)
            np.testing.assert_allclose(frames[0],self.c.policy_delivery['depth_pose'],atol=1e-6)
            from preparation_geometry import default_pose_target
            goal=default_pose_target('preparation_default_table')
            np.testing.assert_allclose(frames[-1,[8,17]],self.backend.model.tips(goal),atol=1e-6)
            self.assertGreater(np.max(np.abs(frames[16]-frames[0])),.01)
            capture.reset_mock()
            reply=await self.send('task_operator_pose',**req)
            self.assertFalse(reply['ok'])
            capture.assert_not_awaited()
        self.backend.simulation=True

    async def test_recording_cannot_override_rejected_start(self):
        self.backend.simulation=False
        self.c.planning_session.request=AsyncMock()
        with patch('pose_depth.record_pose',side_effect=self.depth_fixture) as capture, patch.object(
                self.c.operator,'check_start',side_effect=ValueError('Starting surface below floor')):
            reply=await self.send('task_operator_preview',request_id=str(uuid.uuid4()),destination='table_ready',
                                  table_mode='model_led',workspace=None,pose_depth_observation=True,pose_depth_version=1)
            self.assertTrue(reply['ok'])
            await self.c.operation
            capture.assert_awaited_once()
            self.c.planning_session.request.assert_not_awaited()
            self.assertIn('below floor',self.c.policy_delivery['reason'])
            self.assertFalse(self.backend.enabled)
        self.backend.simulation=True

    async def test_one_use_review_moves_only_the_inspected_table_ready_trajectory(self):
        await self.check_one_use_table_ready_review('table_ready', 'preparation_default_table')

    async def test_one_use_review_moves_only_the_inspected_splayed_table_ready_trajectory(self):
        await self.check_one_use_table_ready_review('table_ready_splayed', 'preparation_default_table_splayed')

    async def check_one_use_table_ready_review(self, destination, profile):
        import base64
        from pose_obstacles import CELL, ORIGIN, SHAPE
        from preparation_geometry import default_pose_target
        self.backend.q=default_pose_target('preparation_default_vr')
        await self.c.read_state()
        token=await self.prepare('arms')
        self.backend.simulation=False
        from pose_depth import PoseExposureUnavailable
        capture_attempt = 0

        async def capture(c,req,current,*,obstacles):
            nonlocal capture_attempt
            capture_attempt += 1
            if capture_attempt == 2:
                raise PoseExposureUnavailable('Arm feedback gap at head exposure')
            scene,seen,frame,joints=await self.depth_fixture(c,req,current,obstacles=obstacles)
            bits=np.zeros(SHAPE,dtype=bool);bits[:4,0,0]=True
            cell=tuple(np.floor((self.backend.model.tips(joints)[0]-ORIGIN)/CELL).astype(int))
            bits[cell]=True
            scene['occupied']=base64.b64encode(np.packbits(bits,bitorder='little')).decode()
            return scene,seen,frame,joints
        request=dict(request_id=str(uuid.uuid4()),operator_token=token,destination=destination,
                     table_mode='model_led',pose_depth_version=1,stereo_review_version=1)
        request_plan = self.c.planning_session.request

        async def slow_checked_route(message):
            result = await request_plan(message)
            if 'pose_depth_grid' not in message['action']:
                self.now += 31.
                self.base.tick()
                await self.c.read_state()
            return result

        with patch('pose_depth.record_pose', side_effect=capture) as captures, \
                patch.object(self.c.planning_session, 'request', side_effect=slow_checked_route):
            reply=await self.send('task_operator_stereo_review',**request)
            self.assertTrue(reply['ok'],reply['error'])
            await self.c.operation
        self.assertEqual(3, captures.await_count)
        event=self.c.policy_delivery
        self.assertEqual('pose_preview',event['stage'],event.get('reason'))
        self.assertTrue(event['stereo_review']['held'])
        self.assertTrue(event['stereo_review']['cells'])
        self.assertIsNone(self.c.state.plan)
        review=self.c.operator.stereo_review
        self.assertEqual(self.now, review['seen'])
        reviewed=review['plan']
        move=dict(request,kind='task_operator_stereo_move',request_id=str(uuid.uuid4()),
                  capture_id=request['request_id'],review_id=reviewed['id'],review_digest=reviewed['digest'],
                  age_ms=0,can_move=True)
        from test_tip_height import binding
        other_table = 'table_ready_splayed' if destination == 'table_ready' else 'table_ready'
        for changed in [dict(destination=other_table),dict(destination='vr_ready'),dict(review_id=str(uuid.uuid4())),dict(review_digest='other'),
                        dict(capture_id=str(uuid.uuid4())),dict(operator_token='other'),dict(can_move=False),binding(.451)]:
            with self.subTest(changed=changed):
                self.c.operator.stereo_review=review
                with self.assertRaises(ValueError):
                    await self.c.operator.handle(dict(move,**changed))
                self.assertIsNone(self.c.operator.stereo_review)
                self.assertIsNone(self.c.state.plan)
        for stale in [dict(seen=self.now-31),dict(frame=('other',0)),dict(generation='other'),
                      dict(epoch=review['epoch']+1),dict(measured=np.asarray(review['measured'])+.01)]:
            self.c.operator.stereo_review=dict(review,**stale)
            with self.assertRaises(ValueError):await self.c.operator.handle(move)
            self.assertIsNone(self.c.state.plan)
        self.c.operator.stereo_review=review
        self.c.remote_authority.required=True
        self.c.remote_authority.connected=True
        move.update(epoch=self.c.state.epoch,authority_id=str(uuid.uuid4()),
                    authority_epoch=self.c.state.epoch,authority_deadline=self.now+.5)
        await self.c.operator.handle(move)
        self.assertEqual('moving',self.c.state.phase)
        self.assertIs(self.c.state.plan,reviewed)
        np.testing.assert_allclose(reviewed['path'][-1],default_pose_target(profile))
        with self.assertRaises(ValueError):await self.c.operator.handle(move)

        # Expire the remote lease with fresh local feedback and an on-time servo tick.
        self.now+=.501
        self.c.last_tick=self.now-.01
        self.base.tick()
        await self.c.read_state()
        await self.c.tick()
        self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.state.plan)
        first_receipt=self.c.policy_delivery
        reply=await self.send('stop')
        receipt=reply['policy']
        self.assertIs(first_receipt,receipt)
        self.assertEqual('task_motion_diagnostics',receipt['kind'])
        self.assertEqual(move['request_id'],receipt['request_id'])
        self.assertIn('Remote movement authority expired; 500 ms budget',receipt['reason'])
        self.assertEqual('authority_deadline_missed',receipt['diagnostics'][-2]['kind'])
        self.backend.simulation=True

    async def test_captured_low_elbows_require_review_raise_and_then_allow_a_guarded_task(self):
        from test_raised_ready import sdk_fixture, plan_sdk, START
        from test_tip_height import binding
        from tip_height import check_path, height_floor

        with tempfile.TemporaryDirectory() as folder:
            model, bundle = sdk_fixture(folder)
            self.backend.model = model
            self.backend.q = START.copy()
            await self.c.read_state()
            token = await self.prepare('arms')
            self.backend.simulation = False
            request = dict(operator_token=token, destination='table_ready_splayed', table_mode='model_led',
                           pose_depth_version=1, stereo_review_version=1, **binding(.570))
            async def checked(message):
                try:
                    result = await asyncio.to_thread(plan_sdk, model, bundle, json.loads(json.dumps(message)))
                    return dict(ok=True, plan=result)
                except ValueError as error:
                    return dict(ok=False, error=str(error))
            with patch('pose_depth.record_pose', side_effect=self.depth_fixture), \
                 patch.object(self.c.planning_session, 'request', side_effect=checked):
                reply = await self.send('task_operator_preview', request_id=str(uuid.uuid4()), **request)
                self.assertTrue(reply['ok'],reply['error'])
                await self.c.operation
                self.assertTrue(self.c.policy_delivery['height_override_available'])
                self.assertIsNone(self.c.state.plan)
                np.testing.assert_array_equal(self.backend.q,START)

                # A task cannot initialize jaws or move from the low posture.
                reply = await self.send('task_operator_prepare', mode='arms', token=str(uuid.uuid4()),
                                        initialize_grippers=True, **binding(.570))
                self.assertFalse(reply['ok'])
                self.assertFalse(self.c.policy_initialized)
                self.assertIsNone(self.c.operator.token)
                token = await self.prepare('arms')
                request['operator_token'] = token

                capture = str(uuid.uuid4())
                await self.send('task_operator_stereo_review', request_id=capture, reduced_margin=True, **request)
                await self.c.operation
                event = self.c.policy_delivery
                self.assertEqual('pose_preview',event['stage'],event.get('reason'))
                self.assertTrue(event['stereo_review']['raised_ready'])
                review = self.c.operator.stereo_review
                route = review['plan']
                self.assertAlmostEqual(.570,height_floor(route))
                self.assertIsNone(self.c.state.plan)
                np.testing.assert_array_equal(self.backend.q,START)

                move = dict(request, request_id=str(uuid.uuid4()), capture_id=capture,
                            review_id=route['id'], review_digest=route['digest'], reduced_margin=True)
                for changed in (binding(.569),dict(review_digest='other'),dict(operator_token='other')):
                    self.c.operator.stereo_review = review
                    with self.assertRaises(ValueError):
                        await self.c.operator.handle(dict(move,kind='task_operator_stereo_move',**changed))
                    self.assertIsNone(self.c.state.plan)
                self.c.operator.stereo_review = review
                jaws = self.backend.grippers.copy()
                reply = await self.send('task_operator_stereo_move',**move)
                self.assertTrue(reply['ok'],reply['error'])
                self.assertEqual('moving',self.c.state.phase)
                self.assertTrue(reply['policy']['raised_ready'])
                self.assertIsNone(self.c.operator.stereo_review)
                with self.assertRaises(ValueError):
                    await self.c.operator.handle(dict(move,kind='task_operator_stereo_move'))

                self.backend.simulation = True
                for _ in range(int((route['duration']+.1)*100)):
                    self.c.state = replace(self.c.state,last_authority=self.now+.01)
                    await self.tick(.01)
                self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
                self.assertIsNone(self.c.state.plan)
                check_path(model,[self.c.state.measured],.570)
                np.testing.assert_array_equal(self.backend.grippers,jaws)

                # A fresh, explicitly requested task can move from measured clearance.
                await self.begin_task_cycle()
                self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
                self.c.stop('Fixture complete')

    async def test_table_ready_margin_override_is_reviewed_once_above_the_tabletop(self):
        from preparation_geometry import default_pose_target
        from test_tip_height import binding
        from tip_height import check_path, height_floor

        # Preserve the low measured posture that made the 8 mm margin review necessary.
        history = json.loads((Path(__file__).resolve().parents[2] /
            'tests/Axol.Motion.Tests/table-ready-asymmetric-starts.json').read_text(encoding='utf-8'))
        goal = np.asarray(history[self.backend.model.id]['splayed'])
        start = goal.copy()
        start[0] -= .01
        self.backend.q = start.copy()
        await self.c.read_state()
        token = await self.prepare('arms')
        self.backend.simulation = False
        request = dict(operator_token=token, destination='table_ready_splayed', table_mode='model_led',
                       pose_depth_version=1, stereo_review_version=1, **binding(.524))

        with patch('pose_depth.record_pose', side_effect=self.depth_fixture):
            reply = await self.send('task_operator_preview', request_id=str(uuid.uuid4()), **request)
            self.assertTrue(reply['ok'], reply['error'])
            await self.c.operation
            self.assertTrue(self.c.policy_delivery['height_override_available'])
            self.assertIsNone(self.c.state.plan)

            with self.assertRaisesRegex(ValueError, 'explicit Set pose review'):
                await self.c.operator.handle(dict(request, kind='task_operator_pose',
                                                  request_id=str(uuid.uuid4()), reduced_margin=True))
            self.assertIsNone(self.c.state.plan)

            unsafe = dict(request, **binding(.529))
            reply = await self.send('task_operator_stereo_review', request_id=str(uuid.uuid4()), reduced_margin=True, **unsafe)
            self.assertTrue(reply['ok'], reply['error'])
            await self.c.operation
            self.assertIn('both grippers at least 2 mm', self.c.policy_delivery['reason'])
            self.assertIsNone(self.c.operator.stereo_review)

            capture = str(uuid.uuid4())
            reply = await self.send('task_operator_stereo_review', request_id=capture, reduced_margin=True, **request)
            self.assertTrue(reply['ok'], reply['error'])
            await self.c.operation
        event = self.c.policy_delivery
        self.assertEqual('pose_preview', event['stage'], event.get('reason'))
        self.assertTrue(event['stereo_review']['reduced_margin'])
        self.assertEqual([], event['stereo_review']['cells'])
        self.assertIsNone(self.c.state.plan)
        review = self.c.operator.stereo_review
        plan = review['plan']
        self.assertAlmostEqual(.516, height_floor(plan))
        check_path(self.backend.model, plan['path'], .516)
        from preparation_geometry import scene_default_pose_target
        expected = scene_default_pose_target('preparation_default_table_splayed', self.backend.model,
            dict(binding(.516), table_ready_goal_height=.524, operator_direct=True))
        np.testing.assert_allclose(plan['path'][-1], expected)
        check_path(self.backend.model, [expected], .524)

        move = dict(request, request_id=str(uuid.uuid4()), capture_id=capture,
                    review_id=plan['id'], review_digest=plan['digest'], reduced_margin=True)
        for changed in (dict(reduced_margin=False), binding(.525)):
            self.c.operator.stereo_review = review
            with self.assertRaisesRegex(ValueError, 'Scene height or margin changed'):
                await self.c.operator.handle(dict(move, kind='task_operator_stereo_move', **changed))
            self.assertIsNone(self.c.state.plan)
            self.assertIsNone(self.c.operator.stereo_review)

        self.c.operator.stereo_review = review
        result = await self.send('task_operator_stereo_move', **move)
        self.assertTrue(result['ok'], result['error'])
        self.assertIs(self.c.state.plan, plan)
        self.assertIsNone(self.c.operator.stereo_review)
        self.backend.simulation = True

    async def test_depth_block_cannot_hide_existing_height_override_for_captured_table_ready(self):
        import base64
        from pose_obstacles import CELL, ORIGIN, SHAPE
        from test_raised_ready import sdk_fixture, plan_sdk
        from test_tip_height import binding
        from tip_height import check_path, check_rows, height_floor
        from pose_retraction import POLICY
        fixture=Path(__file__).resolve().parents[2]/'tests/Axol.Motion.Tests/table-override-request.json'
        start=np.asarray(json.loads(fixture.read_bytes())['start'])
        with tempfile.TemporaryDirectory() as folder:
            model,bundle=sdk_fixture(folder)
            self.backend.model=model;self.backend.q=start.copy()
            await self.c.read_state()
            token=await self.prepare('arms')
            self.backend.simulation=False
            async def capture(c,req,current,*,obstacles):
                scene,seen,frame,joints=await self.depth_fixture(c,req,current,obstacles=obstacles)
                bits=np.zeros(SHAPE,dtype=bool);bits[:4,0,0]=True
                cell=tuple(np.floor((model.tips(joints)[0]-ORIGIN)/CELL).astype(int))
                bits[cell]=True
                scene['occupied']=base64.b64encode(np.packbits(bits,bitorder='little')).decode()
                return scene,seen,frame,joints
            async def checked(request):
                try:return dict(ok=True,plan=await asyncio.to_thread(plan_sdk,model,bundle,json.loads(json.dumps(request))))
                except ValueError as error:return dict(ok=False,error=str(error))
            request=dict(operator_token=token,destination='table_ready_splayed',table_mode='model_led',
                         pose_depth_version=1,stereo_review_version=1,pose_retraction_policy=POLICY,**binding(.570))
            with patch('pose_depth.record_pose',side_effect=capture), \
                    patch.object(self.c.planning_session,'request',side_effect=checked):
                await self.send('task_operator_preview',request_id=str(uuid.uuid4()),**request)
                await self.c.operation
                event=self.c.policy_delivery
                self.assertIn('Depth return',event['reason'])
                self.assertTrue(event['height_override_available'])
                self.assertIsNone(self.c.state.plan)
                np.testing.assert_array_equal(self.backend.q,start)
                capture_id=str(uuid.uuid4())
                await self.send('task_operator_stereo_review',request_id=capture_id,reduced_margin=True,**request)
                await self.c.operation
            event=self.c.policy_delivery
            self.assertEqual('pose_preview',event['stage'],event.get('reason'))
            self.assertTrue(event['stereo_review']['reduced_margin'])
            self.assertTrue(event['stereo_review']['cells'])
            review=self.c.operator.stereo_review;plan=review['plan']
            self.assertNotIn('pose_retraction',plan)
            self.assertNotIn('raised_ready_policy',plan)
            self.assertAlmostEqual(.562,height_floor(plan))
            check_path(model,plan['path'],.562)
            check_rows(model,[plan['target']],.570)
            # Reviewing or navigating grants no movement. The exact combined
            # exception still requires its own explicit operator Start.
            self.assertIsNone(self.c.state.plan)
            jaws=self.backend.grippers.copy()
            move=dict(request,request_id=str(uuid.uuid4()),capture_id=capture_id,
                      review_id=plan['id'],review_digest=plan['digest'],reduced_margin=True)
            await self.send('task_operator_stereo_move',**move)
            self.assertIs(self.c.state.plan,plan)
            self.assertIsNone(self.c.operator.stereo_review)
            self.backend.simulation=True
            # Preparation retains a measured 200 ms stop at every intermediate
            # waypoint. Completion must be acknowledged after those stops, not
            # inferred from the nominal motion-only duration.
            stages=plan['preparation_preview']['stages']
            maximum=plan['duration']+.25*max(0,len(stages)-1)+.5
            for _ in range(int(maximum*100)+1):
                self.c.state=replace(self.c.state,last_authority=self.now+.01)
                await self.tick(.01)
                if self.c.state.phase!='moving':break
            self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
            self.assertEqual('pose_complete',self.c.policy_delivery['stage'])
            np.testing.assert_allclose(self.c.state.measured,plan['target'],atol=1e-5)
            np.testing.assert_array_equal(jaws,self.backend.grippers)
    async def test_override_review_does_not_fall_back_on_non_stereo_rejection(self):
        self.backend.simulation=False
        self.c.planning_session.request=AsyncMock(return_value=dict(ok=False,error='SDK self collision'))
        with patch('pose_depth.record_pose',side_effect=self.depth_fixture):
            reply=await self.send('task_operator_stereo_review',request_id=str(uuid.uuid4()),destination='table_ready',
                table_mode='model_led',pose_depth_version=1,stereo_review_version=1)
            self.assertTrue(reply['ok'])
            await self.c.operation
        self.c.planning_session.request.assert_awaited_once()
        self.assertIsNone(self.c.operator.stereo_review)
        self.assertIsNone(self.c.state.plan)
        self.assertFalse(self.backend.enabled)
        self.backend.simulation=True

    async def test_real_table_ready_requires_depth_even_when_other_table_checks_off(self):
        self.backend.simulation=False
        req=dict(request_id=str(uuid.uuid4()),destination='table_ready',table_mode='model_led')
        self.c.planning_session.request=AsyncMock()
        reply=await self.send('task_operator_preview',**req)
        self.assertFalse(reply['ok'])
        with patch('pose_depth.record_pose',side_effect=ValueError('No fresh stereo pair')):
            reply=await self.send('task_operator_preview',pose_depth_version=1,**req)
            self.assertTrue(reply['ok'])
            await self.c.operation
            self.assertIn('No fresh stereo pair',self.c.policy_delivery['reason'])
            self.assertNotIn('illustration',self.c.policy_delivery)
            self.c.planning_session.request.assert_not_awaited()
            self.assertIsNone(self.c.state.plan)
        self.backend.simulation=True

    async def test_table_binding_is_invalidated_by_actual_base_movement(self):
        table=dict(height=.4,near=.8,far=1.2,right=-.5,left=.5)
        reply=await self.send('task_operator_table',workspace=table);self.assertTrue(reply['ok'])
        request=dict(table_mode='measured',workspace=table)
        self.assertEqual(table,self.c.operator.environment(request))
        self.base.frame_epoch+=1;self.base.tick()
        with self.assertRaises(ValueError):self.c.operator.environment(request)
        self.assertIsNone(self.c.operator.environment(dict(table_mode='model_led')))
    def refresh_task_cameras(self):
        for slot in ('overhead','left_arm','right_arm'):
            self.interlock.publish_snapshot('.camera-'+slot,dict(live=True,seen=self.now,source_id=slot,
                history=[dict(sequence=1,seen=self.now)],policy_history=[dict(sequence=1,seen=self.now,published=self.now)]))
        return [dict(slot=slot,source_id=slot,sequence=1) for slot in ('overhead','left_arm','right_arm')]

    async def begin_task_cycle(self,intent='one_chunk',large=False):
        token=await self.prepare('arms',True);self.refresh_task_cameras()
        run=str(uuid.uuid4())
        reply=await self.send('task_begin',run_id=run,source_epoch=self.c.state.epoch,
            mode='continuous' if intent=='continuous' else 'reviewed',execution_intent=intent,
            task_execution_policy='bounded_prefix_v1',joint_target_policy='range_margin_10pct_v1',operator_token=token,table_mode='model_led',
            workspace=None,max_seconds=120,task='Move left hand')
        self.assertTrue(reply['ok'],reply['error'])
        obs=await self.predict_task_cycle(run,large)
        return run,obs

    async def predict_task_cycle(self,run,large=False):
        await self.c.read_state()
        observed=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        self.assertTrue(observed['ok'],observed['error'])
        obs=observed['policy']['observation'];start=np.asarray(obs['state'])
        actions=[]
        for step in range(32):
            row=start.copy()
            if large:row[6]+=.6 if step%2==0 else -.6
            else:row[0]+=.01*(step+1)/32
            actions.append(row.tolist())
        reply=await self.send('task_predict',run_id=run,observation_id=obs['id'],actions=actions,latency_budget=1.)
        self.assertTrue(reply['ok'],reply['error']);await self.c.operation
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        return obs

    async def finish_task_cycle(self):
        duration=self.c.state.plan['duration']
        for _ in range(int((duration+.05)*120)):
            self.now+=1/120;self.base.tick();await self.c.read_state();self.refresh_task_cameras()
            self.c.state=replace(self.c.state,last_authority=self.now);await self.c.tick()

    async def test_one_chunk_operator_intent_starts_without_playback_and_holds_after_one_chunk(self):
        await self.begin_task_cycle()
        await self.finish_task_cycle()
        self.assertEqual('holding',self.c.state.phase);self.assertIsNone(self.c.tasks.run)
        self.assertEqual('task_chunk_complete',self.c.policy_delivery['kind'],self.c.state.reason)

    async def test_continuous_prefix_holds_discards_unused_actions_and_reobserves(self):
        run,first=await self.begin_task_cycle('continuous',large=True)
        self.assertIn('task_prefix',self.c.state.plan)
        epoch=self.c.state.epoch
        await self.finish_task_cycle()
        self.assertEqual('holding',self.c.state.phase);self.assertEqual(epoch,self.c.state.epoch)
        self.assertEqual(run,self.c.tasks.run['id'])
        self.assertIsNone(self.c.tasks.pending);self.assertIsNone(self.c.tasks.observation)
        self.assertEqual('task_segment_complete',self.c.policy_delivery['kind'])
        second=await self.predict_task_cycle(run)
        self.assertNotEqual(first['id'],second['id'])
        np.testing.assert_allclose(self.c.state.plan['native_start'],second['state'],atol=1e-10)
        self.c.stop('Operator Freeze')
        self.assertIsNone(self.c.tasks.run);self.assertEqual('holding',self.c.state.phase)

    async def test_completed_prefix_rejects_a_reused_observation_and_retains_hold(self):
        run,obs=await self.begin_task_cycle('continuous',large=True)
        await self.finish_task_cycle()
        reply=await self.send('task_predict',run_id=run,observation_id=obs['id'],actions=[obs['state']]*32,latency_budget=1.)
        self.assertFalse(reply['ok']);self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.tasks.run)

    async def test_expired_authority_cannot_restart_continuous_motion_after_hold(self):
        from arm_authority import RemoteAuthority
        run,_=await self.begin_task_cycle('continuous',large=True)
        await self.finish_task_cycle()
        self.c.remote_authority=RemoteAuthority(lambda:self.now,required=True)
        self.c.remote_authority.connected=True
        await self.c.read_state()
        observed=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        obs=observed['policy']['observation'];row=obs['state'].copy();row[6]+=.001
        await self.send('task_predict',run_id=run,observation_id=obs['id'],actions=[row]*32,latency_budget=1.)
        await asyncio.gather(self.c.operation,return_exceptions=True)
        self.assertEqual('holding',self.c.state.phase);self.assertIsNone(self.c.tasks.run)
        self.assertIn('authority expired',self.c.state.reason)

    async def test_missing_bounded_policy_is_rejected_before_task_authority(self):
        token=await self.prepare('arms',True)
        reply=await self.send('task_begin',run_id=str(uuid.uuid4()),source_epoch=self.c.state.epoch,
            mode='reviewed',execution_intent='one_chunk',joint_target_policy='range_margin_10pct_v1',operator_token=token,table_mode='model_led',workspace=None)
        self.assertFalse(reply['ok']);self.assertIsNone(self.c.tasks.run)
        self.assertIn('bounded task prefix support',reply['error'])

    def test_direct_default_pose_no_table_model_uses_full_independent_validation(self):
        from preparation_geometry import DEFAULT_POSE_POLICY
        request=dict(start=[0.]*14,action=dict(kind='preparation_default_vr',model_id=self.backend.model.id,
            operator_direct=True,default_pose_policy=DEFAULT_POSE_POLICY,
            preparation_binding=dict(default_pose_policy=DEFAULT_POSE_POLICY,location='unmodeled_scene')))
        result=plan(request,True)
        self.assertNotIn('workspace',result['preparation_preview'])
        self.assertEqual('unmodeled_scene',result['preparation_binding']['location'])
        request['action']['operator_direct']=False
        with self.assertRaises(ValueError):plan(request,True)

    async def test_stop_revokes_pending_pose_intent(self):
        token=await self.prepare('arms')
        gate=asyncio.Event()
        async def delayed(request):
            await gate.wait();return dict(ok=False,error='late result')
        self.c.planning_session.request=delayed
        reply=await self.send('task_operator_pose',operator_token=token,request_id=str(uuid.uuid4()),destination='vr_ready',table_mode='model_led',workspace=None)
        self.assertTrue(reply['ok']);operation=self.c.operation
        await self.send('stop');gate.set();await asyncio.gather(operation,return_exceptions=True)
        self.assertEqual('holding',self.c.state.phase);self.assertIsNone(self.c.operator.token)

    async def test_missing_or_unknown_joint_correction_policy_is_rejected_before_task_authority(self):
        for policy in (None,'unknown'):
            token=await self.prepare('arms',True)
            message=dict(run_id=str(uuid.uuid4()),source_epoch=self.c.state.epoch,mode='reviewed',
                execution_intent='one_chunk',task_execution_policy='bounded_prefix_v1',operator_token=token,
                table_mode='model_led',workspace=None)
            if policy is not None:message['joint_target_policy']=policy
            reply=await self.send('task_begin',**message)
            self.assertFalse(reply['ok']);self.assertIsNone(self.c.tasks.run)
            self.assertIn('joint projection support',reply['error'])

    async def observation_waiting(self):
        token=await self.prepare('arms',True);run=str(uuid.uuid4())
        reply=await self.send('task_begin',run_id=run,source_epoch=self.c.state.epoch,mode='continuous',
            execution_intent='continuous',operator_token=token,table_mode='model_led',workspace=None,
            task_execution_policy='bounded_prefix_v1',joint_target_policy='range_margin_10pct_v1',max_seconds=120)
        self.assertTrue(reply['ok'],reply['error'])
        reply=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        self.assertTrue(reply['ok'],reply['error'])
        return run,reply['policy']['observation']

    async def send_waiting_prediction(self,run,obs,latency=1.):
        actions=[]
        for step in range(1,33):
            row=obs['state'].copy();row[6]+=.0001*step;actions.append(row)
        reply=await self.send('task_predict',run_id=run,observation_id=obs['id'],actions=actions,latency_budget=latency)
        self.assertTrue(reply['ok'],reply['error'])
        await asyncio.gather(self.c.operation,return_exceptions=True)

    async def move_test_clock(self,seconds,heartbeat=True):
        self.now+=seconds;self.base.tick();await self.c.read_state();self.refresh_task_cameras()
        if heartbeat:self.c.state=replace(self.c.state,last_authority=self.now)

    async def test_late_full_plan_gets_one_short_replan_before_any_movement(self):
        run,obs=await self.observation_waiting();requests=[]
        original=self.c.planning_session.request
        async def delayed(request):
            requests.append(request)
            response=await original(request)
            if len(requests)==1:await self.move_test_clock(15.)
            return response
        with patch.object(self.c.planning_session,'request',side_effect=delayed):
            await self.send_waiting_prediction(run,obs,latency=7.)
        self.assertEqual(2,len(requests))
        self.assertFalse(requests[0]['action']['observation_budget']['force_prefix'])
        self.assertTrue(requests[1]['action']['observation_budget']['force_prefix'])
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.assertEqual(6.,self.c.state.plan['duration'])
        self.assertLess(self.now-obs['seen']+self.c.state.plan['duration']+1.,30.)

    async def test_exhausted_budget_holds_and_requests_one_bound_fresh_capture(self):
        run,obs=await self.observation_waiting();before=self.backend.q.copy()
        await self.move_test_clock(24.)
        with patch.object(self.c.planning_session,'request',new_callable=AsyncMock) as request:
            await self.send_waiting_prediction(run,obs);request.assert_not_awaited()
        self.assertEqual('holding',self.c.state.phase);self.assertIsNone(self.c.state.plan)
        self.assertEqual('task_observation_required',self.c.policy_delivery['kind'])
        self.assertEqual(obs['id'],self.c.policy_delivery['observation_id'])
        self.assertEqual(run,self.c.tasks.run['id']);np.testing.assert_array_equal(before,self.backend.q)
        reply=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        self.assertTrue(reply['ok'],reply['error']);fresh=reply['policy']['observation']
        self.assertNotEqual(obs['id'],fresh['id'])
        await self.send_waiting_prediction(run,fresh)
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.assertEqual(0,self.c.tasks.run['observation_refreshes'])

    async def test_repeated_capture_expiry_stops_without_infinite_retry_or_rearming(self):
        run,obs=await self.observation_waiting()
        await self.move_test_clock(24.);await self.send_waiting_prediction(run,obs)
        reply=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        obs=reply['policy']['observation']
        await self.move_test_clock(24.);await self.send_waiting_prediction(run,obs)
        self.assertEqual('holding',self.c.state.phase);self.assertIsNone(self.c.tasks.run)
        self.assertIn('could not be validated in time',self.c.state.reason)

    async def test_expired_authority_cannot_request_fresh_views_or_start_late_plan(self):
        run,obs=await self.observation_waiting()
        self.c.state=replace(self.c.state,phase='planning')
        await self.move_test_clock(24.,heartbeat=False)
        with self.assertRaisesRegex(ValueError,'authority expired'):self.c.tasks.refresh_observation()
        self.assertEqual('planning',self.c.state.phase)
        self.assertIsNotNone(self.c.tasks.observation)
        self.assertNotEqual('task_observation_required',(self.c.policy_delivery or {}).get('kind'))

    async def test_final_start_guard_rejects_a_route_that_outlives_its_observation(self):
        await self.begin_task_cycle();plan=self.c.state.plan
        self.c.state=replace(self.c.state,phase='ready')
        await self.move_test_clock(29.-plan['duration']+.01)
        with self.assertRaisesRegex(ValueError,'insufficient lifetime'):self.c.tasks.start(plan,None)
        self.assertEqual('ready',self.c.state.phase)

    async def test_collision_failure_is_not_hidden_by_automatic_recapture(self):
        run,obs=await self.observation_waiting()
        with patch.object(self.c.planning_session,'request',new_callable=AsyncMock,return_value=dict(ok=False,error='SDK collision fixture')):
            await self.send_waiting_prediction(run,obs)
        self.assertIsNone(self.c.tasks.run);self.assertEqual('holding',self.c.state.phase)
        self.assertIn('SDK collision fixture',self.c.state.reason)
        self.assertEqual('task_failed',self.c.policy_delivery['kind'])


    async def splay_preview(self):
        from surface_recovery import SPLAY
        from test_tip_height import binding
        start = [-.4270493073, -.4909611344, .2782053947, 2.361604929, .3251547813, -.2455993891, -.4882179499,
                 .7473500371, .2446951866, .0630064011, -2.600191593, -.0057594776, -.0584365129, .1128460169]
        self.backend.q = np.array(start)
        await self.c.read_state()
        token = await self.prepare('arms')
        message = dict(operator_token=token, request_id=str(uuid.uuid4()), destination='splay',
                       table_mode='model_led', workspace=None, surface_recovery_policy=SPLAY, **binding(.50))
        reply = await self.send('task_operator_preview', **message)
        self.assertTrue(reply['ok'], reply['error'])
        await self.c.operation
        preview = self.c.policy_delivery
        self.assertEqual('pose_preview', preview['stage'], preview)
        self.assertEqual('holding', self.c.state.phase)
        self.assertFalse(preview['execute'])
        self.assertIsNone(self.c.state.plan)
        self.assertFalse(self.c.policy_initialized)
        return dict(message, request_id=str(uuid.uuid4()), review_id=preview['preview']['id'],
                    review_digest=preview['preview']['digest']), start

    async def test_splay_requires_confirmed_exact_fresh_preview_and_rejects_unreviewed_move(self):
        message, _ = await self.splay_preview()
        rejected = await self.send('task_operator_pose', **message)
        self.assertFalse(rejected['ok'])
        self.assertEqual('holding', self.c.state.phase)
        message, _ = await self.splay_preview()
        rejected = await self.send('task_operator_splay_move', **message)
        self.assertFalse(rejected['ok'])
        self.assertIn('confirm', rejected['error'])
        self.assertEqual('holding', self.c.state.phase)
        message, _ = await self.splay_preview()
        self.now += 45.01
        self.base.tick()
        await self.c.read_state()
        rejected = await self.send('task_operator_splay_move', **message, sweep_clear=True)
        self.assertFalse(rejected['ok'])
        self.assertIn('expired', rejected['error'])
        self.assertEqual('holding', self.c.state.phase)

    async def test_splay_executes_reviewed_route_and_preserves_grippers(self):
        from surface_recovery import complete, validate_path
        jaws = self.backend.grippers.copy()
        message, start = await self.splay_preview()
        reply = await self.send('task_operator_splay_move', **message, sweep_clear=True)
        self.assertTrue(reply['ok'], reply['error'])
        self.assertEqual('splay_started', reply['policy']['stage'])
        self.assertIsNone(self.c.operator.splay_review)
        plan = self.c.state.plan
        self.assertEqual(message['review_id'], plan['id'])
        invalid = np.array(plan['path'])
        invalid[len(invalid)//2, 8] += .001
        with self.assertRaises(ValueError):
            validate_path(self.backend.model, invalid, plan)
        for _ in range(1500):
            self.now += 1/120
            self.base.tick()
            await self.c.read_state()
            self.c.state = replace(self.c.state, last_authority=self.now)
            await self.c.tick()
            if self.c.state.phase != 'moving':
                break
        self.assertEqual('holding', self.c.state.phase, self.c.state.reason)
        self.assertEqual('pose_complete', self.c.policy_delivery['stage'])
        self.assertTrue(complete(self.backend.model, self.backend.q, plan))
        np.testing.assert_allclose(start[7:], self.backend.q[7:], atol=1e-12)
        np.testing.assert_array_equal(jaws, self.backend.grippers)

    async def recovery_fixture(self,execute):
        from test_surface_recovery import START
        from test_tip_height import binding
        from surface_recovery import POLICY
        self.backend.q=np.asarray(START).copy()
        await self.c.read_state()
        if execute:await self.prepare('arms')
        message=dict(operator_token=self.c.operator.token,request_id=str(uuid.uuid4()),destination='lift_clear',
            table_mode='model_led',workspace=None,surface_recovery_policy=POLICY,**binding(.451))
        reply=await self.send('task_operator_pose' if execute else 'task_operator_preview',**message)
        self.assertTrue(reply['ok'],reply['error'])
        await self.c.operation
        self.assertEqual('pose_preview',self.c.policy_delivery['stage'],self.c.policy_delivery)
        return message

    async def test_upward_recovery_preview_never_enables_or_initializes_grippers(self):
        before=self.backend.grippers.copy()
        self.backend.enable=AsyncMock();self.backend.enable_policy=AsyncMock()
        await self.recovery_fixture(False)
        self.backend.enable.assert_not_awaited();self.backend.enable_policy.assert_not_awaited()
        self.assertEqual('readonly',self.c.state.phase)
        self.assertIsNone(self.c.state.plan)
        np.testing.assert_array_equal(before,self.backend.grippers)

    async def test_upward_recovery_executes_then_holds_without_task_or_jaw_movement(self):
        from surface_recovery import complete
        from test_surface_recovery import START
        jaws=self.backend.grippers.copy()
        await self.recovery_fixture(True)
        self.assertEqual('moving',self.c.state.phase)
        plan=self.c.state.plan
        for _ in range(1300):
            self.now+=1/120;self.base.tick();await self.c.read_state()
            self.c.state=replace(self.c.state,last_authority=self.now)
            await self.c.tick()
            if self.c.state.phase!='moving':break
        self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
        self.assertEqual('pose_complete',self.c.policy_delivery['stage'])
        self.assertTrue(complete(self.backend.model,self.backend.q,plan))
        np.testing.assert_array_equal(START[:7],self.backend.q[:7])
        np.testing.assert_array_equal(jaws,self.backend.grippers)
        self.assertFalse(self.c.policy_initialized);self.assertIsNone(self.c.tasks.run)

    async def test_upward_recovery_preserves_watchdog_freshness_and_remote_expiry(self):
        from arm_authority import RemoteAuthority
        for failure in ('watchdog','feedback','authority'):
            if self.c.state.phase=='moving':self.c.stop('Fixture stop')
            self.c.remote_authority=RemoteAuthority(lambda:self.now,False,500)
            await self.recovery_fixture(True)
            self.backend.command=AsyncMock()
            if failure=='watchdog':self.now+=.051
            elif failure=='feedback':self.c.state=replace(self.c.state,seen=self.now-.101)
            else:self.c.state=replace(self.c.state,last_authority=self.now-.501)
            await self.c.tick()
            self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
            self.assertIsNone(self.c.state.plan)
            self.assertIsNone(self.c.operator.token)
            self.assertTrue(any(term in self.c.state.reason for term in ('50 ms','100 ms','500 ms')))
            # Stop may reissue the retained measured hold, but never a recovery target.
            for call in self.backend.command.await_args_list:
                np.testing.assert_array_equal(self.c.state.measured,call.args[0])


    async def retraction_fixture(self,execute):
        from test_pose_retraction import START
        from test_tip_height import binding
        from pose_retraction import POLICY
        self.backend.q=np.asarray(START).copy();await self.c.read_state()
        if execute:await self.prepare('arms')
        request=dict(operator_token=self.c.operator.token,request_id=str(uuid.uuid4()),destination='table_ready',
                     pose_retraction_policy=POLICY,table_mode='model_led',workspace=None,**binding(.451))
        reply=await self.send('task_operator_pose' if execute else 'task_operator_preview',**request)
        self.assertTrue(reply['ok'],reply['error']);await self.c.operation
        self.assertEqual('pose_preview',self.c.policy_delivery['stage'],self.c.policy_delivery)
        return request

    async def test_table_ready_preview_includes_entry_without_enabling_or_moving(self):
        self.backend.enable=AsyncMock();self.backend.enable_policy=AsyncMock();before=self.backend.grippers.copy()
        await self.retraction_fixture(False)
        self.backend.enable.assert_not_awaited();self.backend.enable_policy.assert_not_awaited()
        self.assertEqual('readonly',self.c.state.phase);self.assertIsNone(self.c.state.plan)
        self.assertIn('pose_retraction',self.c.policy_delivery['preview'])
        np.testing.assert_array_equal(before,self.backend.grippers)

    async def test_table_ready_retraction_executes_both_stages_and_holds_exact_destination(self):
        from preparation_geometry import default_pose_target
        jaws=self.backend.grippers.copy();await self.retraction_fixture(True)
        plan=self.c.state.plan;n=plan['pose_retraction']['prefix_samples'];passed_entry=False
        for _ in range(15000):
            self.now+=1/120;self.base.tick();await self.c.read_state()
            self.c.state=replace(self.c.state,last_authority=self.now)
            await self.c.tick()
            passed_entry=passed_entry or self.c.preparation.motion_stage>0
            if self.c.state.phase!='moving':break
        self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
        self.assertTrue(passed_entry)
        self.assertEqual('pose_complete',self.c.policy_delivery['stage'])
        np.testing.assert_allclose(self.backend.q,default_pose_target('preparation_default_table'),atol=.00001,rtol=0)
        np.testing.assert_array_equal(jaws,self.backend.grippers)
        self.assertFalse(self.c.policy_initialized);self.assertIsNone(self.c.tasks.run)

    async def test_table_ready_cannot_leave_entry_until_measured_surface_clears(self):
        from test_pose_retraction import START
        await self.retraction_fixture(True);plan=self.c.state.plan
        boundary=plan['pose_retraction']['prefix_duration'];index=round(boundary*120)
        self.now=self.c.state.started+boundary+.01
        self.c.state=replace(self.c.state,measured=tuple(START),seen=self.now,last_authority=self.now)
        self.base.tick()
        self.assertEqual(index,self.c.preparation.path_index(plan))
        self.now+=.3;self.base.tick()
        self.assertEqual(index,self.c.preparation.path_index(plan))
        self.assertEqual(0,self.c.preparation.motion_stage)
        self.c.state=replace(self.c.state,measured=tuple(plan['path'][index]),seen=self.now)
        self.assertEqual(index,self.c.preparation.path_index(plan))
        self.assertEqual(1,self.c.preparation.motion_stage)

    async def test_scene_override_preview_never_opens_depth_or_enables_motors(self):
        from pose_scene_override import POLICY
        from tip_height import VERSION,MARGIN,GEOMETRY_ID
        self.backend.simulation=False
        self.backend.enable=AsyncMock()
        self.c.planning_session.request=AsyncMock(return_value=dict(ok=False,error='Fixture joint collision'))
        try:
            for destination in ('vr_ready','table_ready','table_ready_splayed'):
                with patch('pose_depth.record_pose',new_callable=AsyncMock) as capture:
                    reply=await self.send('task_operator_preview',request_id=str(uuid.uuid4()),destination=destination,
                        table_mode='measured',workspace=None,pose_depth_version=1,pose_depth_observation=True,
                        pose_scene_override_policy=POLICY,minimum_tip_height=.58,tip_height_version=VERSION,
                        gripper_surface_margin=MARGIN,gripper_surface_geometry=GEOMETRY_ID)
                    self.assertTrue(reply['ok'],reply['error'])
                    await self.c.operation
                    capture.assert_not_awaited()
                    self.backend.enable.assert_not_awaited()
                    action=self.c.planning_session.request.await_args.args[0]['action']
                    self.assertEqual(POLICY,action['pose_scene_override_policy'])
                    self.assertIsNone(action.get('minimum_tip_height'))
                    if destination in ('table_ready','table_ready_splayed'):self.assertEqual(.58,action['table_ready_goal_height'])
                    else:self.assertNotIn('table_ready_goal_height',action)
                    self.assertNotIn('workspace',action)
                    self.assertEqual('failed',self.c.policy_delivery['stage'])
                    self.assertIn('Fixture joint collision',self.c.policy_delivery['reason'])
                    self.assertIsNone(self.c.state.plan)
        finally:self.backend.simulation=True

    async def test_jetson_cartesian_session_replaces_active_plan(self):
        import os
        from test_jetson_cartesian import fixture
        from cartesian_preview import poses
        request=fixture()
        action=request["action"]
        height={k:v for k,v in action.items() if k in ("minimum_tip_height","tip_height_version","gripper_surface_geometry","gripper_surface_margin")}
        limits=json.dumps(dict(elbow=.015,velocity=.05,acceleration=.05,tip=.01))
        with patch.dict(os.environ,AXOL_JETSON_PREVIEW=limits,AXOL_JETSON_NAMED_EXECUTION="1"):
            await self.c.release()
            await self.c.claim()
            self.backend.q=np.array(request["start"])
            await self.c.read_state()
            token=str(uuid.uuid4())
            prepared=await self.send("task_operator_prepare",mode="arms",initialize_grippers=True,
                                     jetson_cartesian_version=1,token=token,**height)
            self.assertTrue(prepared["ok"],prepared["error"])
            await self.c.operation
            run=action["run_id"]
            begun=await self.send("task_begin",run_id=run,source_epoch=self.c.state.epoch,mode="continuous",
                execution_intent="continuous",operator_token=token,table_mode="model_led",workspace=None,
                task="Move both tools",continuity_version=1,cartesian_execution_version=1,cartesian_continuity_version=1,
                jetson_cartesian_version=1,joint_target_policy=action["joint_target_policy"],
                task_execution_policy=action["task_execution_policy"],**height)
            self.assertTrue(begun["ok"],begun["error"])
            for index in range(2):
                await self.tick(1/120)
                reply=await self.send("task_observe",run_id=run,cameras=self.refresh_task_cameras())
                self.assertTrue(reply["ok"],reply["error"])
                obs=self.c.tasks.observation
                self.assertEqual(1,obs["jetson_cartesian_version"])
                joints=np.delete(obs["state"],[7,15])
                frames=self.backend.model.transforms(joints)
                def encode(frame,jaw):
                    return [*frame[:3,3],*frame[:3,0],*frame[:3,1],jaw]
                anchor=encode(frames["left_gripper"],obs["state"][7])+encode(frames["right_gripper"],obs["state"][15])
                binding=dict(action["cartesian"],capture_time_s=obs["seen"],observation_id=obs["id"],anchor=anchor)
                rows=[row.copy() for row in binding["actions"]]
                for row in rows:
                    row[9],row[19]=obs["state"][7],obs["state"][15]
                binding["actions"]=rows
                targets=[encode(l,row[9])+encode(r,row[19]) for (l,r),row in zip(poses(anchor) @ poses(rows),rows)]
                reply=await self.send("task_predict",run_id=run,observation_id=obs["id"],cartesian=binding,
                                      tool_targets=targets,latency_budget=3.)
                self.assertTrue(reply["ok"],reply["error"])
                await self.c.operation
                self.assertEqual("moving",self.c.state.phase,list(self.c.tasks.trace))
                if index==0:
                    parent=self.c.state.plan["id"]
            pending=self.c.tasks.pending
            self.assertIsNotNone(pending,list(self.c.tasks.trace))
            while self.now<pending["start_at"]:
                self.c.state=replace(self.c.state,last_authority=self.now)
                self.refresh_task_cameras()
                await self.tick(1/120)
            self.assertEqual(parent,self.c.state.plan["task_trajectory"]["parent_plan_id"])
            self.assertEqual(pending["id"],self.c.state.plan["id"])
            self.assertTrue((await self.send("stop"))["ok"])
            self.assertIsNone(self.c.tasks.pending)

    async def test_jetson_named_move_from_hold_to_verified_endpoint(self):
        from preparation_geometry import DEFAULT_DESTINATIONS, default_pose_target
        import os
        limits=json.dumps(dict(elbow=.015,velocity=.05,acceleration=.05,tip=.01))
        with patch.dict(os.environ,AXOL_JETSON_PREVIEW=limits,AXOL_JETSON_NAMED_EXECUTION='1'):
            await self.c.release()
            await self.c.claim()
            for destination in DEFAULT_DESTINATIONS:
                goal=default_pose_target(DEFAULT_DESTINATIONS[destination],self.backend.model.id)
                self.backend.q=goal.copy()
                self.backend.q[0]+=.005
                self.c.target=self.backend.q.copy()
                await self.c.read_state()
                token=await self.prepare('arms')
                reply=await self.send('task_operator_pose',operator_token=token,request_id=str(uuid.uuid4()),
                                      destination=destination,table_mode='model_led',workspace=None)
                self.assertTrue(reply['ok'],reply['error'])
                await self.c.operation
                self.assertEqual('moving',self.c.state.phase,self.c.policy_delivery)
                self.assertEqual('axol_jetson',self.c.state.plan['planner'])
                for _ in range(650):
                    self.c.state=replace(self.c.state,last_authority=self.now)
                    await self.tick(1/120)
                    if self.c.state.phase!='moving':break
                self.assertEqual('pose_complete',self.c.policy_delivery.get('stage'),self.c.state.reason)
                np.testing.assert_allclose(self.backend.q,goal,atol=1e-8)
                if destination == "table_ready":
                    await self.prepare("wheels")
                    binding = self.c.operator.binding
                    self.assertTrue((await self.base_send("operator_prepare", **binding))["ok"])
                    self.assertTrue((await self.base_send("operator_arm", neutral=True, **binding))["ok"])
                    sample = await self.base_send("operator_sample", deadman=True, forward=.05,
                        left=0., counterclockwise=0., input_deadline=self.now+.5, **binding)
                    self.assertTrue(sample["ok"],sample["error"])
                    self.assertGreater(self.base.motion.forward,0.)
                    np.testing.assert_allclose(self.c.target,goal,atol=1e-8)
                    self.assertTrue((await self.base_send("stop"))["ok"])
                    self.base.tick()
                    self.assertEqual(Motion(),self.base.motion)
                    await self.prepare("arms")

    async def test_jetson_named_move_stop_and_preview_only(self):
        from preparation_geometry import default_pose_target
        import os
        limits=json.dumps(dict(elbow=.015,velocity=.05,acceleration=.05,tip=.01))
        with patch.dict(os.environ,AXOL_JETSON_PREVIEW=limits,AXOL_JETSON_NAMED_EXECUTION='0'):
            reply=await self.send('task_operator_prepare',mode='arms',token=str(uuid.uuid4()),initialize_grippers=False)
            self.assertFalse(reply['ok'])
            self.assertFalse(self.backend.enabled)
        with patch.dict(os.environ,AXOL_JETSON_PREVIEW=limits,AXOL_JETSON_NAMED_EXECUTION='1'):
            await self.c.release()
            await self.c.claim()
            self.backend.q=default_pose_target('preparation_default_vr',self.backend.model.id)
            self.backend.q[0]+=.02
            await self.c.read_state()
            token=await self.prepare('arms')
            reply=await self.send('task_operator_pose',operator_token=token,request_id=str(uuid.uuid4()),
                                  destination='vr_ready',table_mode='model_led',workspace=None)
            self.assertTrue(reply['ok'],reply['error'])
            await self.c.operation
            self.assertEqual('moving',self.c.state.phase,self.c.policy_delivery)
            self.assertTrue((await self.send('stop'))['ok'])
            await self.tick()
            self.assertEqual('holding',self.c.state.phase)
            self.assertIsNone(self.c.state.plan)

    async def test_scene_override_move_keeps_tracking_stop_without_review(self):
        from pose_scene_override import POLICY
        from preparation_geometry import default_pose_target
        from tip_height import VERSION,MARGIN,GEOMETRY_ID
        self.backend.q=default_pose_target('preparation_default_table')
        await self.c.read_state()
        token=await self.prepare('arms')
        original_grippers=self.backend.grippers.copy()
        reply=await self.send('task_operator_pose',operator_token=token,request_id=str(uuid.uuid4()),
            destination='vr_ready',table_mode='measured',workspace=None,pose_scene_override_policy=POLICY,
            minimum_tip_height=.9,tip_height_version=VERSION,gripper_surface_margin=MARGIN,gripper_surface_geometry=GEOMETRY_ID)
        self.assertTrue(reply['ok'],reply['error'])
        await self.c.operation
        self.assertEqual('moving',self.c.state.phase,self.c.policy_delivery)
        self.assertFalse(self.c.policy_initialized)
        self.assertEqual(6.,self.c.state.plan['rest_contact_threshold'])
        self.backend.q[0]+=.04
        await self.tick()
        self.assertEqual('holding',self.c.state.phase)
        self.assertIn('tracking error',self.c.state.reason)
        np.testing.assert_array_equal(original_grippers,self.backend.grippers)


if __name__=='__main__':unittest.main()


class SdkTargetDiagnosticsTests(unittest.TestCase):
    def test_sdk_target_cache_keeps_arm_order_and_tolerates_unavailable_feedback(self):
        from types import SimpleNamespace
        from arm_server import HardwareArms
        fake=SimpleNamespace(robot=SimpleNamespace(_robot=SimpleNamespace(
            left=SimpleNamespace(_last_q_commanded=np.arange(8.)),
            right=SimpleNamespace(_last_q_commanded=np.arange(8.)+10))))
        np.testing.assert_array_equal(list(range(7))+list(range(10,17)),HardwareArms.commanded_target(fake))
        fake.robot._robot.right._last_q_commanded=None
        self.assertIsNone(HardwareArms.commanded_target(fake))
