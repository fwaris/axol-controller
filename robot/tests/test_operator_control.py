import asyncio
from dataclasses import replace
from pathlib import Path
import sys,tempfile,unittest,uuid
from unittest.mock import AsyncMock,patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from adapter import Controller,Simulator,Motion
from arm_interlock import Interlock
from arm_server import ArmController,SimulatedArms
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
    async def test_height_floor_rejects_gripper_initialization_before_enabling(self):
        before=self.backend.q.copy();jaws=self.backend.grippers.copy()
        result=await self.send('task_operator_prepare',mode='arms',token=str(uuid.uuid4()),initialize_grippers=True,
            minimum_tip_height=.9,tip_height_version=2,gripper_surface_margin=.010,gripper_surface_geometry=__import__("tip_height").GEOMETRY_ID)
        self.assertFalse(result['ok']);self.assertIn('Gripper surface clearance',result['error'])
        self.assertFalse(self.backend.enabled);self.assertFalse(self.c.policy_initialized)
        np.testing.assert_array_equal(before,self.backend.q);np.testing.assert_array_equal(jaws,self.backend.grippers)

    async def test_live_height_floor_violation_stops_without_sending_new_motion(self):
        plan=await self.tracking_fixture();plan.update(minimum_tip_height=.9,tip_height_version=2,gripper_surface_margin=.010,gripper_surface_geometry=__import__("tip_height").GEOMETRY_ID)
        self.backend.command=AsyncMock();before=self.backend.q.copy()
        await self.tick()
        self.assertEqual('holding',self.c.state.phase);self.assertIn('Gripper surface clearance',self.c.state.reason)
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
        self.assertIn('two degrees',self.c.state.reason)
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

    async def test_preview_does_not_enable_or_initialize_and_failure_is_reported(self):
        self.c.planning_session.request=AsyncMock(return_value=dict(ok=False,error='Fixture geometry rejection'))
        reply=await self.send('task_operator_preview',request_id=str(uuid.uuid4()),destination='vr_ready',table_mode='model_led',workspace=None)
        self.assertTrue(reply['ok']);await self.c.operation
        self.assertFalse(self.backend.enabled);self.assertFalse(self.c.policy_initialized)
        self.assertEqual('failed',self.c.policy_delivery['stage'])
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
