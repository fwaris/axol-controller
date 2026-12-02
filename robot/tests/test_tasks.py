import asyncio, copy, math, sys, tempfile, unittest, uuid
from pathlib import Path
from dataclasses import replace
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_server import ArmController, SimulatedArms
from arm_interlock import Interlock
from app_planner_fixture import plan,numerical_plan
from arm_model import Model, RATE, MAX_VEL, MAX_ACCEL
from native_actions import native, ARM_SLOTS, GRIP_SLOTS
from task_trajectory import sample, braking_samples, check_dynamics
from adapter import Controller, Simulator

TABLE=dict(height=.7,near=1.2,far=1.8,right=-.5,left=.5)

def request(returning=False):
    backend=SimulatedArms()
    start=native(backend.q,[.6,.7])
    end=start.copy();end[0]+=.02;end[7]-=.01
    action=dict(kind="task_return" if returning else "task_policy",run_id=str(uuid.uuid4()),
                state=start.tolist(),workspace=TABLE,latency_budget=1.,
                actions=np.linspace(start,end,33)[1:].tolist(),observation_id=str(uuid.uuid4()))
    if returning:
        goal=backend.q.copy();goal[0]+=.02;goal[7]-=.02
        action["target"]=goal.tolist()
    return dict(start=backend.q.tolist(),action=action)

class TaskTrajectoryTests(unittest.TestCase):
    def test_full_horizon_and_reserved_dynamics(self):
        result=plan(request(),True)
        q,v,a=(np.asarray(result[k]) for k in ("path16","velocity16","acceleration16"))
        check_dynamics(q,v,a)
        np.testing.assert_allclose(v[[0,-1]],0,atol=1e-12)
        np.testing.assert_allclose(a[[0,-1]],0,atol=1e-12)
        self.assertGreater(len(q),61)
        self.assertEqual(18,len(result["links"][0]))
        self.assertEqual(len(result["links"]),len(q[::12])+(0 if (len(q)-1)%12==0 else 1))
        for at in np.linspace(0,result["duration"],11):
            stopped=braking_samples(result,at)
            np.testing.assert_allclose(stopped[0][0],sample(result,at)[0],atol=1e-12)
            np.testing.assert_allclose(stopped[1][-1],0,atol=1e-12)
            np.testing.assert_allclose(stopped[2][-1],0,atol=1e-12)

    def test_model_led_tasks_require_explicit_mode_and_keep_native_and_sdk_checks(self):
        value=request();value['action'].update(table_mode='model_led',supervised=True,workspace=None)
        result=plan(value,True)
        self.assertEqual('model_led',result['table_mode'])
        self.assertNotIn('workspace',result)
        for mode,supervised in [('measured',True),('model_led',False),('unknown',True)]:
            changed=request();changed['action'].update(table_mode=mode,supervised=supervised,workspace=None)
            with self.subTest(mode=mode,supervised=supervised),self.assertRaises(ValueError):plan(changed,True)
        for slot,target in [(0,100.),(7,1.1),(8,.8)]:
            changed=request();changed['action'].update(table_mode='model_led',supervised=True,workspace=None)
            changed['action']['actions'][-1][slot]=target
            with self.subTest(slot=slot),self.assertRaises(ValueError):plan(changed,True)
        with patch('sdk_collision.sdk_validate',side_effect=ValueError('SDK collision fixture')):
            with self.assertRaisesRegex(ValueError,'SDK collision fixture'):plan(value,True)
        value=request(True);value['action'].update(table_mode='model_led',supervised=True,workspace=None)
        with self.assertRaises(ValueError):plan(value,True)

    def test_model_led_reference_geometry_is_bound_without_claiming_table_validation(self):
        value=request();value['action'].update(table_mode='model_led',supervised=True,
            workspace=dict(height=1.5,near=-.5,far=2.,right=-2.,left=2.))
        result=plan(value,True)
        self.assertEqual(value['action']['workspace'],result['workspace'])
        value['action']['table_mode']='measured'
        with self.assertRaises(ValueError):plan(value,True)

    def test_saved_return_moves_both_arms_but_preserves_jaws(self):
        value=request(True);result=plan(value,True);q=np.asarray(result["path16"])
        np.testing.assert_allclose(q[-1,ARM_SLOTS],value["action"]["target"],atol=1e-12)
        np.testing.assert_array_equal(q[:,GRIP_SLOTS],np.tile(q[0,GRIP_SLOTS],(len(q),1)))

    def test_invalid_horizon_and_table_rejected(self):
        for change in ("right","nan","table","latency"):
            value=request()
            if change=="right":value["action"]["actions"][-1][8]+=.01
            if change=="nan":value["action"]["actions"][-1][0]=float("nan")
            if change=="table":value["action"]["workspace"]=dict(height=1.5,near=-.5,far=2.,right=-2.,left=2.)
            if change=="latency":value["action"]["latency_budget"]=20.
            with self.subTest(change=change),self.assertRaises(ValueError):plan(value,True)

    def test_replacement_join_matches_position_velocity_and_acceleration(self):
        first=plan(request(),True)
        q,v,a=sample(first,1.)
        value=request()
        value["action"]["splice"]=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=100.,
            elapsed=1.,blend=1.)
        result=numerical_plan(value,True)
        accepted=plan(value,True)
        np.testing.assert_allclose(accepted['velocity16'][0],v,atol=1e-12)
        for key,expected in zip(("path16","velocity16","acceleration16"),(q,v,a)):
            np.testing.assert_allclose(result[key][0],expected,atol=1e-12)
        check_dynamics(*(np.asarray(result[k]) for k in ("path16","velocity16","acceleration16")))

class TaskControllerTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory=tempfile.TemporaryDirectory();self.now=100.
        self.interlock=Interlock(Path(self.directory.name)/"session",clock=lambda:self.now)
        self.backend=SimulatedArms()
        self.controller=ArmController(self.backend,self.interlock,clock=lambda:self.now)
        await self.controller.claim();self.sequence=0
        self.refresh()
        await self.send("policy_initialize")
        await self.controller.operation
        await self.controller.read_state()
        self.run=str(uuid.uuid4())
    def refresh(self):
        base=Controller(Simulator(),clock=lambda:self.now);base.interlock=self.interlock;base.tick()
        self.cameras=[]
        for slot in ("overhead","left_arm","right_arm"):
            self.interlock.publish_snapshot(".camera-"+slot,dict(live=True,seen=self.now,source_id=slot,
                history=[dict(sequence=1,seen=self.now)],policy_history=[dict(sequence=1,seen=self.now,published=self.now)]))
            self.cameras.append(dict(slot=slot,source_id=slot,sequence=1))
    async def send(self,kind,*,can_move=True,age_ms=0,**extra):
        self.sequence+=1
        return await self.controller.handle(dict(version=1,generation=self.controller.state.generation,
            epoch=self.controller.state.epoch,sequence=self.sequence,kind=kind,can_move=can_move,age_ms=age_ms,**extra))
    async def begin(self,mode="reviewed",preview_first=False):
        reply=await self.send("task_begin",run_id=self.run,source_epoch=self.controller.state.epoch,
            workspace=TABLE,mode=mode,preview_first=preview_first,max_seconds=120,task="Move left hand")
        self.assertTrue(reply["ok"],reply["error"])
    async def predict(self):
        observed=await self.send("task_observe",run_id=self.run,cameras=self.cameras)
        self.assertTrue(observed["ok"],observed["error"])
        obs=observed["policy"]["observation"]
        start=np.asarray(obs["state"]);goal=start.copy();goal[0]+=.02
        reply=await self.send("task_predict",run_id=self.run,observation_id=obs["id"],
            actions=np.linspace(start,goal,33)[1:].tolist(),latency_budget=1.)
        self.assertTrue(reply["ok"],reply["error"])
        await self.controller.operation
        return self.controller.state.plan
    async def numerical_replacement(self):
        # Executor-only handoff fixture. Production bridge acceptance is tested
        # separately and still rejects nonzero entry speed at its current gate.
        async def response(request):
            result=await asyncio.to_thread(numerical_plan,request,True)
            return dict(ok=True,plan=result)
        with patch.object(self.controller.planning_session,'request',side_effect=response):
            return await self.predict()

    async def ticks(self,seconds):
        for _ in range(int(seconds*RATE)):
            self.now+=1/RATE;self.refresh()
            await self.controller.read_state()
            if self.controller.tasks.run:
                self.controller.state=replace(self.controller.state,last_authority=self.now)
            await self.controller.tick()
    async def asyncTearDown(self):
        await self.controller.release();self.directory.cleanup()
    async def test_late_heartbeat_preserves_original_stop_and_failure_delivery(self):
        await self.begin()
        reason="Camera input expired during observation"
        self.controller.stop(reason)
        epoch=self.controller.state.epoch
        for _ in range(3):
            reply=await self.send("task_pulse",run_id=self.run)
            self.assertFalse(reply["ok"])
            self.assertEqual(epoch,self.controller.state.epoch)
            self.assertEqual(reason,self.controller.state.reason)
            self.assertEqual("task_failed",reply["policy"]["kind"])
            self.assertEqual(self.run,reply["policy"]["run_id"])
            self.assertIn(reason,reply["policy"]["reason"])
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("holding",self.controller.state.phase)

    async def test_stop_inside_heartbeat_tick_delivers_the_original_failure(self):
        await self.begin()
        epoch=self.controller.state.epoch
        reason="Motion paused: Arm telemetry age 101 ms exceeds 100 ms"
        async def stopped_tick():
            self.controller.stop(reason)
        with patch.object(self.controller,"tick",side_effect=stopped_tick):
            reply=await self.send("task_pulse",run_id=self.run)
        self.assertFalse(reply["ok"])
        self.assertEqual(epoch+1,self.controller.state.epoch)
        self.assertEqual(reason,self.controller.state.reason)
        self.assertEqual(dict(kind="task_failed",run_id=self.run,reason=reason),reply["policy"])

    async def test_old_heartbeat_cannot_stop_or_renew_a_new_run(self):
        await self.begin()
        old=self.run
        self.run=str(uuid.uuid4())
        await self.begin()
        epoch=self.controller.state.epoch
        authority=self.controller.state.last_authority
        self.now+=.01;self.refresh();await self.controller.read_state()
        reply=await self.send("task_pulse",run_id=old)
        self.assertFalse(reply["ok"])
        self.assertEqual(epoch,self.controller.state.epoch)
        self.assertEqual(self.run,self.controller.tasks.run["id"])
        self.assertEqual(authority,self.controller.state.last_authority)
        self.assertEqual(old,reply["policy"]["run_id"])
        self.assertIsNone(self.controller.state.plan)

    async def test_chunk_completion_during_heartbeat_tick_is_not_overwritten(self):
        await self.begin()
        plan=await self.predict()
        self.controller.tasks.run["execution_intent"]="one_chunk"
        self.controller.tasks.start(plan,None)
        self.now+=plan["duration"]+.01
        self.refresh();await self.controller.read_state()
        self.controller.last_tick=self.now
        self.controller.state=replace(self.controller.state,last_authority=self.now)
        epoch=self.controller.state.epoch
        reply=await self.send("task_pulse",run_id=self.run)
        self.assertEqual(dict(kind="task_chunk_complete",run_id=self.run),reply["policy"])
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("holding",self.controller.state.phase)
        self.assertEqual("Chunk complete; holding",self.controller.state.reason)
        self.assertEqual(epoch,self.controller.state.epoch)

    async def test_old_generation_heartbeat_does_not_cancel_active_task(self):
        await self.begin()
        active_run = self.controller.tasks.run['id']
        active_epoch = self.controller.state.epoch
        self.controller.policy_delivery = dict(kind='task_motion_diagnostics', reason='preserve')

        result = await self.controller.handle(dict(
            version=1, generation='old-generation', sequence=999,
            epoch=active_epoch, kind='task_pulse', run_id=active_run))

        self.assertFalse(result['ok'])
        self.assertEqual(active_run, self.controller.tasks.run['id'])
        self.assertEqual(active_epoch, self.controller.state.epoch)
        self.assertEqual(dict(kind='task_motion_diagnostics', reason='preserve'),
                         self.controller.policy_delivery)

    async def test_old_heartbeat_does_not_mask_a_local_control_loop_failure(self):
        await self.begin()
        old=self.run
        self.run=str(uuid.uuid4())
        await self.begin()
        with patch.object(self.controller,"tick",side_effect=RuntimeError("SDK hold command failed")):
            reply=await self.send("task_pulse",run_id=old)
        self.assertFalse(reply["ok"])
        self.assertIsNone(self.controller.tasks.run)
        self.assertIn("SDK hold command failed",self.controller.state.reason)
        self.assertEqual(self.run,reply["policy"]["run_id"])
        self.assertEqual("task_failed",reply["policy"]["kind"])

    async def test_current_heartbeat_still_rejects_stale_local_arm_feedback(self):
        await self.begin()
        self.now+=.101;self.refresh()
        reply=await self.send("task_pulse",run_id=self.run)
        self.assertFalse(reply["ok"])
        self.assertIn("fresh feedback",reply["error"])
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("task_failed",reply["policy"]["kind"])
        self.assertEqual(self.run,reply["policy"]["run_id"])

    async def test_control_traffic_only_renews_the_matching_unexpired_lease(self):
        remote=self.controller.remote_authority
        remote.required=remote.connected=True
        grant=str(uuid.uuid4())
        epoch=self.controller.state.epoch
        renewal=dict(authority_id=grant,authority_epoch=epoch,authority_deadline=self.now+.5,
                     can_move=True,age_ms=0.)
        reply=await self.send("task_begin",run_id=self.run,source_epoch=epoch,
                              workspace=TABLE,mode="reviewed",**renewal)
        self.assertTrue(reply["ok"],reply["error"])
        self.now+=.1
        self.refresh()
        renewal["authority_deadline"]=self.now+.5
        for invalid in (None,dict(renewal,authority_id=str(uuid.uuid4())),
                        dict(renewal,authority_deadline=self.now+5),dict(renewal,age_ms=700)):
            reply=await self.send("status",lease_renewal=invalid)
            self.assertFalse(reply["renewed_control"])
        reply=await self.send("status",lease_renewal=renewal)
        self.assertTrue(reply["renewed_control"])
        self.assertEqual(renewal["authority_deadline"],remote.lease.deadline)
        self.now=renewal["authority_deadline"]
        self.refresh()
        reply=await self.send("status",lease_renewal=dict(renewal,authority_deadline=self.now+.5))
        self.assertFalse(reply["renewed_control"])
        self.assertTrue(remote.expired(0))
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("task_failed",reply["policy"]["kind"])

    async def test_task_pulse_uses_the_independent_lease_without_renewing_it(self):
        remote = self.controller.remote_authority
        remote.required = True
        remote.connected = True
        deadline = self.now + .5
        reply = await self.send(
            "task_begin", run_id=self.run, source_epoch=self.controller.state.epoch,
            workspace=TABLE, mode="reviewed", authority_id=str(uuid.uuid4()),
            authority_epoch=self.controller.state.epoch, authority_deadline=deadline)
        self.assertTrue(reply["ok"], reply["error"])
        last_authority = self.controller.state.last_authority
        self.now += .15
        self.refresh()
        await self.controller.read_state()
        # The legacy control socket stamps snapshots older than 100 ms as false.
        reply = await self.send("task_pulse", run_id=self.run, age_ms=150., can_move=False)
        self.assertTrue(reply["ok"], reply["error"])
        self.assertEqual(deadline, remote.lease.deadline)
        self.assertEqual(last_authority, self.controller.state.last_authority)

        self.now = deadline
        self.refresh()
        await self.controller.read_state()
        reply = await self.send("task_pulse", run_id=self.run)
        self.assertFalse(reply["ok"])
        self.assertIn("500 ms", reply["error"])
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("holding", self.controller.state.phase)

    async def test_model_led_begin_without_measurements_never_skips_review(self):
        reply=await self.send('task_begin',run_id=self.run,source_epoch=self.controller.state.epoch,
            table_mode='model_led',supervised=True,workspace=None,mode='reviewed',max_seconds=120,task='Move left hand')
        self.assertTrue(reply['ok'],reply['error'])
        self.assertEqual('model_led',self.controller.tasks.run['table_mode'])
        initial=self.backend.q.copy();result=await self.predict()
        self.assertEqual('ready',self.controller.state.phase)
        self.assertEqual('model_led',result['table_mode'])
        np.testing.assert_array_equal(initial,self.backend.q)
        reply=await self.send('task_execute',run_id=self.run,plan_id=result['id'],digest=result['digest'])
        self.assertFalse(reply['ok'])
        self.assertNotEqual('moving',self.controller.state.phase)

    async def test_model_led_still_requires_operator_supervision_at_begin(self):
        reply=await self.send('task_begin',run_id=self.run,source_epoch=self.controller.state.epoch,
            table_mode='model_led',supervised=False,workspace=None,mode='continuous')
        self.assertFalse(reply['ok'])
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual('holding',self.controller.state.phase)

    async def test_model_led_continuous_keeps_500ms_authority_deadline(self):
        reply=await self.send('task_begin',run_id=self.run,source_epoch=self.controller.state.epoch,
            table_mode='model_led',supervised=True,workspace=None,mode='continuous',max_seconds=120,task='Move left hand')
        self.assertTrue(reply['ok'],reply['error']);await self.predict()
        for step in range(62):
            self.now+=1/RATE;self.refresh();await self.controller.read_state();await self.controller.tick()
            if step in (21,58):self.assertEqual('moving',self.controller.state.phase)
        self.assertEqual('holding',self.controller.state.phase)
        self.assertIsNone(self.controller.tasks.run)

    async def test_reviewed_motion_requires_exact_complete_playback(self):
        await self.begin();result=await self.predict()
        self.assertEqual("ready",self.controller.state.phase)
        reply=await self.send("task_preview_begin",run_id=self.run,plan_id=result["id"],digest=result["digest"])
        self.assertTrue(reply["ok"])
        await self.ticks(result["duration"]+.01)
        reply=await self.send("task_preview_complete",run_id=self.run,plan_id=result["id"],digest=result["digest"])
        self.assertTrue(reply["ok"],reply["error"])
        reply=await self.send("task_execute",run_id=self.run,plan_id=result["id"],digest=result["digest"])
        self.assertTrue(reply["ok"],reply["error"])
        await self.ticks(result["duration"]+.05)
        self.assertEqual("holding",self.controller.state.phase)
        self.assertEqual("task_segment_complete",self.controller.policy_delivery["kind"])
    async def test_freeze_invalidates_preview_and_late_inference(self):
        await self.begin();result=await self.predict()
        await self.send("stop")
        self.assertIsNone(self.controller.tasks.run)
        reply=await self.send("task_execute",run_id=self.run,plan_id=result["id"],digest=result["digest"])
        self.assertFalse(reply["ok"]);self.assertEqual("holding",self.controller.state.phase)
    async def test_late_begin_cannot_restart_after_freeze(self):
        epoch=self.controller.state.epoch
        await self.send("stop")
        reply=await self.send("task_begin",run_id=self.run,source_epoch=epoch,workspace=TABLE,mode="continuous")
        self.assertFalse(reply["ok"]);self.assertIsNone(self.controller.tasks.run)
    async def test_continuous_deadline_holds_without_replaying(self):
        await self.begin("continuous");result=await self.predict()
        self.assertEqual("moving",self.controller.state.phase)
        await self.ticks(result["duration"]+.05)
        self.assertEqual("holding",self.controller.state.phase)
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("task_failed",self.controller.policy_delivery["kind"])
    async def test_pause_follows_bounded_braking_path(self):
        await self.begin("continuous");await self.predict()
        await self.ticks(.5)
        reply=await self.send("task_pause",run_id=self.run)
        self.assertTrue(reply["ok"],reply["error"])
        self.assertTrue(self.controller.tasks.braking)
        await self.ticks(1.05)
        self.assertEqual("holding",self.controller.state.phase)
        self.assertEqual("task_paused",self.controller.policy_delivery["kind"])
    async def test_return_and_freeze_preserve_grippers(self):
        initial=self.backend.grippers.copy();target=self.backend.q.copy();target[0]+=.02;target[7]-=.02
        reply=await self.send("task_return",run_id=self.run,source_epoch=self.controller.state.epoch,workspace=TABLE,
            target=target.tolist(),simulation=True,model_id=self.backend.model.id)
        self.assertTrue(reply["ok"],reply["error"])
        await self.controller.operation
        await self.ticks(.2);await self.send("stop")
        self.assertEqual("holding",self.controller.state.phase)
        np.testing.assert_array_equal(initial,self.backend.grippers)
    async def test_return_reaches_saved_pose_and_stops(self):
        target=self.backend.q.copy();target[0]+=.01;target[7]-=.01
        reply=await self.send("task_return",run_id=self.run,source_epoch=self.controller.state.epoch,workspace=TABLE,
            target=target.tolist(),simulation=True,model_id=self.backend.model.id)
        self.assertTrue(reply["ok"],reply["error"])
        await self.controller.operation
        result=self.controller.state.plan
        await self.ticks(result["duration"]+.05)
        self.assertEqual("holding",self.controller.state.phase)
        self.assertEqual("task_returned",self.controller.policy_delivery["kind"])
        np.testing.assert_allclose(self.backend.q,target,atol=1e-5)
    async def test_failed_validation_keeps_hold(self):
        await self.begin()
        observed=await self.send("task_observe",run_id=self.run,cameras=self.cameras)
        obs=observed["policy"]["observation"]
        actions=np.tile(obs["state"],(32,1));actions[-1,0]=float("nan")
        await self.send("task_predict",run_id=self.run,observation_id=obs["id"],actions=actions.tolist(),latency_budget=1.)
        await asyncio.gather(self.controller.operation,return_exceptions=True)
        self.assertEqual("holding",self.controller.state.phase)
        self.assertIsNone(self.controller.tasks.run)
    async def test_heartbeat_expiry_stops_continuous_motion(self):
        await self.begin("continuous");await self.predict()
        for step in range(62):
            self.now+=1/RATE;self.refresh();await self.controller.read_state();await self.controller.tick()
            if step in (21,58):self.assertEqual("moving",self.controller.state.phase)
        self.assertEqual("holding",self.controller.state.phase)
        self.assertIsNone(self.controller.tasks.run)



    async def test_continuous_replacement_is_single_and_c2_at_handoff(self):
        await self.begin("continuous");first=await self.predict()
        await self.ticks(.25)
        await self.numerical_replacement()
        pending=self.controller.tasks.pending
        self.assertIsNotNone(pending)
        q,v,a=sample(first,pending["start_at"]-self.controller.state.started)
        for key,expected in zip(("path16","velocity16","acceleration16"),(q,v,a)):
            np.testing.assert_allclose(pending[key][0],expected,atol=1e-10)
        await self.ticks(pending["start_at"]-self.now+.02)
        self.assertEqual(pending["id"],self.controller.state.plan["id"])
        self.assertIsNone(self.controller.tasks.pending)
        self.assertEqual("moving",self.controller.state.phase)
        await self.send("stop")
        self.assertIsNone(self.controller.tasks.run)

    async def test_freeze_cancels_inflight_validation_and_repeated_freeze_is_effective(self):
        await self.begin()
        observed=await self.send("task_observe",run_id=self.run,cameras=self.cameras)
        obs=observed["policy"]["observation"]
        start=np.asarray(obs["state"]);goal=start.copy();goal[0]+=.02
        await self.send("task_predict",run_id=self.run,observation_id=obs["id"],
            actions=np.linspace(start,goal,33)[1:].tolist(),latency_budget=1.)
        operation=self.controller.operation
        epoch=self.controller.state.epoch
        for _ in range(3): await self.send("stop")
        await asyncio.gather(operation,return_exceptions=True)
        self.assertGreaterEqual(self.controller.state.epoch,epoch+3)
        self.assertIsNone(self.controller.tasks.run)
        self.assertIsNone(self.controller.state.plan)
        self.assertEqual("holding",self.controller.state.phase)

    async def test_invalid_pending_replacement_brakes_and_never_restarts(self):
        await self.begin("continuous");await self.predict();await self.ticks(.2)
        observed=await self.send("task_observe",run_id=self.run,cameras=self.cameras)
        obs=observed["policy"]["observation"]
        actions=np.tile(obs["state"],(32,1));actions[-1,8]+=.2
        await self.send("task_predict",run_id=self.run,observation_id=obs["id"],
            actions=actions.tolist(),latency_budget=1.)
        await self.controller.operation
        self.assertTrue(self.controller.tasks.braking)
        await self.ticks(1.05)
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("holding",self.controller.state.phase)

    def test_routine_status_keeps_motor_buffers_local_and_payload_size_bounded(self):
        import json
        source=native(self.backend.q,self.backend.grippers).tolist()
        sizes=[]
        for count in (721,2881):
            plan=dict(id=str(uuid.uuid4()),duration=(count-1)/RATE,task=True,
                start=self.backend.q.tolist(),target=self.backend.q.tolist(),
                path=[self.backend.q.tolist() for _ in range(count)],
                path16=[source.copy() for _ in range(count)],
                velocity16=[[.00123456789*(index+1)/(joint+1) for joint in range(16)] for index in range(count)],
                acceleration16=[[.000123456789*(index+1)/(joint+1) for joint in range(16)] for index in range(count)],
                links=[[[0.,0.,0.]]*18]*61,preparation_preview={'links':[]})
            self.controller.state=replace(self.controller.state,plan=plan)
            payload=self.controller.status()
            wire=json.dumps(payload,separators=(',',':')).encode()
            sizes.append(len(wire))
            for key in ('path','path16','velocity16','acceleration16','links','preparation_preview'):
                self.assertFalse(key in payload['plan'], 'Motor buffers leaked into routine status: '+key)
            # Projection must not mutate the exact buffers used by execution.
            self.assertIs(plan,self.controller.state.plan)
            self.assertEqual(count,len(plan['velocity16']))
            self.assertEqual(count,len(plan['acceleration16']))
            self.assertEqual(plan['id'],payload['plan']['id'])
        self.assertLess(max(sizes),4096)
        self.assertLess(abs(sizes[0]-sizes[1]),32)
        self.controller.state=replace(self.controller.state,plan=None)

    def transferred_capture(self, captured, published=None, receipts=True):
        for camera in self.cameras:
            receipt=dict(sequence=camera['sequence'],seen=captured,
                         published=captured+.01 if published is None else published)
            self.interlock.publish_snapshot('.camera-'+camera['slot'],dict(
                live=True,seen=self.now,source_id=camera['source_id'],
                history=[dict(sequence=camera['sequence'],seen=captured),dict(sequence=999,seen=self.now)],
                policy_history=[receipt] if receipts else []))

    async def test_remote_native_transfer_uses_attested_capture_time_and_historical_pose(self):
        await self.begin()
        captured=self.now
        original=native(self.backend.q,self.backend.grippers).copy()
        for _ in range(480):
            self.now+=1/RATE
            self.backend.q[0]+=.000001
            await self.controller.read_state()
        self.refresh()
        self.transferred_capture(captured)
        # Strict local/legacy frame expiry remains unchanged.
        with self.assertRaisesRegex(ValueError,'Frozen policy camera frame expired'):
            self.controller.check_policy_cameras(self.cameras)
        reply=await self.send('task_observe',run_id=self.run,cameras=self.cameras)
        self.assertTrue(reply['ok'],reply['error'])
        observation=reply['policy']['observation']
        self.assertAlmostEqual(captured,observation['seen'])
        np.testing.assert_allclose(original,observation['state'])
        self.assertGreater(observation['transfer_age_ms'],3900)
        self.assertEqual('holding',self.controller.state.phase)
        self.assertIsNone(self.controller.state.plan)

    async def test_receiver_checks_the_full_stereo_and_cross_camera_exposure_range(self):
        await self.begin()
        captured=self.now
        self.now+=.3;self.refresh();await self.controller.read_state()
        self.transferred_capture(captured,published=self.now)
        for slot in ('overhead','left_arm'):
            health=self.interlock.read_snapshot('.camera-'+slot)
            receipt=health['policy_history'][0]
            if slot=='overhead':receipt['latest_seen']=captured+.14
            else:receipt['seen']=captured-.02
            self.interlock.publish_snapshot('.camera-'+slot,health)
        reply=await self.send('task_observe',run_id=self.run,cameras=self.cameras)
        self.assertFalse(reply['ok'])
        self.assertIn('150 ms',reply['error'])
        self.assertEqual('task_failed',reply['policy']['kind'])
        self.assertIsNone(self.controller.tasks.run)
        self.assertIsNone(self.controller.state.plan)

    async def test_transfer_beyond_five_seconds_notifies_and_revokes_run(self):
        await self.begin();captured=self.now
        self.now+=5.01;self.refresh();await self.controller.read_state()
        self.transferred_capture(captured)
        reply=await self.send('task_observe',run_id=self.run,cameras=self.cameras)
        self.assertFalse(reply['ok'])
        self.assertIn('snapshot transfer expired',reply['error'])
        self.assertEqual('task_failed',reply['policy']['kind'])
        self.assertEqual(self.run,reply['policy']['run_id'])
        self.assertIsNone(self.controller.tasks.run)
        self.assertIsNone(self.controller.state.plan)

    async def test_live_preview_sequence_is_not_a_native_capture_receipt(self):
        await self.begin();self.transferred_capture(self.now,receipts=False)
        reply=await self.send('task_observe',run_id=self.run,cameras=self.cameras)
        self.assertFalse(reply['ok'])
        self.assertIn('receipt unavailable',reply['error'])
        self.assertEqual('task_failed',reply['policy']['kind'])

    async def test_native_staleness_before_transfer_is_still_rejected(self):
        await self.begin();captured=self.now-.7
        self.transferred_capture(captured,published=self.now)
        reply=await self.send('task_observe',run_id=self.run,cameras=self.cameras)
        self.assertFalse(reply['ok'])
        self.assertIn('stale before transfer',reply['error'])

    async def test_capture_receipt_does_not_override_stale_live_feed(self):
        await self.begin();self.transferred_capture(self.now)
        old={camera['slot']:self.interlock.read_snapshot('.camera-'+camera['slot']) for camera in self.cameras}
        self.now+=.501;self.refresh();await self.controller.read_state()
        for slot,snapshot in old.items():self.interlock.publish_snapshot('.camera-'+slot,snapshot)
        reply=await self.send('task_observe',run_id=self.run,cameras=self.cameras)
        self.assertFalse(reply['ok'])
        self.assertIn('camera stale',reply['error'])

    async def test_capture_receipt_does_not_override_arm_feedback_age(self):
        await self.begin();self.now+=.101;self.refresh();self.transferred_capture(self.now-.05)
        reply=await self.send('task_observe',run_id=self.run,cameras=self.cameras)
        self.assertFalse(reply['ok'])
        self.assertIn('fresh feedback',reply['error'])

    async def test_changed_camera_source_invalidates_run(self):
        await self.begin("continuous");await self.predict();await self.ticks(.1)
        self.interlock.publish_snapshot(".camera-overhead",dict(live=True,seen=self.now,source_id="new",
            history=[dict(sequence=1,seen=self.now)],policy_history=[dict(sequence=1,seen=self.now,published=self.now)]))
        self.cameras[0]["source_id"]="new"
        reply=await self.send("task_observe",run_id=self.run,cameras=self.cameras)
        self.assertFalse(reply["ok"])
        self.assertIsNone(self.controller.tasks.run)

    async def test_return_requires_enabled_arms_compatible_identity_and_clear_path(self):
        initial=self.backend.grippers.copy()
        for reason in ("identity","table","disabled"):
            if reason=="disabled": self.backend.enabled=False
            reply=await self.send("task_return",run_id=str(uuid.uuid4()),source_epoch=self.controller.state.epoch,
                workspace=(dict(height=1.5,near=-.5,far=2.,right=-2.,left=2.) if reason=="table" else TABLE),
                target=self.backend.q.tolist(),simulation=reason!="identity",model_id=self.backend.model.id)
            if reply["ok"]: await asyncio.gather(self.controller.operation,return_exceptions=True)
            self.assertIsNone(self.controller.tasks.run)
            np.testing.assert_array_equal(initial,self.backend.grippers)
        self.assertFalse(self.backend.enabled)

    async def test_return_tracking_failure_holds(self):
        target=self.backend.q.copy();target[0]+=.01
        await self.send("task_return",run_id=self.run,source_epoch=self.controller.state.epoch,workspace=TABLE,
            target=target.tolist(),simulation=True,model_id=self.backend.model.id)
        await self.controller.operation
        plan_id=self.controller.state.plan['id']
        self.backend.q[1]+=.1
        await self.controller.read_state();await self.controller.tick()
        self.assertIsNone(self.controller.tasks.run)
        self.assertEqual("holding",self.controller.state.phase)
        name=self.backend.model.names[1]
        self.assertIn(name,self.controller.state.reason)
        trace=self.controller.tasks.trace[-2]
        self.assertEqual('joint_tracking_failure',trace['kind'])
        self.assertEqual(plan_id,trace['plan_id'])
        self.assertEqual(name,trace['joint'])
        self.assertAlmostEqual(math.degrees(.1),trace['error_deg'])
        self.assertGreaterEqual(trace['feedback_age_ms'],0.)


    async def test_continuous_first_preview_does_not_move_until_exact_execute(self):
        await self.begin("continuous",preview_first=True)
        result=await self.predict()
        self.assertEqual("ready",self.controller.state.phase)
        await self.send("task_preview_begin",run_id=self.run,plan_id=result["id"],digest=result["digest"])
        await self.ticks(result["duration"]+.01)
        await self.send("task_preview_complete",run_id=self.run,plan_id=result["id"],digest=result["digest"])
        reply=await self.send("task_execute",run_id=self.run,plan_id=result["id"],digest=result["digest"])
        self.assertTrue(reply["ok"],reply["error"])
        self.assertEqual("task_started",reply["policy"]["kind"])
        self.assertEqual("moving",self.controller.state.phase)
        self.assertFalse(self.controller.tasks.run["preview_first"])
        await self.ticks(.2);await self.numerical_replacement()
        self.assertIsNotNone(self.controller.tasks.pending)


if __name__=="__main__":unittest.main()


class StreamIdentityTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp = TaskControllerTests.asyncSetUp
    asyncTearDown = TaskControllerTests.asyncTearDown
    begin = TaskControllerTests.begin
    transferred_capture = TaskControllerTests.transferred_capture
    refresh = TaskControllerTests.refresh
    send = TaskControllerTests.send
    async def test_stream_receipt_rejects_mismatched_generation_or_frame(self):
        await self.begin()
        self.transferred_capture(self.now, published=self.now)
        for camera in self.cameras:
            health=self.controller.interlock.read_snapshot('.camera-'+camera['slot'])
            health['policy_history'][0].update(stream_generation='stream-a',frame_id=42)
            self.controller.interlock.publish_snapshot('.camera-'+camera['slot'],health)
            camera.update(stream_generation='stream-a',frame_id=42)
        self.controller.task_snapshot_times(self.cameras)
        self.cameras[0]['stream_generation']='stream-b'
        with self.assertRaisesRegex(ValueError,'Stream frame identity'):
            self.controller.task_snapshot_times(self.cameras)
