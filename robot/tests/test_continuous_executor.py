"""Deterministic transport/executor tests; no physical motor drivers."""
import asyncio,copy,gzip,json,sys,unittest,uuid
from dataclasses import replace
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import test_operator_control as fixtures

class ContinuousExecutorTests(unittest.IsolatedAsyncioTestCase):
    asyncSetUp=fixtures.OperatorTests.asyncSetUp
    asyncTearDown=fixtures.OperatorTests.asyncTearDown
    send=fixtures.OperatorTests.send
    base_send=fixtures.OperatorTests.base_send
    prepare=fixtures.OperatorTests.prepare
    refresh_task_cameras=fixtures.OperatorTests.refresh_task_cameras

    async def begin(self, *, desktop=False, continuous=True, cartesian=False, observation_retry=False, sequential=False, solved=False, selected_guards=None):
        if desktop: await self.c.planner_warmup
        token=await self.prepare('arms',True);self.refresh_task_cameras();run=str(uuid.uuid4())
        from tip_height import VERSION, MARGIN, GEOMETRY_ID
        height=dict(minimum_tip_height=-.5,tip_height_version=VERSION,gripper_surface_margin=MARGIN,gripper_surface_geometry=GEOMETRY_ID) if solved else {}
        reply=await self.send('task_begin',task_constraints_version=1 if desktop else None,run_id=run,source_epoch=self.c.state.epoch,**height,
            mode='continuous' if continuous else 'reviewed',
            execution_intent='continuous' if continuous else 'one_chunk',
            execution_strategy='observe_move_hold_v1' if sequential else None,
            sequential_cycle_version=2 if sequential else None,
            endpoint_hold_version=2 if sequential else None,
            endpoint_tolerance_version=(4 if selected_guards is not None else 2) if sequential else None,
            task_guard_limits=selected_guards, endpoint_position_tolerance_mm=4 if selected_guards is not None else 3,
            endpoint_joint_tolerance_degrees=self.c.tasks.endpoint_joint_tolerance if sequential else None,
            continuity_version=1 if continuous and not sequential else None, desktop_plan_version=1 if desktop else None,
            solved_joint_version=1 if solved else None,
            solved_joint_limits=dict(elbow=.025,velocity=.05,acceleration=.1,tip=.02) if solved else None,
            cartesian_execution_version=1 if cartesian or solved else None,
            cartesian_continuity_version=1 if (cartesian or solved) and continuous and not sequential else None,
            observation_retry_version=1 if observation_retry else None,
            task_execution_policy='bounded_prefix_v1',
            joint_target_policy='range_margin_10pct_v1',operator_token=token,table_mode='model_led',workspace=None,
            max_seconds=120,task='Move left hand')
        self.assertTrue(reply['ok'],reply['error']);return run

    async def test_custom_guards_bind_to_real_task_handshake(self):
        from task_completion import CYCLE_DEFAULTS
        limits=dict(CYCLE_DEFAULTS,travel_mm=20,pose_gap_ms=50,stable_ms=300,extra_body_mm=2)
        await self.begin(desktop=True,cartesian=True,sequential=True,solved=True,selected_guards=limits)
        contract=self.c.tasks.run["task_constraints"]
        self.assertEqual(limits,contract["task_guard_limits"])
        self.assertEqual(4,contract["endpoint"]["position_mm"])
        self.assertEqual(.30,contract["endpoint"]["stable_s"])
        self.assertEqual(.020,contract["cycle"]["max_travel_m"])
        self.c.tasks.require_current_constraints()

    async def capture(self,run):
        await self.c.read_state();reply=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        self.assertTrue(reply['ok'],reply['error']);return self.c.tasks.observation

    async def predict(self,run,observed):
        actions=[]
        for i in range(1,33):
            q=observed['state'].copy();q[6]+=.0005*i;actions.append(q)
        reply=await self.send('task_predict',run_id=run,observation_id=observed['id'],actions=actions,latency_budget=2.)
        self.assertTrue(reply['ok'],reply['error']);return self.c.operation

    async def ticks(self,count):
        for _ in range(count):
            self.now+=1/120;self.base.tick();await self.c.read_state();self.refresh_task_cameras()
            self.c.state=replace(self.c.state,last_authority=self.now);await self.c.tick()
            await asyncio.sleep(0)

    async def submit_desktop(self, run, obs, change=None, before_upload=None, cartesian=False, recorded_rows=None, transfer_delay=0):
        from app_planner_fixture import numerical_plan

        await self.c.planner_warmup
        self.assertEqual(1, obs.get("desktop_plan_version"))
        self.assertIsNotNone(self.c.desktop_profile)
        rows = []
        for i in range(1, 33):
            q = obs["state"].copy()
            q[6] += .0005 * i
            rows.append(q)
        if recorded_rows is not None:rows=copy.deepcopy(recorded_rows)
        hello = dict(version=1, token="simulation", generation=self.c.state.generation,
                     run_id=run, observation_id=obs["id"], actions=rows, latency_budget=2.)
        if cartesian:
            def poses(row):
                frames=self.backend.model.transforms(np.r_[row[:7],row[8:15]])
                return [frames[side+'_gripper'] for side in ('left','right')]
            def encode(frames,row):
                return [v for t,jaw in zip(frames,(row[7],row[15])) for v in [*t[:3,3],*t[:3,0],*t[:3,1],jaw]]
            anchor=poses(obs['state'])
            actions=[encode([np.linalg.inv(a)@b for a,b in zip(anchor,poses(row))],row) for row in rows]
            binding=dict(version=1,representation='axol_cartesian_tools_v1',contract_id='a'*64,
                         geometry_id=self.backend.model.id,observation_id=obs['id'],capture_time_s=obs['seen'],
                         anchor=encode(anchor,obs['state']),actions=actions)
            hello.update(actions=actions,cartesian=binding)
        solved=(self.c.tasks.run or {}).get("solved_joint_version")==1
        if solved:hello.update(actions=[],solved_joint_version=1)
        async def payload(request):
            if not solved:return await asyncio.to_thread(numerical_plan,request)
            return dict(solved_joint_version=1,run_id=run,observation_id=obs["id"],
                profile_id=self.c.desktop_profile["profile_id"],model_id=self.c.backend.model.id,
                parent_plan_id=(request["action"].get("splice") or {}).get("parent_plan_id"),
                joint_order=self.c.backend.model.names[:7]+["left_gripper"]+self.c.backend.model.names[7:]+["right_gripper"],source_count=32,solved_count=29,rows=rows[:29])
        sent = []

        if self.c.quic_policy:
            import struct
            offer = obs['planning_context']
            request = copy.deepcopy(offer['request'])
            request['action'].update(actions=hello['actions'],
                latency_budget=min(12.,hello['latency_budget']+offer['planning_latency']))
            if solved:del request['action']['actions']
            if cartesian: request['action']['cartesian']=binding
            text=json.dumps(request,separators=(',',':'),allow_nan=False)
            plan=await payload(request)
            if change is not None: change(plan)
            # The fixture and the runtime use the exact serialized request as digest input.
            header=json.dumps(dict(version=2,token="simulation",generation=self.c.state.generation,
                run_id=run,observation_id=obs['id'],latency_budget=2.,inference_seconds=.05,request=text)).encode()
            packed=struct.pack('<I',len(header))+header+gzip.compress(json.dumps(plan,allow_nan=False).encode())
            class Submission:
                def __init__(self):self.reads=0
                async def recv(inner):
                    inner.reads+=1
                    self.assertEqual(1,inner.reads,"unexpected planning context round trip")
                    await asyncio.sleep(transfer_delay)
                    return packed
                async def send(inner,value):sent.append(json.loads(value))
            if before_upload is not None: await before_upload()
            await self.c.tasks.serve_desktop(Submission(),"simulation",lambda:True)
            self.assertEqual(1,len(sent))
            return sent[0]

        deferred = not solved and not cartesian
        if deferred:
            del hello["actions"]
            hello["deferred_native_version"] = 1
        class Socket:
            async def send(self, value):
                sent.append(json.loads(value))

            async def recv(self):
                if not sent:
                    return json.dumps(hello)
                context = sent[0]
                assert context["ok"], context
                assert 0 < context['planning_budget_seconds'] <= 20., context
                request = json.loads(context["request"])
                if deferred:
                    assert "actions" not in request["action"]
                    request["action"]["actions"] = rows
                plan = await payload(request)
                if change is not None:
                    change(plan)
                if before_upload is not None:
                    await before_upload()
                packed = gzip.compress(json.dumps(plan, allow_nan=False).encode())
                if deferred:
                    evidence=json.dumps(dict(request=json.dumps(request,separators=(",",":")))).encode()
                    return len(evidence).to_bytes(4,"little") + evidence + packed
                return packed

        await self.c.tasks.serve_desktop(Socket(), "simulation", lambda: True)
        self.assertGreaterEqual(len(sent), 1)
        return sent[-1]

    def enable_quic_fixture(self):
        import os,subprocess,tempfile
        self.c.quic_policy=True
        if os.environ.get("AXOL_QUIC_GUARD"):return
        root=Path(__file__).resolve().parents[2]
        import hashlib
        source=root/"native/axol-quic/policy_guard.rs"
        suffix="dll" if os.name=="nt" else "so"
        folder=root/"artifacts"/"quic-test-guards"/hashlib.sha256(source.read_bytes()).hexdigest()
        folder.mkdir(parents=True,exist_ok=True)
        library=folder/("test_guard."+suffix)
        if not library.exists():
            subprocess.run(["rustc","--edition=2021","--crate-type=cdylib",str(source),"-o",str(library)],check=True)
        from unittest.mock import patch
        env=patch.dict(os.environ,{"AXOL_QUIC_GUARD":str(library)})
        env.start()
        self.addCleanup(env.stop)

    async def solved_cycle(self,continuous,sequential=False):
        run=await self.begin(desktop=True,continuous=continuous,sequential=sequential,solved=True)
        obs=await self.capture(run)
        response=await self.submit_desktop(run,obs)
        self.assertTrue(response["ok"],response)
        await self.c.operation
        self.assertEqual("moving",self.c.state.phase,list(self.c.tasks.trace))
        parent=self.c.state.plan
        self.assertEqual(29,parent["solved_count"])
        self.assertNotIn("cartesian_ik",parent)
        self.assertFalse((await self.submit_desktop(run,obs))["ok"])
        if not continuous or sequential:return
        await self.ticks(60)
        next_obs=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,next_obs))["ok"])
        await self.c.operation
        self.assertIsNotNone(self.c.tasks.pending,list(self.c.tasks.trace))
        self.assertEqual(parent["id"],self.c.tasks.pending["task_trajectory"]["parent_plan_id"])
        await self.send("task_pause",run_id=run)
        self.assertIsNone(self.c.tasks.pending)
        self.assertFalse((await self.submit_desktop(run,next_obs))["ok"])

    async def test_solved_livekit_overlap(self): await self.solved_cycle(True)
    async def test_solved_quic_overlap(self):
        self.enable_quic_fixture()
        await self.solved_cycle(True)
    async def test_solved_stop_before_upload(self):
        run=await self.begin(desktop=True,cartesian=True,solved=True)
        obs=await self.capture(run)
        async def stop(): await self.send("task_pause",run_id=run)
        response=await self.submit_desktop(run,obs,before_upload=stop)
        self.assertFalse(response["ok"])
        self.assertIsNone(self.c.state.plan)

    async def test_solved_quic_stale_observation(self):
        self.enable_quic_fixture()
        run=await self.begin(desktop=True,solved=True)
        first=await self.capture(run)
        await self.capture(run)
        self.assertFalse((await self.submit_desktop(run,first))["ok"])
        self.assertIsNone(self.c.state.plan)

    async def test_solved_partial_approach_holds_jaws_and_consumes_no_source_rows(self):
        run = await self.begin(desktop=True, continuous=True, sequential=True, solved=True)
        obs = await self.capture(run)
        def partial(chunk):
            chunk.update(rows=chunk["rows"][:1], solved_count=1, approach_fraction=.125)
            for slot in (7, 15):
                chunk["rows"][0][slot] = obs["state"][slot]
        receipt = await self.submit_desktop(run, obs, change=partial)
        self.assertTrue(receipt["ok"], receipt)
        await self.c.operation
        self.assertEqual("moving", self.c.state.phase, list(self.c.tasks.trace))
        plan = self.c.state.plan
        self.assertEqual([], plan["source_row_samples"])
        np.testing.assert_allclose(np.asarray(plan["path16"])[:,[7,15]], np.tile(np.asarray(obs["state"])[[7,15]], (len(plan["path16"]),1)))

    async def test_task_start_freezes_actual_jetson_limits_for_each_offer(self):
        self.c.tasks.endpoint_joint_tolerance = .75
        run = await self.begin(desktop=True, sequential=True, solved=True)
        snapshot = copy.deepcopy(self.c.tasks.run["task_constraints"])
        self.assertEqual(.75, snapshot["endpoint"]["joint_deg"])
        self.assertEqual(.75, snapshot["endpoint"]["orientation_deg"])
        self.assertEqual(self.c.live_tracking_degrees, snapshot["measured"]["tracking_deg"])
        self.assertEqual(self.c.remote_authority.timeout_ms, snapshot["measured"]["authority_ms"])
        obs = await self.capture(run)
        request, _ = self.c.tasks.desktop_template(obs, 0., self.now)
        self.assertEqual(snapshot, request["action"]["task_constraints"])
        self.assertEqual(snapshot["run_id"], run)
        self.assertGreater(request["action"]["task_remaining_s"], 0.)
        self.c.live_tracking_degrees += .1
        with self.assertRaisesRegex(ValueError, "changed during the run"):
            self.c.tasks.require_desktop_parent(None, request["action"])

    async def test_solved_one_chunk(self): await self.solved_cycle(False)
    async def test_solved_sequential(self): await self.solved_cycle(True,True)

    async def test_quic_transfer_outlasts_legacy_handshake(self):
        self.enable_quic_fixture()
        run = await self.begin(desktop=True, continuous=False)
        obs = await self.capture(run)
        reply = await self.submit_desktop(run, obs, transfer_delay=3.25)
        self.assertTrue(reply["ok"], reply)
        await self.c.operation
        self.assertEqual("moving", self.c.state.phase)

    async def test_quic_single_upload_and_replay_rejection(self):
        self.enable_quic_fixture()
        run=await self.begin(desktop=True,continuous=False)
        obs=await self.capture(run)
        reply=await self.submit_desktop(run,obs)
        self.assertTrue(reply['ok'],reply)
        await self.c.operation
        self.assertEqual('moving',self.c.state.phase,list(self.c.tasks.trace))
        self.assertFalse((await self.submit_desktop(run,obs))['ok'])

    async def test_quic_rejects_old_observation_and_frozen_run(self):
        self.enable_quic_fixture()
        run=await self.begin(desktop=True)
        old=await self.capture(run)
        fresh=await self.capture(run)
        self.assertFalse((await self.submit_desktop(run,old))['ok'])
        self.c.tasks.cancel()
        self.assertFalse((await self.submit_desktop(run,fresh))['ok'])

    async def test_quic_continuation_binds_to_measured_parent(self):
        self.enable_quic_fixture()
        run=await self.begin(desktop=True)
        first=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,first))['ok'])
        await self.c.operation
        initial=self.c.state.plan
        await self.ticks(60)
        successor=await self.capture(run)
        self.assertEqual(initial['id'],successor['planning_context']['request']['action']['splice']['parent_plan_id'])
        self.assertTrue((await self.submit_desktop(run,successor))['ok'])
        await self.c.operation
        self.assertEqual(initial['id'],self.c.tasks.pending['task_trajectory']['parent_plan_id'])

    async def test_quic_cartesian_single_upload(self):
        self.enable_quic_fixture()
        run=await self.begin(desktop=True,continuous=False,cartesian=True)
        obs=await self.capture(run)
        reply=await self.submit_desktop(run,obs,cartesian=True)
        self.assertTrue(reply['ok'],reply)
        await self.c.operation
        self.assertEqual('moving',self.c.state.phase,list(self.c.tasks.trace))

    async def test_desktop_submission_validates_and_hands_off_without_planning_callback(self):
        run = await self.begin(desktop=True)
        first = await self.capture(run)
        self.assertTrue((await self.submit_desktop(run, first))["ok"])
        await self.c.operation
        self.assertEqual("moving", self.c.state.phase, list(self.c.tasks.trace))
        parent = self.c.state.plan
        await self.ticks(60)
        observed = await self.capture(run)
        self.assertTrue((await self.submit_desktop(run, observed))["ok"])
        await self.c.operation
        successor = self.c.tasks.pending
        self.assertIsNotNone(successor, list(self.c.tasks.trace))
        self.assertEqual(parent["id"], successor["task_trajectory"]["parent_plan_id"])
        for entry in [x for x in self.c.tasks.trace if x["kind"] == "validated"]:
            self.assertTrue(entry["stages"]["desktop_submission"])
            self.assertEqual(0., entry["stages"]["app_roundtrip_seconds"])
        await self.ticks(int((successor["start_at"] - self.now) * 120) + 2)
        self.assertEqual(successor["id"], self.c.state.plan["id"])

    async def test_desktop_one_chunk_uses_existing_validator_and_holds(self):
        run = await self.begin(desktop=True, continuous=False)
        observed = await self.capture(run)
        self.assertTrue((await self.submit_desktop(run, observed))["ok"])
        await self.c.operation
        self.assertEqual("moving", self.c.state.phase, self.c.state.reason)
        self.assertTrue(self.c.state.plan["fresh_after_hold"])
        await self.ticks(int(self.c.state.plan["duration"] * 120) + 3)
        self.assertEqual("holding", self.c.state.phase)

    async def test_cartesian_one_chunk_crosses_real_fsharp_and_python_validation_then_holds(self):
        run=await self.begin(desktop=True,continuous=False,cartesian=True)
        observed=await self.capture(run)
        self.assertEqual(1,observed['cartesian_execution_version'])
        self.assertEqual('one_chunk',observed['execution_intent'])
        self.assertTrue((await self.submit_desktop(run,observed,cartesian=True))['ok'])
        await self.c.operation
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.assertEqual('single_chunk_v1',self.c.state.plan['cartesian_ik']['execution'])
        await self.ticks(int(self.c.state.plan['duration']*120)+3)
        self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.tasks.pending)
        await self.ticks(60)
        self.assertEqual('holding',self.c.state.phase)

    async def test_cartesian_continuous_handoff_is_bound_and_c2_then_stops_without_a_successor(self):
        from task_trajectory import sample
        run=await self.begin(desktop=True,cartesian=True)
        first=await self.capture(run)
        self.assertEqual(1,first['cartesian_continuity_version'])
        self.assertEqual('continuous',first['execution_intent'])
        self.assertTrue((await self.submit_desktop(run,first,cartesian=True))['ok'])
        await self.c.operation
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        parent=self.c.state.plan
        started=self.c.state.started
        self.assertEqual('continuous_v1',parent['cartesian_ik']['execution'])
        self.assertEqual(0.,parent['task_trajectory']['smoothing_weight'])
        await self.ticks(60)
        observed=await self.capture(run)
        self.assertNotEqual(first['id'],observed['id'])
        self.assertTrue((await self.submit_desktop(run,observed,cartesian=True))['ok'])
        await self.c.operation
        successor=self.c.tasks.pending
        self.assertIsNotNone(successor,list(self.c.tasks.trace))
        self.assertEqual(parent['id'],successor['task_trajectory']['parent_plan_id'])
        self.assertEqual(observed['id'],successor['cartesian_ik']['binding']['observation_id'])
        for expected,actual in zip(sample(parent,successor['start_at']-started),sample(successor,0.)):
            np.testing.assert_allclose(actual,expected,atol=1e-7,rtol=0.)
        await self.ticks(int((successor['start_at']-self.now)*120)+2)
        self.assertEqual(successor['id'],self.c.state.plan['id'])
        await self.ticks(int(successor['duration']*120)+3)
        self.assertEqual('holding',self.c.state.phase)
        self.assertIsNone(self.c.tasks.pending)

    async def test_cartesian_continuous_rejects_a_canceled_parent(self):
        run=await self.begin(desktop=True,cartesian=True)
        obs=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,obs,cartesian=True))['ok'])
        await self.c.operation
        await self.ticks(60)
        obs=await self.capture(run)
        reply=await self.submit_desktop(run,obs,cartesian=True,before_upload=lambda:self.send('stop'))
        self.assertFalse(reply['ok'])
        self.assertIsNone(self.c.tasks.pending)
        self.assertIsNone(self.c.state.plan)

    async def test_cartesian_cannot_borrow_a_joint_run_or_survive_stop(self):
        run=await self.begin(desktop=True,continuous=False)
        obs=await self.capture(run)
        rejected=await self.submit_desktop(run,obs,cartesian=True)
        self.assertFalse(rejected['ok'])
        self.assertIn('negotiated',rejected['error'])
        self.assertIsNone(self.c.state.plan)
        run=await self.begin(desktop=True,continuous=False,cartesian=True)
        obs=await self.capture(run)
        rejected=await self.submit_desktop(run,obs,cartesian=True,before_upload=lambda:self.send('stop'))
        self.assertFalse(rejected['ok'])
        self.assertIsNone(self.c.state.plan)

    async def observation_gap(self,continuous):
        run=await self.begin(desktop=True,continuous=continuous,cartesian=True,observation_retry=True)
        observed=await self.capture(run)
        if continuous:
            self.assertTrue((await self.submit_desktop(run,observed,cartesian=True))['ok'])
            await self.c.operation
            await self.ticks(60)
        await self.ticks(48)
        cameras=self.refresh_task_cameras()
        for camera in cameras:
            health=self.interlock.read_snapshot('.camera-'+camera['slot'])
            health['policy_history'][0].update(seen=self.now-.2,published=self.now)
            self.interlock.publish_snapshot('.camera-'+camera['slot'],health)
        old=self.c.state
        self.c.tasks.pose_history.clear()
        self.c.tasks.pose_history.append((self.now-.4,np.asarray(observed['state'])))
        await self.c.read_state()
        epoch=self.c.state.epoch
        reply=await self.send('task_observe',run_id=run,cameras=cameras)
        self.assertTrue(reply['ok'],reply['error'])
        policies=[reply['policy']]
        while self.c.tasks.deliveries:
            policies.append(self.c.tasks.delivery())
        retry=next(value for value in policies if value['kind']=='task_observation_retry')
        self.assertEqual('history_gap',retry['code'])
        self.assertEqual(epoch,self.c.state.epoch)
        self.assertIs(old.plan,self.c.state.plan)
        self.assertEqual(run,self.c.tasks.run['id'])
        self.assertIsNone(self.c.tasks.observation)
        self.assertGreater(self.c.tasks.trace[-1]['sample_gap_ms'],100.)
        fresh=await self.capture(run)
        self.assertNotEqual(observed['id'],fresh['id'])
        self.assertAlmostEqual(self.now,fresh['seen'],places=10)
        await self.send('stop')
        self.assertIsNone(self.c.tasks.run)
        self.assertIsNone(self.c.tasks.pending)

    async def test_one_chunk_reacquires_after_a_gap_without_rearming(self):
        await self.observation_gap(False)

    async def test_continuous_reacquires_after_a_gap_without_changing_committed_motion(self):
        await self.observation_gap(True)

    async def test_observation_retry_requires_a_post_start_frame(self):
        run=await self.begin(desktop=True,cartesian=True,observation_retry=True)
        cameras=self.refresh_task_cameras()
        for camera in cameras:
            health=self.interlock.read_snapshot('.camera-'+camera['slot'])
            health['policy_history'][0]['seen']=self.now-.02
            self.interlock.publish_snapshot('.camera-'+camera['slot'],health)
        reply=await self.send('task_observe',run_id=run,cameras=cameras)
        self.assertTrue(reply['ok'],reply['error'])
        self.assertEqual('before_task_start',reply['policy']['code'])
        self.assertIsNone(self.c.tasks.observation)
        self.assertIsNotNone(self.c.tasks.run)

    async def test_desktop_upload_rejects_tampered_samples_and_a_stopped_run(self):
        run = await self.begin(desktop=True)
        observed = await self.capture(run)
        def tamper(plan):
            plan["path"][1][0] += .25
        self.assertTrue((await self.submit_desktop(run, observed, change=tamper))["ok"])
        await self.c.operation
        self.assertEqual("holding", self.c.state.phase)
        self.assertTrue(any("integrity mismatch" in e.get("reason", "") for e in self.c.tasks.trace))
        next_observation = await self.capture(run)
        response = await self.submit_desktop(run, next_observation, before_upload=lambda: self.send("stop"))
        self.assertFalse(response["ok"])
        self.assertEqual("holding", self.c.state.phase)
        self.assertIsNone(self.c.state.plan)

    async def test_latest_slot_replaces_unplanned_predictions_without_cancelling_validation(self):
        run=await self.begin();original=self.c.planning_session.request
        entered=asyncio.Event();release=asyncio.Event();requests=[]
        async def delayed(request):
            requests.append(request);entered.set();await release.wait();return await original(request)
        self.c.planning_session.request=delayed
        first=await self.capture(run);job=await self.predict(run,first);await entered.wait()
        second=await self.capture(run);await self.predict(run,second)
        third=await self.capture(run);await self.predict(run,third)
        self.assertIs(job,self.c.operation);self.assertFalse(job.cancelled())
        self.assertEqual(third['id'],self.c.tasks.latest_prediction[1]['id']);self.assertEqual(1,len(requests))
        release.set();await job
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.assertEqual(first['id'],self.c.tasks.active_observation['id'])
        self.assertIsNot(self.c.tasks.active_observation,self.c.tasks.observation)
        await self.send('stop')
        self.assertIsNone(self.c.tasks.latest_prediction);self.assertIsNone(self.c.tasks.pending)

    async def test_real_validated_successor_commits_without_stopping_and_freeze_discards_it(self):
        run=await self.begin();first=await self.capture(run);await (await self.predict(run,first))
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason);parent=self.c.state.plan
        await self.ticks(60)
        next_observation=await self.capture(run);await (await self.predict(run,next_observation))
        successor=self.c.tasks.pending
        self.assertIsNotNone(successor,list(self.c.tasks.trace))
        self.assertIs(self.c.state.plan,parent)
        self.assertEqual(parent['id'],successor['task_trajectory']['parent_plan_id'])
        count=int((successor['start_at']-self.now)*120)+2
        await self.ticks(count)
        self.assertEqual('moving',self.c.state.phase,self.c.state.reason)
        self.assertEqual(successor['id'],self.c.state.plan['id'])
        self.assertEqual(next_observation['id'],self.c.tasks.active_observation['id'])
        self.assertTrue(any(item['kind']=='handoff' for item in self.c.tasks.trace))
        await self.send('stop');self.assertIsNone(self.c.tasks.run);self.assertIsNone(self.c.tasks.pending)

    async def test_stale_parent_discards_late_reply_and_retains_current_validated_motion(self):
        run=await self.begin();obs=await self.capture(run);await (await self.predict(run,obs));await self.ticks(60)
        entered=asyncio.Event();release=asyncio.Event();original=self.c.planning_session.request
        async def delayed(request):
            entered.set();await release.wait();return await original(request)
        self.c.planning_session.request=delayed
        observed=await self.capture(run);job=await self.predict(run,observed);await entered.wait()
        current=dict(self.c.state.plan,id=str(uuid.uuid4()));self.c.state=replace(self.c.state,plan=current)
        release.set();await job
        self.assertIsNone(self.c.tasks.pending);self.assertIs(self.c.state.plan,current)
        self.assertEqual('moving',self.c.state.phase)
        self.assertTrue(any(item['kind']=='candidate_rejected' for item in self.c.tasks.trace))

    async def test_no_successor_finishes_in_hold_without_rearming(self):
        run=await self.begin();obs=await self.capture(run);await (await self.predict(run,obs))
        duration=self.c.state.plan['duration'];epoch=self.c.state.epoch
        await self.ticks(int(duration*120)+3)
        self.assertEqual('holding',self.c.state.phase,self.c.state.reason)
        self.assertEqual(epoch,self.c.state.epoch);self.assertEqual(run,self.c.tasks.run['id'])
        self.assertIsNone(self.c.tasks.active_observation)
        self.assertTrue(any(item['kind']=='buffer_underrun' for item in self.c.tasks.trace))
        # An expired lease cannot authorize another accepted prediction.
        self.now+=.6;await self.c.read_state();self.base.tick();self.refresh_task_cameras()
        self.c.remote_authority.required=True;self.c.remote_authority.connected=True;self.c.remote_authority.lease=None
        current=await self.capture(run);job=await self.predict(run,current);await job
        self.assertEqual('holding',self.c.state.phase)
        self.assertTrue(any('authority expired' in item.get('reason','') for item in self.c.tasks.trace))

    async def test_short_parent_defers_planning_and_keeps_latest_prediction(self):
        from unittest.mock import AsyncMock
        run=await self.begin();first=await self.capture(run);await(await self.predict(run,first))
        parent=self.c.state.plan
        self.c.tasks.planning_latency=10.
        request=AsyncMock();self.c.planning_session.request=request
        second=await self.capture(run);await self.predict(run,second)
        third=await self.capture(run);await self.predict(run,third)
        self.assertEqual(third['id'],self.c.tasks.latest_prediction[1]['id'])
        request.assert_not_called()
        self.assertIs(parent,self.c.state.plan)
        self.assertEqual('moving',self.c.state.phase)
        self.assertEqual(1,sum(item['kind']=='handoff_deferred' for item in self.c.tasks.trace))
        self.assertFalse(any(item['kind']=='candidate_rejected' for item in self.c.tasks.trace))

    async def test_readonly_warmup_cannot_enable_or_grant_motion_authority(self):
        before=self.backend.q.copy();epoch=self.c.state.epoch
        await self.c.planner_warmup
        self.assertEqual('readonly',self.c.state.phase)
        self.assertFalse(self.backend.enabled)
        self.assertIsNone(self.c.remote_authority.lease)
        self.assertEqual(epoch,self.c.state.epoch)
        np.testing.assert_array_equal(before,self.backend.q)
        self.assertTrue(any(item['kind']=='planner_warmed' for item in self.c.tasks.trace))

    async def test_warmup_wait_uses_new_observations_without_inference_or_authority_changes(self):
        run=await self.begin(desktop=True,cartesian=True,observation_retry=True)
        profile=self.c.desktop_profile;self.c.desktop_profile=None
        epoch=self.c.state.epoch;pose=self.backend.q.copy()
        reply=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        self.assertTrue(reply['ok'],reply['error'])
        self.assertEqual('planner_warming',reply['policy']['code'])
        self.assertIsNone(self.c.tasks.observation)
        self.assertEqual(epoch,self.c.state.epoch)
        np.testing.assert_array_equal(pose,self.backend.q)
        self.c.desktop_profile=profile
        observed=await self.capture(run)
        self.assertIsNotNone(observed)
        self.assertEqual(epoch,self.c.state.epoch)

    async def test_failed_warmup_reports_failure_instead_of_repeated_inference(self):
        run=await self.begin(desktop=True,cartesian=True,observation_retry=True)
        self.c.desktop_profile=None;self.c.desktop_warmup_error='Fixture model export failed'
        reply=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        self.assertFalse(reply['ok'])
        self.assertIn('warmup failed',reply['error'])
        self.assertIn('Fixture model export failed',reply['error'])
        self.assertIsNone(self.c.state.plan)

    def test_desktop_transfer_allowance_is_bounded_by_observation_lifetime(self):
        from task_executor import desktop_upload_budget
        from native_actions import TASK_OBSERVATION_TIMEOUT,TASK_OBSERVATION_RESERVE
        remaining=TASK_OBSERVATION_TIMEOUT-TASK_OBSERVATION_RESERVE-2.
        self.assertEqual(20.,desktop_upload_budget(1.))
        self.assertAlmostEqual(1.25,desktop_upload_budget(remaining-1.25))
        for age in (remaining,remaining+1.,-1.,float('nan'),float('inf')):
            with self.subTest(age=age),self.assertRaises(ValueError):desktop_upload_budget(age)

    async def test_closed_desktop_upload_releases_slot_without_accepting_or_moving(self):
        from websockets.exceptions import ConnectionClosedError
        run=await self.begin(desktop=True)
        obs=await self.capture(run)
        hello=dict(version=1,token='simulation',generation=self.c.state.generation,
            run_id=run,observation_id=obs['id'],actions=[obs['state']]*32,latency_budget=2.)
        sent=[]
        class Socket:
            async def recv(self):
                if not sent:return json.dumps(hello)
                raise ConnectionClosedError(None,None)
            async def send(self,raw):sent.append(json.loads(raw))
        epoch=self.c.state.epoch;pose=self.backend.q.copy()
        await self.c.tasks.serve_desktop(Socket(),'simulation',lambda:True)
        self.assertEqual(1,len(sent))
        self.assertTrue(sent[0]['ok'])
        self.assertIsNone(self.c.tasks.desktop_offer)
        self.assertIsNone(self.c.state.plan)
        self.assertFalse(obs.get('consumed',False))
        self.assertEqual(epoch,self.c.state.epoch)
        np.testing.assert_array_equal(pose,self.backend.q)
        self.assertEqual('channel_closed',self.c.tasks.trace[-1]['code'])

    async def test_desktop_budget_uses_actual_age_and_separate_validation_reserve(self):
        run=await self.begin(desktop=True)
        observed=await self.capture(run)
        self.c.tasks.planning_latency=9.
        self.c.tasks.validation_latency=.4
        message=dict(latency_budget=2.,actions=[observed["state"]]*32)
        now=self.c.clock()
        age=now-observed["seen"]
        request,parent=self.c.tasks.desktop_request(message,observed,age,now)
        self.assertIsNone(parent)
        budget=request["action"]["observation_budget"]
        self.assertEqual(age,budget["age_seconds"])
        self.assertAlmostEqual(.85,budget["delivery_reserve_seconds"])
        self.c.tasks.validation_latency=10.
        request,_=self.c.tasks.desktop_request(message,observed,age,now)
        self.assertEqual(3.,request["action"]["observation_budget"]["delivery_reserve_seconds"])

    async def test_recorded_cup_timing_can_request_a_handoff_before_twelve_second_stop(self):
        from task_executor import handoff_delay
        run=await self.begin(desktop=True)
        first=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,first))["ok"])
        await self.c.operation
        # Replay the observed 7.82 s acceptance cost and 1.50 s inference gap.
        # Keep the real validated parent arrays; the check only needs its horizon.
        parent=dict(self.c.state.plan,duration=12.)
        self.c.state=replace(self.c.state,plan=parent,started=self.now-1.5)
        self.c.tasks.planning_latency=7.821148224989884
        observed=await self.capture(run)
        requested,actual=self.c.tasks.desktop_request(
            dict(latency_budget=1.5,actions=[observed['state']]*32),
            observed,0.,self.now)
        self.assertIs(actual,parent)
        splice=requested['action']['splice']
        self.assertGreater(splice['handoff_delay'],self.c.tasks.planning_latency)
        self.assertLess(splice['start_at']+1.,self.c.state.started+12.)
        self.assertAlmostEqual(handoff_delay(self.c.tasks.planning_latency),splice['handoff_delay'])

    async def test_short_desktop_window_retries_capture_after_hold_without_using_old_pose(self):
        run=await self.begin(desktop=True,observation_retry=True)
        first=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,first))['ok'])
        await self.c.operation
        parent=self.c.state.plan
        self.c.tasks.planning_latency=20.
        epoch=self.c.state.epoch
        self.c.tasks.deliveries.clear()
        reply=await self.send('task_observe',run_id=run,cameras=self.refresh_task_cameras())
        self.assertTrue(reply['ok'],reply['error'])
        self.assertEqual('continuation_window',reply['policy']['code'])
        self.assertIsNone(self.c.tasks.observation)
        self.assertIs(self.c.state.plan,parent)
        self.assertEqual(epoch,self.c.state.epoch)
        self.c.state=replace(self.c.state,phase='holding',plan=None)
        fresh=await self.capture(run)
        self.assertNotEqual(first['id'],fresh['id'])

    async def test_moving_desktop_request_cannot_wait_until_parent_stops(self):
        from unittest.mock import patch,AsyncMock
        run=await self.begin(desktop=True)
        first=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,first))['ok'])
        await self.c.operation
        obs=await self.capture(run)
        self.c.tasks.planning_latency=20.
        hello=dict(version=1,token='simulation',generation=self.c.state.generation,
            run_id=run,observation_id=obs['id'],actions=[obs['state']]*32,latency_budget=2.)
        sent=[]
        class Socket:
            async def recv(self):return json.dumps(hello)
            async def send(self,raw):sent.append(json.loads(raw))
        parent=self.c.state.plan
        with patch('task_executor.asyncio.sleep',new_callable=AsyncMock) as sleep:
            await self.c.tasks.serve_desktop(Socket(),'simulation',lambda:True)
            sleep.assert_not_awaited()
        self.assertFalse(sent[0]['ok'])
        self.assertIn('fresh views',sent[0]['error'])
        self.assertIs(self.c.state.plan,parent)
        self.assertFalse(obs.get('consumed',False))
        self.assertIsNone(self.c.tasks.desktop_offer)

    def test_committed_reference_uses_retimed_path_including_truncated_end(self):
        from task_executor import committed_samples,refill_estimate
        from task_trajectory import sample
        ticks=np.arange(181)[:,None]
        path=np.zeros((181,16))
        path[:,2]=.1*(ticks[:,0]/180)**2
        path[:,7]=1.-ticks[:,0]/180
        plan=dict(id="repaired",duration=1.5,path16=path,velocity16=path*0,acceleration16=path*0)
        ref=committed_samples(plan,2.,2.5,2.75)
        self.assertEqual(ref["committed_steps"],4)
        self.assertEqual(len(ref["samples"]),16)
        for i,q in enumerate(ref["samples"]):
            np.testing.assert_allclose(q,sample(plan,.5+i/15)[0])
        self.assertIsNone(committed_samples(plan,2.,2.5,3.6))
        self.assertIsNone(committed_samples(plan,2.,1.8,2.75))
        self.assertEqual(refill_estimate([1.]*7,1.,.9)[1],"baseline")
        self.assertEqual(refill_estimate([1.]*7+[3.],1.,.9),(3.75,"matched_p95"))

    def test_handoff_estimate_never_changes_authority_or_accepts_nonfinite_timing(self):
        from task_executor import handoff_delay
        for latency in (0.,.1,1.,7.82,12.,20.):
            self.assertGreaterEqual(handoff_delay(latency),latency+.75)
        for latency in (-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):handoff_delay(latency)

if __name__=='__main__':unittest.main()
