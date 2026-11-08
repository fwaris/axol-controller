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

    async def begin(self, *, desktop=False, continuous=True):
        token=await self.prepare('arms',True);self.refresh_task_cameras();run=str(uuid.uuid4())
        reply=await self.send('task_begin',run_id=run,source_epoch=self.c.state.epoch,
            mode='continuous' if continuous else 'reviewed',
            execution_intent='continuous' if continuous else 'one_chunk',
            continuity_version=1 if continuous else None, desktop_plan_version=1 if desktop else None,
            task_execution_policy='bounded_prefix_v1',
            joint_target_policy='range_margin_10pct_v1',operator_token=token,table_mode='model_led',workspace=None,
            max_seconds=120,task='Move left hand')
        self.assertTrue(reply['ok'],reply['error']);return run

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

    async def submit_desktop(self, run, obs, change=None, before_upload=None):
        from app_planner_fixture import numerical_plan

        await self.c.planner_warmup
        self.assertEqual(1, obs.get("desktop_plan_version"))
        self.assertIsNotNone(self.c.desktop_profile)
        rows = []
        for i in range(1, 33):
            q = obs["state"].copy()
            q[6] += .0005 * i
            rows.append(q)
        hello = dict(version=1, token="simulation", generation=self.c.state.generation,
                     run_id=run, observation_id=obs["id"], actions=rows, latency_budget=2.)
        sent = []

        class Socket:
            async def send(self, value):
                sent.append(json.loads(value))

            async def recv(self):
                if not sent:
                    return json.dumps(hello)
                context = sent[0]
                assert context["ok"], context
                plan = await asyncio.to_thread(numerical_plan, json.loads(context["request"]))
                if change is not None:
                    change(plan)
                if before_upload is not None:
                    await before_upload()
                return gzip.compress(json.dumps(plan, allow_nan=False).encode())

        await self.c.tasks.serve_desktop(Socket(), "simulation", lambda: True)
        self.assertGreaterEqual(len(sent), 1)
        return sent[-1]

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

if __name__=='__main__':unittest.main()
