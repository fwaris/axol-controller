"""Remote lease tests use an artificial clock, with no hardware interfaces."""
import sys
from pathlib import Path
import unittest
import uuid
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from arm_authority import RemoteAuthority

class AuthorityDeadlineTests(unittest.TestCase):
    def setUp(self):
        self.now=100.
        self.authority=RemoteAuthority(lambda:self.now,True)
        self.authority.connected=True
        self.identifier=str(uuid.uuid4())
    def message(self,deadline=None,**changes):
        result=dict(authority_id=self.identifier,authority_epoch=2,epoch=2,age_ms=0,can_move=True,authority_deadline=self.now+.5 if deadline is None else deadline)
        result.update(changes);return result
    def test_full_500ms_budget_and_exact_expiry(self):
        self.authority.begin(self.message())
        for elapsed in (.150,.350,.499):
            self.now=100.+elapsed;self.assertFalse(self.authority.expired(0))
        self.now=100.5;self.assertTrue(self.authority.expired(0))
        self.now=100.501;self.assertTrue(self.authority.expired(0))
    def test_delayed_heartbeat_cannot_revive_expired_lease(self):
        self.authority.begin(self.message())
        self.now=100.501
        self.assertEqual('expired',self.authority.renew(self.message()))
        self.assertTrue(self.authority.expired(0))
    def test_transit_time_consumes_budget_instead_of_restarting_it(self):
        deadline=100.5
        self.now=100.350
        self.authority.begin(self.message(deadline))
        self.now=100.499;self.assertFalse(self.authority.expired(0))
        self.now=100.5;self.assertTrue(self.authority.expired(0))
    def test_older_packets_cannot_extend_newer_deadline(self):
        self.authority.begin(self.message())
        self.now=100.10
        self.assertEqual('renewed',self.authority.renew(self.message(100.6)))
        self.assertEqual('superseded',self.authority.renew(self.message(100.55)))
        self.assertEqual(100.6,self.authority.lease.deadline)
    def test_queued_expired_packet_does_not_renew_current_lease(self):
        self.authority.begin(self.message())
        self.now=100.3
        self.assertEqual('expired_packet',self.authority.renew(self.message(100.2)))
        self.assertEqual(100.5,self.authority.lease.deadline)
    def test_stop_requires_new_identity_and_explicit_start(self):
        self.authority.begin(self.message())
        self.authority.revoke()
        self.assertEqual('inactive',self.authority.renew(self.message()))
        self.identifier=str(uuid.uuid4());self.authority.begin(self.message())
        self.assertEqual('stale',self.authority.renew(self.message(authority_id=str(uuid.uuid4()))))
        self.assertEqual('stale',self.authority.renew(self.message(authority_epoch=1)))
    def test_explicit_start_stays_fresh_while_heartbeat_uses_the_shared_budget(self):
        with self.assertRaises(ValueError):self.authority.begin(self.message(age_ms=101))
        self.authority.begin(self.message())
        self.assertEqual('revoked',self.authority.renew(self.message(age_ms=501)))
        self.assertEqual('revoked',self.authority.renew(self.message(can_move=False)))
    def test_jittered_snapshot_renews_within_capture_bound_and_replay_does_not_extend(self):
        self.authority.begin(self.message())
        self.now=100.2
        deadline=100.5867  # capture 100.0867 + 500 ms; 113.3 ms old at send
        self.assertEqual('renewed',self.authority.renew(self.message(deadline,age_ms=113.3)))
        self.now=100.3
        self.assertEqual('superseded',self.authority.renew(self.message(deadline,age_ms=213.3)))
        self.assertEqual(deadline,self.authority.lease.deadline)
        self.now=deadline-.001;self.assertFalse(self.authority.expired(0))
        self.now=deadline;self.assertTrue(self.authority.expired(0))

    def test_input_age_cannot_be_added_on_top_of_the_remote_budget(self):
        self.authority.begin(self.message())
        self.now=100.2
        self.assertEqual('expired_packet',self.authority.renew(self.message(age_ms=113.3)))
        self.assertEqual(100.5,self.authority.lease.deadline)
        with self.assertRaisesRegex(ValueError,'from input capture'):
            self.authority.begin(self.message(age_ms=50))

    def test_configured_snapshot_budget_and_focus_revocation(self):
        for budget,age in ((100,80.),(500,113.3),(1000,650.)):
            with self.subTest(budget=budget):
                self.now=100.
                self.authority=RemoteAuthority(lambda:self.now,True,timeout_ms=budget)
                self.authority.connected=True
                self.authority.begin(self.message(100.+budget/1000.))
                self.now+=age/1000.+.01
                self.assertEqual('renewed',self.authority.renew(
                    self.message(self.now+(budget-age)/1000.,age_ms=age)))
                self.assertEqual('revoked',self.authority.renew(
                    self.message(age_ms=age,can_move=False)))
                self.assertEqual('revoked',self.authority.renew(
                    self.message(age_ms=budget+1)))

    def test_future_nonfinite_and_missing_channel_are_rejected(self):
        for deadline in (100.501,float('nan'),float('inf'),100.):
            with self.assertRaises(ValueError):self.authority.begin(self.message(deadline))
        self.authority.connected=False
        with self.assertRaises(ValueError):self.authority.begin(self.message())
    def test_legacy_numerical_harness_uses_same_500ms_expiry(self):
        legacy=RemoteAuthority(lambda:self.now,False)
        self.now=100.499;self.assertFalse(legacy.expired(100.))
        self.now=100.5;self.assertTrue(legacy.expired(100.))


    def test_revoke_arriving_before_start_prevents_that_start(self):
        self.assertEqual('inactive',self.authority.renew(self.message(can_move=False)))
        with self.assertRaisesRegex(ValueError,'revoked'):
            self.authority.begin(self.message())
        self.identifier=str(uuid.uuid4())
        self.authority.begin(self.message())
        self.assertFalse(self.authority.expired(0))

import asyncio
from dataclasses import dataclass,replace
import json
from types import SimpleNamespace
from arm_authority import serve_authority

@dataclass(frozen=True)
class WireState:
    generation:str
    phase:str='holding'
    last_authority:float=100.

class FakeSocket:
    def __init__(self,hello):
        self.hello=json.dumps(hello)
        self.incoming=asyncio.Queue()
        self.sent=[]
        self.closed=False
        self.block_replies=asyncio.Event()
    async def recv(self):return self.hello
    async def send(self,raw):
        value=json.loads(raw)
        if value['kind']=='authority_ack':await self.block_replies.wait()
        self.sent.append(value)
    def __aiter__(self):return self
    async def __anext__(self):
        value=await self.incoming.get()
        if value is None:raise StopAsyncIteration
        return json.dumps(value)
    async def close(self,*args):self.closed=True

class AuthorityWireTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.now=100.
        self.generation=str(uuid.uuid4())
        self.controller=SimpleNamespace(state=WireState(self.generation),clock=lambda:self.now,
            remote_authority=RemoteAuthority(lambda:self.now,True))
        self.stops=[]
        def stop(reason):
            self.stops.append(reason)
            self.controller.remote_authority.revoke()
            self.controller.state=replace(self.controller.state,phase='holding')
        self.controller.stop=stop
        self.hello=dict(version=1,kind='authority_hello',token='simulation',generation=self.generation)
        self.socket=FakeSocket(self.hello)
        self.trace=[]
        self.server=asyncio.create_task(serve_authority(self.socket,self.controller,'simulation',lambda:True,
            lambda kind,**fields:self.trace.append(dict(kind=kind,**fields))))
        await self.until(lambda:bool(self.socket.sent))
        self.identifier=str(uuid.uuid4())
    async def asyncTearDown(self):
        await self.socket.incoming.put(None)
        await asyncio.wait_for(self.server,1)
    async def until(self,predicate):
        async def wait():
            while not predicate():await asyncio.sleep(0)
        await asyncio.wait_for(wait(),1)
    def message(self,sequence,**changes):
        result=dict(version=1,kind='authority',generation=self.generation,sequence=sequence,
            authority_id=self.identifier,authority_epoch=2,epoch=2,age_ms=0,can_move=True,authority_deadline=self.now+.5)
        result.update(changes);return result
    def begin(self):
        self.controller.remote_authority.begin(self.message(0))
        self.controller.state=replace(self.controller.state,phase='moving')
    async def test_blocked_reply_writer_cannot_block_renewals_or_stop(self):
        self.begin()
        for sequence in range(1,7):
            self.now=100.+sequence*.05
            await self.socket.incoming.put(self.message(sequence))
            await self.until(lambda:self.controller.remote_authority.lease.deadline==self.now+.5)
        self.assertEqual(1,len(self.socket.sent),'Only the hello may be sent while replies are blocked')
        await self.socket.incoming.put(self.message(7,can_move=False))
        await self.until(lambda:bool(self.stops))
        self.assertEqual('holding',self.controller.state.phase)
    async def test_wrong_token_generation_and_second_owner_cannot_revoke_owner(self):
        self.begin()
        for changes in ({'token':'wrong'},{'generation':str(uuid.uuid4())},{}):
            other=FakeSocket(dict(self.hello,**changes))
            await serve_authority(other,self.controller,'simulation',lambda:True)
            self.assertTrue(other.closed)
            self.assertTrue(self.controller.remote_authority.connected)
            self.assertFalse(self.stops)
    async def test_disconnect_stops_motion_and_keeps_hold(self):
        self.begin()
        await self.socket.incoming.put(None)
        await self.server
        self.assertEqual('holding',self.controller.state.phase)
        self.assertIn('disconnected',self.stops[0])
        self.assertFalse(self.controller.remote_authority.connected)
        self.assertIsNone(self.controller.remote_authority.lease)
    async def test_replayed_sequence_revokes_channel(self):
        self.begin()
        await self.socket.incoming.put(self.message(1))
        await asyncio.sleep(.01)
        await self.socket.incoming.put(self.message(1))
        await self.server
        self.assertEqual('holding',self.controller.state.phase)
        self.assertTrue(self.socket.closed)



    async def test_ui_staleness_has_its_own_stop_diagnostic(self):
        self.begin()
        await self.socket.incoming.put(self.message(1,age_ms=540,can_move=False))
        await self.until(lambda:bool(self.stops))
        self.assertIn('UI authority snapshot stale',self.stops[0])
        self.assertIn('500 ms',self.stops[0])

    async def test_remote_expiry_reports_the_500ms_input_deadline(self):
        self.begin();self.now+=.501
        await self.socket.incoming.put(self.message(1))
        await self.until(lambda:bool(self.stops))
        self.assertIn('500 ms input deadline',self.stops[0])

    async def test_delivery_gap_is_distinct_from_stale_ui_input(self):
        self.begin();self.now+=.02
        await self.socket.incoming.put(self.message(1))
        await self.until(lambda:self.controller.remote_authority.lease.deadline==self.now+.5)
        self.now+=.510
        await self.socket.incoming.put(self.message(2))
        await self.until(lambda:bool(self.stops))
        sample=next(value for value in self.trace if value['kind']=='authority_packet')
        self.assertEqual('expired',sample['outcome'])
        self.assertEqual(0,sample['ui_age_ms'])
        self.assertAlmostEqual(510.,sample['receive_gap_ms'])

    async def test_explicit_revocation_is_distinct_from_expiry(self):
        self.begin()
        await self.socket.incoming.put(self.message(1,can_move=False))
        await self.until(lambda:bool(self.stops))
        self.assertIn('explicitly revoked',self.stops[0])

    async def test_planning_revocation_keeps_specific_cause_until_a_new_explicit_start(self):
        self.begin();self.controller.state=replace(self.controller.state,phase='planning')
        await self.socket.incoming.put(self.message(1,age_ms=540,can_move=False))
        await self.until(lambda:self.controller.remote_authority.lease is None)
        self.assertFalse(self.stops)
        self.assertIn('UI authority snapshot stale: 540.0 ms',self.controller.remote_authority.failure_reason())
        self.controller.remote_authority.revoke('Later channel shutdown')
        self.assertIn('UI authority snapshot stale',self.controller.remote_authority.failure_reason())
        with self.assertRaisesRegex(ValueError,'revoked'):self.controller.remote_authority.begin(self.message(2))
        self.identifier=str(uuid.uuid4());self.controller.remote_authority.begin(self.message(3))
        self.assertIsNone(self.controller.remote_authority.loss_reason)

    async def test_channel_loss_while_planning_is_not_labelled_network_deadline(self):
        self.begin();self.controller.state=replace(self.controller.state,phase='planning')
        await self.socket.incoming.put(None);await self.server
        self.assertIn('channel disconnected',self.controller.remote_authority.failure_reason())
        self.assertTrue(self.controller.remote_authority.expired(100.))
        self.assertFalse(self.stops)

class TaskAuthorityBindingTests(unittest.IsolatedAsyncioTestCase):
    async def test_task_setup_epoch_change_keeps_original_heartbeat_binding(self):
        import importlib
        fixture=importlib.import_module('test_tasks').TaskControllerTests()
        await fixture.asyncSetUp()
        try:
            controller=fixture.controller
            controller.remote_authority.required=True
            controller.remote_authority.connected=True
            original_epoch=controller.state.epoch
            identifier=str(uuid.uuid4())
            reply=await fixture.send('task_begin',run_id=fixture.run,source_epoch=original_epoch,
                workspace=importlib.import_module('test_tasks').TABLE,mode='continuous',max_seconds=120,task='fixture',
                authority_id=identifier,authority_epoch=original_epoch,authority_deadline=fixture.now+.5)
            self.assertTrue(reply['ok'],reply['error'])
            self.assertGreater(controller.state.epoch,original_epoch)
            fixture.now+=.35
            outcome=controller.remote_authority.renew(dict(authority_id=identifier,authority_epoch=original_epoch,
                can_move=True,age_ms=0,authority_deadline=fixture.now+.5))
            self.assertEqual('renewed',outcome)
            self.assertEqual(original_epoch,controller.remote_authority.lease.source_epoch)
            controller.stop('Fixture explicit Freeze')
            self.assertIsNone(controller.remote_authority.lease)
        finally:
            await fixture.asyncTearDown()

if __name__=='__main__':unittest.main()
