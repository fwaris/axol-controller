"""Global delivery budgets; tests never import hardware drivers."""
import os,sys,unittest,uuid
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from remote_link import validate_timeout_ms,parse_timeout_ms,configured_timeout_ms,outstanding_capacity
from adapter import Controller,Simulator
from arm_authority import RemoteAuthority

class ConfigurationTests(unittest.TestCase):
    def test_bounds_defaults_and_no_silent_clamping(self):
        for value in (100,250,500,1000,2000):self.assertEqual(value,validate_timeout_ms(value))
        for value in (0,99,2001,True,500.,'500',None):
            with self.subTest(value=value),self.assertRaises(ValueError):validate_timeout_ms(value)
        for value in ('500.0','-100','1e3','True','2001',''):
            with self.subTest(value=value),self.assertRaises(ValueError):parse_timeout_ms(value)
        with patch.dict(os.environ,{},clear=True):self.assertEqual(500,configured_timeout_ms())
        with patch.dict(os.environ,{'AXOL_CONTROLLER_REMOTE_TIMEOUT_MS':'2000'}):self.assertEqual(2000,configured_timeout_ms())
        self.assertEqual(32,outstanding_capacity(500));self.assertEqual(57,outstanding_capacity(1000));self.assertEqual(107,outstanding_capacity(2000))

class WheelBudgetTests(unittest.IsolatedAsyncioTestCase):
    async def test_each_configured_budget_stops_and_requires_explicit_rearming(self):
        for timeout in (250,500,1000,2000):
            with self.subTest(timeout=timeout):
                now=[10.]
                controller=Controller(Simulator(),lambda:now[0],remote_timeout_ms=timeout)
                generation=controller.claim();sequence=0
                async def send(kind,**values):
                    nonlocal sequence
                    sequence+=1
                    return await controller.handle(dict(version=1,generation=generation,epoch=controller.epoch,sequence=sequence,kind=kind,**values))
                self.assertTrue((await send('arm',neutral=True))['ok'])
                self.assertTrue((await send('sample',input_deadline=10.+timeout/1000.,deadman=True,forward=.05,left=0,counterclockwise=0))['ok'])
                now[0]=10.+timeout/1000.-.001;controller.tick();self.assertTrue(controller.armed)
                epoch=controller.epoch
                now[0]=10.+timeout/1000.;controller.tick();self.assertFalse(controller.armed)
                reply=await send('sample',input_deadline=now[0]+timeout/1000.,deadman=True,forward=.05,left=0,counterclockwise=0)
                self.assertFalse(reply['ok']);self.assertFalse(controller.armed)
                self.assertGreater(controller.epoch,epoch)
                hello=controller.reply('hello',0)
                self.assertEqual(timeout,hello['remote_timeout_ms']);self.assertEqual(1,hello['remote_timeout_version'])

    async def test_larger_budget_never_makes_an_already_expired_queued_sample_fresh(self):
        now=[10.]
        controller=Controller(Simulator(),lambda:now[0],remote_timeout_ms=1000)
        generation=controller.claim()
        base=dict(version=1,generation=generation,epoch=controller.epoch)
        self.assertTrue((await controller.handle(dict(base,sequence=1,kind='arm',neutral=True)))['ok'])
        now[0]=10.2
        reply=await controller.handle(dict(base,sequence=2,kind='sample',input_deadline=10.1,deadman=True,forward=.05,left=0,counterclockwise=0))
        self.assertFalse(reply['ok']);self.assertFalse(controller.armed)
        self.assertIn('deadline',reply['error'].lower())

class ArmBudgetTests(unittest.TestCase):
    def test_all_budgets_expire_without_resurrection_and_keep_a_fresh_explicit_start(self):
        for timeout in (250,500,1000,2000):
            with self.subTest(timeout=timeout):
                now=[100.]
                authority=RemoteAuthority(lambda:now[0],True,timeout_ms=timeout);authority.connected=True
                message=dict(authority_id=str(uuid.uuid4()),authority_epoch=2,epoch=2,age_ms=0,can_move=True,authority_deadline=100.+timeout/1000.)
                authority.begin(message)
                now[0]=100.+timeout/1000.-.001;self.assertFalse(authority.expired(0))
                now[0]=100.+timeout/1000.;self.assertTrue(authority.expired(0))
                self.assertEqual('expired',authority.renew(dict(message,authority_deadline=now[0]+timeout/1000.)))
                now[0]=200.
                message.update(authority_id=str(uuid.uuid4()),authority_deadline=now[0]+timeout/1000.)
                with self.assertRaises(ValueError):authority.begin(dict(message,age_ms=101))
                authority.begin(message)
                now[0]+=.15
                captured_deadline=now[0]+(timeout-101)/1000.-.005
                self.assertEqual('renewed',authority.renew(dict(message,age_ms=101,authority_deadline=captured_deadline)))
                self.assertEqual(captured_deadline,authority.lease.deadline)
                self.assertEqual('revoked',authority.renew(dict(message,age_ms=timeout+1)))

    def test_advertised_budget_cannot_be_exceeded(self):
        authority=RemoteAuthority(lambda:100.,True,timeout_ms=250);authority.connected=True
        message=dict(authority_id=str(uuid.uuid4()),authority_epoch=2,epoch=2,age_ms=0,can_move=True,authority_deadline=100.251)
        with self.assertRaisesRegex(ValueError,'250 ms'):authority.begin(message)

class RecordedGapTests(unittest.TestCase):
    def test_recorded_delivery_gap_fits_two_seconds_but_never_revives_expired_authority(self):
        gap=1.0706518919905648
        consumed=.4105582690099254
        for timeout,expected in [(1000,'expired'),(2000,'renewed')]:
            with self.subTest(timeout=timeout):
                now=[100.]
                authority=RemoteAuthority(lambda:now[0],True,timeout_ms=timeout)
                authority.connected=True
                message=dict(authority_id=str(uuid.uuid4()),authority_epoch=15,epoch=15,
                    age_ms=16.8539,can_move=True,authority_deadline=now[0]+timeout/1000.-consumed)
                authority.begin(message)
                now[0]+=gap
                renewed=dict(message,authority_deadline=now[0]+timeout/1000.-consumed)
                self.assertEqual(expected,authority.renew(renewed))
                if timeout==2000:
                    self.assertGreater(authority.lease.deadline-now[0],1.5)
                    now[0]=authority.lease.deadline
                    self.assertEqual('expired',authority.renew(dict(renewed,authority_deadline=now[0]+2.)))

if __name__=='__main__':unittest.main()
