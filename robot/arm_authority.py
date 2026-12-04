"""Bounded remote UI authority, independent of the robot-local servo guards."""
import asyncio
from dataclasses import dataclass
import hmac
import json
import math
import time
import uuid
from remote_link import DEFAULT_TIMEOUT_MS, validate_timeout_ms

UI_SNAPSHOT_MS=100.
AUTHORITY_VERSION=1

def clock_lower_bound(clock):
    return max(0.,clock()-time.get_clock_info('monotonic').resolution)

@dataclass(frozen=True)
class Lease:
    identifier:str
    source_epoch:int
    deadline:float

class RemoteAuthority:
    def __init__(self,clock,required=False,timeout_ms=DEFAULT_TIMEOUT_MS):
        self.timeout_ms=validate_timeout_ms(timeout_ms)
        self.timeout_seconds=self.timeout_ms/1000.
        self.clock=clock
        self.required=required
        self.lease=None
        self.connected=False
        self.revoked=()
        self.loss_reason=None
        self.last_received={}

    def remember_revocation(self,identity):
        if identity not in self.revoked:self.revoked=(*self.revoked,identity)[-128:]

    def revoke(self,reason=None):
        if self.loss_reason is None and reason is not None:self.loss_reason=reason
        if self.lease is not None:self.remember_revocation((self.lease.identifier,self.lease.source_epoch))
        self.lease=None

    def failure_reason(self):
        return self.loss_reason or f'Remote movement authority expired; {self.timeout_ms} ms budget'

    @staticmethod
    def identity(message):
        identifier=message.get('authority_id')
        if not isinstance(identifier,str) or str(uuid.UUID(identifier))!=identifier:raise ValueError('Invalid remote authority identity')
        epoch=message.get('authority_epoch')
        if type(epoch) is not int or epoch<0:raise ValueError('Invalid remote authority epoch')
        return identifier,epoch

    def deadline(self,message):
        deadline=message.get('authority_deadline')
        if type(deadline) not in (int,float) or not math.isfinite(deadline):raise ValueError('Finite remote authority deadline required')
        remaining=deadline-self.clock()
        age=message.get('age_ms')
        if (type(age) not in (int,float) or not math.isfinite(age) or age<0
            or not 0<remaining or remaining+age/1000.>self.timeout_seconds+1e-9):
            raise ValueError(f'Remote authority deadline expired or exceeds {self.timeout_ms} ms from input capture')
        return deadline

    def begin(self,message):
        if not self.required:return
        if not self.connected:raise ValueError('Independent remote authority channel is unavailable')
        identifier,epoch=self.identity(message)
        if (identifier,epoch) in self.revoked:raise ValueError('Remote authority was revoked; review and explicitly Start again')
        if epoch!=message.get('epoch'):raise ValueError('Remote authority does not bind this Start epoch')
        age=message.get('age_ms')
        if type(age) not in (int,float) or not math.isfinite(age) or not 0<=age<=UI_SNAPSHOT_MS or message.get('can_move') is not True:
            raise ValueError('Fresh focused UI snapshot required for remote authority')
        self.lease=Lease(identifier,epoch,self.deadline(message))
        self.last_received={}
        self.loss_reason=None

    def expired(self,last_authority):
        if not self.required:return self.clock()-last_authority>=self.timeout_seconds
        return self.lease is None or self.clock()>=self.lease.deadline

    def control_renewal(self, message, generation, epoch):
        renewal = message["lease_renewal"]
        if (message.get("kind") not in ("status", "task_predict", "task_observe")
                or message.get("generation") != generation or type(message.get("epoch")) is not int
                or message["epoch"] != epoch or renewal.get("can_move") is not True
                or not self.required or not self.connected or self.lease is None):
            return "inactive"
        try:
            self.deadline(renewal)
            return self.renew(renewal)
        except (ValueError, TypeError):
            return "invalid"

    def tracking(self, measured, target, limit_deg, jaws=None):
        if len(measured) != 14 or len(target) != 14:
            raise ValueError("Expected 14 joints for tracking")
        errors = [abs(a-b) for a,b in zip(measured, target)]
        if not all(map(math.isfinite, errors)):
            raise ValueError("Invalid joint tracking sample")
        joint = max(range(14), key=errors.__getitem__)
        jaw_error = jaws is not None and any(abs(a-b) > .03 for a,b in zip(*jaws))
        return (joint if errors[joint] > math.radians(limit_deg) else None), jaw_error

    def motion_tick(self, gap, feedback_age, elapsed, native_reset, last_authority):
        expired = self.expired(last_authority)
        reason = ("Native SDK reset exceeded its 30-second playback limit" if native_reset and elapsed >= 30 else
                  f"Control-loop gap {gap*1000:.1f} ms exceeds 50 ms" if gap > .05 else
                  self.failure_reason() if expired else
                  f"Arm telemetry age {feedback_age*1000:.1f} ms exceeds 100 ms" if feedback_age > .100 else None)
        diagnostics = None
        if expired:
            diagnostics = dict(self.last_received, channel_connected=self.connected,
                               last_renewal_age_ms=(self.clock()-last_authority)*1000)
        return reason, diagnostics

    def renew(self,message):
        """Ignore old identities; an expired lease can only be replaced by Start."""
        identifier,epoch=self.identity(message)
        age=message.get('age_ms')
        fresh=message.get('can_move') is True and type(age) in (int,float) and math.isfinite(age) and 0<=age<=self.timeout_ms
        if not fresh:self.remember_revocation((identifier,epoch))
        if self.lease is None:return 'inactive'
        if (identifier,epoch)!=(self.lease.identifier,self.lease.source_epoch):return 'stale'
        if self.clock()>=self.lease.deadline:return 'expired'
        if not fresh:return 'revoked'
        try:deadline=self.deadline(message)
        except ValueError:return 'expired_packet'
        # Queued, reordered or repeated input may never extend a newer deadline.
        if deadline<=self.lease.deadline:return 'superseded'
        self.lease=Lease(identifier,epoch,deadline)
        return 'renewed'

async def serve_authority(socket,controller,token,is_owner,report=None):
    """One reader and bounded latest-only clock replies; sending never gates renewal."""
    from websockets.exceptions import ConnectionClosed
    generation=controller.state.generation
    replies=asyncio.Queue(maxsize=1)
    writer=None
    claimed=False
    try:
        raw=await asyncio.wait_for(socket.recv(),3)
        if not isinstance(raw,str) or len(raw.encode('utf-8'))>65536:
            raise ValueError("Bounded authority handshake required")
        hello=json.loads(raw)
        if (not isinstance(hello,dict) or hello.get('version')!=AUTHORITY_VERSION or hello.get('kind')!='authority_hello'
            or not isinstance(hello.get('token'),str) or not hmac.compare_digest(hello['token'],token)
            or generation is None or hello.get('generation')!=generation or not is_owner()):
            raise ValueError('Invalid authority session')
        if controller.remote_authority.connected:raise ValueError('Another authority channel owns this session')
        controller.remote_authority.connected=True;claimed=True
        await socket.send(json.dumps(dict(version=1,kind='authority_hello',generation=generation,budget_ms=controller.remote_authority.timeout_ms,
                                         server_time=clock_lower_bound(controller.clock))))
        async def publish():
            while True:await socket.send(await replies.get())
        writer=asyncio.create_task(publish())
        sequence=0
        previous_received=None
        async for raw in socket:
            if not isinstance(raw,str) or len(raw.encode('utf-8'))>65536:
                raise ValueError("Bounded authority message required")
            if not isinstance(raw,str) or len(raw)>2048:raise ValueError('Bounded text authority required')
            message=json.loads(raw,parse_constant=lambda value:(_ for _ in ()).throw(ValueError(value)))
            if (not isinstance(message,dict) or message.get('version')!=1 or message.get('kind')!='authority'
                or message.get('generation')!=generation or controller.state.generation!=generation or not is_owner()
                or type(message.get('sequence')) is not int or message['sequence']<=sequence):
                raise ValueError('Expired or replayed authority session')
            sequence=message['sequence']
            received=controller.clock()
            receive_gap_ms=(received-previous_received)*1000 if previous_received is not None else None
            previous_received=received
            outcome='clock'
            if message.get('authority_id') is not None:
                outcome=controller.remote_authority.renew(message)
                if outcome not in ('stale','inactive'):
                    trace=dict(sequence=sequence,outcome=outcome,receive_gap_ms=receive_gap_ms)
                    for key,source in [('ui_age_ms','age_ms'),('sender_gap_ms','sender_gap_ms')]:
                        number=message.get(source)
                        if type(number) in (int,float) and math.isfinite(number):trace[key]=number
                    controller.remote_authority.last_received=trace
                if outcome in ('expired','revoked','expired_packet'):
                    if report is not None:report('authority_packet',outcome=outcome,ui_age_ms=message.get('age_ms'),sequence=sequence,
                        receive_gap_ms=receive_gap_ms,
                        deadline_remaining_ms=(controller.remote_authority.lease.deadline-controller.clock())*1000 if controller.remote_authority.lease else None)
                if outcome=='renewed':
                    from dataclasses import replace
                    controller.state=replace(controller.state,last_authority=controller.clock())
                elif outcome in ('expired','revoked'):
                    age=message.get('age_ms')
                    reason=(f'Remote movement authority expired; {controller.remote_authority.timeout_ms} ms input deadline elapsed' if outcome=='expired' else
                            f'UI authority snapshot stale: {age:.1f} ms exceeds {controller.remote_authority.timeout_ms} ms' if type(age) in (int,float) and age>controller.remote_authority.timeout_ms else
                            'Movement authority explicitly revoked by the app')
                    controller.remote_authority.revoke(reason)
                    if controller.state.phase=='moving':controller.stop(reason+'; hold retained')
            reply=json.dumps(dict(version=1,kind='authority_ack',generation=generation,sequence=sequence,
                                  server_time=clock_lower_bound(controller.clock),outcome=outcome))
            if replies.full():replies.get_nowait()
            replies.put_nowait(reply)
    except (ConnectionClosed,ValueError,asyncio.TimeoutError):
        await socket.close(1008,'Authority session ended')
    finally:
        if writer is not None:
            writer.cancel();await asyncio.gather(writer,return_exceptions=True)
        if claimed and controller.state.generation==generation:
            if report is not None:report("authority_channel_lost")
            controller.remote_authority.connected=False
            controller.remote_authority.revoke('Remote authority channel disconnected; hold retained')
            if controller.state.phase=='moving':controller.stop('Remote authority channel disconnected; hold retained')
