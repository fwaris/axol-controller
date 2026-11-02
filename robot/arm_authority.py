"""Bounded remote UI authority, independent of the robot-local servo guards."""
import asyncio
from dataclasses import dataclass
import hmac
import json
import math
import time
import uuid

REMOTE_AUTHORITY_SECONDS=.500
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
    def __init__(self,clock,required=False):
        self.clock=clock
        self.required=required
        self.lease=None
        self.connected=False
        self.revoked=()

    def remember_revocation(self,identity):
        if identity not in self.revoked:self.revoked=(*self.revoked,identity)[-128:]

    def revoke(self):
        if self.lease is not None:self.remember_revocation((self.lease.identifier,self.lease.source_epoch))
        self.lease=None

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
        if not 0<remaining<=REMOTE_AUTHORITY_SECONDS:raise ValueError('Remote authority deadline expired or exceeds 500 ms')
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

    def expired(self,last_authority):
        if not self.required:return self.clock()-last_authority>=REMOTE_AUTHORITY_SECONDS
        return self.lease is None or self.clock()>=self.lease.deadline

    def renew(self,message):
        """Ignore old identities; an expired lease can only be replaced by Start."""
        identifier,epoch=self.identity(message)
        age=message.get('age_ms')
        fresh=message.get('can_move') is True and type(age) in (int,float) and math.isfinite(age) and 0<=age<=UI_SNAPSHOT_MS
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

async def serve_authority(socket,controller,token,is_owner):
    """One reader and bounded latest-only clock replies; sending never gates renewal."""
    from websockets.exceptions import ConnectionClosed
    generation=controller.state.generation
    replies=asyncio.Queue(maxsize=1)
    writer=None
    claimed=False
    try:
        hello=json.loads(await asyncio.wait_for(socket.recv(),3))
        if (not isinstance(hello,dict) or hello.get('version')!=AUTHORITY_VERSION or hello.get('kind')!='authority_hello'
            or not isinstance(hello.get('token'),str) or not hmac.compare_digest(hello['token'],token)
            or generation is None or hello.get('generation')!=generation or not is_owner()):
            raise ValueError('Invalid authority session')
        if controller.remote_authority.connected:raise ValueError('Another authority channel owns this session')
        controller.remote_authority.connected=True;claimed=True
        await socket.send(json.dumps(dict(version=1,kind='authority_hello',generation=generation,budget_ms=500,
                                         server_time=clock_lower_bound(controller.clock))))
        async def publish():
            while True:await socket.send(await replies.get())
        writer=asyncio.create_task(publish())
        sequence=0
        async for raw in socket:
            if not isinstance(raw,str) or len(raw)>2048:raise ValueError('Bounded text authority required')
            message=json.loads(raw,parse_constant=lambda value:(_ for _ in ()).throw(ValueError(value)))
            if (not isinstance(message,dict) or message.get('version')!=1 or message.get('kind')!='authority'
                or message.get('generation')!=generation or controller.state.generation!=generation or not is_owner()
                or type(message.get('sequence')) is not int or message['sequence']<=sequence):
                raise ValueError('Expired or replayed authority session')
            sequence=message['sequence']
            outcome='clock'
            if message.get('authority_id') is not None:
                outcome=controller.remote_authority.renew(message)
                if outcome=='renewed':
                    from dataclasses import replace
                    controller.state=replace(controller.state,last_authority=controller.clock())
                elif outcome in ('expired','revoked'):
                    if controller.state.phase=='moving':
                        age=message.get('age_ms')
                        reason=('Remote movement authority expired; 500 ms input deadline elapsed' if outcome=='expired' else
                                f'UI authority snapshot stale: {age:.1f} ms exceeds 100 ms' if type(age) in (int,float) and age>UI_SNAPSHOT_MS else
                                'Movement authority explicitly revoked by the app')
                        controller.stop(reason+'; hold retained')
                    else:controller.remote_authority.revoke()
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
            controller.remote_authority.connected=False
            controller.remote_authority.revoke()
            if controller.state.phase=='moving':controller.stop('Remote authority channel disconnected; hold retained')
