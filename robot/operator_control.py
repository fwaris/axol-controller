"""Explicit operator intents and current-pose wheel hold; no planning implementation."""
import asyncio
from dataclasses import replace
import hashlib
import json
import math
import uuid
import numpy as np
from native_actions import workspace
from tip_height import height_floor, bind_height, check_rows, require_binding

VERSION=1
FIELDS=("token","arm_generation","arm_epoch","model_id","pose_digest")

class OperatorControl:
    def __init__(self,owner):
        self.c=owner;self.token=None;self.mode=None;self.binding=None;self.table=None

    def event(self,stage,**values):
        self.c.policy_delivery=dict(kind="task_operator",version=VERSION,token=self.token,stage=stage,**values)

    def revoke(self):
        self.token=None;self.mode=None;self.binding=None
        self.c.interlock.publish_snapshot('.operator_hold',dict(phase='stopped',seen=self.c.clock()))

    def require(self,message,mode='arms'):
        c=self.c
        if self.token is None or message.get('operator_token')!=self.token or self.mode!=mode:
            raise ValueError('Operator mode changed; select the mode again')
        if c.state.fault or not c.backend.enabled or c.clock()-c.state.seen>.100:
            raise ValueError('Fresh, enabled, fault-free arm hold required')
        if mode=='arms':
            error=c.interlock.stationary_error()
            if error:raise ValueError(error)

    def environment(self,message):
        height_floor(message)
        mode=message.get('table_mode')
        if mode=='model_led':return None
        if mode!='measured':raise ValueError('Choose Off or Measured table model')
        base=self.c.interlock.read_snapshot('.base')
        if (self.table is None or self.table['frame']!=(base['generation'],base['frame_epoch'])
            or workspace(message.get('workspace'))!=self.table['workspace']):
            raise ValueError('Save fresh table measurements in Setup; the base frame changed or no table was saved')
        return self.table['workspace']

    async def handle(self,message):
        c=self.c;kind=message['kind']
        if kind=='task_operator_prepare':
            mode=message.get('mode');token=str(uuid.UUID(message.get('token','')))
            if mode not in ('arms','wheels'):raise ValueError('Unknown operator mode')
            age=message.get('age_ms')
            if message.get('can_move') is not True or type(age) not in (int,float) or not 0<=age<=100:
                raise ValueError('Fresh explicit mode selection required')
            error=c.interlock.stationary_error()
            if error:raise ValueError(error)
            if c.state.fault or c.backend.fault:raise ValueError('Arm fault requires operator intervention')
            if mode=='arms' and message.get('initialize_grippers') is True:
                check_rows(c.backend.model,[c.state.measured],height_floor(message))
            previous=c.operation
            if c.state.phase=='enabling' and (previous is None or previous.done()):raise ValueError('SDK initialization is still finishing; wait for holding')
            if previous is not None and not previous.done() and c.state.phase!='enabling':previous.cancel()
            c.stop('Changing operator mode; current motion discarded')
            self.token=token;self.mode=mode
            c.operation=asyncio.create_task(self.prepare(token,mode,message.get('initialize_grippers') is True,previous))
        elif kind=='task_operator_table':
            error=c.interlock.stationary_error()
            if error:raise ValueError(error)
            base=c.interlock.read_snapshot('.base')
            self.table=dict(workspace=workspace(message.get('workspace')),frame=(base['generation'],base['frame_epoch']))
            self.event('table_saved')
        elif kind in ('task_operator_pose','task_operator_preview'):
            execute=kind=='task_operator_pose'
            if execute:self.require(message)
            else:
                error=c.interlock.stationary_error()
                if error:raise ValueError(error)
                if c.state.phase not in ('readonly','holding','ready'):raise ValueError('Wait for stationary arms before preview')
                if c.clock()-c.state.seen>.100 or c.state.fault:raise ValueError('Fresh fault-free feedback required')
            table=self.environment(message)
            target=message.get('destination')
            if target=='lift_clear':
                from surface_recovery import entry
                entry(c.backend.model,c.state.measured,message)
            elif target=='table_ready' and message.get('pose_retraction_policy') is not None:
                try:check_rows(c.backend.model,[c.state.measured],height_floor(message))
                except ValueError:
                    from pose_retraction import entry
                    entry(c.backend.model,c.state.measured,message)
            else:check_rows(c.backend.model,[c.state.measured],height_floor(message))
            if target not in ('vr_ready','table_ready','fold','lift_clear'):raise ValueError('Unknown pose destination')
            if c.operation is not None and not c.operation.done():raise ValueError('An operator operation is already running')
            request=str(uuid.UUID(message.get('request_id','')))
            if execute:
                c.remote_authority.begin(message)
                c.state=replace(c.state,last_authority=c.clock())
            c.operation=asyncio.create_task(self.plan_pose(dict(message),request,target,table,execute,(self.token,c.state.epoch,c.state.generation)))
        else:raise ValueError('Unknown operator command')

    async def prepare(self,token,mode,grippers,previous):
        c=self.c
        try:
            if previous is not None and previous is not asyncio.current_task() and not previous.done():
                await asyncio.wait_for(asyncio.shield(asyncio.gather(previous,return_exceptions=True)),10.)
            if self.token!=token:return
            c.interlock.enter()
            c.state=replace(c.state,phase='enabling',plan=None)
            if not c.backend.enabled or (grippers and not c.policy_initialized):
                await c.enable(policy=grippers,notify=False)
            else:c.state=replace(c.state,phase='holding')
            if self.token!=token:return
            if c.state.fault or not c.backend.enabled:raise ValueError(c.state.reason)
            if c.clock()-c.state.seen>.100:raise ValueError('Arm feedback is stale after preparation')
            c.target=np.asarray(c.state.measured).copy()
            c.preparation.stage='idle';c.preparation.preview=None
            if mode=='wheels':
                digest=self.held_digest()
                self.binding=dict(token=token,arm_generation=c.state.generation,arm_epoch=c.state.epoch,
                    model_id=c.backend.model.id,pose_digest=digest)
                c.state=replace(c.state,phase='operator_wheels',reason='Holding current posture for keyboard driving')
                self.publish()
            else:c.state=replace(c.state,phase='holding',reason='Arms ready; explicit Move or Start required')
            self.event('ready',mode=mode,binding=self.binding,grippers_initialized=c.policy_initialized)
        except asyncio.CancelledError:raise
        except Exception as error:
            if self.token==token:self.event('failed',reason=str(error))

    def held_digest(self):
        c=self.c
        values=np.asarray(c.target,dtype='<f8').tobytes()
        if getattr(c.backend,'policy_enabled',False):values+=np.asarray(c.backend.gripper_target,dtype='<f8').tobytes()
        return hashlib.sha256(values).hexdigest()

    def publish(self):
        c=self.c
        if self.mode!='wheels' or self.binding is None or c.state.phase!='operator_wheels':return
        if (self.binding['arm_generation']!=c.state.generation or self.binding['arm_epoch']!=c.state.epoch
            or self.binding['model_id']!=c.backend.model.id or self.binding['pose_digest']!=self.held_digest()):
            c.stop('Wheel hold binding changed; select Wheels again');return
        error=float(np.max(np.abs(np.asarray(c.state.measured)-c.target)))
        if c.state.fault or c.clock()-c.state.seen>.100 or error>math.radians(2):
            c.stop('Wheel hold revoked: stale arm feedback, fault or tracking error above 2 degrees');return
        c.interlock.publish_snapshot('.operator_hold',dict(self.binding,phase='held',enabled=c.backend.enabled,
            seen=c.clock(),feedback_seen=c.state.seen,error_rad=error,fault=c.state.fault))

    async def plan_pose(self,message,request,target,table,execute,context):
        c=self.c;token,epoch,generation=context
        if c.state.epoch!=epoch or c.state.generation!=generation or (execute and (self.token!=token or self.mode!='arms')):return
        try:
            from preparation_geometry import CARRY_POLICY,DEFAULT_POSE_POLICY
            base=c.interlock.read_snapshot('.base')
            binding=dict(carry_policy=CARRY_POLICY,base_generation=base['generation'],base_epoch=base['epoch'],
                base_frame_epoch=base['frame_epoch'],arm_generation=generation,arm_epoch=epoch)
            binding['operator_token']=token
            action=dict(kind='surface_recovery' if target=='lift_clear' else 'preparation_raise' if target=='fold' else 'preparation_default_vr' if target=='vr_ready' else 'preparation_default_table',
                carry_policy=CARRY_POLICY,model_id=c.backend.model.id,request_id=request,side_limit=1.,rear_limit=.9,
                preparation_binding=binding,operator_direct=True)
            if target=='lift_clear':
                from surface_recovery import POLICY
                action['surface_recovery_policy']=POLICY
            elif target!='fold':
                action['default_pose_policy']=DEFAULT_POSE_POLICY
                binding.update(default_pose_policy=DEFAULT_POSE_POLICY,location='at_table' if table is not None else 'unmodeled_scene')
            if target=='table_ready' and message.get('pose_retraction_policy') is not None:
                from pose_retraction import POLICY
                if message['pose_retraction_policy']!=POLICY:raise ValueError('Matching lift-first Table ready support required')
                action['pose_retraction_policy']=POLICY
            bind_height(action,message)
            if table is not None:action['workspace']=table
            if execute:c.state=replace(c.state,phase='planning',plan=None,reason='Planning requested pose')
            result=await c.planning_session.request(dict(start=list(c.state.measured),action=action))
            if c.state.generation!=generation or c.state.epoch!=epoch or (execute and (self.token!=token or self.mode!='arms')):return
            if not result['ok']:raise ValueError(result['error'])
            plan=dict(result['plan'],id=str(uuid.uuid4()),epoch=epoch)
            require_binding(plan,message)
            preview=dict(plan['preparation_preview'],id=plan['id'],epoch=epoch,request_id=request,digest=plan['digest'],model_id=plan['model_id'])
            self.event('pose_preview',request_id=request,preview=preview,execute=execute)
            if execute:
                self.require(message)
                if target=='lift_clear':
                    from surface_recovery import entry,check_live
                    entry(c.backend.model,c.state.measured,message)
                    check_live(c,plan,plan['start'])
                elif plan.get('pose_retraction') is not None:
                    from pose_retraction import check_live
                    check_live(c,plan,plan['start'])
                else:check_rows(c.backend.model,[c.state.measured],height_floor(message))
                if self.environment(message)!=table:raise ValueError('Environment changed during planning')
                if c.remote_authority.expired(c.state.last_authority):raise ValueError(c.remote_authority.failure_reason())
                if np.max(np.abs(np.asarray(c.state.measured)-plan['start']))>math.radians(2):raise ValueError('Measured pose changed during planning; Move again')
                if plan.get('rest_contact_threshold') is not None:c.backend.begin_rest_guard(plan['rest_contact_threshold'])
                c.preparation.motion_started=c.clock();c.preparation.motion_stage=0;c.preparation.motion_wait=None
                c.state=replace(c.state,phase='moving',plan=plan,started=c.clock(),reason='Executing requested pose')
        except asyncio.CancelledError:raise
        except Exception as error:
            if c.state.generation==generation and c.state.epoch==epoch:
                if execute:c.state=replace(c.state,phase='holding',plan=None,reason='Pose failed: '+str(error))
                c.tasks.diagnostic('pose_plan_failed',request_id=request,reason=str(error),
                    last_authority_age_ms=(c.clock()-c.state.last_authority)*1000)
                self.event('failed',request_id=request,reason=str(error),diagnostics=list(c.tasks.trace)[-24:])
