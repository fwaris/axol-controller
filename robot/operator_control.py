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
        self.c=owner;self.token=None;self.mode=None;self.binding=None;self.table=None;self.stereo_review=None

    def event(self,stage,**values):
        self.c.policy_delivery=dict(kind="task_operator",version=VERSION,token=self.token,stage=stage,**values)

    def revoke(self):
        self.token=None;self.mode=None;self.binding=None;self.stereo_review=None
        self.c.interlock.publish_snapshot('.operator_hold',dict(phase='stopped',seen=self.c.clock()))

    def require(self,message,mode='arms'):
        c=self.c
        if self.token is None or message.get('operator_token')!=self.token or self.mode!=mode:
            raise ValueError('Operator mode changed; select the mode again')
        if c.state.fault:
            raise ValueError('Arm fault prevents movement: '+str(c.state.fault))
        if not c.backend.enabled:
            raise ValueError('Arm hold is disabled; select Arms again')
        feedback_age=c.clock()-c.state.seen
        if not 0<=feedback_age<=.100:
            raise ValueError(f'Arm feedback is {feedback_age*1000:.1f} ms old; requires 0 to 100 ms before movement')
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
        review, self.stereo_review = self.stereo_review, None
        if kind=='task_operator_prepare':
            mode=message.get('mode');token=str(uuid.UUID(message.get('token','')))
            if mode not in ('arms','wheels','lift'):raise ValueError('Unknown operator mode')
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
        elif kind=='task_operator_lift_check':
            self.require(message,'lift')
            request=str(uuid.UUID(message.get('request_id','')))
            if c.operation is not None and not c.operation.done():
                raise ValueError('Wait for the current operation')
            c.operation=asyncio.create_task(self.check_lift_depth(request,self.token,message.get('frame')))
        elif kind=='task_operator_table':
            error=c.interlock.stationary_error()
            if error:raise ValueError(error)
            base=c.interlock.read_snapshot('.base')
            self.table=dict(workspace=workspace(message.get('workspace')),frame=(base['generation'],base['frame_epoch']))
            self.event('table_saved')
        elif kind=='task_operator_stereo_move':
            self.move_reviewed(message,review)
        elif kind in ('task_operator_pose','task_operator_preview','task_operator_stereo_review'):
            execute=kind=='task_operator_pose'
            if execute:self.require(message)
            else:
                error=c.interlock.stationary_error()
                if error:raise ValueError(error)
                if c.state.phase not in ('readonly','holding','ready'):raise ValueError('Wait for stationary arms before preview')
                if c.clock()-c.state.seen>.100 or c.state.fault:raise ValueError('Fresh fault-free feedback required')
            table=self.environment(message)
            target=message.get('destination')
            depth_preview=(not execute and target in ('table_ready','vr_ready') and not c.backend.simulation
                           and message.get('pose_depth_observation') is True)
            needs_depth = target == 'table_ready' and not c.backend.simulation
            if kind=='task_operator_stereo_review' and (not needs_depth or type(message.get('stereo_review_version')) is not int or message['stereo_review_version']!=1):
                raise ValueError('Stereo exceptions require a matching real Table ready preview')
            if needs_depth and (type(message.get('pose_depth_version')) is not int or message['pose_depth_version'] != 1):
                raise ValueError('Reconnect the matching app for depth-aware Table ready')
            default_preview = not execute and target in ('vr_ready','table_ready')
            if not (depth_preview or needs_depth or default_preview):
                self.check_start(target,message)
            if target not in ('vr_ready','table_ready','fold','lift_clear'):raise ValueError('Unknown pose destination')
            if c.operation is not None and not c.operation.done():raise ValueError('An operator operation is already running')
            request=str(uuid.UUID(message.get('request_id','')))
            if execute:
                c.remote_authority.begin(message)
                c.state=replace(c.state,last_authority=c.clock())
            c.operation=asyncio.create_task(self.plan_pose(dict(message),request,target,table,execute,(self.token,c.state.epoch,c.state.generation),depth_preview))
        else:raise ValueError('Unknown operator command')

    async def check_lift_depth(self,request,token,frame):
        from pose_depth import record_pose
        from pose_obstacles import approach_report
        c=self.c
        def current():
            base=c.interlock.read_snapshot('.base')
            lift=base.get('lift',{})
            return (self.token==token and self.mode=='lift' and c.state.phase=='operator_wheels'
                    and not c.state.fault and c.clock()-c.state.seen<=.100
                    and not c.interlock.stationary_error() and base['enabled'] and base['parked']
                    and base['frame_epoch']==frame and lift.get('last_raise')==token
                    and lift.get('percent') is not None and not lift.get('moving') and not lift.get('token'))
        outcome = ""
        try:
            if not current():raise ValueError("Wait for fresh stopped lift and parked base feedback")
            if c.backend.simulation:
                message="Simulated lift stopped. No physical tabletop depth is available."
            else:
                lift = c.interlock.read_snapshot('.base')['lift']
                start, end = lift['start_percent'], lift['percent']
                outcome = (f"Measured lift {start:.1f}% → {end:.1f}%." if end > start else
                           f"No rise measured ({start:.1f}% → {end:.1f}%).")
                if end <= start:
                    outcome += " Board reported jog." if lift.get("jog_seen") else " Board did not report jog."
                scene,seen,_,joints=await record_pose(c,request,current,obstacles=True)
                message=await asyncio.to_thread(approach_report,c.backend.model,joints,scene,request)
                message = f"{outcome} {message}"
                if not current() or not 0<=c.clock()-seen<=10:
                    raise ValueError("Frame changed or depth expired")
            if self.token==token:self.event('lift_checked',request_id=request,message=message,frame=frame)
        except (ValueError,RuntimeError,OSError,KeyError,TypeError) as error:
            if self.token==token:self.event('failed',request_id=request,reason=(outcome+" Post-lift clearance unknown: "+str(error)).strip())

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
            if mode in ('wheels','lift'):
                digest=self.held_digest()
                self.binding=dict(token=token,arm_generation=c.state.generation,arm_epoch=c.state.epoch,
                    model_id=c.backend.model.id,pose_digest=digest)
                c.state=replace(c.state,phase='operator_wheels',reason='Holding current posture for column adjustment' if mode=='lift' else 'Holding current posture for keyboard driving')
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
        if self.mode not in ('wheels','lift') or self.binding is None or c.state.phase!='operator_wheels':return
        if (self.binding['arm_generation']!=c.state.generation or self.binding['arm_epoch']!=c.state.epoch
            or self.binding['model_id']!=c.backend.model.id or self.binding['pose_digest']!=self.held_digest()):
            c.stop('Wheel hold binding changed; select Wheels again');return
        error=float(np.max(np.abs(np.asarray(c.state.measured)-c.target)))
        if c.state.fault or c.clock()-c.state.seen>.100 or error>math.radians(2):
            c.stop('Wheel hold revoked: stale arm feedback, fault or tracking error above 2 degrees');return
        c.interlock.publish_snapshot('.operator_hold',dict(self.binding,phase='lift' if self.mode=='lift' else 'held',enabled=c.backend.enabled,
            seen=c.clock(),feedback_seen=c.state.seen,error_rad=error,fault=c.state.fault))

    def check_start(self,target,message):
        c=self.c
        if target=='lift_clear':
            from surface_recovery import entry
            entry(c.backend.model,c.state.measured,message)
        elif target=='table_ready' and message.get('pose_retraction_policy') is not None:
            try:check_rows(c.backend.model,[c.state.measured],height_floor(message))
            except ValueError:
                from pose_retraction import entry
                entry(c.backend.model,c.state.measured,message)
        else:check_rows(c.backend.model,[c.state.measured],height_floor(message))

    def move_reviewed(self,message,review):
        from pose_obstacles import MAX_CAPTURE_AGE
        c=self.c
        self.require(message)
        if (not review or c.backend.simulation or message.get('destination')!='table_ready'
                or type(message.get('stereo_review_version')) is not int or message['stereo_review_version']!=1 or c.state.phase!='holding'
                or (c.operation is not None and not c.operation.done())
                or c.tasks.run is not None or c.state.plan is not None):
            raise ValueError('Review a fresh Table ready route in arm hold first')
        plan=review['plan']
        base=c.interlock.read_snapshot('.base')
        if (review['token']!=self.token or review['generation']!=c.state.generation or review['epoch']!=c.state.epoch
                or plan['model_id']!=c.backend.model.id or message.get('review_id')!=plan['id']
                or message.get('review_digest')!=plan['digest'] or message.get('capture_id')!=review['capture']
                or review['frame']!=(base['generation'],base['frame_epoch']) or review['base_epoch']!=base['epoch']
                or not 0<=c.clock()-review['seen']<=MAX_CAPTURE_AGE):
            raise ValueError('Stereo review expired or its binding changed; review again')
        if self.environment(message)!=review['table']:raise ValueError('Table settings changed; review again')
        require_binding(plan,message)
        if np.max(np.abs(np.asarray(c.state.measured)-review['measured']))>math.radians(.25):
            raise ValueError('Measured posture changed since stereo review; review again')
        age=message.get('age_ms')
        if message.get('can_move') is not True or type(age) not in (int,float) or not 0<=age<=100:
            raise ValueError('Fresh focused operator confirmation is required for the stereo exception')
        c.remote_authority.begin(message)
        c.state=replace(c.state,last_authority=c.clock())
        self.start_pose_plan(message,'table_ready',review['table'],plan)
        c.tasks.diagnostic('operator_stereo_exception',plan_id=plan['id'],digest=plan['digest'],
                           capture=review['capture'],cells=review['cell_count'])
        self.event('stereo_started',request_id=message['request_id'])

    def start_pose_plan(self,message,target,table,plan):
        c=self.c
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
        now=c.clock()
        c.last_tick=now  # Execution timing begins after the stationary planning handoff.
        c.preparation.motion_started=now;c.preparation.motion_stage=0;c.preparation.motion_wait=None
        c.state=replace(c.state,phase='moving',plan=plan,started=now,reason='Executing requested pose')

    async def plan_pose(self,message,request,target,table,execute,context,depth_preview=False):
        c=self.c;token,epoch,generation=context
        if c.state.epoch!=epoch or c.state.generation!=generation or (execute and (self.token!=token or self.mode!='arms')):return
        observed = None
        illustration_start = None
        default_preview = not execute and target in ('vr_ready','table_ready')
        overlay = {}
        needs_depth = target == 'table_ready' and not c.backend.simulation
        def verify_capture():
            from pose_obstacles import MAX_CAPTURE_AGE
            scene, seen, frame, joints = observed
            base = c.interlock.read_snapshot('.base')
            if (not 0 <= c.clock() - seen <= MAX_CAPTURE_AGE or c.clock()-c.state.seen > .100
                    or c.state.fault or c.interlock.stationary_error()
                    or frame != (base['generation'], base['frame_epoch'])
                    or np.max(np.abs(np.asarray(c.state.measured)-joints)) > math.radians(2)):
                raise ValueError('Depth observation expired or robot moved; request a new Table ready route')
        try:
            if depth_preview or needs_depth:
                from pose_depth import record_pose
                def current():
                    return (c.state.epoch==epoch and c.state.generation==generation and not c.state.fault
                            and c.state.phase in ('readonly','holding','ready') and c.clock()-c.state.seen<=.100)
                try:
                    if needs_depth:
                        from native_actions import LINKS
                        observed = await record_pose(c,request,current,obstacles=True)
                        if observed is None:raise ValueError('No depth grid returned')
                        verify_capture()
                        scene, _, _, joints = observed
                        frames = c.backend.model.transforms(np.asarray(joints))
                        tips = c.backend.model.tips(np.asarray(joints))
                        pose = [[*frames[n][:3,3]] for n in LINKS[:8]] + [list(tips[0])] + [[*frames[n][:3,3]] for n in LINKS[8:]] + [list(tips[1])]
                        overlay = dict(depth_grid=scene, depth_pose=pose)
                    else:await record_pose(c,request,current)
                    c.tasks.diagnostic('set_pose_depth_recorded',request_id=request,diagnostic_only=not needs_depth)
                except (ValueError,OSError,TimeoutError) as error:
                    c.tasks.diagnostic('set_pose_depth_unavailable',request_id=request,reason=str(error))
                    if needs_depth:raise ValueError(f'Table ready depth unavailable: {error}') from error
                if not current() or c.interlock.stationary_error():
                    raise ValueError('Arm or base state changed while observing Set pose')
            if default_preview:
                illustration_start = list(observed[3] if observed is not None else c.state.measured)
            if depth_preview or needs_depth or default_preview:
                self.check_start(target,message)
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
            if observed is not None:action['pose_depth_grid']=observed[0]
            if table is not None:action['workspace']=table
            if execute:c.state=replace(c.state,phase='planning',plan=None,reason='Planning requested pose')
            measured = list(c.state.measured)
            result=await c.planning_session.request(dict(start=measured,action=action))
            cells = None
            if (not result['ok'] and message.get('kind')=='task_operator_stereo_review' and observed is not None):
                from pose_obstacles import blocking_cell, review_cells
                if blocking_cell(observed[0],result['error']) is not None:
                    verify_capture()
                    if c.state.generation!=generation or c.state.epoch!=epoch or self.token!=token:return
                    # This candidate stays outside the execution state until its exact
                    # intersections are displayed and the operator explicitly accepts it.
                    candidate = {k:v for k,v in action.items() if k!='pose_depth_grid'}
                    result = await c.planning_session.request(dict(start=measured,action=candidate))
                    if result['ok']:
                        cells = await asyncio.to_thread(review_cells,c.backend.model,measured,result['plan']['path'],observed[0],request)
            if c.state.generation!=generation or c.state.epoch!=epoch or (execute and (self.token!=token or self.mode!='arms')):return
            if not result['ok']:raise ValueError(result['error'])
            if execute or observed is not None:
                age_before=(c.clock()-c.state.seen)*1000
                refresh_at=c.clock()
                try:
                    async with asyncio.timeout(.100):
                        while True:
                            await asyncio.sleep(0)
                            await c.read_state()
                            if c.state.generation!=generation or c.state.epoch!=epoch or (execute and (self.token!=token or self.mode!='arms')):return
                            if c.state.fault or not c.backend.enabled or c.state.seen>=refresh_at:break
                            await asyncio.sleep(.005)
                except TimeoutError:
                    if execute:self.require(message)
                    raise ValueError('No arm feedback captured after planning within 100 ms')
                c.tasks.diagnostic('pose_feedback_refreshed',request_id=request,
                    before_ms=age_before,after_ms=(c.clock()-c.state.seen)*1000)
            illustration_start = None
            plan=dict(result['plan'],id=str(uuid.uuid4()),epoch=epoch,operator_request_id=request)
            require_binding(plan,message)
            if observed is not None:
                verify_capture()
                if cells is None and plan.get('depth_request') != request:raise ValueError('Planner did not validate this depth capture')
                if cells is not None:
                    from pose_obstacles import MAX_CAPTURE_AGE
                    if self.token != token:return
                    held = self.mode=='arms' and token is not None and c.state.phase=='holding' and c.backend.enabled
                    overlay['stereo_review'] = dict(cells=cells,held=held,generation=generation,epoch=epoch,remaining_ms=int(1000*(MAX_CAPTURE_AGE-(c.clock()-observed[1]))))
                    if held:
                        self.stereo_review=dict(plan=plan,token=token,generation=generation,epoch=epoch,
                            frame=observed[2],base_epoch=base['epoch'],seen=observed[1],table=table,measured=measured,
                            capture=request,cell_count=len(cells))
            preview=dict(plan['preparation_preview'],id=plan['id'],epoch=epoch,request_id=request,digest=plan['digest'],model_id=plan['model_id'])
            self.event('pose_preview',request_id=request,preview=preview,execute=execute,**overlay)
            if execute:
                self.start_pose_plan(message,target,table,plan)
        except asyncio.CancelledError:raise
        except Exception as error:
            if c.state.generation==generation and c.state.epoch==epoch:
                if execute:c.state=replace(c.state,phase='holding',plan=None,reason='Pose failed: '+str(error))
                c.tasks.diagnostic('pose_plan_failed',request_id=request,reason=str(error),
                    last_authority_age_ms=(c.clock()-c.state.last_authority)*1000,
                    feedback_age_ms=(c.clock()-c.state.seen)*1000,enabled=c.backend.enabled,fault=c.state.fault)
                if overlay:
                    from pose_obstacles import blocking_cell
                    overlay['depth_blocked'] = blocking_cell(overlay['depth_grid'], str(error))
                if illustration_start is not None:
                    from preparation_kinematics import direct_pose_illustration
                    try:
                        links = await asyncio.to_thread(direct_pose_illustration,c.backend.model,illustration_start,target)
                        overlay['illustration'] = dict(destination=target,model_id=c.backend.model.id,
                                                       generation=generation,epoch=epoch,links=links)
                    except (ValueError,KeyError,TypeError,OSError) as illustration_error:
                        c.tasks.diagnostic('pose_illustration_unavailable',request_id=request,reason=str(illustration_error))
                if c.state.generation==generation and c.state.epoch==epoch and self.token==token:
                    self.event('failed',request_id=request,reason=str(error),diagnostics=list(c.tasks.trace)[-24:],**overlay)
