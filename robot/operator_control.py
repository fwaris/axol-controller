"""Explicit operator intents and current-pose wheel hold; no planning implementation."""
import asyncio
from dataclasses import replace
import hashlib
import json
import math
import os
import uuid
import numpy as np
from native_actions import workspace
from tip_height import height_floor, bind_height, check_rows, require_binding

VERSION=1
FIELDS=("token","arm_generation","arm_epoch","model_id","pose_digest")

class OperatorControl:
    def __init__(self,owner):
        self.c=owner;self.token=None;self.mode=None;self.binding=None;self.table=None;self.stereo_review=None;self.splay_review=None

    def event(self,stage,**values):
        if stage == 'failed':
            values.setdefault('diagnostics', list(self.c.tasks.trace)[-24:])
        self.c.policy_delivery=dict(kind="task_operator",version=VERSION,token=self.token,stage=stage,**values)

    def revoke(self):
        self.token=None;self.mode=None;self.binding=None;self.stereo_review=None;self.splay_review=None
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
        from pose_scene_override import source
        message=source(message)
        review, self.stereo_review = self.stereo_review, None
        splay, self.splay_review = self.splay_review, None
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
        elif kind=='task_operator_splay_move':
            self.move_splay(message,splay)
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
            reduced = message.get('reduced_margin', False)
            if type(reduced) is not bool or (reduced and kind != 'task_operator_stereo_review'):
                raise ValueError('Reduced scene margin requires an explicit Set pose review')
            if target == 'splay' and (execute or kind != 'task_operator_preview'):
                raise ValueError('Elbow splay requires an exact preview and explicit clear-sweep Move')
            from preparation_geometry import DEFAULT_DESTINATIONS, TABLE_DESTINATIONS
            if target not in (*DEFAULT_DESTINATIONS, 'lift_clear', 'splay'):
                raise ValueError('Unknown pose destination')
            depth_preview=(not execute and target in DEFAULT_DESTINATIONS and not c.backend.simulation
                           and message.get('pose_depth_observation') is True)
            needs_depth = target in TABLE_DESTINATIONS and not c.backend.simulation and message.get('pose_scene_override_policy') is None
            if kind=='task_operator_stereo_review' and (not needs_depth or type(message.get('stereo_review_version')) is not int or message['stereo_review_version']!=1):
                raise ValueError('Stereo exceptions require a matching real Table ready preview')
            if needs_depth and (type(message.get('pose_depth_version')) is not int or message['pose_depth_version'] != 1):
                raise ValueError('Reconnect the matching app for depth-aware Table ready')
            default_preview = not execute and target in DEFAULT_DESTINATIONS
            if not (depth_preview or needs_depth or default_preview):
                self.check_start(target,message)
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
        from preparation_geometry import TABLE_DESTINATIONS
        c=self.c
        if target=='splay':
            from surface_recovery import SPLAY, entry
            if message.get('surface_recovery_policy') != SPLAY:
                raise ValueError('Matching elbow splay support required')
            entry(c.backend.model,c.state.measured,message)
        elif target=='lift_clear':
            from surface_recovery import entry
            entry(c.backend.model,c.state.measured,message)
        elif target in TABLE_DESTINATIONS and message.get('pose_retraction_policy') is not None:
            try:check_rows(c.backend.model,[c.state.measured],height_floor(message))
            except ValueError:
                from pose_retraction import entry
                entry(c.backend.model,c.state.measured,message)
        else:check_rows(c.backend.model,[c.state.measured],height_floor(message))

    @staticmethod
    def pose_margin_source(message, reduced_margin):
        if not reduced_margin:
            return message
        from tip_height import MARGIN
        height = height_floor(message)
        if height is None:
            raise ValueError('Set a tabletop estimate before reviewing a reduced margin')
        # Only this reviewed route uses a 2 mm guard above the original estimate.
        # The measured footprint, when enabled, still uses its own original geometry.
        return dict(message, minimum_tip_height=height - (MARGIN - .002))

    def move_reviewed(self,message,review):
        from pose_obstacles import MAX_CAPTURE_AGE
        from preparation_geometry import DEFAULT_DESTINATIONS, TABLE_DESTINATIONS
        c=self.c
        self.require(message)
        target=message.get('destination')
        if (not review or c.backend.simulation or target not in TABLE_DESTINATIONS or target!=review['destination']
                or type(message.get('stereo_review_version')) is not int or message['stereo_review_version']!=1 or c.state.phase!='holding'
                or (c.operation is not None and not c.operation.done())
                or c.tasks.run is not None or c.state.plan is not None):
            raise ValueError('Review a fresh Table ready route in arm hold first')
        plan=review['plan']
        base=c.interlock.read_snapshot('.base')
        if (review['token']!=self.token or review['generation']!=c.state.generation or review['epoch']!=c.state.epoch
                or plan['model_id']!=c.backend.model.id or plan['preparation_profile']!=DEFAULT_DESTINATIONS[target]
                or message.get('review_id')!=plan['id']
                or message.get('review_digest')!=plan['digest'] or message.get('capture_id')!=review['capture']
                or review['frame']!=(base['generation'],base['frame_epoch']) or review['base_epoch']!=base['epoch']
                or not 0<=c.clock()-review['seen']<=MAX_CAPTURE_AGE):
            raise ValueError('Stereo review expired or its binding changed; review again')
        if self.environment(message)!=review['table']:raise ValueError('Table settings changed; review again')
        if (height_floor(message)!=review['tabletop']
                or message.get('reduced_margin', False) is not review['reduced_margin']):
            raise ValueError('Scene height or margin changed; review again')
        source = message if review.get('raised_ready') else self.pose_margin_source(message, review['reduced_margin'])
        require_binding(plan,source)
        if np.max(np.abs(np.asarray(c.state.measured)-review['measured']))>math.radians(.25):
            raise ValueError('Measured posture changed since stereo review; review again')
        age=message.get('age_ms')
        if message.get('can_move') is not True or type(age) not in (int,float) or not 0<=age<=100:
            raise ValueError('Fresh focused operator confirmation is required for the stereo exception')
        request=str(uuid.UUID(message.get('request_id','')))
        c.remote_authority.begin(message)
        c.state=replace(c.state,last_authority=c.clock())
        self.start_pose_plan(source,target,review['table'],plan,request)
        c.tasks.diagnostic('operator_stereo_exception',plan_id=plan['id'],digest=plan['digest'],
                           capture=review['capture'],cells=review['cell_count'],reduced_margin=review['reduced_margin'],raised_ready=review.get('raised_ready',False))
        self.event('stereo_started',request_id=request,reduced_margin=review['reduced_margin'],raised_ready=review.get('raised_ready',False))

    def move_splay(self,message,review):
        c = self.c
        self.require(message)
        if (not review or message.get('sweep_clear') is not True or message.get('destination') != 'splay'
                or c.state.phase != 'holding' or c.tasks.run is not None
                or (c.operation is not None and not c.operation.done())):
            raise ValueError('Preview in arm hold and confirm the elbow is free and its outward sweep is clear')
        plan = review['plan']
        base = c.interlock.read_snapshot('.base')
        if (review['token'] != self.token or review['generation'] != c.state.generation
                or review['epoch'] != c.state.epoch or plan['model_id'] != c.backend.model.id
                or message.get('review_id') != plan['id'] or message.get('review_digest') != plan['digest']
                or review['frame'] != (base['generation'],base['frame_epoch'],base['epoch'])
                or not 0 <= c.clock() - review['seen'] <= 45.
                or np.max(np.abs(np.asarray(c.state.measured)-plan['start'])) > math.radians(.25)):
            raise ValueError('Elbow preview expired or the robot moved; preview again')
        if self.environment(message) != review['table']:
            raise ValueError('Table settings changed; preview again')
        require_binding(plan,message)
        self.check_start('splay',message)
        age = message.get('age_ms')
        if message.get('can_move') is not True or type(age) not in (int,float) or not 0 <= age <= 100:
            raise ValueError('Fresh focused operator confirmation required for elbow splay')
        request = str(uuid.UUID(message.get('request_id','')))
        c.remote_authority.begin(message)
        c.state = replace(c.state,last_authority=c.clock())
        self.start_pose_plan(message,'splay',review['table'],plan,request)
        self.event('splay_started',request_id=request)

    def start_pose_plan(self,message,target,table,plan,request):
        c=self.c
        self.require(message)
        if "AXOL_JETSON_PREVIEW" in os.environ:
            from preparation_geometry import DEFAULT_DESTINATIONS
            if (os.environ.get("AXOL_JETSON_NAMED_EXECUTION") != "1" or target not in DEFAULT_DESTINATIONS
                    or plan.get("planner") != "axol_jetson" or plan.get("preparation_profile") != DEFAULT_DESTINATIONS[target]):
                raise ValueError("Jetson execution requires a locally validated matching named pose")
        if plan.get('pose_scene_override_policy') != message.get('pose_scene_override_policy'):
            raise ValueError('Set pose scene override changed during planning')
        if plan.get('raised_ready_policy') is not None:
            from raised_ready import check_live
            check_live(c,plan,plan['start'])
        elif target in ('lift_clear','splay'):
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
        plan['operator_request_id']=request
        c.state=replace(c.state,phase='moving',plan=plan,started=now,reason='Executing requested pose')

    async def plan_pose(self,message,request,target,table,execute,context,depth_preview=False):
        from preparation_geometry import CARRY_POLICY, DEFAULT_POSE_POLICY, DEFAULT_DESTINATIONS, TABLE_DESTINATIONS, uses_table_goal
        c=self.c;token,epoch,generation=context
        if c.state.epoch!=epoch or c.state.generation!=generation or (execute and (self.token!=token or self.mode!='arms')):return
        observed = None
        illustration_start = None
        default_preview = not execute and target in DEFAULT_DESTINATIONS
        overlay = {}
        needs_depth = target in TABLE_DESTINATIONS and not c.backend.simulation and message.get('pose_scene_override_policy') is None
        reviewing = message.get('kind') == 'task_operator_stereo_review'
        reduced_margin = reviewing and message.get('reduced_margin') is True
        raised_ready = False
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
            source = self.pose_margin_source(message, reduced_margin)
            illustration_action = dict(source, operator_direct=True)
            if uses_table_goal(target) and height_floor(message) is not None:
                illustration_action['table_ready_goal_height'] = height_floor(message)
            if depth_preview or needs_depth:
                from pose_depth import PoseExposureUnavailable, record_pose
                def current():
                    return (c.state.epoch==epoch and c.state.generation==generation and not c.state.fault
                            and c.state.phase in ('readonly','holding','ready') and c.clock()-c.state.seen<=.100)
                async def capture_stereo():
                    from native_actions import LINKS
                    observation = await record_pose(c, request, current, obstacles=True)
                    if observation is None:
                        raise ValueError('No depth grid returned')
                    scene, _, _, joints = observation
                    frames = c.backend.model.transforms(np.asarray(joints))
                    tips = c.backend.model.tips(np.asarray(joints))
                    pose = ([[*frames[n][:3, 3]] for n in LINKS[:8]] + [list(tips[0])] +
                            [[*frames[n][:3, 3]] for n in LINKS[8:]] + [list(tips[1])])
                    return observation, dict(depth_grid=scene, depth_pose=pose)

                try:
                    if needs_depth:
                        observed, overlay = await capture_stereo()
                        verify_capture()
                    else:await record_pose(c,request,current)
                    c.tasks.diagnostic('set_pose_depth_recorded',request_id=request,diagnostic_only=not needs_depth)
                except (ValueError,OSError,TimeoutError) as error:
                    c.tasks.diagnostic('set_pose_depth_unavailable',request_id=request,reason=str(error))
                    if needs_depth:raise ValueError(f'Table ready depth unavailable: {error}') from error
                if not current() or c.interlock.stationary_error():
                    raise ValueError('Arm or base state changed while observing Set pose')
            if default_preview:
                illustration_start = list(observed[3] if observed is not None else c.state.measured)
            if reduced_margin:
                try:
                    check_rows(c.backend.model, [c.state.measured], height_floor(source))
                except ValueError:
                    if target != 'table_ready_splayed':
                        raise
                    from raised_ready import entry
                    entry(c.backend.model,c.state.measured,message)
                    source = message
                    raised_ready = True
            elif depth_preview or needs_depth or default_preview:
                self.check_start(target,source)
            base=c.interlock.read_snapshot('.base')
            binding=dict(carry_policy=CARRY_POLICY,base_generation=base['generation'],base_epoch=base['epoch'],
                base_frame_epoch=base['frame_epoch'],arm_generation=generation,arm_epoch=epoch)
            binding['operator_token']=token
            profile = DEFAULT_DESTINATIONS.get(target, 'surface_recovery')
            action=dict(kind=profile,
                carry_policy=CARRY_POLICY,model_id=c.backend.model.id,request_id=request,side_limit=1.,rear_limit=.9,
                preparation_binding=binding,operator_direct=True)
            if target in ('lift_clear','splay'):
                from surface_recovery import POLICY,SPLAY
                action['surface_recovery_policy']=SPLAY if target=='splay' else POLICY
            else:
                action['default_pose_policy']=DEFAULT_POSE_POLICY
                binding.update(default_pose_policy=DEFAULT_POSE_POLICY,location='at_table' if table is not None else 'unmodeled_scene')
            if target in TABLE_DESTINATIONS and not reduced_margin and message.get('pose_retraction_policy') is not None:
                from pose_retraction import POLICY
                if message['pose_retraction_policy']!=POLICY:raise ValueError('Matching lift-first Table ready support required')
                action['pose_retraction_policy']=POLICY
            bind_height(action,source)
            if raised_ready:
                from raised_ready import POLICY
                action['raised_ready_policy'] = POLICY
            if uses_table_goal(target):
                goal_height = message.get('table_ready_goal_height',height_floor(message))
                if goal_height is not None:action['table_ready_goal_height'] = goal_height
            if message.get('pose_scene_override_policy') is not None:
                action['pose_scene_override_policy'] = message['pose_scene_override_policy']
            if observed is not None:action['pose_depth_grid']=observed[0]
            if table is not None:action['workspace']=table
            if execute:c.state=replace(c.state,phase='planning',plan=None,reason='Planning requested pose')
            measured = list(c.state.measured)
            result=await c.planning_session.request(dict(start=measured,action=action))
            cells = None
            if not result['ok'] and reviewing and observed is not None:
                from pose_obstacles import blocking_cell, review_cells
                if blocking_cell(observed[0],result['error']) is not None:
                    verify_capture()
                    if c.state.generation!=generation or c.state.epoch!=epoch or self.token!=token:return
                    # This candidate stays outside the execution state until its exact
                    # intersections are displayed and the operator explicitly accepts it.
                    candidate = {k:v for k,v in action.items() if k!='pose_depth_grid'}
                    result = await c.planning_session.request(dict(start=measured,action=candidate))
                    if result['ok']:
                        if c.state.generation != generation or c.state.epoch != epoch or self.token != token:
                            return
                        # Refresh the scene after numerical validation. The review
                        # lists intersections of this exact route with the new image.
                        original_frame = observed[2]
                        for attempt in range(3):
                            # Let telemetry and the camera publish past the
                            # trajectory decode before taking another exposure.
                            await asyncio.sleep(.15)
                            if not current() or self.token != token:
                                raise ValueError('Robot changed during stereo review; preview a new route')
                            try:
                                observed, overlay = await capture_stereo()
                                break
                            except PoseExposureUnavailable:
                                if attempt == 2:
                                    raise
                        verify_capture()
                        current_base = c.interlock.read_snapshot('.base')
                        if (observed[2] != original_frame or current_base['epoch'] != base['epoch']
                                or np.max(np.abs(np.asarray(observed[3]) - measured)) > math.radians(2)):
                            raise ValueError('Robot changed during stereo review; preview a new route')
                        cells = await asyncio.to_thread(
                            review_cells, c.backend.model, measured, result['plan']['path'], observed[0], request)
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
            require_binding(plan,source)
            if observed is not None:
                verify_capture()
                if cells is None and plan.get('depth_request') != request:raise ValueError('Planner did not validate this depth capture')
                if cells is not None or reduced_margin:
                    from pose_obstacles import MAX_CAPTURE_AGE
                    if self.token != token:return
                    held = self.mode=='arms' and token is not None and c.state.phase=='holding' and c.backend.enabled
                    conflicts = cells if cells is not None else []
                    overlay['stereo_review'] = dict(cells=conflicts,held=held,generation=generation,epoch=epoch,
                        remaining_ms=int(1000*(MAX_CAPTURE_AGE-(c.clock()-observed[1]))),reduced_margin=reduced_margin,raised_ready=raised_ready)
                    if held:
                        self.stereo_review=dict(plan=plan,destination=target,token=token,generation=generation,epoch=epoch,
                            frame=observed[2],base_epoch=base['epoch'],seen=observed[1],table=table,measured=measured,
                            capture=request,cell_count=len(conflicts),tabletop=height_floor(message),reduced_margin=reduced_margin,raised_ready=raised_ready)
            if target=='splay' and self.token==token and token is not None and self.mode=='arms' and c.state.phase=='holding':
                self.splay_review = dict(plan=plan,token=token,generation=generation,epoch=epoch,table=table,seen=c.clock(),
                    frame=(base['generation'],base['frame_epoch'],base['epoch']))
            preview=dict(plan['preparation_preview'],id=plan['id'],epoch=epoch,request_id=request,digest=plan['digest'],model_id=plan['model_id'])
            self.event('pose_preview',request_id=request,preview=preview,execute=execute,
                       sample_count=len(plan['path']),worker_seconds=result.get('worker_seconds'),
                       wire_decode_seconds=result.get('wire_decode_seconds'),stages=result.get('timings'),**overlay)
            if message.get('pose_scene_override_policy') is not None:
                c.tasks.diagnostic('set_pose_scene_override',request_id=request,destination=target,execute=execute,plan_id=plan['id'])
            if execute:
                self.start_pose_plan(message,target,table,plan,request)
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
                # Stereo and scalar-height conflicts are independent. A voxel at
                # the starting hand must not hide the existing explicit margin
                # review and leave the operator unknowingly on lift-first recovery.
                start_height_blocked = False
                if observed is not None and not reduced_margin:
                    try:
                        check_rows(c.backend.model, [c.state.measured], height_floor(message))
                    except ValueError:
                        start_height_blocked = True
                if observed is not None and not reduced_margin and (
                        start_height_blocked or 'Scene height clearance:' in str(error)
                        or 'global gripper minimum is' in str(error)):
                    try:
                        lower = self.pose_margin_source(message, True)
                        check_rows(c.backend.model, [c.state.measured], height_floor(lower))
                        overlay['height_override_available'] = True
                    except ValueError:
                        if target == 'table_ready_splayed':
                            try:
                                from raised_ready import entry
                                entry(c.backend.model,c.state.measured,message)
                                overlay['height_override_available'] = True
                            except ValueError:
                                pass
                if illustration_start is not None:
                    from preparation_kinematics import direct_pose_illustration
                    try:
                        links = await asyncio.to_thread(direct_pose_illustration,c.backend.model,illustration_start,target,illustration_action)
                        overlay['illustration'] = dict(destination=target,model_id=c.backend.model.id,
                                                       generation=generation,epoch=epoch,links=links)
                    except (ValueError,KeyError,TypeError,OSError) as illustration_error:
                        c.tasks.diagnostic('pose_illustration_unavailable',request_id=request,reason=str(illustration_error))
                if c.state.generation==generation and c.state.epoch==epoch and self.token==token:
                    self.event('failed',request_id=request,reason=str(error),diagnostics=list(c.tasks.trace)[-24:],**overlay)
